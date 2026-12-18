/* DS82 bench motor test — simple left/right drive at 100%.
 * STM8S003F3, HSI 16 MHz, OPT2=0x01 (PC5 = TIM2_CH1).
 *
 * Pins (confirmed by earlier bench work):
 *   PC5  MOSFET gate (50N06 low side), TIM2_CH1 PWM / 100% = CCR1 > ARR
 *   PC3  direction relay coil (HIGH = energised)
 *        relay off = dir 0 (CCW, seen in R8D), relay on = dir 1 (CW)
 *   PB4/PB5  hall A/B (external pull-ups)
 *   PD3  AIN4 current sense (R100 shunt)
 *   PA3  OPEN/B jack input, active low (button)
 *
 * Trigger: press PA3 button (>=50 ms) or write cmd via SWIM (see struct).
 * Pressing the button or writing cmd=0xFF while running stops the motor.
 * The relay is only switched with the gate off and the shaft at rest.
 */
#include <stdint.h>

#define R8(a) (*(volatile uint8_t *)(a))

#define PA_IDR   R8(0x5001)
#define PA_DDR   R8(0x5002)
#define PA_CR1   R8(0x5003)
#define PB_IDR   R8(0x5006)
#define PC_ODR   R8(0x500A)
#define PC_DDR   R8(0x500C)
#define PC_CR1   R8(0x500D)
#define PC_CR2   R8(0x500E)
#define CLK_CKDIVR R8(0x50C6)
#define RST_SR   R8(0x50B3)
#define IWDG_KR  R8(0x50E0)
#define IWDG_PR  R8(0x50E1)
#define IWDG_RLR R8(0x50E2)

#define TIM2_CR1   R8(0x5300)
#define TIM2_EGR   R8(0x5306)
#define TIM2_CCMR1 R8(0x5307)
#define TIM2_CCER1 R8(0x530A)
#define TIM2_PSCR  R8(0x530E)
#define TIM2_ARRH  R8(0x530F)
#define TIM2_ARRL  R8(0x5310)
#define TIM2_CCR1H R8(0x5311)
#define TIM2_CCR1L R8(0x5312)

#define TIM4_CR1  R8(0x5340)
#define TIM4_SR   R8(0x5344)
#define TIM4_PSCR R8(0x5347)
#define TIM4_ARR  R8(0x5348)

#define ADC_CSR  R8(0x5400)
#define ADC_CR1  R8(0x5401)
#define ADC_CR2  R8(0x5402)
#define ADC_DRH  R8(0x5404)
#define ADC_DRL  R8(0x5405)
#define ADC_TDRL R8(0x5407)

#define RELAY_BIT 0x08u   /* PC3 */
#define GATE_BIT  0x20u   /* PC5 */
#define KEY_DOWN  ((PA_IDR & 0x08u) == 0)
#define HALL      ((uint8_t)((PB_IDR >> 4) & 3u))

#define PWM_ARR   7999u   /* 16 MHz / 8000 = 2 kHz */

/* defaults (host may change cfg_* in RAM before sending a command) */
#define DEF_RUN_MS    5000u
#define DEF_RAMP_MS    300u
#define DEF_START_MS  1200u  /* no hall edge after start -> NOSTART */
#define DEF_LOST_MS    500u  /* no hall edge while running -> STALL   */
#define DEF_OC_RAW      80u  /* ADC raw; stall current is ~22 (5 V ref) */
#define RELAY_SETTLE_MS 80u
#define COAST_QUIET_MS 300u
#define COAST_MAX_MS  3000u
#define PAUSE_MS       700u

enum { ST_IDLE, ST_SETTLE, ST_RAMP, ST_FULL, ST_COAST, ST_PAUSE };
enum { WHY_NONE, WHY_TIME_OK, WHY_NOSTART, WHY_STALL, WHY_BUTTON,
       WHY_HOST, WHY_OVERCURRENT };
enum { CMD_NONE = 0, CMD_CYCLE = 1, CMD_DIR0 = 2, CMD_DIR1 = 3,
       CMD_STOP = 0xFF };

typedef struct {
    uint16_t edges;       /* all valid quadrature transitions */
    int16_t  position;    /* signed quadrature count           */
    uint16_t bad;         /* invalid (double) transitions      */
    uint16_t first_ms;    /* ms from start to first edge, 0xFFFF none */
    uint16_t run_ms;      /* ms gate was on                    */
    uint16_t full_ms;     /* ms at 100%                        */
    uint16_t adc_max;
    uint16_t adc_full_avg;/* mean ADC while at 100%            */
    uint16_t coast_edges;
    uint8_t  why;
    uint8_t  pad;
} DirLog;                 /* 20 bytes */

typedef struct {
    uint8_t  magic[2];    /* 0x0280 'C' 'L' */
    uint8_t  version;     /* 0x0282 */
    uint8_t  cmd;         /* 0x0283 host writes here */
    uint8_t  state;       /* 0x0284 */
    uint8_t  dir;         /* 0x0285 */
    uint8_t  duty;        /* 0x0286 */
    uint8_t  hall;        /* 0x0287 */
    uint16_t tick;        /* 0x0288 ms heartbeat */
    uint16_t adc_now;     /* 0x028A */
    uint8_t  runs;        /* 0x028C completed commands */
    uint8_t  reset_src;   /* 0x028D */
    uint16_t cfg_run_ms;  /* 0x028E */
    uint16_t cfg_ramp_ms; /* 0x0290 */
    uint16_t cfg_start_ms;/* 0x0292 */
    uint16_t cfg_lost_ms; /* 0x0294 */
    uint16_t cfg_oc_raw;  /* 0x0296 */
    uint8_t  cfg_flags;   /* 0x0298 bit0: ignore hall stall checks */
    uint8_t  cfg_cycles;  /* 0x0299 repeat count for CMD_CYCLE */
    uint8_t  pad[6];      /* 0x029A */
    DirLog   log[2];      /* 0x02A0, 0x02B4 */
} Status;

volatile __at(0x0280) Status s;

static uint8_t hall_prev;
static uint32_t adc_sum;
static uint16_t adc_n;

/* quadrature table: index = prev<<2 | now ; +1, -1, 0 (none), 2 (bad) */
static const int8_t qtab[16] = {
    0, 1, -1, 2,
   -1, 0, 2, 1,
    1, 2, 0, -1,
    2, -1, 1, 0
};

static uint16_t since_edge;

static void hall_poll(DirLog *l, uint8_t coasting)
{
    uint8_t h = HALL;
    if (h != hall_prev) {
        int8_t q = qtab[(hall_prev << 2) | h];
        hall_prev = h;
        if (q == 2) { l->bad++; return; }
        if (coasting) { l->coast_edges++; return; }
        l->edges++;
        l->position += q;
        since_edge = 0;
    }
}

static void gate_off(void)
{
    TIM2_CCER1 = 0;          /* release pin to GPIO */
    PC_ODR &= (uint8_t)~GATE_BIT;
    TIM2_CR1 = 0;
}

static void gate_duty(uint8_t pct)   /* pct 0..100, 100 = constantly on */
{
    uint16_t ccr;
    if (pct >= 100) ccr = PWM_ARR + 1u;
    else ccr = (uint16_t)(((uint32_t)(PWM_ARR + 1u) * pct) / 100u);
    TIM2_CCR1H = (uint8_t)(ccr >> 8);
    TIM2_CCR1L = (uint8_t)ccr;
    s.duty = pct;
}

static void gate_start(uint8_t pct)
{
    TIM2_CR1 = 0;
    TIM2_PSCR = 0;
    TIM2_ARRH = (uint8_t)(PWM_ARR >> 8);
    TIM2_ARRL = (uint8_t)PWM_ARR;
    TIM2_CCMR1 = 0x68;       /* PWM mode 1, preload */
    gate_duty(pct);
    TIM2_EGR = 1;            /* load preload registers */
    TIM2_CCER1 = 0x01;       /* CC1E, active high */
    TIM2_CR1 = 0x81;         /* ARPE | CEN */
}

static uint16_t adc_read(void)
{
    uint16_t v;
    ADC_CR1 = 0x21;          /* start conversion (ADON already set, keep /4) */
    while (!(ADC_CSR & 0x80)) {}
    v = ADC_DRL;
    v |= (uint16_t)ADC_DRH << 8;
    ADC_CSR = 0x04;          /* clear EOC, keep channel 4 */
    return v;
}

static uint8_t tick_elapsed(void)
{
    if (TIM4_SR & 1u) { TIM4_SR = 0; s.tick++; IWDG_KR = 0xAA; return 1; }
    return 0;
}

/* returns 1 if an abort was requested */
static uint8_t key_latch;
static uint8_t key_cnt;
static uint8_t abort_req(void)
{
    if (s.cmd == CMD_STOP) { s.cmd = CMD_NONE; return WHY_HOST; }
    if (key_latch) { key_latch = 0; return WHY_BUTTON; }
    return 0;
}

static void key_ms(void)   /* called each ms; latch a debounced press */
{
    if (KEY_DOWN) {
        if (key_cnt < 255) key_cnt++;
        if (key_cnt == 50) key_latch = 1;
    } else key_cnt = 0;
}

static void wait_ms(uint16_t ms, DirLog *l)
{
    while (ms) {
        if (l) hall_poll(l, 1); else hall_prev = HALL;
        if (tick_elapsed()) { key_ms(); ms--; }
    }
}

/* wait until the shaft is quiet (no hall change for COAST_QUIET_MS) */
static void coast(DirLog *l)
{
    uint16_t quiet = 0, total = 0;
    s.state = ST_COAST;
    while (quiet < COAST_QUIET_MS && total < COAST_MAX_MS) {
        uint16_t before = l->coast_edges;
        hall_poll(l, 1);
        if (l->coast_edges != before) quiet = 0;
        if (tick_elapsed()) { key_ms(); quiet++; total++; }
    }
}

static uint8_t run_dir(uint8_t dir)
{
    DirLog *l = &s.log[dir];
    uint16_t t = 0, ramp = s.cfg_ramp_ms, run = s.cfg_run_ms;
    uint8_t why = 0, pct;
    uint16_t a;

    /* reset this direction's log */
    {
        uint8_t i, *p = (uint8_t *)l;
        for (i = 0; i < sizeof(DirLog); i++) p[i] = 0;
    }
    l->first_ms = 0xFFFF;
    s.dir = dir;

    /* relay change only with gate off */
    gate_off();
    s.state = ST_SETTLE;
    if (dir) PC_ODR |= RELAY_BIT; else PC_ODR &= (uint8_t)~RELAY_BIT;
    wait_ms(RELAY_SETTLE_MS, 0);
    hall_prev = HALL;
    since_edge = 0;
    adc_sum = 0; adc_n = 0;

    pct = ramp ? 30 : 100;
    gate_start(pct);
    s.state = ramp ? ST_RAMP : ST_FULL;

    while (t < run) {
        hall_poll(l, 0);
        if (l->edges && l->first_ms == 0xFFFF) l->first_ms = t;
        if (!tick_elapsed()) continue;
        key_ms();
        t++;
        since_edge++;

        a = adc_read();
        s.adc_now = a;
        if (a > l->adc_max) l->adc_max = a;
        if (a >= s.cfg_oc_raw) { why = WHY_OVERCURRENT; break; }

        if (s.state == ST_RAMP) {
            uint16_t p = 30u + (uint16_t)((70ul * t) / ramp);
            if (p >= 100u) { p = 100u; s.state = ST_FULL; }
            gate_duty((uint8_t)p);
        } else {
            l->full_ms++;
            adc_sum += a; adc_n++;
        }

        if (!(s.cfg_flags & 1u)) {
            if (!l->edges && t >= s.cfg_start_ms) { why = WHY_NOSTART; break; }
            if (l->edges && since_edge >= s.cfg_lost_ms) { why = WHY_STALL; break; }
        }
        why = abort_req();
        if (why) break;
        s.hall = HALL;
    }
    gate_off();
    s.duty = 0;
    l->run_ms = t;
    if (adc_n) l->adc_full_avg = (uint16_t)(adc_sum / adc_n);
    if (!why) why = WHY_TIME_OK;
    l->why = why;

    coast(l);          /* relay stays put until the shaft stops */
    PC_ODR &= (uint8_t)~RELAY_BIT;
    return why;
}

static void init(void)
{
    uint8_t i, *p = (uint8_t *)&s;
    for (i = 0; i < sizeof(Status); i++) p[i] = 0;
    s.reset_src = RST_SR;
    RST_SR = 0x1F;
    CLK_CKDIVR = 0;              /* 16 MHz HSI */

    /* outputs low first, then drive */
    PC_ODR &= (uint8_t)~(RELAY_BIT | GATE_BIT);
    PC_CR2 &= (uint8_t)~(RELAY_BIT | GATE_BIT);
    PC_CR1 |= RELAY_BIT | GATE_BIT;   /* push-pull */
    PC_DDR |= RELAY_BIT | GATE_BIT;
    gate_off();

    PA_DDR &= (uint8_t)~0x0Cu;
    PA_CR1 |= 0x0Cu;                  /* pull-ups on PA2/PA3 */

    /* TIM4: 16 MHz / 128 / 125 = 1 kHz */
    TIM4_PSCR = 7;
    TIM4_ARR = 124;
    TIM4_SR = 0;
    TIM4_CR1 = 0x01;

    /* ADC: AIN4, right aligned, fADC = fMASTER/4 */
    ADC_TDRL = 0x10;                  /* disable Schmitt on AIN4 */
    ADC_CR2 = 0x08;
    ADC_CSR = 0x04;
    ADC_CR1 = 0x21;                   /* SPSEL=/4, ADON */

    /* IWDG ~250 ms: LSI/2/64 = 1 kHz, reload 250 */
    IWDG_KR = 0xCC;
    IWDG_KR = 0x55;
    IWDG_PR = 4;
    IWDG_RLR = 250;
    IWDG_KR = 0xAA;

    s.magic[0] = 'C'; s.magic[1] = 'L';
    s.version = 1;
    s.cmd = CMD_NONE;
    s.cfg_run_ms = DEF_RUN_MS;
    s.cfg_ramp_ms = DEF_RAMP_MS;
    s.cfg_start_ms = DEF_START_MS;
    s.cfg_lost_ms = DEF_LOST_MS;
    s.cfg_oc_raw = DEF_OC_RAW;
    s.cfg_flags = 0;
    s.cfg_cycles = 1;
    s.log[0].first_ms = s.log[1].first_ms = 0xFFFF;
    hall_prev = HALL;
}

void main(void)
{
    uint8_t cmd, n, w;
    init();
    for (;;) {
        s.state = ST_IDLE;
        s.hall = HALL;
        if (tick_elapsed()) {
            key_ms();
            if (!(s.tick & 63)) s.adc_now = adc_read();
        }
        cmd = s.cmd;
        if (key_latch) { key_latch = 0; cmd = CMD_CYCLE; }
        if (cmd == CMD_STOP) { s.cmd = CMD_NONE; continue; }
        if (cmd != CMD_CYCLE && cmd != CMD_DIR0 && cmd != CMD_DIR1) continue;
        s.cmd = CMD_NONE;

        n = (cmd == CMD_CYCLE) ? s.cfg_cycles : 1;
        if (!n) n = 1;
        while (n--) {
            if (cmd != CMD_DIR1) {
                w = run_dir(0);
                if (w != WHY_TIME_OK && w != WHY_NOSTART && w != WHY_STALL) break;
                if (cmd == CMD_DIR0) break;
                s.state = ST_PAUSE;
                wait_ms(PAUSE_MS, 0);
                if (abort_req()) break;
            }
            w = run_dir(1);
            if (w != WHY_TIME_OK && w != WHY_NOSTART && w != WHY_STALL) break;
            if (n) { s.state = ST_PAUSE; wait_ms(PAUSE_MS, 0); if (abort_req()) break; }
        }
        key_latch = 0;
        s.runs++;
    }
}
