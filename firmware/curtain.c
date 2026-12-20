/* DS82 curtain firmware v12.3.2
 * STM8S003F3 @16 MHz HSI, OPT2=0x01 (PC5 = TIM2_CH1)
 *
 *   PC5  MOSFET gate      PC3  direction relay (HIGH = on)
 *   PB4/PB5 hall A/B (EXTI)   PD3 AIN4 current   PA3 OPEN, PA2 CLOSE (active high)
 *   PD5 UART1 TX -> TYZS3, PD6 UART1 RX <- TYZS3, 9600 8N1, Tuya Zigbee MCU protocol
 *
 * v1 (Claude): hall-ISR position, stall-learned ends, seat re-zero, EEPROM
 *   position restore, Tuya DP1/2/3/5, buttons, retarget/reverse handling.
 * v2 adds from the ChatGPT ds82-rail design: hold-to-run teach jog (55%),
 *   both-key reference/teach marks, DP105 speed, sustained-load stop,
 *   wrong-way / bad-hall / coast-timeout faults, obstacle remote block,
 *   hand-pull start, held-key-at-boot ignore, option byte check,
 *   two-slot CRC EEPROM, Zigbee duplicate filter, byte-gap timeout, 0x05 echo.
 *
 * v3: stall-to-end only while learning (position unknown). Once calibrated,
 *   0/100 moves slow down near the end and stop at the learned soft end
 *   (1% inside the stall point) without touching it. Load limit scales with
 *   PWM. Hand movement clears an obstacle block. Hand assist flips the relay
 *   while the curtain is moved by hand so the freewheel diode does not brake.
 * v4-v6: power-on init (both ends every power-up), button menu on the board
 *   button (PD1, shared with SWIM), green LED (PA1), destination slow option.
 * v7: RJ jack = maintained dry contacts per the motor spec (held = run to the
 *   end, released / both = stop; an SPDT relay gives on = open, off = close).
 *   Idle relay = opening drive direction, so hand opening stays free after a
 *   direction reverse.
 *
 * v12.2: bound motor-only clutch motion, keep manual travel and support
 *   supervised endpoint recovery from an obstacle lock via PD1.
 * v12.3: user-settable clutch release, stored independently of calibration.
 * Position = hall quadrature counts, 0 = closed end, travel = open end.
 * A stall far from an end is an obstacle: stop, never reverse. Relay
 * changes only with gate off. Hand assist may track manual rotation.
 */
#include <stdint.h>
#include "status.h"

#ifdef HOST_TEST
#include "host_shim.h"
#else
#define R8(a) (*(volatile uint8_t *)(a))
#define SIM_EOC()
#define SIM_EE()
#endif
#define PA_ODR R8(0x5000)
#define PA_IDR R8(0x5001)
#define PA_DDR R8(0x5002)
#define PA_CR1 R8(0x5003)
#define PB_IDR R8(0x5006)
#define PB_DDR R8(0x5007)
#define PB_CR2 R8(0x5009)
#define PC_ODR R8(0x500A)
#define PC_IDR R8(0x500B)
#define PD_IDR R8(0x5010)
#define PC_DDR R8(0x500C)
#define PC_CR1 R8(0x500D)
#define PC_CR2 R8(0x500E)
#define EXTI_CR1 R8(0x50A0)
#define RST_SR R8(0x50B3)
#define CLK_CKDIVR R8(0x50C6)
#define IWDG_KR R8(0x50E0)
#define IWDG_PR R8(0x50E1)
#define IWDG_RLR R8(0x50E2)
#define FLASH_IAPSR R8(0x505F)
#define FLASH_DUKR R8(0x5064)
#define OPT2 R8(0x4803)
#define NOPT2 R8(0x4804)
#define UART_SR R8(0x5230)
#define UART_DR R8(0x5231)
#define UART_BRR1 R8(0x5232)
#define UART_BRR2 R8(0x5233)
#define UART_CR1 R8(0x5234)
#define UART_CR2 R8(0x5235)
#define UART_CR3 R8(0x5236)
#define TIM2_CR1 R8(0x5300)
#define TIM2_EGR R8(0x5306)
#define TIM2_CCMR1 R8(0x5307)
#define TIM2_CCER1 R8(0x530A)
#define TIM2_PSCR R8(0x530E)
#define TIM2_ARRH R8(0x530F)
#define TIM2_ARRL R8(0x5310)
#define TIM2_CCR1H R8(0x5311)
#define TIM2_CCR1L R8(0x5312)
#define TIM4_CR1 R8(0x5340)
#define TIM4_SR R8(0x5344)
#define TIM4_PSCR R8(0x5347)
#define TIM4_ARR R8(0x5348)
#define ADC_CSR R8(0x5400)
#define ADC_CR1 R8(0x5401)
#define ADC_CR2 R8(0x5402)
#define ADC_DRH R8(0x5404)
#define ADC_DRL R8(0x5405)
#define ADC_TDRL R8(0x5407)

#define RELAY_BIT 0x08u
#define LED_BIT 0x02u     /* PA1: green LED next to the button, high = on */
#define GATE_BIT 0x20u
#define HALL ((uint8_t)((PB_IDR >> 4) & 3u))
/* 1 = PA3 external OPEN input, 2 = PA2 external CLOSE input,
 * 4 = PD1 board button (shared with SWIM: read only, SWIM stays enabled;
 *     SWIM bit pulses are us long, the debounce filters them) */
/* jack inputs are active HIGH (24 V from jack pin 1 via 10 k, board pull-down ~100 k); PD1 button active low */
#define KEYS_RAW ((uint8_t)((PA_IDR & 0x08u) >> 3 | (PA_IDR & 0x04u) >> 1 | ((PD_IDR & 0x02u) ? 0 : 4u)))
#define PWM_ARR 799u    /* 20 kHz: above hearing */

#define RELAY_SETTLE_MS 80u
#define COAST_QUIET_MS 300u
#define HAND_RELEASE_MS 120u   /* hand let go: no edge for this long */
#define HAND_START_DUTY 50u
#define INIT_DELAY_MS 3000u
#define COAST_MAX_MS 3000u
#define MIN_TRAVEL 200
#define MAX_TRAVEL 28000
#define KEY_DEBOUNCE 50u
#define BACK_DEFAULT 25u   /* 25 Hall transitions or 200 ms, whichever comes first */
#define BACK_TAIL_MS 40u    /* bounded motor run-down after de-energizing the clutch */
#define HOLD_SLOW_MS 3000u
#define HOLD_FLIP_MS 6000u
#define HOLD_PAIR_MS 10000u
#define WRONG_WAY_COUNTS 6
#define BAD_HALL_LIMIT 4u
#define LOAD_START_MS 450u
#define LOAD_HOLD_MS 25u
#define DUP_MS 3000u
#define RX_GAP_MS 40u

#ifndef HOST_TEST
#define DI() __asm sim __endasm
#define EI() __asm rim __endasm
#endif

volatile __at(ST_BASE) Status s;

/* ---------------- hall (EXTI port B) ---------------- */
static volatile int16_t q_delta;      /* CW positive, consumed by main */
static volatile uint16_t q_edges;
static volatile uint8_t q_prev;
static const int8_t qtab[16] = { 0, 1, -1, 2, -1, 0, 2, 1, 1, 2, 0, -1, 2, -1, 1, 0 };

void hall_isr(void) __interrupt(4)
{
    uint8_t h = HALL;
    int8_t q;
    if (h == q_prev) return;
    q = qtab[(q_prev << 2) | h];
    q_prev = h;
    if (q == 2) { s.bad++; return; }
    q_delta += q;
    q_edges++;
}

/* ---------------- UART ring buffers ---------------- */
#define RXN 64u
#define TXN 128u
static volatile uint8_t rxb[RXN], rx_h, rx_t;
static volatile uint8_t txb[TXN], tx_h, tx_t;

void uart_tx_isr(void) __interrupt(17)
{
    if (tx_t != tx_h) { UART_DR = txb[tx_t]; tx_t = (uint8_t)((tx_t + 1u) & (TXN - 1u)); }
    if (tx_t == tx_h) UART_CR2 &= (uint8_t)~0x80u;   /* TIEN off */
}

void uart_rx_isr(void) __interrupt(18)
{
    uint8_t sr = UART_SR, d = UART_DR, n;
    if (sr & 0x03u) { s.rx_err++; return; }           /* PE / FE */
    if (sr & 0x08u) s.rx_err++;                        /* overrun, keep byte */
    n = (uint8_t)((rx_h + 1u) & (RXN - 1u));
    if (n != rx_t) { rxb[rx_h] = d; rx_h = n; } else s.rx_err++;
}

static uint8_t tx_free(void) { return (uint8_t)((tx_t - tx_h - 1u) & (TXN - 1u)); }
static void tx_put(uint8_t b) { txb[tx_h] = b; tx_h = (uint8_t)((tx_h + 1u) & (TXN - 1u)); }

static uint16_t mcu_seq;

static void tx_frame(uint8_t cmd, uint16_t seq, const uint8_t *d, uint8_t n)
{
    uint8_t sum, i, hdr[8];
    if (tx_free() < (uint8_t)(n + 9u)) { s.tx_drop++; return; }
    hdr[0] = 0x55; hdr[1] = 0xAA; hdr[2] = 0x02;
    hdr[3] = (uint8_t)(seq >> 8); hdr[4] = (uint8_t)seq;
    hdr[5] = cmd; hdr[6] = 0; hdr[7] = n;
    sum = 0;
    for (i = 0; i < 8; i++) { sum += hdr[i]; tx_put(hdr[i]); }
    for (i = 0; i < n; i++) { sum += d[i]; tx_put(d[i]); }
    tx_put(sum);
    s.tx_frames++;
    UART_CR2 |= 0x80u;                                 /* TIEN */
}
static uint16_t next_seq(void) { if (++mcu_seq > 0xFFF0u) mcu_seq = 1; return mcu_seq; }

static const char product[] = "{\"p\":\"zpzndjez\",\"v\":\"1.0.1\",\"g\":1}";

/* ---------------- EEPROM: two slots, generation + CRC ----------------
 * slot (12 bytes) at 0x10 / 0x20:
 *  0 magic 0xB7 (written last)  1 tag 0x52  2 generation  3 flags
 *  4-5 travel  6-7 pos  8 coast  9 speed  10 ~flags  11 crc8(1..10)
 * flags: F_CAL | F_POSVALID | F_OPENDIR, 0x80 = dirty (moving) */
#define EE (&R8(0x4000))
#define SLOT_A 0x10u
#define SLOT_B 0x20u
#define EE_BACK 0x41u
/* Preserve the v12.3 codewords. XOR of the nibbles identifies the bank
 * (F for steps 0..15, C for 16..25). Every single-bit error is invalid. */
static uint8_t pack_back(uint8_t steps)
{
    uint8_t code = (uint8_t)((steps & 15u) * 17u);
    if (steps >= 16u) code ^= 0x30u;
    return code ^ 0xf0u;
}
static uint8_t ee_slot;

static uint8_t crc8(uint8_t a)
{
    uint8_t i, j, c = 0xFF;
    const volatile uint8_t *p = EE + a + 1;
    for (i = 10; i; --i) {
        c ^= *p++;
        for (j = 8; j; --j) {
            if (c & 0x80u) c = (uint8_t)((c << 1) ^ 7u);
            else c <<= 1;
        }
    }
    return c;
}
static uint8_t slot_ok(uint8_t a)
{
    const volatile uint8_t *p = EE + a;
    return p[0] == 0xB7 && p[1] == 0x52 && (uint8_t)(p[3] ^ p[10]) == 0xFF &&
           crc8(a) == p[11];
}
static void ee_put(uint8_t a, uint8_t v)
{
    uint16_t w = 0;
    if (EE[a] == v) return;
    SIM_EE();
    if (!(FLASH_IAPSR & 0x08u)) { FLASH_DUKR = 0xAE; FLASH_DUKR = 0x56; }
    while (!(FLASH_IAPSR & 0x08u) && ++w) {}
    EE[a] = v;
    SIM_EE();
    w = 0;
    while (!(FLASH_IAPSR & 0x04u) && ++w) IWDG_KR = 0xAA;
    if (EE[a] != v) s.ee_err++;
}
static void ee_lock(void) { FLASH_IAPSR &= (uint8_t)~0x08u; }

static void ee_save(uint8_t dirty)
{
    uint8_t a = ee_slot == SLOT_A ? SLOT_B : SLOT_A, i;
    uint8_t f = (uint8_t)(s.flags & (F_CAL | F_OPENDIR | F_POSVALID));
    uint8_t img[11];
    if (s.init_stage || s.blocked) return;   /* never save an unverified position */
    if (dirty) f |= 0x80u;
    if (!(s.cfg_opts & O_SLOW)) f |= 0x10u;  /* slow-down off (key setting) */
    img[1] = 0x52; img[2] = (uint8_t)(s.ee_gen + 1u); img[3] = f;
    img[4] = (uint8_t)(s.travel >> 8); img[5] = (uint8_t)s.travel;
    img[6] = (uint8_t)((uint16_t)s.pos >> 8); img[7] = (uint8_t)s.pos;
    img[8] = s.coast_est; img[9] = s.speed; img[10] = (uint8_t)~f;
    /* skip if identical to the current slot (except generation) */
    if (ee_slot && slot_ok(ee_slot)) {
        for (i = 3; i < 11 && EE[ee_slot + i] == img[i]; i++) {}
        if (i == 11) return;
    }
    ee_put(a, 0);
    for (i = 1; i < 11; i++) ee_put((uint8_t)(a + i), img[i]);
    ee_put((uint8_t)(a + 11), crc8(a));
    ee_put(a, 0xB7);
    ee_lock();
    if (slot_ok(a)) { ee_slot = a; s.ee_gen = img[2]; } else s.ee_err++;
}
static void ee_load(void)
{
    uint8_t a = 0, f;
    const volatile uint8_t *slot;
    uint8_t oka = slot_ok(SLOT_A), okb = slot_ok(SLOT_B);
    uint8_t steps;
    for (steps=0; steps<=BACK_MAX; ++steps)
        if (EE[EE_BACK] == pack_back(steps)) s.cfg_back_ms = steps;
    if (oka && okb) a = ((int8_t)(EE[SLOT_B + 2] - EE[SLOT_A + 2]) > 0) ? SLOT_B : SLOT_A;
    else if (oka) a = SLOT_A;
    else if (okb) a = SLOT_B;
    if (!a) return;
    ee_slot = a;
    slot = EE + a;
    s.ee_gen = slot[2];
    f = slot[3];
    s.travel = ((uint16_t)slot[4] << 8) | slot[5];
    s.coast_est = slot[8] > 100 ? 15 : slot[8];
    s.speed = slot[9];
    s.flags = (uint8_t)(f & F_OPENDIR);
    if (f & 0x10u) s.cfg_opts &= (uint8_t)~O_SLOW;
    if ((f & F_CAL) && s.travel >= MIN_TRAVEL && s.travel <= MAX_TRAVEL) {
        s.flags |= F_CAL;
        if ((f & F_POSVALID) && !(f & 0x80u)) {
            s.pos = (int16_t)(((uint16_t)slot[6] << 8) | slot[7]);
            s.flags |= F_POSVALID;
        }
    } else s.travel = 0;
}

/* ---------------- hardware helpers ---------------- */
static uint8_t back_tail;
static void gate_off(void)
{
    if (s.state == ST_BACK && s.duty) back_tail = BACK_TAIL_MS;
    TIM2_CCER1 = 0;
    PC_ODR &= (uint8_t)~GATE_BIT;
    TIM2_CR1 = 0;
    s.duty = 0;
}
static void gate_duty(uint8_t pct)
{
    uint16_t c = (uint16_t)((PWM_ARR + 1u) / 100u * pct);   /* 8 per %; >= 100 % = CCR > ARR = steady on */
    TIM2_CCR1H = (uint8_t)(c >> 8);
    TIM2_CCR1L = (uint8_t)c;
    s.duty = pct;
}
static void gate_start(uint8_t pct)
{
    TIM2_CR1 = 0; TIM2_PSCR = 0;
    TIM2_ARRH = (uint8_t)(PWM_ARR >> 8); TIM2_ARRL = (uint8_t)PWM_ARR;
    TIM2_CCMR1 = 0x68;
    gate_duty(pct);
    TIM2_EGR = 1;
    TIM2_CCER1 = 0x01;
    TIM2_CR1 = 0x81;
}
static uint8_t relay_quiet;              /* ms since the relay last changed (saturating) */
/* idle relay position = the opening drive direction: the freewheel diode then
 * leaves hand opening free (the other way is braked until hand assist flips) */
/* toward the far end: near the open end the hand can only close, else open */
#define IDLE_REL idle_rel()
#define REL_NOW ((uint8_t)((PC_ODR & RELAY_BIT) != 0))
static void relay(uint8_t on)
{
    if ((TIM2_CCER1 & 1u) || (PC_IDR & GATE_BIT)) gate_off();   /* never switch under load */
    if (REL_NOW != on) { PC_ODR ^= RELAY_BIT; relay_quiet = 0; }
}
static uint8_t relay_for(uint8_t open) { return (s.flags & F_OPENDIR) ? open : !open; }
static uint8_t idle_rel(void)
{
    return relay_for(s.pos < (int16_t)(s.travel >> 1));
}
static uint16_t adc_read(void)
{
    uint16_t v;
#ifndef HOST_TEST
    /* the 1 ms tick is phase-locked to the 20 kHz PWM: wait for the on-phase,
     * otherwise a partial duty may always sample the off-phase (reads 0) */
    if ((TIM2_CCER1 & 1u) && s.duty < 100u) { uint16_t n = 0; while (!(PC_IDR & GATE_BIT) && ++n < 700u) {} }
#endif
    ADC_CR1 = 0x21;
    SIM_EOC();
    while (!(ADC_CSR & 0x80u)) {}
    v = ADC_DRL;
    v |= (uint16_t)ADC_DRH << 8;
    ADC_CSR = 0x04;
    return v;
}
static uint8_t speed_cap(void) { return (uint8_t)(30u + ((uint16_t)s.speed * 70u) / 255u); }

/* ---------------- position ---------------- */
static uint16_t edges_seen;     /* q_edges at last ms */
static uint16_t since_edge;
static uint16_t state_t;
static int16_t hand_net, late_net;
static uint8_t late_window;  /* stays open even after a zero-net rebound */
static int16_t last_d;          /* open-positive delta of the last ms */
static int16_t idle_saved_pos;
static uint8_t pend;              /* 0 none, else C_OPEN/C_CLOSE/C_GOTO */

static uint8_t arrived(void)
{
    return (uint8_t)(s.why - WHY_ARRIVED) <= WHY_END_CLOSE - WHY_ARRIVED || s.why == WHY_LIMIT;
}

static void take_delta(void)
{
    int16_t d;
    uint16_t e;
    uint16_t quiet = since_edge;
    DI(); d = q_delta; q_delta = 0; e = q_edges; EI();
    if (!(s.flags & F_OPENDIR)) d = -d;
    /* One late edge (or a rock back across the same Hall boundary)
     * postpones release. Two net counts hand control to the user. Count
     * both toward hand-pull only when they belong to the same stroke. */
    if (quiet >= HAND_RELEASE_MS) late_window = 1;
    if (d && late_window && (s.state == ST_COAST ||
        (s.state == ST_BACK && state_t < RELAY_SETTLE_MS)) &&
        !pend && !s.init_stage && arrived()) {
        int16_t net = late_net + d;
        if (net > 1 || net < -1) {
            if (quiet < HAND_RELEASE_MS) hand_net = late_net;
            s.state = ST_IDLE;
        }
        late_net = net;
    }
    if (e != edges_seen) { s.edges += (uint16_t)(e - edges_seen); edges_seen = e; since_edge = 0; }
    else if (since_edge < 0xFFFF) since_edge++;
    /* The release motor can turn inside the clutch play. Only its own
     * direction, during the pulse and a bounded tail, is excluded. Never
     * restore an old position after waiting for the shaft to go quiet. */
    /* At most one edge in a batch can be attributed to the clutch.
     * A second edge or an interval below 5 ms passes through immediately
     * and cancels the pulse. Keep tracking the short inertial tail. */
    if (s.state == ST_BACK && (s.duty || back_tail) && quiet >= 4u && s.edges <= s.cfg_back_ms) {
        if (s.flags & F_OPENING) { if (d < 0) ++d; }
        else if (d > 0) --d;
    }
    if (back_tail) back_tail--;
    s.pos += d;
    last_d = d;
}

static uint8_t pos_known(void) { return (s.flags & (F_CAL | F_POSVALID)) == (F_CAL | F_POSVALID); }

static int16_t end_margin(void);

/* Exact floor((n * factor + add) / divisor) without 32-bit runtime helpers.
 * add < divisor. Compare before adding the remainder so even a 16-bit
 * divisor cannot wrap the accumulator. All factors are at most 100. */
static uint16_t scale(uint16_t n, uint8_t factor, uint16_t divisor, uint16_t add)
{
    uint16_t result = (uint16_t)((n / divisor) * factor);
    uint16_t rem = n % divisor, gap = divisor - rem;
    while (factor--) {
        if (add >= gap) { add -= gap; result++; }
        else add += rem;
    }
    return result;
}

static uint8_t percent(void)
{
    int16_t band;
    if (!pos_known() || (s.blocked && s.init_stage)) return 255;
    /* the curtain springs back a few counts after stalling at an end:
     * report the end itself (0 must read CLOSE in Zigbee2MQTT) */
    band = (int16_t)(s.travel / 50u);
    if (band < 3) band = 3;
    band += end_margin();                    /* soft ends rest a margin inside */
    if (s.pos <= band) return 0;
    if (s.pos >= (int16_t)s.travel - band) return 100;
    return (uint8_t)scale((uint16_t)s.pos, 100, s.travel, s.travel >> 1);
}

/* ---------------- Tuya reports ---------------- */
static uint8_t *dp_value(uint8_t *b, uint8_t id, uint8_t v)
{
    b[0] = id; b[1] = 0x02; b[2] = 0; b[3] = 4; b[4] = 0; b[5] = 0; b[6] = 0; b[7] = v;
    return b + 8;
}
static uint8_t *dp_enum(uint8_t *b, uint8_t id, uint8_t v)
{
    b[0] = id; b[1] = 0x04; b[2] = 0; b[3] = 1; b[4] = v;
    return b + 5;
}
static uint8_t moving_open(void) { return (s.flags & F_OPENING) ? 1 : 0; }
static uint8_t cover_state(void)      /* DP1 enum: 0 opening, 1 stopped, 2 closing */
{
    if (s.state == ST_SETTLE || s.state == ST_RUN) return moving_open() ? 0 : 2;
    return 1;
}
static uint8_t last_reported = 254;
#define R_STATE 1u
#define R_POS 2u
#define R_DIR 4u
#define R_SPEED 8u
#define R_BACK 16u
static void report(uint8_t cmd, uint16_t seq, uint8_t mask)
{
    uint8_t b[5+8+5+8+8], *out = b, p = percent(), st = cover_state();
    if (mask & R_STATE) out = dp_enum(out, 1, st);
    if ((mask & R_POS) && p != 255) { out = dp_value(out, st == 1 ? 3 : 2, p); last_reported = p; }
    if (mask & R_DIR) out = dp_enum(out, 5, (s.flags & F_OPENDIR) ? 1 : 0);
    if (mask & R_SPEED) out = dp_value(out, 105, s.speed);
    if (mask & R_BACK) out = dp_value(out, 106, s.cfg_back_ms << 3);
    if (out != b) tx_frame(cmd, seq, b, (uint8_t)(out - b));
}
static void report_position(void) { report(0x06, next_seq(), R_STATE | R_POS); }
static void report_all(void) { report(0x06, next_seq(), R_STATE | R_POS | R_DIR | R_SPEED | R_BACK); }

/* ---------------- motion ---------------- */
static uint16_t run_t;
static int16_t limit;             /* seat overrun bound / raw open ref */
static int16_t start_pos;
static uint16_t bad_start;
static uint8_t load_ms;
static uint8_t pend_pct;
static uint8_t goal_pct;
static uint16_t adc_peak;
static uint16_t report_t;
static uint8_t have_close;
static uint8_t ee_pending;

static uint8_t stop_duty;         /* PWM at the moment of the last stop */

static void begin_stop(uint8_t why)
{
    late_window = 0; late_net = 0;
    stop_duty = s.duty;
    gate_off();
    s.why = why;
    s.run_ms = run_t;
    s.adc_max = adc_peak;
    s.state = ST_COAST;
    state_t = 0;
    since_edge = 0;
}

static void end_reached(uint8_t opening)
{
    if (opening) {
        if (s.flags & F_CAL) { s.pos = (int16_t)s.travel; s.flags |= F_POSVALID; }
        else if (have_close && s.pos >= MIN_TRAVEL && s.pos <= MAX_TRAVEL) {
            s.travel = (uint16_t)s.pos; s.flags |= F_CAL | F_POSVALID;
        } else { limit = s.pos; s.flags |= F_HAVEOPEN; }   /* remember raw open */
        begin_stop(WHY_END_OPEN);
    } else {
        if (!(s.flags & F_CAL) && (s.flags & F_HAVEOPEN)) {
            int16_t t = limit - s.pos;
            if (t >= MIN_TRAVEL && t <= MAX_TRAVEL) { s.travel = (uint16_t)t; s.flags |= F_CAL; }
        }
        s.pos = 0;
        have_close = 1;
        if (s.flags & F_CAL) s.flags |= F_POSVALID;
        begin_stop(WHY_END_CLOSE);
    }
}

static int16_t pct_counts(uint8_t pct) { return (int16_t)scale(s.travel, pct, 100, 50); }
static int16_t zone_counts(uint8_t pct) { return (int16_t)scale(s.travel, pct, 100, 0); }

/* Keep the 531-count rail's five-count soft end even with a longer release. */
static int16_t end_margin(void)
{
    int16_t m = (int16_t)(s.travel / 100u);
    int16_t guard = s.cfg_back_ms > 8u ? 5 : 3;
    return m < guard ? guard : m;
}

/* calibrated: set target. 0/100 = soft end with slow approach (F_SEAT).
 * returns remaining counts (<=0: already there) */
static uint8_t slow_on;                  /* slow zone before the target this move */
static int16_t remaining(uint8_t open)
{
    int16_t d = s.target - s.pos;
    return open ? d : -d;
}
static int16_t set_goal(uint8_t pct, uint8_t open)
{
    int16_t rem, full;
    uint8_t end = pct == 0 || pct == 100;
    goal_pct = pct;
    s.flags &= (uint8_t)~F_SEAT;
    s.target = end ? (pct ? (int16_t)s.travel - end_margin() : end_margin()) : pct_counts(pct);
    rem = remaining(open);
    full = rem - (int16_t)s.coast_est - 2;
    /* slow approach: option on, or a short step inside the full-speed coast */
    slow_on = (s.cfg_opts & O_SLOW) || full <= 0;
    if (end || slow_on) s.flags |= F_SEAT;   /* soft stop (WHY_LIMIT) */
    /* <= 0: already there (never re-open on a repeated close) */
    return slow_on ? rem - (int16_t)s.seat_coast : full;
}

static uint8_t home_open;          /* unknown position: seek this end first */

/* request normalizes OPEN and CLOSE. Only endpoints can change direction
 * during an uncalibrated seek (an intermediate target is queued). */
static uint8_t want_open(uint8_t pct)
{
    if (pct == 100) return 1;
    return pct && pct_counts(pct) > s.pos;
}

static uint8_t start_duty = 30, ramp_base = 30;

static void go(uint8_t open)
{
    uint8_t r = relay_for(open);
    /* relay already in place and settled (idle off, or hand assist): no settle wait */
    uint8_t ready = (((PC_ODR & RELAY_BIT) != 0) == r) && relay_quiet >= RELAY_SETTLE_MS && s.state == ST_IDLE;
    s.assist = 0;
    if (open) s.flags |= F_OPENING;
    if (!(s.cfg_opts & O_BOOTINIT)) ee_save(1);   /* dirty marker (power-on init re-syncs anyway) */
    gate_off();
    relay(r);
    s.edges = 0; adc_peak = 0; run_t = 0; report_t = 0; load_ms = 0;
    state_t = ready ? RELAY_SETTLE_MS - 1u : 0;
    s.state = ST_SETTLE;
    s.why = WHY_NONE;
    s.moves++;
    /* start report is sent 400 ms into RUN: a reply arriving during the relay
     * click / motor inrush was seen to be corrupted on the bench */
}

/* start from IDLE. kind: C_OPEN, C_CLOSE, C_GOTO(pct) */
static void start_move(uint8_t kind, uint8_t pct)
{
    uint8_t open;
    if (s.fault || !s.opt_ok) { s.why = WHY_FAULT; return; }
    s.flags &= (uint8_t)~(F_OPENING | F_SEEK | F_SEAT);
    if (!pos_known()) {
        if (kind == C_GOTO) {
            if (pct >= 100) kind = C_OPEN;
            else if (pct == 0) kind = C_CLOSE;
            else if (s.flags & F_CAL) { pend = C_GOTO; pend_pct = pct; kind = home_open ? C_OPEN : C_CLOSE; }
            else return;
        }
        open = kind == C_OPEN;
        s.flags |= F_SEEK;
    } else { /* Calibrated requests, including pending ones, already carry their target. */
        open = want_open(pct);
        if (set_goal(pct, open) <= 0) { s.flags &= (uint8_t)~F_SEAT; report_position(); return; }
    }
    go(open);
}

/* power-on init state (init_ms is further down) */
enum { IN_NONE, IN_WAIT, IN_FIRST, IN_SECOND, IN_VERIFY };
static uint16_t init_t, init_travel;     /* travel before the init (fallback) */
static uint16_t init_cand;               /* first measurement when it disagreed */
#define EE_INIT_TRY 0x40                 /* consecutive power-on inits not finished */
#define EE_RECOVER 0xA0                  /* interrupted supervised recovery, plus F_OPENING */
static uint8_t init_pct;                 /* saved position, 255 = unknown */
static uint8_t hold_key;

/* init interrupted or an end not confirmed: keep the previous travel */
static void init_try(uint8_t v) { ee_put(EE_INIT_TRY, v); ee_lock(); }

static void init_fallback(void)
{
    if (s.blocked) {                         /* interrupted supervised recovery */
        s.travel = init_travel;
        s.flags = (s.flags & F_OPENDIR) | F_CAL | (home_open ? F_OPENING : 0u);
        return;
    }
    init_try(0);
    if ((s.flags & F_CAL) || !init_travel) return;
    s.travel = init_travel; s.flags |= F_CAL;
    if (s.state == ST_IDLE && s.why == WHY_END_CLOSE) { s.pos = 0; s.flags |= F_POSVALID; }
    else if (s.state == ST_IDLE && s.why == WHY_END_OPEN) { s.pos = (int16_t)s.travel; s.flags |= F_POSVALID; }
}

/* The jack can be controlled by an external automation too. */
static void request(uint8_t kind, uint8_t pct)
{
    if (s.blocked && s.init_stage) { gate_off(); kind = C_STOP; } /* cut before EEPROM */
    if (s.init_stage > IN_WAIT) init_fallback();
    s.init_stage = 0;                        /* a user command replaces the power-on init */
    if (kind == C_STOP) {
        pend = hold_key = 0;
        if (s.state == ST_BACK) {
            gate_off();
            state_t = RELAY_SETTLE_MS + 1u; /* also cancel a kick not yet started */
        }
        if (s.state >= ST_COAST) s.why = WHY_USER;
        if (s.state == ST_SETTLE) { s.state = ST_IDLE; s.why = WHY_USER; report_position(); }
        else if (s.state == ST_RUN) begin_stop(WHY_USER);
        return;
    }
    if (s.fault) { s.why = WHY_FAULT; return; }
    if (s.blocked) { s.why = WHY_BLOCKED; return; }
    if (kind == C_OPEN) pct = 100;
    else if (kind == C_CLOSE) pct = 0;
    switch (s.state) {
    case ST_IDLE:
    case ST_SETTLE:                          /* gate still off: restart cleanly */
        s.state = ST_IDLE;
        start_move(kind, pct);
        return;
    case ST_COAST:
    case ST_BACK:
        /* Same-target repeats must not suppress a deferred release. */
        if (arrived() && !(s.flags & F_SEEK) && pct == goal_pct) { pend = 0; return; }
        pend = kind; pend_pct = pct;
        return;
    default:
        break;
    }
    /* ST_RUN */
    if (!pos_known() && kind == C_GOTO && pct != 0 && pct != 100) {
        pend = C_GOTO; pend_pct = pct;       /* seeking: goto after the end is found */
        return;
    }
    if (want_open(pct) != moving_open()) {
        begin_stop(WHY_REVERSE);
        pend = kind; pend_pct = pct;
        return;
    }
    if (!pos_known()) { pend = 0; return; } /* seeking the requested end already */
    set_goal(pct, moving_open());
}

/* hall stopped or sustained load */
static void stall_event(uint8_t mid_why, int16_t moved)
{
    if (s.flags & F_SEEK) {
        /* During recovery, a dead encoder or no start is not an end. */
        if (s.blocked && (mid_why != WHY_OVERLOAD || moved < WRONG_WAY_COUNTS))
            begin_stop(WHY_NOSTART);
        else end_reached(moving_open());
        return;
    }
    /* calibrated (incl. seat): only a stall near the end counts as the end */
    if (pos_known()) {
        int16_t to_end = moving_open() ? (int16_t)s.travel - s.pos : s.pos;
        if (to_end <= zone_counts(s.cfg_end_pct)) { end_reached(moving_open()); return; }
    }
    pend = 0;
    begin_stop(s.edges ? mid_why : WHY_NOSTART);
    if (s.cfg_opts & O_OBSTLOCK) {
        s.blocked = 1;
        s.block_pos = s.pos;
        s.block_why = s.why;
    }
}

/* safety load limit scales with PWM (stall current falls with duty) */
static uint16_t load_limit(void)
{
    uint16_t l = (uint16_t)((s.cfg_load * s.duty) / 100u);   /* cfg_load <= 655 */
    return l < 6u ? 6u : l;
}

static void run_ms_step(void)
{
    uint16_t a;
    int16_t rem, moved;
    uint8_t cap;
    run_t++;
    if (run_t == 400u) { report_t = 0; report_position(); }
    a = adc_read();
    s.adc_now = a;
    if (a > adc_peak) adc_peak = a;
    if (a >= s.cfg_oc) { begin_stop(WHY_OVERCURRENT); return; }

    rem = (s.flags & F_SEEK) ? 0 : remaining(moving_open());
    cap = speed_cap();
    if (s.blocked && cap > 50) cap = 50;
    if ((s.flags & F_SEAT) && slow_on) {     /* slow zone before the target */
        int16_t zone = zone_counts(s.cfg_slow_pct);
        if (zone < 20) zone = 20;
        if (rem <= zone && cap > s.cfg_slow_duty) cap = s.cfg_slow_duty;
    }
    if (s.cfg_ramp_ms && run_t < s.cfg_ramp_ms) {
        uint16_t p = ramp_base + scale(run_t, 100u - ramp_base, s.cfg_ramp_ms, 0);
        if (p < cap) cap = (uint8_t)p;
    }
    if (cap != s.duty) gate_duty(cap);

    moved = moving_open() ? s.pos - start_pos : start_pos - s.pos;
    if (moved <= -WRONG_WAY_COUNTS) {        /* pushed back by hand or miswired: stop, re-sync */
        s.flags &= (uint8_t)~F_POSVALID; pend = 0;
        begin_stop(WHY_WRONG_WAY);
        return;
    }
    if ((uint16_t)(s.bad - bad_start) >= BAD_HALL_LIMIT) {
        s.flags &= (uint8_t)~F_POSVALID;
        begin_stop(WHY_SENSOR);
        return;
    }
    if (run_t >= LOAD_START_MS && a >= load_limit()) {
        if (++load_ms >= LOAD_HOLD_MS) { stall_event(WHY_OVERLOAD, moved); return; }
    } else load_ms = 0;
    if ((!s.edges && run_t >= s.cfg_start_ms) || (s.edges && since_edge >= s.cfg_stall_ms)) {
        stall_event(WHY_OBSTACLE, moved);
        return;
    }
    if (run_t >= s.cfg_seek_ms) { begin_stop(WHY_TIMEOUT); return; }
    if (s.flags & F_SEAT) {                  /* stop at the soft end, no contact */
        /* in the slow zone use the learned slow coast, else the full one */
        if (rem <= (int16_t)(s.duty <= s.cfg_slow_duty ? s.seat_coast : s.coast_est)) { begin_stop(WHY_LIMIT); return; }
    } else if (!(s.flags & F_SEEK)) {
        if (rem <= (int16_t)s.coast_est) { begin_stop(WHY_ARRIVED); return; }
    }
    if (++report_t >= 1000) { report_t = 0; report_position(); }
}

static void motion_ms(void)
{
    if (state_t != 0xffffu) state_t++;   /* never wrap into another release pulse */
    switch (s.state) {
    case ST_SETTLE:
        if (state_t >= RELAY_SETTLE_MS) {
            since_edge = 0; s.edges = 0;
            start_pos = s.pos; bad_start = s.bad;
            gate_start(start_duty);
            ramp_base = start_duty; start_duty = 30;
            s.state = ST_RUN; run_t = 0;
        }
        break;
    case ST_RUN:
        run_ms_step();
        break;
    case ST_COAST:
        if (since_edge >= COAST_QUIET_MS || state_t >= COAST_MAX_MS) {
            if (since_edge < COAST_QUIET_MS) {
                if (adc_read() < 6u) { state_t = 0; s.why = WHY_USER; break; }
                s.fault = WHY_COAST_TIMEOUT;
                s.flags &= (uint8_t)~F_POSVALID;
                pend = 0;
            }
            if (s.why == WHY_ARRIVED && !s.fault) {   /* learn coast overshoot (normal stops only) */
                int16_t over = s.coast_est - remaining(moving_open());
                if (over < 0) over = 0;
                if (over > 100) over = 100;
                s.coast_est = (uint8_t)(((uint16_t)s.coast_est * 3u + (uint16_t)over + 2u) / 4u);
            }
            if (s.why == WHY_LIMIT && !s.fault && stop_duty <= s.cfg_slow_duty) {   /* learn slow soft-end coast */
                int16_t over = s.seat_coast - remaining(moving_open());
                if (over < 0) over = 0;
                if (over > 40) over = 40;
                s.seat_coast = (uint8_t)(((uint16_t)s.seat_coast + (uint16_t)over + 1u) / 2u);
            }
            s.state = ST_IDLE;
            ee_save(0); ee_pending = 0;
            idle_saved_pos = s.pos;
            report_position();
            /* Release the clutch only on normal arrival or a confirmed end. */
            if (!pend && s.cfg_back_ms && !s.fault && !s.blocked && arrived()) {
                relay(!relay_for(moving_open()));
                s.state = ST_BACK; state_t = 0; s.edges = 0;
            }
        }
        break;
    case ST_BACK:
        if (s.duty && adc_read() >= s.cfg_oc) {
            gate_off();
            s.fault = s.why = WHY_OVERCURRENT;
            pend = 0;
        }
        /* Before the pulse, allow at most one out-and-back pair.
         * Require a fresh quiet interval, then the full relay delay.
         * Never re-arm a cancelled or already started pulse. */
        if (state_t <= RELAY_SETTLE_MS && since_edge < COAST_QUIET_MS) {
            if (s.edges <= 2 && !pend && !s.init_stage) { state_t = 0; break; }
            state_t = RELAY_SETTLE_MS + 1u;
        }
        if (last_d) {
            if (s.duty) { gate_off(); break; } /* filter the inertial tail before hand assist */
            if (!pend && !s.init_stage && s.why != WHY_USER) s.state = ST_IDLE;
        } else if (state_t == RELAY_SETTLE_MS) { s.edges = 0; gate_start(100u); }
        else if (s.duty && (s.edges >= s.cfg_back_ms || state_t >= RELAY_SETTLE_MS + (s.cfg_back_ms << 3))) gate_off();
        else if (!s.duty && state_t > RELAY_SETTLE_MS && !back_tail && since_edge >= COAST_QUIET_MS) s.state = ST_IDLE;
        break;
    default:
        break;
    }
    /* Dispatch from rest, using the latest measured position. */
    if (s.state == ST_IDLE && pend) { uint8_t k = pend; pend = 0; start_move(k, pend_pct); }
}

/* ---------------- keys ----------------
 * RJ jack per the DS82 spec: pin 1 = +24 V, pin 2 = GND, 1+3 / 1+4 = run one way /
 * the other, 1+3+4 = stop. Pins 3/4 reach PA3 (OPEN/B) / PA2 (CLOSE/A) through
 * 10 k with board pull-downs, so a contact reads HIGH. A new contact starts a move
 * to the end (it keeps running after release); both = stop; releasing does
 * nothing, leaving "both" does nothing. Contacts closed at power-up are only a
 * baseline. An SPDT relay (COM = pin 1, NO = OPEN, NC = CLOSE) gives on = open,
 * off = close; its changeover gap is shorter than the debounce.
 * Board button (PD1):
 *           short (< 3 s, on release): toggle (opposite of the last move); while moving: stop
 *           blocked: hold 3 s and keep holding to verify both ends
 *           hold 3 s (1 relay click): destination slow-down on/off
 *           hold 6 s (2 clicks): reverse direction
 *           hold 10 s (3 clicks): Zigbee pairing          (act on release) */
static void start_init(void);
static uint8_t available(void) { return s.state == ST_IDLE && !s.fault && !s.blocked; }
static void init_now(void)
{
    if (!available()) return;
    start_init(); init_t = INIT_DELAY_MS - 1u;
}
static uint16_t led_t, led_flash, pair_t;
static uint8_t led_ok;                   /* confirm pattern: 1 steady, 0 blinking */
static void pair(void) { uint8_t m = 1; tx_frame(0x03, next_seq(), &m, 1); s.net = 255; pair_t = 60000u; }
static void flip(void)
{
    if (!available()) return;
    s.flags ^= F_OPENDIR;
    if (s.flags & F_CAL) s.pos = (int16_t)s.travel - s.pos;
    idle_saved_pos = s.pos;
    ee_save(0);
}

static uint8_t key_cand, key_cnt, click_t;
static uint16_t hold_ms;

static void on_button(uint8_t down)
{
    uint16_t h = hold_ms;
    if (down) {
        if (s.state != ST_IDLE) request(C_STOP, 0);
        else { hold_key = 1; hold_ms = 0; }
        return;
    }
    if (!hold_key) return;
    hold_key = 0;
    if (h >= HOLD_PAIR_MS) pair();
    else if (h >= HOLD_FLIP_MS) { flip(); report_all(); led_ok = 0; led_flash = 1500; }
    else if (h >= HOLD_SLOW_MS) { s.cfg_opts ^= O_SLOW; ee_save(0); led_ok = (s.cfg_opts & O_SLOW) != 0; led_flash = 1500; }
    else {
        uint8_t k = (s.flags & F_OPENING) ? C_CLOSE : C_OPEN;   /* mid: opposite of the last move */
        if (s.pct == 100) k = C_CLOSE; else if (s.pct == 0) k = C_OPEN;   /* at an end: the other end */
        request(k, 0);
    }
}

static void keys_ms(void)
{
    uint8_t raw = KEYS_RAW;
    /* Recovery is hold-to-run. Stop on the first released sample. */
    if (s.blocked && s.init_stage && !(raw & 4u)) request(C_STOP, 0);
    if (raw != key_cand) { key_cand = raw; key_cnt = 0; }
    else if (key_cnt < KEY_DEBOUNCE && ++key_cnt == KEY_DEBOUNCE && raw != s.keys) {
        uint8_t d = raw ^ s.keys, was = s.keys & 3u;
        s.keys = raw;
        raw &= 3u;                           /* jack: act on a new contact; leaving 3+4 (stop) does nothing */
        /* Jack bit mask 1/2/3 = C_OPEN/C_CLOSE/C_STOP in status.h. */
        if ((d & 3u) && raw && was != 3u) request(raw, 0);
        if (d & 4u) on_button(s.keys & 4u);
    }
    if (hold_key && hold_ms < 0xFFFF) {
        hold_ms++;                           /* relay click = menu step (idle only, no drive) */
        if (s.blocked && hold_ms == HOLD_SLOW_MS) {
            hold_key = 0;
            if ((raw & 4u) && raw != 7 && !s.fault && (s.flags & F_CAL) && since_edge >= COAST_QUIET_MS && s.state == ST_IDLE) {
                home_open = moving_open();   /* first move away from the obstruction */
                s.init_stage = IN_WAIT;
                init_t = INIT_DELAY_MS - 1u;
            }
            return;
        }
        if ((hold_ms == HOLD_SLOW_MS || hold_ms == HOLD_FLIP_MS || hold_ms == HOLD_PAIR_MS) && s.state == ST_IDLE) { relay(!IDLE_REL); click_t = 80; }
    }
    if (click_t) click_t--;               /* hand_ms puts the relay back */
}

/* ---------------- green LED ----------------
 * menu step 1/2/3 pulses · key held: on · confirm 1.5 s (on = enabled, blink = off/flipped)
 * obstacle/fault: fast blink · initializing: 1 Hz · pairing: 2 Hz (until joined, max 60 s)
 * moving: on · idle: off */
static void led_ms(void)
{
    uint8_t on;
    uint8_t slow = (uint8_t)(++led_t >> 8);
    if (s.fault || s.blocked) on = s.init_stage ? slow & 2u : led_t & 128u;
    else if (hold_key && hold_ms >= HOLD_SLOW_MS) {
        uint16_t ph = led_t % 1200u;
        uint8_t pulses = hold_ms >= HOLD_PAIR_MS ? 3 : hold_ms >= HOLD_FLIP_MS ? 2 : 1;
        on = ph / 300u < pulses && ph % 300u < 150u;
    } else if (s.keys & 4u) on = 1;
    else if (led_flash) { led_flash--; on = led_ok | (led_flash & 128u); }
    else if (s.init_stage) on = slow & 2u;
    else if (pair_t) { pair_t--; if (s.net == 1) pair_t = 0; on = slow & 1u; }
    else on = s.state;
    if (on) PA_ODR |= LED_BIT; else PA_ODR &= (uint8_t)~LED_BIT;
}

/* ---------------- hand movement ----------------
 * Idle: gate off, relay pointing at the far end. The freewheel diode (MOT1 -> +24 V) shorts the
 * motor when it is turned by hand in the direction the current relay state
 * does NOT drive, so that direction feels braked. Hand assist switches the
 * relay to the state that drives the moved direction (CW: relay on), which
 * leaves the diode reverse biased. Relay returns to idle after 1.5 s quiet. */
#define ASSIST_QUIET_MS 1500u
static void hand_ms(void)
{
    if (s.state != ST_IDLE || s.fault) {
        /* One edge can start a hand stroke during release. A batch alone
         * must never reach the automatic start threshold. */
        if (!back_tail) hand_net = 0;
        else if (last_d) hand_net = last_d < 0 ? -1 : 1;
        return;
    }
    if (s.assist && since_edge >= ASSIST_QUIET_MS) s.assist = 0;
    if (!s.assist && !click_t && since_edge >= ASSIST_QUIET_MS && REL_NOW != IDLE_REL) relay(IDLE_REL);   /* shaft at rest only */
    /* A new stroke can start as soon as the old one has expired. */
    if (s.init_stage || s.keys >= 3u) { hand_net = 0; return; } /* STOP or PD1 */
    if (since_edge >= HAND_RELEASE_MS) hand_net = 0;
    if (!last_d) return;
    hand_net += last_d;
    if ((s.cfg_opts & O_HANDASSIST) && (hand_net >= 3 || hand_net <= -3)) {
        uint8_t want = relay_for(hand_net > 0);
        if (want != REL_NOW) { relay(want); s.assist = 1; }
    }
    if (hand_net >= (int16_t)s.cfg_hand || hand_net <= -(int16_t)s.cfg_hand) {
        uint8_t k = hand_net > 0 ? C_OPEN : C_CLOSE;
        hand_net = 0;
        if (!pos_known() || (s.blocked && ((k == C_OPEN) == moving_open()))) return;
        s.blocked = 0;
        if (s.cfg_opts & O_HANDPULL) {
            start_duty = HAND_START_DUTY;
            request(k, 0);
            if (s.state == ST_IDLE) start_duty = 30;
        }
    }
}

/* ---------------- power-on initialization ----------------
 * The saved position cannot be trusted after a power loss (the curtain may
 * have been moved by hand while unpowered) and the rail may have changed.
 * INIT_DELAY_MS after power-up both ends are found again with current
 * sensing: the end farther from the saved position first, then the other one
 * (travel re-learned), then back to the saved position (unknown: closed).
 * State/vars are declared before request(). */
static uint16_t udiff(uint16_t a, uint16_t b) { return a > b ? a - b : b - a; }

static void init_ms(void)
{
    if (!s.init_stage || s.state != ST_IDLE) return;
    if (s.fault || pend) { init_fallback(); s.init_stage = IN_NONE; return; }
    switch (s.init_stage) {
    case IN_WAIT:
        if (++init_t < INIT_DELAY_MS) return;
        init_try(s.blocked ? (EE_RECOVER | (s.flags & F_OPENING)) : (uint8_t)(EE[EE_INIT_TRY] + 1u));
        if (s.blocked && s.ee_err) { s.init_stage = IN_NONE; return; }
        init_travel = (s.flags & F_CAL) ? s.travel : 0;
        s.flags &= (uint8_t)~(F_CAL | F_POSVALID | F_HAVEOPEN);
        have_close = 0;
        s.init_stage = IN_FIRST;
        start_move(home_open ? C_CLOSE : C_OPEN, 0);   /* far end first: finish near the saved end */
        return;
    case IN_FIRST:                           /* first end found: go to the other */
        if (s.why != WHY_END_CLOSE && s.why != WHY_END_OPEN) break;
        s.init_stage = IN_SECOND;
        start_move(s.why == WHY_END_CLOSE ? C_OPEN : C_CLOSE, 0);
        return;
    case IN_SECOND:
        if (s.blocked) {
            /* A shortened span can be a real obstruction. Do not adopt it
             * or repeat the sweep. Never return to the suspect position. */
            if (arrived() && pos_known() && udiff(s.travel, init_travel) <= init_travel / 33u) {
                s.blocked = s.init_stage = 0;
                ee_save(0);
                if (s.ee_err) { s.blocked = 1; break; }
                init_try(0);
                report_position();
                return;
            }
            break;
        }
        /* travel changed > 10 %: an obstacle or a new rail. measure once more
         * from this end; accept only if both measurements agree */
        if ((s.flags & F_CAL) && init_travel && udiff(s.travel, init_travel) > init_travel / 10u) {
            init_cand = s.travel;
            s.flags &= (uint8_t)~F_CAL;
            if (s.why == WHY_END_OPEN) { limit = s.pos; s.flags |= F_HAVEOPEN; }
            s.init_stage = IN_VERIFY;
            start_move(s.why == WHY_END_CLOSE ? C_OPEN : C_CLOSE, 0);
            return;
        }
        break;
    default:                                 /* IN_VERIFY */
        if ((s.flags & F_CAL) && udiff(s.travel, init_cand) > init_cand / 30u + 3u) s.flags &= (uint8_t)~F_CAL;
        break;
    }
    s.init_stage = IN_NONE;                  /* done (or failed: previous travel kept) */
    init_fallback();
    ee_save(0);
    if (pos_known()) start_move(C_GOTO, init_pct == 255 ? 0 : init_pct);
}

static void start_init(void)
{
    init_pct = percent();  /* already returns 255 if unknown */
    home_open = init_pct != 255 && init_pct > 50;
    s.flags &= (uint8_t)~F_POSVALID;
    s.init_stage = IN_WAIT; init_t = 0;
}

/* ---------------- Tuya parser ---------------- */
static uint8_t pf[56];
static uint8_t pf_n, pf_gap;
static uint8_t net_report_t;
static uint16_t dup_seq, dup_t;
static uint8_t dup_sum;

static uint8_t handle_dp(const uint8_t *d, uint8_t n)
{
    uint8_t mask = 0;
    while (n >= 4) {
        uint8_t id = d[0], type = d[1];
        uint8_t len = d[3], v;
        if (d[2] || !len || (uint16_t)len + 4u > n) break;
        v = d[3 + len];                     /* last byte */
        s.last_dp = id; s.last_dp_val = v;
        if (id == 1 && type == 4) {
            if (v == 0) request(C_OPEN, 0);
            else if (v == 1) request(C_STOP, 0);
            else if (v == 2) request(C_CLOSE, 0);
            mask |= R_STATE | R_POS;
        } else if ((id == 2 || id == 105 || id == 106) && type == 2) {
            /* Numeric DPs are encoded as four bytes, value <= 255. */
            if (len == 4 && !(d[4] | d[5] | d[6])) {
                if (id == 106) {
                    if (!(v & 7u) && v <= BACK_MAX * 8u && available() && !s.init_stage) {
                        uint8_t packed = pack_back(v >> 3);
                        ee_put(EE_BACK, packed);
                        ee_lock();
                        if (EE[EE_BACK] == packed) s.cfg_back_ms = v >> 3;
                    }
                } else if (id == 105) { s.speed = v; ee_pending = 1; }
                else if (v <= 100) request(C_GOTO, v);
            }
            mask |= id == 106 ? R_BACK : id == 105 ? R_SPEED : R_STATE | R_POS;
        } else if (id == 5 && type == 4) {
            if ((s.flags & F_OPENDIR) != (v ? F_OPENDIR : 0)) flip();
            mask |= R_DIR | R_POS;
        }
        d += len + 4u; n -= (uint8_t)(len + 4u);
    }
    return mask;
}

static void handle_frame(void)
{
    uint16_t seq = ((uint16_t)pf[3] << 8) | pf[4];
    uint8_t cmd = pf[5], n = pf[7], mask;
    uint8_t *d = pf + 8;
    s.rx_frames++;
    s.last_rx_cmd = cmd;
    switch (cmd) {
    case 0x01:
        dup_t = 0;
        tx_frame(0x01, seq, (const uint8_t *)product, sizeof(product) - 1);
        break;
    case 0x02:
        tx_frame(0x02, seq, 0, 0);
        if (n) { s.net = d[0]; if (d[0] == 1) net_report_t = 1; }
        break;
    case 0x04:
        tx_frame(0x04, seq, 0, 0);
        if (dup_t && seq == dup_seq && pf[8 + n] == dup_sum) { s.dup++; break; }   /* retransmission */
        dup_seq = seq; dup_sum = pf[8 + n]; dup_t = DUP_MS;
        mask = handle_dp(d, n);
        if (mask) report(0x05, seq, mask);
        break;
    case 0x28:
        tx_frame(0x28, seq, 0, 0);
        net_report_t = 1;
        break;
    default:            /* replies to our 0x03/0x05/0x06 and others: ignore */
        break;
    }
}

static void rx_poll(void)
{
    while (rx_t != rx_h) {
        uint8_t b = rxb[rx_t];
        rx_t = (uint8_t)((rx_t + 1u) & (RXN - 1u));
        pf_gap = 0;
        if (pf_n == 0 && b != 0x55) continue;
        if (pf_n == 1 && b != 0xAA) { pf_n = (b == 0x55); continue; }
        pf[pf_n++] = b;
        if (pf_n == 8) {
            if (pf[6] || pf[7] > sizeof(pf) - 9u) { s.rx_err++; pf_n = 0; }
        } else if (pf_n > 8 && pf_n == pf[7] + 9u) {
            uint8_t i, sum = 0;
            for (i = 0; i < pf_n - 1u; i++) sum += pf[i];
            if (sum == pf[pf_n - 1u]) handle_frame(); else s.rx_err++;
            pf_n = 0;
        }
    }
}

/* ---------------- host commands via SWIM ---------------- */
static void host_cmd(void)
{
    uint8_t c = s.cmd;
    if (!c) return;
    s.cmd = C_NONE;
    switch (c) {
    case C_OPEN: case C_CLOSE: case C_STOP: request(c, 0); break;
    case C_GOTO: if (s.arg <= 100) request(C_GOTO, (uint8_t)s.arg); break;
    case C_FORGET:
        if (available()) {
            s.flags &= (uint8_t)~(F_CAL | F_POSVALID | F_HAVEOPEN);
            have_close = 0; s.travel = 0; ee_save(0); report_all();
        }
        break;
    case C_FLIP: flip(); report_all(); break;
    case C_PAIR: pair(); break;
    case C_REPORT: report_all(); break;
    case C_CLEAR: if (s.state == ST_IDLE && !s.init_stage && (!s.blocked || pos_known())) {
        s.fault = s.opt_ok ? 0 : WHY_FAULT; s.blocked = 0;
    } break;
    case C_INIT: init_now(); break;          /* run the power-on init now (SWIM) */
    default: break;
    }
}

/* ---------------- init / main ---------------- */
static void init(void)
{
    static const Status defaults = {
        .magic = {'C', '2'}, .version = 7, .net = 255, .coast_est = 15, .speed = 255,
        .cfg_seek_ms = 60000u, .cfg_stall_ms = 400, .cfg_start_ms = 1200,
        .cfg_oc = 80, .cfg_ramp_ms = 300, .cfg_end_pct = 3, .cfg_slow_pct = 10,
        .cfg_slow_duty = 50, .seat_coast = 2, .cfg_back_ms = BACK_DEFAULT,
        .cfg_load = 16, .cfg_hand = 12,
        .cfg_opts = O_HANDPULL | O_OBSTLOCK | O_HANDASSIST | O_BOOTINIT | O_SLOW
    };
    uint8_t i, rst;
    volatile uint8_t *p = (volatile uint8_t *)&s;
    for (i = 0; i < sizeof(Status); i++) p[i] = ((const uint8_t *)&defaults)[i];
    rst = RST_SR;
    s.reset_src = rst; RST_SR = 0x1F;
    CLK_CKDIVR = 0;

    PC_ODR &= (uint8_t)~(RELAY_BIT | GATE_BIT);
    PC_CR2 &= (uint8_t)~(RELAY_BIT | GATE_BIT);
    PC_CR1 |= RELAY_BIT | GATE_BIT;
    PC_DDR |= RELAY_BIT | GATE_BIT;
    gate_off();

    PA_DDR = (uint8_t)((PA_DDR & ~0x0Cu) | LED_BIT);   /* PA2/PA3 keys in, PA1 LED out */
    PA_CR1 = (uint8_t)((PA_CR1 & ~0x0Cu) | LED_BIT);   /* jack inputs floating: board pull-downs */

    PB_DDR &= (uint8_t)~0x30u;
    EXTI_CR1 = (uint8_t)((EXTI_CR1 & ~0x0Cu) | 0x0Cu);   /* port B both edges */
    q_prev = HALL;
    PB_CR2 |= 0x30u;

    TIM4_PSCR = 7; TIM4_ARR = 124; TIM4_SR = 0; TIM4_CR1 = 1;

    ADC_TDRL = 0x10; ADC_CR2 = 0x08; ADC_CSR = 0x04; ADC_CR1 = 0x21;

    /* UART1 9600 8N1: 16e6/9600 = 1667 = 0x0683 */
    UART_CR1 = 0; UART_CR3 = 0;
    UART_BRR2 = 0x03; UART_BRR1 = 0x68;
    UART_CR2 = 0x2C;                                   /* RIEN | TEN | REN */

    IWDG_KR = 0xCC; IWDG_KR = 0x55; IWDG_PR = 4; IWDG_RLR = 250; IWDG_KR = 0xAA;

    ee_load();
    if (rst & 0x02u) s.flags &= (uint8_t)~F_POSVALID;  /* watchdog reset: re-sync */
    s.opt_ok = OPT2 == 0x01 && NOPT2 == 0xFE;
    if (!s.opt_ok) s.fault = WHY_FAULT;
    if ((EE[EE_INIT_TRY] & (uint8_t)~F_OPENING) == EE_RECOVER) {
        s.blocked = 1;
        s.flags = (s.flags & (F_CAL | F_OPENDIR)) | (EE[EE_INIT_TRY] & F_OPENING);
    } else if (!(rst & 0x08u) && (s.cfg_opts & O_BOOTINIT) && !s.fault) {
        if (EE[EE_INIT_TRY] < 2u) start_init();
        else { s.flags &= (uint8_t)~F_POSVALID; init_try(0); }   /* init reset twice (weak supply?): skip once */
    }
    idle_saved_pos = s.pos;
    key_cand = KEYS_RAW;
    s.keys = key_cand;                 /* contacts closed at boot: baseline, only changes act */
    EI();
}

static void loop_once(void)
{
    rx_poll();
    host_cmd();
    if (!(TIM4_SR & 1u)) return;
    TIM4_SR = 0;
    IWDG_KR = 0xAA;
    s.tick++;
    take_delta();
    s.hall = HALL;
    if (relay_quiet < 255) relay_quiet++;
    keys_ms();
    led_ms();
    motion_ms();
    hand_ms();
    init_ms();
    s.pct = percent();
    if (pf_n && ++pf_gap >= RX_GAP_MS) { pf_n = 0; s.rx_err++; }
    if (dup_t) dup_t--;
    if (s.state == ST_IDLE) {
        if (!(s.tick & 127)) s.adc_now = adc_read();
        /* manual movement: save + report after 2 s quiet */
        if (s.pos != idle_saved_pos && since_edge >= 2000) {
            idle_saved_pos = s.pos;
            if (pos_known()) { ee_save(0); if (s.pct != last_reported) report_position(); }
        }
        if (ee_pending) { ee_pending = 0; ee_save(0); }
    }
    if (net_report_t && ++net_report_t >= 200) { net_report_t = 0; report_all(); }
}

#ifndef HOST_TEST
void main(void)
{
    init();
    for (;;) loop_once();
}
#endif
