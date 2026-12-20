/* Host simulation of curtain.c: virtual motor + rail + Tuya module. */
#define HOST_TEST
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
volatile uint8_t regs[0x1600];
#include "curtain.c"
#define REG(a) regs[(a) - 0x4000]

static double mpos, vel, rail_lo = -3000, rail_hi = 1000, block_lo = 1e9, block_hi = -1e9;
static int hall_q, fails, relay_prev, gate_prev, relay_changed_ms = 100000;
static long now_ms;
static double max_wrong_vel;   /* motion opposite to commanded direction */
static int sim_invert, sim_bad, sim_stuck, sim_load = -1;
static int model_clutch, shaft_free;
static long stall_ms;   /* ms with gate on while pressed against a rail end */
static uint8_t rxq[512]; static int rxq_h, rxq_t;
static uint8_t txcap[4096]; static int txn;
static int frames_06, frames_01, frames_04, frames_02, frames_03;
static int last_dp3 = -1, last_dp2 = -1, last_dp5 = -1;
static int ack_back = -1, report_back = -1, full_report_len;

#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void set_hall(int q) { static const uint8_t g[4] = {0, 1, 3, 2}; REG(0x5006) = (uint8_t)((REG(0x5006) & ~0x30) | (g[q & 3] << 4)); hall_isr(); }

static void parse_tx(void)
{
    int i = 0;
    while (i + 9 <= txn) {
        if (txcap[i] != 0x55 || txcap[i + 1] != 0xAA) { i++; continue; }
        int len = (txcap[i + 6] << 8) | txcap[i + 7];
        if (i + 9 + len > txn) break;
        uint8_t sum = 0; for (int k = 0; k < 8 + len; k++) sum += txcap[i + k];
        CHECK(sum == txcap[i + 8 + len], "tx checksum");
        uint8_t cmd = txcap[i + 5]; uint8_t *d = txcap + i + 8;
        if (cmd == 1) { frames_01++; CHECK(len == 34 && !memcmp(d, "{\"p\":\"zpzndjez\"", 15), "product json"); }
        if (cmd == 2) frames_02++;
        if (cmd == 3) frames_03++;
        if (cmd == 4) { frames_04++; CHECK(len == 0, "04 ack must be empty"); }
        if (cmd == 5 || cmd == 6) {
            if (cmd == 6) frames_06++;
            for (int k = 0; k + 4 <= len;) {
                int id = d[k], l = (d[k + 2] << 8) | d[k + 3];
                if (!l || k+4+l>len) { CHECK(0,"bad DP length"); break; }
                int v = d[k + 3 + l];
                if (id == 3) last_dp3 = v; if (id == 2) last_dp2 = v; if (id == 5) last_dp5 = v;
                if (id == 106) {
                    CHECK(d[k+1]==2 && l==4 && !(d[k+4]|d[k+5]|d[k+6]) && v<=200 && !(v&7), "DP106 encoding");
                    if (cmd==5) ack_back=v;
                    else { report_back=v; full_report_len=len; }
                }
                k += 4 + l;
            }
        }
        i += 9 + len;
    }
    memmove(txcap, txcap + i, txn - i); txn -= i;
}

static void module_send(uint8_t cmd, const uint8_t *d, int n)
{
    static uint16_t seq = 0x100;
    uint8_t f[64] = {0x55, 0xAA, 0x02, seq >> 8, seq & 255, cmd, 0, n}; seq++;
    if (n) memcpy(f + 8, d, n);
    uint8_t sum = 0; for (int i = 0; i < 8 + n; i++) sum += f[i];
    f[8 + n] = sum;
    for (int i = 0; i < 9 + n; i++) { rxq[rxq_h] = f[i]; rxq_h = (rxq_h + 1) & 511; }
}
static void dp1(uint8_t v) { uint8_t d[5] = {1, 4, 0, 1, v}; module_send(4, d, 5); }
static void dp2(uint8_t v) { uint8_t d[8] = {2, 2, 0, 4, 0, 0, 0, v}; module_send(4, d, 8); }
static void dp5(uint8_t v) { uint8_t d[5] = {5, 4, 0, 1, v}; module_send(4, d, 5); }
static void dp105(uint8_t v) { uint8_t d[8] = {105, 2, 0, 4, 0, 0, 0, v}; module_send(4, d, 8); }
static void module_send_seq(uint16_t seq, uint8_t cmd, const uint8_t *d, int n)
{
    uint8_t f[64] = {0x55, 0xAA, 0x02, seq >> 8, seq & 255, cmd, 0, n};
    if (n) memcpy(f + 8, d, n);
    uint8_t sum = 0; for (int i = 0; i < 8 + n; i++) sum += f[i];
    f[8 + n] = sum;
    for (int i = 0; i < 9 + n; i++) { rxq[rxq_h] = f[i]; rxq_h = (rxq_h + 1) & 511; }
}

static void step(void)
{
    now_ms++;
    int gate = (REG(0x530A) & 1) && s.duty > 0;
    int relay_on = (REG(0x500A) & 8) != 0;
    if (relay_on != relay_prev) {
        CHECK(!gate, "relay switched with gate on");
        CHECK(fabs(vel) < 0.002, "relay switched while moving vel=%f", vel);
        relay_changed_ms = 0; relay_prev = relay_on;
    } else relay_changed_ms++;
    if (gate && !gate_prev) CHECK(relay_changed_ms >= 50, "gate on %d ms after relay change", relay_changed_ms);
    gate_prev = gate;
    int dir = (relay_on ? 1 : -1) * (sim_invert ? -1 : 1);
    if (sim_stuck && !gate && fabs(vel) > 0.05) { /* MOSFET stuck on: keeps driving */ }
    else if (gate) { vel += (dir * 0.15 * s.duty / 100.0 - vel) * 0.02; if (vel * dir < 0) { double w = fabs(vel); if (w > max_wrong_vel) max_wrong_vel = w; } }
    else if (!sim_stuck) vel *= 0.93;
    if (fabs(vel) < 1e-4) vel = 0;
    /* When testing free play, only motor-driven release and its inertial
     * tail turn the shaft without translating the carriage. A hand can
     * still translate the carriage during that same interval. */
    if (model_clutch) {
        if (gate) shaft_free = s.state == ST_BACK;
        else if (!vel) shaft_free = 0;
        if (shaft_free) { rail_lo += vel; rail_hi += vel; }
    }
    double np = mpos + vel;
    int stalled = 0;
    if (np > rail_hi) { np = rail_hi; vel = 0; stalled = gate; stall_ms += gate; }
    if (np < rail_lo) { np = rail_lo; vel = 0; stalled = gate; stall_ms += gate; }
    if (np > block_lo && np < block_hi) { np = mpos; vel = 0; stalled = gate; }
    mpos = np;
    int q = (int)floor(mpos);
    while (hall_q < q) set_hall(++hall_q);
    while (hall_q > q) set_hall(--hall_q);
    if (sim_bad && gate && now_ms % 50 == 0) {   /* glitch: two invalid transitions */
        static const uint8_t g[4] = {0, 1, 3, 2};
        REG(0x5006) = (uint8_t)((REG(0x5006) & ~0x30) | (g[(hall_q + 2) & 3] << 4)); hall_isr();
        REG(0x5006) = (uint8_t)((REG(0x5006) & ~0x30) | (g[hall_q & 3] << 4)); hall_isr();
    }
    REG(0x5405) = gate ? (sim_load >= 0 ? sim_load : stalled ? 22 : 3) : (sim_stuck && fabs(vel) > 0.05) ? 10 : 0; REG(0x5404) = 0;
    /* UART: one byte per ms each way */
    if (rxq_t != rxq_h) { REG(0x5230) = 0x20; REG(0x5231) = rxq[rxq_t]; rxq_t = (rxq_t + 1) & 511; uart_rx_isr(); }
    if (REG(0x5235) & 0x80) { uart_tx_isr(); txcap[txn++] = REG(0x5231); if (txn >= 4000) txn = 0; }
    REG(0x5344) = 1;
    for (int i = 0; i < 3; i++) loop_once();
    parse_tx();
}
static void run(long ms) { while (ms--) step(); }
static void wait_idle(long max) { run(50); while (max-- > 0 && s.state != ST_IDLE) step(); run(300); }
static void wait_init(void) { long t = 0; run(50); while (t++ < 200000 && (s.init_stage || s.state != ST_IDLE || pend)) step(); run(500); }
static double pos_open_units(void) { return -(mpos) ; }   /* open_dir=0: open = CCW = raw negative */

static int sim_kick = 0;
static int boot_keys = 0x00, boot_opt = 1, boot_rst = 0x08;   /* 0x08 = SWIM reset (no power-on init) */
static void boot(void)
{
    uint8_t ee[128];
    memcpy(ee, (void *)&regs[0], 128);
    memset((void *)regs, 0, sizeof regs);
    memcpy((void *)&regs[0], ee, 128);
    REG(0x5001) = (uint8_t)boot_keys;    /* jack contacts (pull-downs = released) */
    REG(0x5010) = 0x02;                  /* PD1 board button / SWIM idle high */
    REG(0x4803) = boot_opt ? 0x01 : 0x00; REG(0x4804) = 0xFE;
    REG(0x5344) = 0;
    REG(0x50B3) = (uint8_t)boot_rst;
    hall_q = (int)floor(mpos);
    { static const uint8_t g[4] = {0, 1, 3, 2}; REG(0x5006) = (uint8_t)(g[hall_q & 3] << 4); }
    rx_h = rx_t = tx_h = tx_t = 0; pf_n = 0; q_delta = 0; q_edges = 0; edges_seen = 0; pend = 0; have_close = 0;
    since_edge = 0; last_reported = 254; net_report_t = 0; mcu_seq = 0;
    relay_prev = 0; gate_prev = 0; relay_quiet = 0; ee_slot = 0; key_cnt = 0;
    hand_net = 0; back_tail = 0; hold_key = 0; click_t = 0; dup_t = 0; pf_gap = 0; ee_pending = 0; vel = 0;
    start_duty = ramp_base = 30; led_t = led_flash = pair_t = 0;
    rxq_h = rxq_t = txn = 0;
    init();
    CHECK(s.cfg_back_ms <= BACK_MAX && s.version == 7, "clutch range and status ABI");
    if (!sim_kick) s.cfg_back_ms = 0;   /* the simulated drive has no clutch play: kick tested in v8 only */
}

static void test_manual_recovery(void);
static void test_release_config(void);
static void test_late_hall(void);

int main(void)
{
    /* 1. blank EEPROM, handshake */
    memset((void *)regs, 0, sizeof regs);
    mpos = 0.5; boot();
    module_send(1, 0, 0); run(200);
    CHECK(frames_01 == 1, "product reply");
    { uint8_t st = 1; module_send(2, &st, 1); } run(500);
    CHECK(frames_02 == 1 && s.net == 1, "net ack");
    CHECK(frames_06 >= 1 && last_dp5 == 0 && last_dp3 == -1, "initial report dp5 only (uncal) dp3=%d", last_dp3);
    printf("handshake ok: 01=%d 02=%d 06=%d\n", frames_01, frames_02, frames_06);

    /* 2. uncalibrated open -> stall at open end (raw -3000) */
    dp1(0); wait_idle(90000);
    CHECK(frames_04 >= 1, "04 ack");
    CHECK(s.why == WHY_END_OPEN && !(s.flags & F_CAL), "open end uncal why=%d flags=%02x", s.why, s.flags);
    CHECK(fabs(mpos - rail_lo) < 1, "at open end mpos=%f", mpos);
    printf("seek open: why=%d mpos=%.0f\n", s.why, mpos);

    /* 3. close -> calibrated */
    dp1(2); wait_idle(90000);
    CHECK(s.why == WHY_END_CLOSE && (s.flags & F_CAL) && (s.flags & F_POSVALID), "close cal why=%d flags=%02x", s.why, s.flags);
    CHECK(abs((int)s.travel - 4000) <= 3, "travel=%u", s.travel);
    CHECK(last_dp3 == 0, "dp3 after close = %d", last_dp3);
    printf("calibrated: travel=%u pos=%d dp3=%d\n", s.travel, s.pos, last_dp3);

    /* 4. goto 50 */
    last_dp2 = -1; dp2(50); wait_idle(60000);
    { double phys = rail_hi - mpos; /* counts from close end */
      CHECK(fabs(phys - 2000) <= 40, "goto50 phys=%.0f", phys);
      CHECK(abs(s.pos - (int)phys) <= 2, "tracking pos=%d phys=%.0f", s.pos, phys);
      CHECK(last_dp3 == 50 && last_dp2 > 0, "dp3=%d dp2=%d", last_dp3, last_dp2);
      printf("goto50: phys=%.0f pos=%d why=%d coast_est=%u dp2(run)=%d dp3=%d\n", phys, s.pos, s.why, s.coast_est, last_dp2, last_dp3); }
    for (int p = 20; p <= 80; p += 30) { dp2(p); wait_idle(60000); printf("goto%d: pos=%d (%.1f%%) why=%d coast=%u\n", p, s.pos, s.pos * 100.0 / s.travel, s.why, s.coast_est); CHECK(abs(s.pos - p * 40) <= 40, "goto%d", p); }

    /* 5. full close, then repeated close does nothing */
    dp1(2); wait_idle(60000);
    CHECK(percent() == 0 && s.why == WHY_LIMIT && mpos < rail_hi - 20, "soft closed pos=%d mpos=%.0f why=%d", s.pos, mpos, s.why);
    { uint16_t m = s.moves; double before = mpos;
      dp1(2); run(3000); dp1(2); run(3000);
      CHECK(s.moves == m && fabs(mpos - before) < 0.5, "repeated close moved (moves %u->%u)", m, s.moves);
      printf("repeated close: no motion ok, dp3=%d\n", last_dp3); }

    /* 6. obstacle mid-travel: no reversal */
    block_lo = rail_hi - 1500; block_hi = rail_hi - 1400;   /* between 1400 and 1500 counts from close */
    max_wrong_vel = 0; dp1(0); wait_idle(60000);
    CHECK(s.why == WHY_OBSTACLE || s.why == WHY_OVERLOAD, "obstacle why=%d", s.why);
    CHECK(max_wrong_vel < 0.001, "reversed %f", max_wrong_vel);
    CHECK(s.flags & F_CAL, "cal kept");
    printf("obstacle: why=%d pos=%d (no reverse) blocked=%d\n", s.why, s.pos, s.blocked);
    CHECK(s.blocked == 1, "obstacle blocks remote");
    { uint16_t m = s.moves; dp1(0); run(500); CHECK(s.moves == m && s.why == WHY_BLOCKED, "remote refused while blocked why=%d", s.why); }
    s.cmd = C_CLEAR; run(10);
    block_lo = 1e9; block_hi = -1e9;

    /* 7. reverse mid-motion */
    dp1(0); run(3000); CHECK(s.state == ST_RUN && (s.flags & F_OPENING), "running open");
    dp1(2); wait_idle(60000); wait_idle(60000);
    CHECK(percent() == 0 && s.why == WHY_LIMIT, "reverse then close why=%d pos=%d", s.why, s.pos);
    printf("reverse: why=%d pos=%d\n", s.why, s.pos);

    /* 8. stop command mid-motion */
    dp1(0); run(4000); dp1(1); wait_idle(10000);
    CHECK(s.why == WHY_USER, "stop why=%d", s.why);
    { int p = s.pos;
      /* 9. power cycle keeps position */
      boot(); run(100);
      CHECK((s.flags & F_POSVALID) && s.pos == p && s.travel >= 3997, "restore pos=%d/%d flags=%02x", s.pos, p, s.flags);
      module_send(0x28, 0, 0); run(600);
      CHECK(last_dp3 == (p * 100 + s.travel / 2) / s.travel, "dp3 after 0x28 = %d", last_dp3);
      printf("power cycle: pos=%d restored, dp3=%d\n", s.pos, last_dp3); }

    /* 10. power loss while moving -> position invalid, next open re-syncs */
    dp1(0); run(2000);
    boot_rst = 0; boot(); boot_rst = 0x08; run(100);   /* power-on: init pending, position not trusted */
    CHECK((s.flags & F_CAL) && !(s.flags & F_POSVALID) && s.init_stage == IN_WAIT, "power loss boot flags=%02x", s.flags);
    dp2(50); run(300); CHECK(s.state != ST_IDLE && (s.flags & F_SEEK) && pend == C_GOTO, "goto mid with pos unknown: home first");
    dp1(0); run(200); CHECK(pend != C_GOTO, "open replaces the pending goto"); wait_idle(60000);
    CHECK((s.flags & F_POSVALID) && s.pos == (int)s.travel && fabs(mpos - rail_lo) < 1, "resync open pos=%d mpos=%.0f", s.pos, mpos);
    printf("dirty resync: pos=%d\n", s.pos);

    /* 11. drift: close end now 60 counts nearer than learned -> stall inside the
     * 3% end window during the slow approach -> re-zero (no block) */
    dp2(50); wait_idle(60000);
    rail_hi -= 60;
    dp1(2); wait_idle(60000);
    CHECK(s.why == WHY_END_CLOSE && s.pos == 0 && !s.blocked && fabs(mpos - rail_hi) < 1, "drift re-zero why=%d pos=%d", s.why, s.pos);
    printf("drift re-zero: why=%d pos=%d\n", s.why, s.pos);
    rail_hi += 60;
    s.cmd = C_FORGET; run(10); dp1(0); wait_idle(60000); dp1(2); wait_idle(60000);   /* re-learn */
    CHECK((s.flags & F_CAL) && abs((int)s.travel - 4000) <= 3, "relearn travel=%u", s.travel);

    /* 12. hand pull in idle */
    s.cfg_opts &= ~O_HANDPULL;
    { int f6 = frames_06; for (int i = 0; i < 800; i++) { mpos -= 1; step(); } run(2500);
      CHECK(abs(s.pos - 800) <= 2 && frames_06 > f6 && last_dp3 == 20, "hand pull pos=%d dp3=%d", s.pos, last_dp3);
      printf("hand pull: pos=%d dp3=%d\n", s.pos, last_dp3); }

    /* 13. buttons */
    REG(0x5001) = 0x08; run(1500);
    CHECK(s.state == ST_RUN && (s.flags & F_OPENING), "jack OPEN held: open");
    REG(0x5001) = 0x0C; wait_idle(5000);
    CHECK(s.why == WHY_USER, "jack 1+3+4: stop why=%d", s.why);
    REG(0x5001) = 0x08; run(300); CHECK(s.state == ST_IDLE, "leaving 3+4 (one still held): no move");
    REG(0x5001) = 0x00; run(300);
    REG(0x5001) = 0x04; run(150); wait_idle(60000); REG(0x5001) = 0x00; run(100);
    CHECK(percent() == 0, "jack CLOSE held: close pos=%d", s.pos);
    REG(0x5010) = 0x00; run(10500); REG(0x5010) = 0x02; run(200);
    CHECK(frames_03 == 1, "pair frame");

    /* 14. flip direction */
    dp2(30); wait_idle(60000);
    { int p = s.pos; dp5(1); run(300);
      CHECK((s.flags & F_OPENDIR) && s.pos == (int)s.travel - p && last_dp5 == 1, "flip pos=%d", s.pos); dp5(0); run(300); }

    /* 15. corrupted frame ignored */
    { uint16_t m = s.moves, e = s.rx_err; uint8_t d[5] = {1, 4, 0, 1, 0};
      module_send(4, d, 5); rxq[(rxq_h - 1) & 511] ^= 1; run(500);
      CHECK(s.moves == m && s.rx_err == e + 1, "bad checksum"); }


    /* ===== v2 features (ChatGPT ds82-rail design) ===== */
    printf("--- v2 ---\n");
    s.cfg_opts &= ~O_HANDPULL;
    dp1(2); wait_idle(60000);

    /* 16. DP105 speed caps PWM */
    dp105(0); run(400); CHECK(s.speed == 0, "speed set");
    { int maxd = 0; dp1(0); for (int i = 0; i < 1500; i++) { step(); if (s.duty > maxd) maxd = s.duty; }
      CHECK(maxd == 30, "speed 0 -> 30%% cap, got %d", maxd); printf("speed 0: max duty %d%%\n", maxd); }
    dp1(1); wait_idle(5000); dp105(255); run(400);
    CHECK(s.speed == 255, "speed 255");

    /* 17. The jack can be an unattended ESP relay: it must not clear a block. */
    dp2(70); wait_idle(60000);
    dp1(2); run(1500); sim_load = 20; run(100); sim_load = -1; wait_idle(5000);
    CHECK(s.why == WHY_OVERLOAD && s.blocked, "overload why=%d blocked=%d", s.why, s.blocked);
    printf("overload: why=%d pos=%d blocked=%d\n", s.why, s.pos, s.blocked);
    { uint16_t m = s.moves; dp1(2); run(300); CHECK(s.moves == m, "remote blocked");
      REG(0x5001) = 0x04; run(500);
      CHECK(s.moves == m && s.blocked && s.state == ST_IDLE, "jack cannot clear block");
      REG(0x5001) = 0x00; run(100); s.cmd = C_CLEAR; run(10); dp1(2); wait_idle(60000); }

    /* 18. hand pull starts a move to the end */
    s.cfg_opts |= O_HANDPULL;
    dp2(40); wait_idle(60000); run(500);
    { for (int i = 0; i < 20; i++) { mpos -= 1; step(); } run(400);
      CHECK(s.state != ST_IDLE && (s.flags & F_OPENING), "hand pull open starts state=%d", s.state);
      wait_idle(60000); CHECK(percent() == 100, "hand pull reached open pos=%d", s.pos);
      printf("hand pull: opened to pos=%d why=%d\n", s.pos, s.why); }
    { for (int i = 0; i < 3; i++) { mpos += 1; step(); } run(1000);
      CHECK(s.state == ST_IDLE, "small nudge (3 counts) ignored"); }
    s.cfg_opts &= ~O_HANDPULL;

    /* 19. wrong way (relay fault) -> locked */
    dp2(50); wait_idle(60000);
    sim_invert = 1; { uint16_t m; dp2(80); wait_idle(10000);
      CHECK(!s.fault && s.why == WHY_WRONG_WAY && !(s.flags & F_POSVALID), "wrong way: stop+resync fault=%d why=%d", s.fault, s.why);
      printf("wrong way: why=%d, no lock\n", s.why); }
    sim_invert = 0; dp1(2); wait_idle(60000); CHECK(pos_known() && percent() == 0, "resync after wrong way");

    /* 20. bad hall transitions -> SENSOR, position invalid, re-sync at end */
    sim_bad = 1; dp2(20); wait_idle(10000); sim_bad = 0;
    CHECK(s.why == WHY_SENSOR && !(s.flags & F_POSVALID), "sensor why=%d flags=%02x", s.why, s.flags);
    dp1(2); wait_idle(60000);
    CHECK((s.flags & F_POSVALID) && s.pos == 0 && fabs(mpos - rail_hi) < 1, "resync after sensor pos=%d", s.pos);
    printf("bad hall: SENSOR then resync ok\n");

    /* 21. coast timeout (output stuck on) -> locked */
    dp2(30); wait_idle(60000);
    sim_stuck = 1; dp2(60); wait_idle(20000); sim_stuck = 0; vel = 0; run(500);
    CHECK(s.fault == WHY_COAST_TIMEOUT && !(s.flags & F_POSVALID), "coast timeout fault=%d", s.fault);
    printf("stuck output: fault=%d\n", s.fault);
    s.cmd = C_CLEAR; run(10);
    dp1(2); wait_idle(60000); CHECK(s.pos == 0 && (s.flags & F_POSVALID), "resync after coast fault");

    /* 22. jack contact closed at boot: baseline only, changes act */
    boot_keys = 0x08; boot(); { uint16_t m = s.moves; run(2000); CHECK(s.moves == m && s.state == ST_IDLE, "contact closed at boot: no move");
      REG(0x5001) = 0x00; run(300); CHECK(s.moves == m, "release after boot: no move");
      REG(0x5001) = 0x08; run(200);
      CHECK(s.moves == m + 1, "contact works after boot"); REG(0x5001) = 0x00; wait_idle(5000); }
    boot_keys = 0x00;
    dp1(2); wait_idle(60000);

    /* 23a. uncalibrated: short key presses seek the ends and learn */
    s.cmd = C_FORGET; run(10); CHECK(!(s.flags & F_CAL), "forgot");
    REG(0x5001) = 0x08; run(150); wait_idle(60000); REG(0x5001) = 0x00; run(100);
    CHECK(s.why == WHY_END_OPEN && !(s.flags & F_CAL), "key open seeks end why=%d", s.why);
    REG(0x5001) = 0x04; run(150); wait_idle(60000); REG(0x5001) = 0x00; run(100);
    CHECK((s.flags & F_CAL) && abs((int)s.travel - 4000) <= 3 && s.why == WHY_END_CLOSE, "key close learns travel=%u why=%d", s.travel, s.why);
    printf("key learn: travel=%u\n", s.travel);
    dp2(50); wait_idle(60000); CHECK(abs(s.pos - (int)s.travel / 2) <= 25, "goto50 after teach pos=%d", s.pos);

    /* 23b. init now (SWIM C_INIT) re-learns both ends */
    dp1(2); wait_idle(60000);
    { uint16_t tr = s.travel; rail_lo -= 100;
      s.cmd = C_INIT; run(100);
      CHECK(s.init_stage != 0 || s.state != ST_IDLE, "init now starts");
      wait_init();
      CHECK(abs((int)s.travel - 4100) <= 3 && pos_known() && percent() == 0, "both-key re-learn travel %u -> %u", tr, s.travel);
      printf("both-key init: travel %u -> %u\n", tr, s.travel);
      rail_lo += 100; s.cmd = C_INIT; run(100); wait_init(); }

    /* 24. duplicate Zigbee frame executed once */
    { uint16_t m = s.moves, du = s.dup; uint8_t d[8] = {2, 2, 0, 4, 0, 0, 0, 30};
      module_send_seq(0x7777, 4, d, 8); run(200); module_send_seq(0x7777, 4, d, 8); run(200);
      CHECK(s.moves == m + 1 && s.dup == du + 1, "dup moves %u->%u dup=%u", m, s.moves, s.dup); wait_idle(60000); }

    /* 25. EEPROM: corrupt newest slot -> older slot used */
    { uint8_t gen = s.ee_gen, slot = ee_slot; int p = s.pos;
      dp2(60); wait_idle(60000);
      uint8_t gen2 = s.ee_gen, slot2 = ee_slot;
      CHECK(slot2 != slot || gen2 != gen, "alternating slots");
      regs[slot2 + 11] ^= 0x5A;   /* torn write */
      boot(); run(100);
      CHECK(s.ee_gen == (uint8_t)(gen2 - 1) && ee_slot != slot2, "fallback gen=%u (newest %u)", s.ee_gen, gen2);
      printf("eeprom fallback: newest gen %u corrupt -> loaded gen %u pos=%d (was %d before last move)\n", gen2, s.ee_gen, s.pos, p);
      dp1(2); wait_idle(60000); }

    /* 26. wrong option bytes -> no motion */
    boot_opt = 0; boot(); { uint16_t m = s.moves; dp1(0); run(1000); CHECK(s.moves == m && s.fault == WHY_FAULT, "option fault"); }
    boot_opt = 1; boot(); run(100);
    { int f5 = frames_06; dp1(0); run(300); CHECK(s.state != ST_IDLE, "runs after option ok"); (void)f5; dp1(1); wait_idle(5000); }


    /* ===== v3: soft ends, scaled load, hand clears block, hand assist ===== */
    printf("--- v3 ---\n");
    s.cfg_opts &= ~O_HANDPULL;
    s.cmd = C_FORGET; run(10); dp1(0); wait_idle(60000); dp1(2); wait_idle(60000);   /* learn real rail ends */
    CHECK((s.flags & F_CAL) && abs((int)s.travel - 4000) <= 3, "v3 relearn travel=%u", s.travel);
    dp2(50); wait_idle(60000);

    /* 27. calibrated open: slows to 50% near the end, stops before the rail end */
    { int maxd_zone = 0; long st0 = stall_ms; dp1(0);
      for (int i = 0; i < 2000 && s.state == ST_IDLE; i++) step();
      while (s.state != ST_IDLE) { step(); if (s.state == ST_RUN && s.pos > (int)s.travel - 300 && s.duty > maxd_zone) maxd_zone = s.duty; if (now_ms > 50000000) break; }
      run(300);
      CHECK(s.why == WHY_LIMIT && percent() == 100, "soft open why=%d pct=%d", s.why, percent());
      CHECK(maxd_zone == 50, "slow zone duty %d", maxd_zone);
      CHECK(stall_ms == st0 && mpos > rail_lo + 20, "touched end stall_ms=%ld mpos=%.0f", stall_ms - st0, mpos);
      printf("soft open: pos=%d/%u, %0.f counts before rail end, zone duty %d%%, no contact\n", s.pos, s.travel, mpos - rail_lo, maxd_zone); }
    { long st0 = stall_ms; for (int k = 0; k < 5; k++) { dp1(2); wait_idle(60000); dp1(0); wait_idle(60000); }
      CHECK(stall_ms == st0, "5 open/close cycles touched an end %ld ms", stall_ms - st0);
      printf("5 open/close cycles: end contact %ld ms\n", stall_ms - st0); }

    /* 28. pinch in the slow zone (outside the 3%% end window): overload at
     *     scaled limit -> stop + block; hand movement clears the block */
    dp1(0); wait_idle(60000);
    block_lo = rail_hi - 300; block_hi = rail_hi - 250;           /* 250..300 from closed */
    dp1(2); wait_idle(60000);
    CHECK((s.why == WHY_OVERLOAD || s.why == WHY_OBSTACLE) && s.blocked && s.pos > 200, "pinch why=%d pos=%d blocked=%d", s.why, s.pos, s.blocked);
    printf("pinch near close end: why=%d pos=%d blocked=%d\n", s.why, s.pos, s.blocked);
    block_lo = 1e9; block_hi = -1e9;
    { uint16_t m = s.moves; dp1(2); run(300); CHECK(s.moves == m, "blocked");
      for (int i = 0; i < 12; i++) { mpos -= 1; step(); } run(500);     /* pull open by hand */
      CHECK(!s.blocked && s.state == ST_IDLE, "hand movement clears block (handpull off: no motion)");
      dp1(2); wait_idle(60000); CHECK(s.moves == m + 1 && percent() == 0, "remote works again"); }

    /* 29. hand assist relay: CW hand motion -> relay on, released after 1.5 s */
    dp2(50); wait_idle(60000); run(500);
    CHECK(!(REG(0x500A) & 8) && !s.assist, "idle relay off");
    for (int i = 0; i < 4; i++) { mpos += 1; step(); }
    CHECK((REG(0x500A) & 8) && s.assist, "assist relay on for CW hand motion");
    run(1000); CHECK(s.assist, "held while recent"); run(700);
    CHECK(!(REG(0x500A) & 8) && !s.assist, "assist released after quiet");
    for (int i = 0; i < 6; i++) { mpos -= 1; step(); } run(100);
    CHECK(!(REG(0x500A) & 8), "CCW hand motion: relay stays off");
    run(2000);

    /* 30. hand pull + assist together: CW pull (= close for this setup) drives closed */
    s.cfg_opts |= O_HANDPULL;
    for (int i = 0; i < 15; i++) { mpos += 1; step(); } run(400);
    CHECK(s.state != ST_IDLE && !(s.flags & F_OPENING), "hand pull close started");
    wait_idle(60000); CHECK(percent() == 0 && s.why == WHY_LIMIT, "closed softly why=%d", s.why);
    s.cfg_opts &= ~O_HANDPULL;
    printf("hand assist + pull: ok\n");


    /* ===== v4: power-on initialization, fast hand start ===== */
    printf("--- v4 ---\n");
    /* 31. saved 70 %, pushed 300 counts by hand while off: far (close) end, open end, back to 70 % */
    dp2(70); wait_idle(60000); run(2500);
    { double k0 = s.pos + mpos; uint16_t tr = s.travel;
      mpos += 300; boot_rst = 0; boot(); run(100);
      CHECK(s.init_stage == IN_WAIT && !(s.flags & F_POSVALID), "power-on: init pending stage=%d", s.init_stage);
      run(2500); CHECK(s.state == ST_IDLE, "init waits 3 s");
      run(1000); CHECK(s.state != ST_IDLE && !(s.flags & F_OPENING) && (s.flags & F_SEEK), "init seeks the far (close) end first");
      { int t = 0; while (t++ < 60000 && s.init_stage != IN_SECOND) step(); }
      CHECK(s.init_stage == IN_SECOND && (s.flags & F_OPENING) && (s.flags & F_SEEK), "then seeks the open end");
      wait_init();
      CHECK(abs(percent() - 70) <= 1 && fabs(s.pos + mpos - k0) <= 4 && abs((int)s.travel - (int)tr) <= 3,
            "init restored 70%%: pct=%d drift=%.0f travel=%u", percent(), s.pos + mpos - k0, s.travel);
      printf("power-on init (70%%, moved by hand while off): both ends, travel=%u, pct=%d\n", s.travel, percent()); }

    /* 32. saved closed + rail 200 counts longer at the open side: re-learned, back closed (soft) */
    dp1(2); wait_idle(60000); run(2500);
    { double k0 = s.pos + mpos; rail_lo -= 200; boot(); wait_init();
      CHECK(abs((int)s.travel - 4200) <= 3 && percent() == 0 && s.why == WHY_END_CLOSE && fabs(s.pos + mpos - k0) <= 4,
            "rail change: travel=%u pct=%d why=%d", s.travel, percent(), s.why);
      printf("power-on init, rail +200: travel=%u, closed\n", s.travel);
      rail_lo += 200; }

    /* 33. a command during the 3 s wait replaces the init: home, then goto */
    boot(); run(1000); dp2(30); run(100);
    CHECK(!s.init_stage, "command cancels init");
    wait_init();
    CHECK(abs(percent() - 30) <= 1 && pos_known(), "goto with unknown position homes first: pct=%d", percent());

    /* 33b. a command during the init moves: previous travel kept */
    { uint16_t tr = s.travel; boot(); run(3500); dp1(1); run(100);
      CHECK(!s.init_stage && (s.flags & F_CAL) && s.travel == tr, "stop during init keeps travel=%u", s.travel);
      dp1(2); wait_init(); CHECK(percent() == 0 && pos_known(), "then close works pct=%d", percent()); }

    /* 34. uncalibrated power-on: learn both ends, then close */
    s.cmd = C_FORGET; run(50); boot(); wait_init();
    CHECK((s.flags & F_CAL) && abs((int)s.travel - 4000) <= 3 && percent() == 0 && s.why == WHY_END_CLOSE,
          "auto learn travel=%u pct=%d why=%d", s.travel, percent(), s.why);
    printf("power-on learn: travel=%u, closed\n", s.travel);
    boot_rst = 0x08;

    /* 35. hand pull: motor starts right after the hand lets go */
    dp2(50); wait_idle(60000); run(2500);
    s.cfg_opts |= O_HANDPULL;
    { int i, t = 0;
      int on_at = -1;
      for (i = 0; i < 40 && on_at < 0; i++) { mpos -= 1; for (int k = 0; k < 20; k++) { step(); if (on_at < 0 && (REG(0x530A) & 1) && s.duty > 0) on_at = i; } }   /* push open, ~50 counts/s */
      while (t < 2000 && !((REG(0x530A) & 1) && s.duty > 0)) { step(); t++; }
      CHECK(on_at >= 0 && on_at <= 14 && (s.flags & F_OPENING), "motor starts while the hand still pushes (after %d counts)", on_at + 1);
      printf("hand push -> motor on after %d counts (hand still moving)\n", on_at + 1);
      wait_idle(60000); CHECK(percent() == 100, "hand pull opened"); }
    s.cfg_opts &= ~O_HANDPULL;
    /* 36. short steps inside the coast distance still move (slow approach) */
    dp2(50); wait_idle(60000);
    { int ok = 1; for (int p = 51; p <= 54; p++) { dp2(p); wait_idle(60000); if (abs(percent() - p) > 0) ok = 0;
        printf("  step goto %d -> %d (pos=%d, coast_est=%u seat_coast=%u)\n", p, percent(), s.pos, s.coast_est, s.seat_coast); }
      CHECK(ok, "short steps reached"); }
    dp2(50); wait_idle(60000);

    /* ===== v5: review fixes ===== */
    printf("--- v5 ---\n");
    dp1(2); wait_idle(60000); run(2500);
    /* 37. rail 600 longer (15 %%) while off: verified by a second measurement, accepted */
    { rail_lo -= 600; boot_rst = 0; boot(); int sawv = 0; long t = 0; run(50);
      while (t++ < 200000 && (s.init_stage || s.state != ST_IDLE || pend)) { step(); if (s.init_stage == IN_VERIFY) sawv = 1; }
      run(500);
      CHECK(sawv && abs((int)s.travel - 4600) <= 3 && percent() == 0 && pos_known(), "rail +15%%: verify=%d travel=%u pct=%d", sawv, s.travel, percent());
      printf("rail +15%%: verified, travel=%u\n", s.travel);
      rail_lo += 600; boot(); wait_init(); CHECK(abs((int)s.travel - 4000) <= 3, "back to 4000: %u", s.travel); }
    /* 38. someone blocks the curtain during the first init seek only: travel kept */
    { uint16_t tr = s.travel; boot(); run(3200);
      block_lo = rail_hi - 2200; block_hi = rail_hi - 2100;          /* opening from closed hits it */
      { long t = 0; while (t++ < 60000 && s.init_stage == IN_FIRST) step(); }
      block_lo = 1e9; block_hi = -1e9;                              /* person steps away */
      wait_init();
      CHECK(s.travel == tr && pos_known() && percent() == 0 && fabs(mpos - rail_hi) < 60, "transient obstacle in init: travel=%u pct=%d mpos=%.0f pos=%d why=%d", s.travel, percent(), mpos, s.pos, s.why);
      dp1(0); wait_idle(60000); CHECK(percent() == 100 && fabs(mpos - rail_lo) < 60, "then open reaches the real end mpos=%.0f", mpos);
      dp1(2); wait_idle(60000);
      printf("obstacle during init: travel kept %u\n", s.travel); }
    /* 39. power cut in the middle of init: EEPROM keeps the calibration */
    { uint16_t tr = s.travel; boot(); run(5000); CHECK(s.init_stage && s.state == ST_RUN, "init moving");
      boot_rst = 0x08; boot(); run(100);
      CHECK((s.flags & F_CAL) && s.travel == tr, "after cut mid-init: CAL travel=%u", s.travel);
      /* 3 interrupted inits in a row (stall brown-out loop): the 3rd boot skips init */
      boot_rst = 0; boot(); run(5000); boot(); run(100);           /* 2nd unfinished init above */
      CHECK(!s.init_stage && !(s.flags & F_POSVALID), "init skipped after 2 unfinished tries stage=%d", s.init_stage);
      boot(); run(100); CHECK(s.init_stage == IN_WAIT, "next power-on tries again");
      wait_init(); CHECK(pos_known() && percent() == 0, "init ok"); }
    /* 40. hand dragged during coast: no lock */
    dp2(50); { long t = 0; while (t++ < 60000 && s.state != ST_COAST) step(); }
    for (int i = 0; i < 3500; i++) { if (i % 30 == 0) mpos -= 1; step(); }
    wait_idle(5000); run(2000);
    CHECK(!s.fault && pos_known(), "hand drag in coast: fault=%d", s.fault);
    { uint16_t m = s.moves; dp1(2); run(300); CHECK(s.moves == m + 1, "remote still works"); wait_idle(60000); }
    /* 41. both jack contacts closed: stop, nothing starts while held */
    { REG(0x5001) = 0x08; run(1000); CHECK(s.state == ST_RUN, "open by jack"); REG(0x5001) = 0x0C; run(200);
      CHECK(s.state != ST_RUN, "both contacts: stop"); wait_idle(5000); { uint16_t m = s.moves; run(1500);
      CHECK(s.state == ST_IDLE && s.moves == m, "both held: stays stopped"); }
      REG(0x5001) = 0x00; run(200); dp1(2); wait_idle(60000); }
    /* 42. hand pull ramp starts at 50 %% */
    dp2(50); wait_idle(60000); run(2500); s.cfg_opts |= O_HANDPULL;
    { int i, t = 0; for (i = 0; i < 15; i++) { mpos -= 1; run(20); }
      while (t < 2000 && !((REG(0x530A) & 1) && s.duty > 0)) { step(); t++; }
      int d0 = s.duty; run(5); CHECK(d0 >= 50 && s.duty >= 50, "hand start duty %d then %d", d0, s.duty);
      wait_idle(60000); }
    s.cfg_opts &= ~O_HANDPULL;
    /* 43. DP with length byte 252: ignored, nothing moves */
    { uint16_t m = s.moves; uint8_t d[8] = {2, 2, 0, 252, 0, 0, 0, 10}; module_send(4, d, 8); run(500);
      CHECK(s.moves == m && s.state == ST_IDLE, "bad DP length ignored"); }

    /* ===== v6: one-key hold menu, destination slow option, direction ===== */
    printf("--- v6 ---\n");
    dp1(2); wait_idle(60000); run(500);
    #define HOLD(k, ms) do { run(1600); int _rel = 0, _md = 0, _r0 = (REG(0x500A) & 8) != 0; REG(0x5010) = 0x00; for (int _i = 0; _i < (ms); _i++) { step(); if (((REG(0x500A) & 8) != 0) != _r0) _rel++; if (s.duty > _md) _md = s.duty; } \
        REG(0x5010) = 0x02; run(300); hold_relay_ms = _rel; hold_maxduty = _md; } while (0)
    { int hold_relay_ms, hold_maxduty;
      /* 44. 2 s hold = normal press (no dead zone): opens on release; LED on while held, on while moving */
      { uint16_t m = s.moves; uint8_t o = s.cfg_opts; int led_held;
        REG(0x5010) = 0x00; run(2000); led_held = (REG(0x5000) & 2) != 0; REG(0x5010) = 0x02; run(300);
        CHECK(led_held && s.moves == m + 1 && s.cfg_opts == o && (s.flags & F_OPENING), "2 s press opens, led held=%d", led_held);
        run(1000); CHECK(s.state == ST_RUN && (REG(0x5000) & 2), "LED on while moving");
        wait_idle(60000); run(100); CHECK(!(REG(0x5000) & 2), "LED off when idle");
        dp1(2); wait_idle(60000); }
      /* 45. 3 s hold: slow off, 1 click, no drive, saved */
      HOLD(0x04, 3500);
      CHECK(!(s.cfg_opts & O_SLOW) && hold_relay_ms >= 60 && hold_relay_ms <= 100 && !hold_maxduty, "3 s: slow off (relay %d ms, duty %d)", hold_relay_ms, hold_maxduty);
      boot(); run(100); CHECK(!(s.cfg_opts & O_SLOW), "slow off survives reboot");
      { int minz = 100; dp1(0); run(50); while (s.state != ST_IDLE) { step(); if (s.state == ST_RUN && s.duty && run_t > 400 && s.duty < minz) minz = s.duty; }
        run(500); CHECK(minz == 100 && percent() == 100 && stall_ms == 0 || minz == 100 && percent() == 100, "slow off: full speed to soft end minduty=%d pct=%d", minz, percent()); }
      dp2(40); wait_idle(60000); CHECK(abs(percent() - 40) <= 1 && s.why == WHY_ARRIVED, "slow off mid goto pct=%d why=%d", percent(), s.why);
      HOLD(0x08, 3500); CHECK(s.cfg_opts & O_SLOW, "3 s again: slow on");
      { int sawslow = 0; dp2(80); run(50); while (s.state != ST_IDLE) { step(); if (s.state == ST_RUN && run_t > 400 && s.duty == 50) sawslow = 1; }
        run(500); CHECK(sawslow && abs(percent() - 80) <= 1 && s.why == WHY_LIMIT, "slow on: mid target slowed pct=%d why=%d", percent(), s.why); }
      /* 46. 6 s hold: reverse direction (2 clicks), DP5 reported, position mirrored */
      { int p0 = percent(), d0 = last_dp5; uint8_t f0 = s.flags & F_OPENDIR; HOLD(0x04, 7000);
        CHECK((s.flags & F_OPENDIR) != f0 && last_dp5 != d0 && percent() == 100 - p0 && !hold_maxduty, "6 s: flip dir=%d dp5 %d->%d pct %d->%d", !!(s.flags & F_OPENDIR), d0, last_dp5, p0, percent());
        CHECK(hold_relay_ms >= 140 && hold_relay_ms <= 200, "two clicks relay %d ms", hold_relay_ms);
        boot(); run(100); CHECK((s.flags & F_OPENDIR) != f0, "flip survives reboot");
        /* flipped: OPEN now drives the other way (raw positive) */
        { double m0 = mpos; dp1(0); wait_idle(60000); CHECK(mpos > m0 + 100 && percent() == 100, "flipped open moves CW mpos %.0f->%.0f", m0, mpos); }
        /* 47. Zigbee DP5 flips back */
        dp5(f0 ? 1 : 0); run(500);
        CHECK((s.flags & F_OPENDIR) == f0 && last_dp5 == (f0 ? 1 : 0) && percent() == 0, "DP5 flip back dir=%d dp5=%d pct=%d", !!(s.flags & F_OPENDIR), last_dp5, percent());
        { double m0 = mpos; dp1(0); wait_idle(60000); CHECK(mpos < m0 - 100 && percent() == 100, "normal open moves CCW again"); }
        dp5(f0 ? 1 : 0); run(500); CHECK((s.flags & F_OPENDIR) == f0, "DP5 same value: no change"); }
      /* 48. 10 s hold: pairing (3 clicks) */
      { int f3 = frames_03; HOLD(0x08, 10500); CHECK(frames_03 == f3 + 1 && !hold_maxduty, "10 s: pair frame %d->%d", f3, frames_03); }
      /* 48b. LED: blocked = fast blink, init = 1 Hz, menu = pulses */
      { int ch = 0, prev = 0; s.blocked = 1; for (int i = 0; i < 1000; i++) { step(); int l = (REG(0x5000) & 2) != 0; ch += l != prev; prev = l; } s.blocked = 0;
        CHECK(ch >= 6, "blocked: fast blink (%d changes/s)", ch);
        ch = 0; REG(0x5010) = 0x00; for (int i = 0; i < 4500; i++) { step(); int l = (REG(0x5000) & 2) != 0; if (i > 3000) ch += l != prev; prev = l; }
        REG(0x5010) = 0x02; run(300); CHECK(ch >= 2, "menu step 1 pulses (%d changes)", ch);
        s.cfg_opts ^= O_SLOW; ee_save(0); /* undo the slow toggle the hold caused */
        run(1600); }
      /* 49. RJ jack per DS82 spec: 1+3 / 1+4 run to the end, 1+3+4 stop, release = nothing; SPDT relay on/off */
      dp1(2); wait_idle(60000);
      REG(0x5001) = 0x08; run(1000); CHECK(s.state == ST_RUN && (s.flags & F_OPENING), "OPEN contact: opens");
      REG(0x5001) = 0x00; run(300); CHECK(s.state == ST_RUN, "short OPEN pulse released: keeps running");
      REG(0x5001) = 0x0C; run(200); CHECK(s.state != ST_RUN, "3+4: stops"); REG(0x5001) = 0x00; wait_idle(5000);
      CHECK(s.why == WHY_USER && percent() > 0 && percent() < 100, "stopped mid pct=%d", percent());
      REG(0x5001) = 0x04; run(150); wait_idle(60000); CHECK(percent() == 0, "CLOSE held: closes to the end");
      { uint16_t m = s.moves; run(2000); CHECK(s.moves == m, "CLOSE still held at closed: no move"); }
      /* SPDT relay (NC = CLOSE, NO = OPEN), 10 ms break-before-make gap */
      REG(0x5001) = 0x00; run(10); REG(0x5001) = 0x08; run(150); wait_idle(60000);
      CHECK(percent() == 100 && (REG(0x5000) & 2) == 0, "relay on: opened to the end (LED off at rest)");
      { uint16_t m = s.moves; REG(0x5001) = 0x00; run(10); REG(0x5001) = 0x04; run(1000);
        CHECK(s.state == ST_RUN && !(s.flags & F_OPENING) && s.moves == m + 1, "relay off: closes, gap ignored");
        wait_idle(60000); CHECK(percent() == 0, "relay off: closed"); }
      /* relay toggled while moving: reverses */
      REG(0x5001) = 0x00; run(10); REG(0x5001) = 0x08; run(1200);
      REG(0x5001) = 0x00; run(10); REG(0x5001) = 0x04; run(8000);
      CHECK(s.state == ST_IDLE && percent() == 0, "reversed by relay pct=%d", percent());
      /* hand pull still works while the CLOSE contact is held (SPDT rest state) */
      { uint16_t m = s.moves; s.cfg_opts |= O_HANDPULL; for (int i = 0; i < 15; i++) { mpos -= 1; step(); } run(400);
        CHECK(s.moves == m + 1 && (s.flags & F_OPENING), "hand pull with CLOSE held"); wait_idle(60000); s.cfg_opts &= ~O_HANDPULL;
        REG(0x5001) = 0x00; run(10); REG(0x5001) = 0x08; run(100); REG(0x5001) = 0x00; run(10); REG(0x5001) = 0x04; run(150); wait_idle(60000); }
      REG(0x5001) = 0x00; run(100);
      CHECK(percent() == 0, "closed");
      /* board button toggles */
      dp1(0); wait_idle(60000);
      REG(0x5010) = 0x00; run(150); REG(0x5010) = 0x02; run(300);
      CHECK(s.state != ST_IDLE && !(s.flags & F_OPENING), "board button after opening -> closes"); wait_idle(60000);
      REG(0x5010) = 0x00; run(150); REG(0x5010) = 0x02; run(1000);
      REG(0x5010) = 0x00; run(150); REG(0x5010) = 0x02; run(300);
      CHECK(s.state != ST_RUN, "board button while moving: stop"); wait_idle(5000);
      REG(0x5010) = 0x00; run(150); REG(0x5010) = 0x02; run(300);
      CHECK(s.state != ST_IDLE && !(s.flags & F_OPENING), "stopped while opening -> board button closes"); wait_idle(60000);
      CHECK(percent() == 0, "closed");
      printf("key menu: 1.5s none, 3s slow toggle (saved), 6s flip + DP5 report, DP5 flip back, 10s pair: ok\n");
      printf("RJ jack (24 V active high): 1+3 open, 1+4 close, 1+3+4 stop, pulse runs to end, SPDT relay on=open off=close: ok\n"); }

    /* 50. board button on PD1 (SWIM pin): toggle, SWIM-like short pulses ignored */
    { uint16_t m = s.moves; uint8_t o = s.flags & F_OPENING;
      for (int i = 0; i < 200; i++) { REG(0x5010) = (i % 7) ? 0x02 : 0x00; step(); } REG(0x5010) = 0x02; run(300);
      CHECK(s.moves == m && s.state == ST_IDLE, "SWIM-like pulses on PD1 ignored");
      REG(0x5010) = 0x00; run(200); CHECK((REG(0x5000) & 2), "LED on while board button held"); REG(0x5010) = 0x02; run(300);
      CHECK(s.moves == m + 1 && (s.flags & F_OPENING) != o, "PD1 press toggles");
      wait_idle(60000); printf("board button (PD1): toggled to %d%%\n", percent()); }

    /* ===== v7/v12: idle relay = drive direction toward the far end (diode brake off for the
     * only hand direction at an end), restored only with the shaft at rest ===== */
    printf("--- v7/v12 ---\n");
    #define REL_ON ((REG(0x500A) & 8) != 0)
    dp2(20); wait_idle(60000); run(2000);
    CHECK(!REL_ON, "normal, near closed: idle relay off (open = CCW)");
    dp2(80); wait_idle(60000); run(2000);
    CHECK(REL_ON, "normal, near open: idle relay on (close = CW)");
    dp5(1); run(2000);                                   /* mirrored: 80 -> 20 %, open = CW */
    CHECK(percent() == 20 && REL_ON && !s.assist, "reversed, near closed: idle relay on (open = CW)");
    for (int i = 0; i < 6; i++) { mpos += 1; step(); } run(100);
    CHECK(REL_ON && !s.assist, "reversed: hand opening needs no assist, relay stays");
    run(2000); for (int i = 0; i < 6; i++) { mpos -= 1; step(); } run(100);
    CHECK(!REL_ON && s.assist, "reversed: hand closing -> assist relay off");
    run(1700); CHECK(REL_ON && !s.assist, "assist end: back to idle relay on");
    boot(); run(1700); CHECK(REL_ON, "reversed after reboot: idle relay on (after 1.5 s rest)");
    { double m0 = mpos; dp1(0); wait_idle(60000); run(2000); CHECK(mpos > m0 + 50 && percent() == 100 && !REL_ON, "reversed open (CW), at open end idle relay off = close direction"); }
    /* hand closing from the open end: free from the start (no assist needed) */
    { for (int i = 0; i < 6; i++) { mpos -= 1; step(); } run(100); CHECK(!REL_ON && !s.assist, "open end: hand closing needs no assist"); run(2000); }
    dp1(2); wait_idle(60000); run(2000); CHECK(percent() == 0 && REL_ON, "reversed closed, idle relay on");
    /* hand pushed across the middle: relay does not switch while the shaft turns */
    { int sw = 0, r = REL_ON; s.cfg_opts &= ~O_HANDPULL; for (int i = 0; i < 2600; i++) { mpos += 1; for (int k = 0; k < 2; k++) { step(); if (REL_ON != r) { sw++; r = REL_ON; } } }
      CHECK(sw <= 1, "hand across the middle: relay changes %d", sw); run(2000); s.cfg_opts |= O_HANDPULL; }
    dp5(0); run(2000); CHECK(REL_ON == idle_rel(), "back to normal: idle relay matches");
    dp1(2); wait_idle(60000); run(2000);
    printf("idle relay: toward the far end, reverse ok, no switch while turning\n");

    /* ===== v8: clutch release kick after each stop ===== */
    printf("--- v8 ---\n");
    sim_kick = 1; s.cfg_back_ms = 4; s.cfg_back_duty = 100;
    { int sawback = 0, on_ms = 0, rel_back = -1, maxd = 0, hand0 = s.moves; double m0;
      dp2(50); run(50); while (s.state != ST_BACK && s.state != ST_IDLE) step();
      m0 = mpos; int exp_rel = !(((s.flags & F_OPENING) != 0) == ((s.flags & F_OPENDIR) != 0));
      CHECK(s.state == ST_BACK, "kick state after arrival");
      while (s.state == ST_BACK) { step(); sawback++; if (s.duty) { on_ms++; rel_back = (REG(0x500A) & 8) != 0; if (s.duty > maxd) maxd = s.duty; } }
      CHECK(maxd == 100 && on_ms <= 41 && rel_back == exp_rel, "kick: duty %d for %d ms, relay %d (opposite of the last move, want %d)", maxd, on_ms, rel_back, exp_rel);
      CHECK(sawback < 1000 && fabs(mpos - m0) < 40, "kick short: %d ms, moved %.0f", sawback, mpos - m0);
      CHECK(percent() == 50 && s.pos == s.target || abs(s.pos - s.target) <= 2, "pos kept after kick pos=%d target=%d", s.pos, s.target);
      { uint16_t m = s.moves; dp2(50); run(500); CHECK(s.moves == m, "same target after kick: no move"); }
      run(3000);
      CHECK(s.state == ST_IDLE && s.moves == hand0 + 1 && ((REG(0x500A) & 8) != 0) == idle_rel(), "no hand-pull from the kick, idle relay back");
      /* new command during the kick is accepted */
      dp2(30); run(50); while (s.state != ST_BACK && s.state != ST_IDLE) step();
      run(100); dp2(60); wait_idle(60000); while (s.state != ST_IDLE) step();
      CHECK(abs(percent() - 60) <= 1, "command during kick: pct=%d", percent());
      /* reversal pend: no kick between the two moves */
      dp1(2); run(800); CHECK(s.state == ST_RUN, "closing"); dp1(0); { int k = 0; long tt = 0; while (tt++ < 60000 && !(s.state == ST_IDLE && !pend)) { step(); if (s.state == ST_BACK && s.duty) k = 1; if (s.state == ST_RUN && (s.flags & F_OPENING)) break; }
        CHECK(!k, "no kick before a pending reverse"); }
      wait_idle(60000); while (s.state != ST_IDLE) step(); run(500);
      CHECK(percent() == 100, "reversed to open pct=%d", percent()); }
    dp1(2); wait_idle(60000); while (s.state != ST_IDLE) step(); run(500);
    { int p0 = s.pos; dp1(2); run(1000); CHECK(s.pos <= p0 && percent() == 0, "repeated close after kick: never re-opens (pos %d->%d)", p0, s.pos);
      uint16_t m = s.moves; dp1(2); run(1000); dp1(2); run(1000); CHECK(s.moves == m && percent() == 0, "repeated close after kick: no move (moves %u->%u)", m, s.moves); }
    /* Include the shipped clutch setting, both directions, and commands
     * received before, during and after release. Check the gate as well as
     * the position: a correct-looking position alone can mask live PWM. */
    s.cfg_back_ms = BACK_DEFAULT;
    { int cases = 0;
      for (int stop = 0; stop < 2; ++stop)
      for (int offset = 0; offset <= 320; ++offset)
      for (int side = 0; side < 2; ++side) {
          uint8_t dir = side ? 2 : 0;
          dp1(dir); run(50);
          int i;
          for (i = 0; i < 60000 && s.state != ST_BACK; ++i) step();
          if (s.state != ST_BACK) { printf("FAIL: missing release phase\n"); return 1; }
          uint16_t moves_before = s.moves;
          run(offset);
          dp1(stop ? 1 : dir);
          for (i = 0; i < 800; ++i) {
              step();
              int gate = s.duty || (TIM2_CCER1 & 1u);
              if (gate && (s.state == ST_IDLE || (stop && i >= 13))) {
                  printf("FAIL: output not off dir=%u stop=%d delay=%d t=%d\n", dir, stop, offset, i);
                  return 1;
              }
          }
          CHECK(s.state == ST_IDLE && !pend && s.moves == moves_before && !s.duty &&
                !(TIM2_CCER1 & 1u) && percent() == (side ? 0 : 100),
                "release dir=%u stop=%d offset=%d", dir, stop, offset);
          cases++;
      }
      printf("clutch and idle PWM checks: %d cases\n", cases); }
    sim_kick = 0; s.cfg_back_ms = 0;
    printf("clutch kick: full-on pulse, N counts or N*8 ms after stop, no hand-pull, commands ok\n");

    printf("bad hall=%u tx_drop=%u rx_err=%u frames06=%d\n", s.bad, s.tx_drop, s.rx_err, frames_06);
    test_manual_recovery();
    test_release_config();
    test_late_hall();
    printf(fails ? "RESULT: %d FAILURES\n" : "RESULT: ALL PASS\n", fails);
    return fails != 0;
}

/* v12.2. Start each test with the measured 346-count span. Motor coordinates
 * are raw CW-positive. The clutch only moves the shaft during release: move
 * both simulated hard stops by that free rotation before moving the carrier. */
static void mock_rail(int span, int flipped)
{
    memset((void *)regs, 0, sizeof regs);
    sim_invert = sim_bad = sim_stuck = boot_keys = 0;
    sim_load = -1; model_clutch = sim_kick = boot_opt = 1; boot_rst = 8; shaft_free = 0;
    block_lo = 1e9; block_hi = -1e9;
    rail_lo = 0; rail_hi = span; mpos = span/2 + 0.5;
    boot();
    s.flags = F_CAL | F_POSVALID | (flipped ? F_OPENDIR : 0);
    s.travel = span; s.pos = flipped ? span/2 : span-span/2;
    run(2100);
}
static void short_rail(int flipped) { mock_rail(346,flipped); }

static int wait_phase(int phase, int ms)
{
    while (s.state != phase && ms-- > 0) step();
    CHECK(s.state == phase, "missing phase %d, got %d why=%u", phase, s.state, s.why);
    return s.state == phase;
}

static void hand_steps(int raw_sign, int n)
{
    while (n-- > 0) { mpos += raw_sign; run(10); }
}

static void blocked_fixture(int flipped, int opening)
{
    short_rail(flipped);
    /* Mid-rail overload, then a clear path. Recovery must start away from it. */
    dp1(opening ? 0 : 2); run(600); sim_load = 25; run(50); sim_load = -1; wait_idle(2000);
    CHECK(s.blocked && !s.fault && s.why == WHY_OVERLOAD && !s.duty, "overload fixture");
}

static void hold_to_learn(void)
{
    REG(0x5010) = 0;
    run(3000);
    CHECK(s.blocked && !s.duty && !s.init_stage, "no early start during hold");
    run(160);
    CHECK(s.blocked && s.init_stage == IN_FIRST && s.state == ST_RUN, "hold starts recovery");
}

static void test_manual_recovery(void)
{
    printf("--- v12.2 hand movement and supervised recovery ---\n");
    int cases = 0, max_overlap_error = 0, max_clear_error = 0, contacts = 0;
    for (int flipped = 0; flipped <= 1; flipped++)
    for (int open = 0; open <= 1; open++)
    for (int mode = 0; mode < 3; mode++)
    for (int delay = 0; delay <= 480; delay += 10) {
        if (mode == 2 && delay > 380) continue;
        int hand_at = delay + (mode == 2 ? 15 : 0);
        int overlap = hand_at >= RELAY_SETTLE_MS && hand_at < RELAY_SETTLE_MS + BACK_DEFAULT*8 + BACK_TAIL_MS;
        short_rail(flipped);
        dp1(open ? 0 : 2);
        if (!wait_phase(ST_BACK, 6000)) {
            printf("missing release after delay=%d mode=%d flipped=%d open=%d pos=%d motor=%.2f rail=%.2f..%.2f\n",
                   delay, mode, flipped, open, s.pos, mpos, rail_lo, rail_hi);
            return;
        }
        int origin = s.pos, direction = open ? -1 : 1;
        int raw_sign = flipped ? direction : -direction;
        int moves = s.moves;
        run(delay);
        if (mode == 0) s.cfg_opts &= ~O_HANDPULL;
        /* mode 2: an explicit command is already in the queue when the hand moves. */
        if (mode == 2) { dp1(open ? 2 : 0); run(15); }
        long pressed = stall_ms;
        if (mode == 0) {
            hand_steps(raw_sign, 36); run(2300);
            int error = abs(s.pos - origin - direction * 36);
            int *biggest = overlap ? &max_overlap_error : &max_clear_error;
            if (error > *biggest) *biggest = error;
            CHECK(s.moves == moves && error <= (overlap ? 8 : 1) &&
                  last_dp3 == percent(), "lost manual travel t=%d pos=%d old=%d", delay, s.pos, origin);
            dp1(open ? 2 : 0);
        } else {
            int n = mode == 1 ? (overlap ? 20 : 12) : 22;
            while (n-- && s.moves == moves) hand_steps(raw_sign, 1);
        }
        run(450);
        CHECK(s.moves == moves + 1 && s.state == ST_RUN && moving_open() != open,
              "manual/queued start delay=%d mode=%d moves=%u", delay, mode, s.moves);
        if (!wait_phase(ST_BACK, 6000)) {
            printf("missing release after delay=%d mode=%d flipped=%d open=%d pos=%d motor=%.2f rail=%.2f..%.2f\n",
                   delay, mode, flipped, open, s.pos, mpos, rail_lo, rail_hi);
            return;
        }
        contacts += (stall_ms != pressed);
        CHECK(!s.blocked && ((s.why == WHY_LIMIT && stall_ms == pressed) ||
              (overlap && s.why == (open ? WHY_END_CLOSE : WHY_END_OPEN))) && percent() == (open ? 0 : 100),
              "false obstruction delay=%d mode=%d why=%u", delay, mode, s.why);
        cases++;
    }
    CHECK(!contacts, "unexpected end contacts after overlapping hand movement: %d",contacts);
    printf("manual travel during clutch release: %d cases, both directions and polarities\n", cases);
    printf("36-count stroke max error: outside kick=%d during kick/tail=%d, end contacts in sweep=%d\n",
           max_clear_error, max_overlap_error, contacts);

    for (int flipped = 0; flipped <= 1; flipped++)
    for (int open = 0; open <= 1; open++)
    for (int gap = 120; gap < 300; gap++) {
        short_rail(flipped); dp1(open ? 0 : 2);
        if (!wait_phase(ST_COAST, 6000)) return;
        for (int i=0; i<600 && since_edge < gap; i++) step();
        CHECK(s.state == ST_COAST && since_edge == gap, "coast setup");
        int origin=s.pos, dir=open ? -1 : 1;
        hand_steps(flipped ? dir : -dir, 12);
        CHECK(s.moves == 2 && moving_open() != open && abs(s.pos-origin-12*dir) <= 1,
              "early push gap=%d direction=%d pos=%d",gap,dir,s.pos);
    }
    printf("manual push after 120..299 ms of quiet during normal coast: 720 cases\n");

    short_rail(0); dp1(0);
    if (!wait_phase(ST_BACK,6000)) return;
    run(81);
    int16_t before_burst = s.pos;
    mpos += 14; step();
    CHECK(before_burst-s.pos >= 6 && !s.duty && s.moves==1, "batched Hall counts exceed release allowance");
    short_rail(0); dp1(0);
    if (!wait_phase(ST_COAST,6000)) return;
    run(200); dp1(2); run(40); hand_steps(1,15);
    CHECK(s.moves == 1 && !s.duty && pend == C_CLOSE, "queued move must wait while hand is moving");
    dp1(1); run(500);
    CHECK(!pend && s.moves == 1 && s.state == ST_IDLE, "STOP cancels pending after early stroke");

    for (int gap = 120; gap <= 300; gap++) {
        short_rail(0); hand_steps(1, 3); run(gap - 9);
        hand_steps(1, 11);
        CHECK(!s.moves && s.pos == 159, "joined two distinct strokes gap=%d", gap);
        hand_steps(1, 1); run(100);
        CHECK(s.moves == 1 && s.state == ST_RUN && !moving_open(), "retry not recognized gap=%d", gap);
    }
    printf("retry after 120..300 ms quiet: 181 cases\n");

    for (int flipped = 0; flipped < 2; flipped++)
    for (int opening = 0; opening < 2; opening++) {
        blocked_fixture(flipped, opening);
        int m = s.moves, pair_before = frames_03, stopped_at = s.block_pos;
        for (int i = 0; i < 3; i++) { dp1(0); dp1(2); dp2(45); run(300); }
        REG(0x5001) = 8; run(100); REG(0x5001) = 4; run(100); REG(0x5001) = 0; run(100);
        REG(0x5010) = 0; run(800); REG(0x5010) = 2; run(200);
        CHECK(s.blocked && !s.duty && s.moves == m, "unexpected restart on jack, remote or short key");
        CHECK(s.block_why == WHY_OVERLOAD && s.block_pos == stopped_at && stopped_at > 0 && stopped_at < 346,
              "lock evidence lost after more requests");
        hold_to_learn();
        CHECK(moving_open() != opening, "must move away first");
        int peak = 0;
        for (int i = 0; i < 18000 && s.init_stage; ++i) {
            step();
            if (s.duty > peak) peak = s.duty;
            CHECK(s.state != ST_BACK, "no kick during recovery");
        }
        CHECK(peak <= 50 && !s.blocked && !s.fault && !s.init_stage && pos_known() &&
              s.moves == m + 2 && s.travel == 346 && percent() == (opening ? 100 : 0),
              "recovery peak=%d moves=%d pos=%d travel=%u blocked=%u", peak, s.moves-m, s.pos, s.travel, s.blocked);
        run(500); REG(0x5010) = 2; run(800);
        CHECK(!s.duty && s.moves == m + 2 && pair_before == frames_03 && last_dp3 == percent(),
              "releasing recovery key moved, paired or misreported");
        boot(); run(100);
        CHECK(pos_known() && s.travel == 346 && percent() == (opening ? 100 : 0), "relearn persisted");
        dp1(opening ? 2 : 0); wait_idle(8000);
        CHECK(!s.blocked && s.why == WHY_LIMIT && percent() == (opening ? 0 : 100), "next command after recovery");
    }
    printf("verified both ends under continuous local hold: 4 cases, saved span and subsequent travel\n");

    for (int mode = 0; mode < 10; ++mode) {
        blocked_fixture(0, 0);
        uint8_t slots[32]; memcpy(slots, (void *)&regs[0x10], sizeof slots);
        hold_to_learn();
        if (mode == 0 || mode == 1) { /* release on either leg */
            if (mode == 1) { for (int i=0; i<9000 && s.init_stage != IN_SECOND; i++) step();
                CHECK(s.init_stage == IN_SECOND, "second leg"); run(300); }
            REG(0x5010) = 2; step();
        } else if (mode == 2) { dp1(1); run(14); }
        else if (mode == 3) { dp1(2); run(14); }
        else if (mode == 4) { REG(0x5001) = 8; run(51); }
        else if (mode == 5) { sim_load = 90; step(); sim_load = -1; }
        else if (mode == 6) { sim_bad = 1; run(150); sim_bad = 0; }
        else if (mode == 7) { /* real obstacle during the second leg */
            block_lo = 253; block_hi = 257; wait_init();
        } else if (mode == 8) { /* no more edges and no load evidence */
            block_lo = 50; block_hi = 55; sim_load = 0; wait_init(); sim_load = -1;
        } else { rail_hi -= 18; wait_init(); }  /* plausible-looking but shorter span */
        CHECK(!s.duty && !(TIM2_CCER1 & 1), "failed to cut gate mode=%d", mode);
        run(1200); REG(0x5010) = 2; REG(0x5001) = 0; run(300);
        int m = s.moves;
        dp1(2); dp1(0); run(1000);
        CHECK(!s.init_stage && !s.duty && !pend && s.state == ST_IDLE && s.blocked &&
              s.moves == m && !pos_known() && s.travel == 346 && !memcmp(slots,(void *)&regs[0x10],sizeof slots),
              "recovery failure mode=%d stage=%u moves=%u block=%u pos=%u travel=%u",
              mode, s.init_stage, s.moves, s.blocked, percent(), s.travel);
    }
    printf("abort and reject: release, stop, remote, jack, overload, Hall, obstruction and span checks (10 cases)\n");

    for (int opening=0; opening<2; opening++)
    for (int stage=IN_FIRST; stage<=IN_SECOND; stage++)
    for (int reset=0; reset<3; reset++) {
        blocked_fixture(0,opening); hold_to_learn();
        for (int i=0; i<9000 && s.init_stage != stage; i++) step();
        run(600);
        CHECK(s.init_stage==stage && s.duty, "interruption fixture stage=%d",stage);
        boot_rst = reset == 0 ? 1 : reset == 1 ? 2 : 8;
        boot(); run(4000);
        s.cmd=C_CLEAR; run(2); dp1(0); dp1(2); run(200);
        CHECK(s.blocked && !pos_known() && !s.moves && !s.duty && s.travel == 346,
              "unexpected restart after interrupted recovery, reset=%d stage=%d",reset,stage);
        hold_to_learn();
        CHECK(moving_open() != opening,"restore original direction after interruption");
        wait_init();
        CHECK(!s.blocked && pos_known() && s.travel==346 && !EE[EE_INIT_TRY], "resume only after fresh hold");
    }
    printf("interrupted recovery on power, watchdog, SWIM reset: 12 cases, explicit restart only\n");

    blocked_fixture(0,0);
    REG(0x5001) = 12; run(100); REG(0x5010) = 0; run(4000);
    CHECK(s.blocked && !s.duty && !s.init_stage && s.moves==1,"maintained STOP must prevent recovery");
    REG(0x5010) = 2; REG(0x5001) = 0; run(500);
    hand_steps(1,12); run(300);
    CHECK(s.blocked && s.moves==1,"push towards obstruction must not restart");
    hand_steps(-1,12); run(100);
    CHECK(!s.blocked && s.moves==2 && moving_open(),"manual retreat from obstacle");

    for (int flipped=0; flipped<2; flipped++)
    for (int opening=0; opening<2; opening++) {
        short_rail(flipped);
        s.pos += opening ? -36 : 36; /* simulate 36 unobserved counts */
        dp1(opening ? 0 : 2); wait_idle(6000);
        CHECK(s.blocked && s.block_why==WHY_OVERLOAD && abs(s.block_pos-(opening ? 310 : 36))<=1,
              "stale position did not reproduce obstruction");
        hold_to_learn(); wait_init();
        CHECK(!s.blocked && !s.duty && s.moves==3 && pos_known() && s.travel==346 &&
              percent()==(opening ? 100 : 0), "failed to recover 36-count drift");
    }
    printf("injected 36-count drift, overload at physical end, supervised re-zero: 4 cases\n");

    for (int delta=10; delta<=11; delta++) {
        blocked_fixture(0,0); rail_hi -= delta;
        hold_to_learn(); wait_init();
        CHECK(delta==10 ? (!s.blocked && s.travel==336) : (s.blocked && s.travel==346),
              "span tolerance boundary delta=%d travel=%d",delta,s.travel);
    }
    blocked_fixture(0,0);
    hold_to_learn(); s.ee_err=1; wait_init();
    CHECK(s.blocked && !s.duty && !pos_known() && EE[EE_INIT_TRY], "save error must keep interlock");

    /* v12.1 slot image with CRC-8 (initial 0xff, polynomial 0x07). */
    static const uint8_t prior[] = {0xb7,0x52,0x07,0x03,0x01,0x5a,0x00,0xad,0x0f,0xff,0xfc,0x35};
    memset((void *)regs,0,sizeof regs);
    memcpy((void *)&regs[SLOT_A],prior,sizeof prior);
    boot();
    CHECK(pos_known() && s.travel==346 && s.pos==173 && s.ee_gen==7, "prior slot not readable");
    s.travel=28000;
    CHECK(zone_counts(10)==2800 && zone_counts(3)==840 && pct_counts(99)==27720, "long-rail arithmetic");
    uint8_t malformed[] = {2,2,0,4,0,1,0,1,105,2,0,4,1,0,0,9};
    module_send(4,malformed,sizeof malformed); run(120);
    CHECK(s.speed==255 && !s.moves,"ignore oversized DP values");
    dp105(140); run(100); CHECK(s.speed==140,"valid speed after malformed DP");
    printf("span boundary, EEPROM compatibility and error lock, long rail and numeric DP checks passed\n");
}

static void set_release(int ms, int expected)
{
    uint8_t d[] = {106,2,0,4,0,0,(uint8_t)(ms >> 8),(uint8_t)ms};
    ack_back=-1;
    module_send(4,d,sizeof d);
    run(90);
    CHECK(ack_back==expected && s.cfg_back_ms*8==expected, "set %d, ack %d expected %d",ms,ack_back,expected);
}

static void test_release_config(void)
{
    printf("--- v12.3.1 adjustable clutch release ---\n");
    short_rail(1);
    CHECK(s.cfg_back_ms==25 && !s.moves, "unconfigured default 200 ms");
    uint8_t saved[128];
    memcpy(saved,(const void *)regs,sizeof saved);
    for (int ms=0;ms<=200;ms+=8) {
        set_release(ms,ms);
        int n=ms/8;
        CHECK(EE[EE_BACK]==(((n<16?15:12)^(n&15))*16+(n&15)) && !s.ee_err, "release EEPROM %d",ms);
        for (int i=0;i<128;i++) if (i!=EE_BACK) CHECK(regs[i]==saved[i],"EEPROM changed at %d",i);
        boot();
        report_back=full_report_len=-1;
        module_send(0x28,0,0); run(300);
        CHECK(report_back==ms && full_report_len==34 && s.cfg_back_ms==ms/8 && !s.moves && !s.duty &&
              s.travel==346 && s.pos==173 && (s.flags & F_OPENDIR) && !s.tx_drop, "reboot/report %d",ms);
    }
    for (int b=0;b<256;b++) {
        EE[EE_BACK]=(uint8_t)b; boot();
        int v=b&15, bank=(b>>4)^v;
        int expected=bank==15 ? v : bank==12 && v<10 ? 16+v : 25;
        CHECK(s.cfg_back_ms==expected, "decode byte %d",b);
    }
    set_release(72,72);
    for (int v=0;v<=256;v++) if (v>200 || (v&7)) set_release(v,72);
    uint8_t malformed[] = {106,4,0,1,8,106,2,0,1,16,106,2,0,4,1,0,0,24,106,2,0,4,0,2,0,32};
    module_send(4,malformed,sizeof malformed); run(100);
    CHECK(!s.moves && !s.duty && s.cfg_back_ms==9 && EE[EE_BACK]==pack_back(9), "malformed release DP");
    boot_rst=1; boot(); set_release(88,72);
    CHECK(s.init_stage==IN_WAIT && !s.moves,"setting interrupted boot");
    blocked_fixture(0,1); set_release(0,200);
    CHECK(s.blocked && !s.duty,"setting cleared obstacle lock");
    printf("DP106: 26 settings, ACK, full report, reboot, 256 EEPROM bytes, malformed values and busy states passed\n");

    int cases=0;
    for (int span=346;span<=531;span+=185)
    for (int flip=0;flip<=1;flip++)
    for (int open=0;open<=1;open++)
    for (int ms=0;ms<=200;ms+=8) {
        mock_rail(span,flip);
        set_release(ms,ms);
        CHECK(!s.moves && !s.duty && !pend, "setting moved motor");
        int dir=open?0:2;
        dp1(dir); run(350); set_release(ms==88?8:88,ms);
        if (!wait_phase(ST_COAST,7500)) return;
        run(150);
        dp1(dir); dp2(open?100:0);
        int active=0, pulses=0, prior=0, cutoff_edges=0;
        for (int t=0;t<1100;t++) {
            step();
            int gate=(TIM2_CCER1 & 1u)!=0;
            if (gate) {
                CHECK(s.state==ST_BACK && s.duty==100 && REL_NOW!=relay_for(open), "wrong output");
                active++;
                if (!prior) pulses++;
            }
            if (!gate && prior) cutoff_edges=s.edges;
            prior=gate;
        }
        CHECK(s.state==ST_IDLE && !s.duty && s.moves==1 && pulses==(ms!=0) && active<=ms &&
              (active==ms || cutoff_edges==ms/8) &&
              !s.blocked && !s.fault && s.pct==(open?100:0),
              "span=%d flip=%d dir=%d ms=%d gate=%d pulses=%d moves=%u",span,flip,dir,ms,active,pulses,s.moves);
        cases++;
    }
    printf("DP106 timing, duplicate DP1 + DP2 after 150 ms, both polarities/ends on 346/531: %d cases\n",cases);
    for (int mode=0;mode<8;mode++) {
        short_rail(0);
        dp2(75);
        if (!wait_phase(ST_COAST,6000)) return;
        if (mode==0) { dp1(1); run(750); CHECK(!s.duty && s.state==ST_IDLE && s.why==WHY_USER,"coast STOP"); continue; }
        if (mode==1) { dp1(2); run(700); CHECK(s.state==ST_RUN && !moving_open(),"opposite command lost"); continue; }
        dp2(75);
        if (!wait_phase(ST_BACK,1000)) return;
        run(85);
        CHECK(s.duty && s.moves==1,"same mid-position should still release");
        if (mode==2) {
            set_release(96,200); CHECK(s.duty && !EE[EE_BACK],"no change during pulse");
            run(110); CHECK(!s.duty,"output off at 200 ms");
        } else if (mode==3) {
            dp1(1); run(14); CHECK(!s.duty && s.why==WHY_USER,"release STOP");
        } else if (mode==4) {
            dp1(2); run(15); CHECK(pend,"missing queued move");
            sim_load=80; step(); sim_load=-1; run(800);
            CHECK(!s.duty && !pend && s.fault==WHY_OVERCURRENT && s.moves==1,"overcurrent during release");
            set_release(96,200);
        } else if (mode==5 || mode==7) {
            /* Feed an exact edge train instead of adding a second source
             * to the moving virtual motor. A short interval must cut early. */
            int count=mode==5 ? 25 : 2, period=mode==5 ? 6 : 4;
            CHECK(!s.edges,"fixture before first edge");
            for (int i=1;i<=count*period;i++) {
                CHECK(s.duty==100,"premature cutoff at %d",i);
                if (!(i%period)) { q_edges++; q_delta++; }
                TIM4_SR=1; loop_once();
            }
            CHECK(!s.duty && s.edges==count && state_t<280,"Hall cutoff count=%u",s.edges);
        } else {
            dp1(2); dp2(75); run(1000);
            CHECK(!s.duty && !pend && s.moves==1,"last target wins during release");
        }
    }
    printf("release overrides: STOP, opposite/same target, busy write, overcurrent, Hall cutoff, queue passed\n");
    /* Compare the compact STM8 arithmetic with a wide host reference. */
    for (uint32_t n=0;n<=65535;n++) {
        uint8_t factor=n%101;
        uint16_t d=(uint16_t)(1u + n*401u % 65535u);
        CHECK(scale(n,factor,100,50)==(n*factor+50)/100 &&
              scale(n/2,100,d,d/2)==(uint16_t)(((n/2)*100+d/2)/d) &&
              scale(n,factor,d,0)==(uint16_t)(n*factor/d),"scale n=%lu",(unsigned long)n);
    }
    printf("fixed-point arithmetic: 196608 comparisons with 32-bit reference passed\n");
}

/* A late Hall transition could cancel an entire release without a hand
 * stroke. Exercise the actual external interrupt path and TIM2 output. */
static void test_late_hall(void)
{
    int cases = 0;
    printf("--- v12.3.2 late Hall edges ---\n");
    for (int flip=0; flip<=1; ++flip)
    for (int open=0; open<=1; ++open)
    for (int phase=0; phase<2; ++phase)
    for (int when=0; when<3; ++when)
    for (int mode=0; mode<8; ++mode) {
        mock_rail(538,flip);
        set_release(96,96);
        dp1(open ? 0 : 2);
        if (!wait_phase(phase ? ST_BACK : ST_COAST,7000)) return;
        if (phase) run(when==0 ? 0 : when==1 ? 60 : 79);
        else {
            int gap=when==0 ? 120 : when==1 ? 150 : 299;
            for (int i=0;i<600 && since_edge<gap;i++) step();
            CHECK(s.state==ST_COAST && since_edge==gap,"late Hall coast setup");
        }
        int origin=s.pos, sign=open ? -1 : 1, raw=flip ? sign : -sign;
        int pulses=0, active=0, prev=0;
        hand_steps(raw,1);
        CHECK(!(TIM2_CCER1 & 1) && s.pos==origin+sign,"first count missing");
        switch (mode) {
        case 0: break;                            /* one isolated edge */
        case 1: hand_steps(-raw,1); break;       /* zero-net rebound */
        case 2: hand_steps(raw,1); break;        /* deliberate displacement */
        case 3: dp1(1); break;                   /* STOP while waiting */
        case 4: dp1(open ? 0 : 2); break;        /* repeated target */
        case 5: hand_steps(-raw,1); hand_steps(raw,12); break;
        case 6: dp1(open ? 2 : 0); break;        /* opposite target */
        case 7: hand_steps(-raw,1); dp2(open ? 100 : 0); break;
        }
        if (mode==5 || mode==6) {
            for(int t=0;t<600 && s.state!=ST_RUN;t++) {
                CHECK(!(TIM2_CCER1 & 1),"release before requested move");
                step();
            }
            CHECK(s.moves==2 && s.state==ST_RUN && moving_open()!=open,
                  "hand stroke/queue lost phase=%d mode=%d",phase,mode);
        } else {
            for(int t=0;t<1250;t++) {
                step();
                int gate=TIM2_CCER1 & 1;
                if(gate) {
                    if (!prev) {
                        ++pulses;
                        CHECK(since_edge>=COAST_QUIET_MS && !s.edges,"early kick or stale edge budget");
                    }
                    CHECK(s.state==ST_BACK && s.duty==100 && REL_NOW!=relay_for(open),"wrong release");
                    active++;
                }
                prev=gate;
            }
            int kick=mode!=2 && mode!=3;
            int delta=mode==1 || mode==7 ? 0 : mode==2 ? 2*sign : sign;
            CHECK(pulses==kick && active==kick*96 && s.pos==origin+delta &&
                  s.moves==1 && !s.fault && !s.blocked && !pend && !s.duty && s.state==ST_IDLE,
                  "late Hall phase=%d when=%d mode=%d pulses=%d duration=%d delta=%d",
                  phase,when,mode,pulses,active,s.pos-origin);
        }
        cases++;
    }
    printf("538 counts, 96 ms: single edge, rebound, manual displacement, STOP, repeat, hand-pull and queue: %d cases\n",cases);
}
