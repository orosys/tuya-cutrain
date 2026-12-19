/* Build against a selected version with -I/path/to/firmware.
 * No hardware access. Keep the same stimulus for the old and new code. */
#define main all_firmware_tests
#include "test_host.c"
#undef main

static void fixture(int kick)
{
    memset((void *)regs, 0, sizeof regs);
    rail_lo = 0; rail_hi = 346; mpos = 260.5; sim_kick = kick;
    block_lo = 1e9; block_hi = -1e9; sim_load = -1; boot_rst = 8;
    boot();
    s.flags = F_CAL | F_POSVALID;
    s.pos = 86; s.travel = 346;
    run(2100);
}

static void push(int n)
{
    while (n--) { mpos += 1; run(10); }
}

int main(void)
{
    for (int auto_start=0; auto_start<=1; ++auto_start) {
        fixture(1);
        dp1(0); run(40);
        for (int i=0; i<10000 && s.state!=ST_BACK; ++i) step();
        if (s.state!=ST_BACK) return 2;
        int origin = s.pos, moves = s.moves;
        run(240);
        /* Account for free rotation inside the clutch before the hand push. */
        rail_hi = hall_q + origin; rail_lo = rail_hi - 346;
        if (!auto_start) s.cfg_opts &= (uint8_t)~O_HANDPULL;
        push(36); run(900);
        printf("handpull=%d initial=%d hand=-36 after_900ms=%d starts=%d\n",
               auto_start,origin,s.pos,s.moves-moves);
        dp1(2); wait_idle(9000);
        printf("close pos=%d blocked=%d why=%u peak=%u\n",s.pos,s.blocked,s.why,s.adc_max);
        moves = s.moves;
        dp1(0); run(350); dp1(2); run(350);
        printf("follow-up OPEN and CLOSE blocked=%d new_starts=%d\n",s.blocked,s.moves-moves);
    }
    fixture(0); push(3); run(170); push(15); run(200);
    printf("3 counts, short pause, 15 counts auto_start=%d\n",s.state==ST_RUN);
    return fails!=0;
}
