/*
 * Bring-up stages 7 + 8: cyclic process data at 4 kHz with DC / SYNC0.
 *
 * Core 1 owns EtherCAT: RMII init (so the RX interrupt lands there), SOEM
 * configuration, then ufc_cycle_run() which spin-waits on the cycle counter
 * and trims its period to follow the DC reference clock. Core 0 only prints
 * statistics once a second.
 *
 * Sequence on core 1:
 *   ecx_config_init -> map (manual state change) -> ecx_configdc
 *   -> ecx_dcsync0 on every DC slave (cycle UFC_CYCLE_NS, shift UFC_SYNC0_SHIFT_NS)
 *   -> request SAFE_OP -> cycle in SAFE_OP for UFC_SAFEOP_SETTLE_CYCLES so the
 *   slaves' DC loops converge -> request OP -> keep cycling.
 *
 * Outputs stay all-zero, so a CiA 402 drive sees controlword 0 and stays
 * disabled. Drives that need 0x1C32/0x1C33 sync-mode SDOs will refuse
 * SAFE_OP or OP here; those writes belong in the drive profiles (later).
 *
 * Scope: SYNC0 on the slave vs. TX_EN (TP13) or UFC_PIN_DEBUG. The frame
 * should leave ~sync_offset after each DC cycle boundary and SYNC0 should
 * fire UFC_SYNC0_SHIFT_NS after it, locked with no drift.
 * Keys: 'o' = request OP again, 'i' = back to INIT, 'c' = clear counters.
 */
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "soem/soem.h"
#include "ufc_board.h"
#include "ufc_cycle.h"

#ifndef UFC_CYCLE_NS
#define UFC_CYCLE_NS             250000u   // 4 kHz
#endif
#ifndef UFC_SYNC0_SHIFT_NS
#define UFC_SYNC0_SHIFT_NS       125000    // half a cycle after the frame
#endif
#ifndef UFC_SAFEOP_SETTLE_CYCLES
#define UFC_SAFEOP_SETTLE_CYCLES 6000u     // 1.5 s at 4 kHz
#endif

static ecx_contextt ctx;
static uint8_t IOmap[2048];

static ufc_cycle_stats_t stats;
static volatile bool stop_cycle;

typedef enum { APP_INIT, APP_SAFEOP_SETTLE, APP_OP_REQUESTED, APP_OP, APP_FAULT, APP_GO_INIT } app_state_t;
static volatile app_state_t app_state = APP_INIT;
static volatile int cmd;            // key from core 0
static volatile uint16_t al_state;  // slavelist[0].state after the last read
static volatile uint32_t state_cycles;

// --- cyclic hooks (the grblHAL SPI image plugs in here later) ---

static void pre_send(ecx_contextt *c, void *user)
{
    (void)c; (void)user;
    // Later: copy target positions / controlwords from the SPI RX buffer
    // into c->slavelist[n].outputs.
}

static void post_recv(ecx_contextt *c, int wkc, void *user)
{
    (void)c; (void)wkc; (void)user;
    // Later: copy statuswords / actual positions into the SPI TX buffer and
    // start the SPI exchange with grblHAL.
}

// Runs in the slack after each exchange: slow state handling only.
static void slack(ecx_contextt *c, void *user)
{
    (void)user;
    state_cycles++;

    int k = cmd;
    if (k) {
        cmd = 0;
        if (k == 'o' && app_state != APP_OP) { app_state = APP_SAFEOP_SETTLE; state_cycles = UFC_SAFEOP_SETTLE_CYCLES; }
        if (k == 'i') app_state = APP_GO_INIT;
    }

    switch (app_state) {
    case APP_SAFEOP_SETTLE:
        if (state_cycles >= UFC_SAFEOP_SETTLE_CYCLES) {
            c->slavelist[0].state = EC_STATE_OPERATIONAL;
            ecx_writestate(c, 0);
            app_state = APP_OP_REQUESTED;
            state_cycles = 0;
        }
        break;
    case APP_OP_REQUESTED:
    case APP_OP:
        // a few datagrams; keep it to ~25 Hz so it stays inside the slack
        if ((state_cycles % 160u) == 0) {
            ecx_readstate(c);
            al_state = c->slavelist[0].state;
            if (app_state == APP_OP_REQUESTED && al_state == EC_STATE_OPERATIONAL) {
                app_state = APP_OP;
            } else if (app_state == APP_OP && al_state != EC_STATE_OPERATIONAL) {
                app_state = APP_FAULT;
            } else if (app_state == APP_OP_REQUESTED && state_cycles > 4u * 4000u) {
                app_state = APP_FAULT;   // no OP after ~4 s
            }
        }
        break;
    case APP_GO_INIT:
        c->slavelist[0].state = EC_STATE_INIT;
        ecx_writestate(c, 0);
        app_state = APP_INIT;
        break;
    default:
        break;
    }
}

static const ufc_cycle_hooks_t hooks = {
    .pre_send = pre_send,
    .post_recv = post_recv,
    .slack = slack,
    .user = NULL,
};

static void core1_main(void)
{
    if (!ufc_board_rmii_init(UFC_REFCLK_PHASE, UFC_RX_SAMPLE_DELAY)) return;
    sleep_ms(3000);   // auto-negotiation with the first slave

    if (!ecx_init(&ctx, "rmii0")) {
        printf("ecx_init failed\n");
        return;
    }
    int n = ecx_config_init(&ctx);
    if (n <= 0) {
        printf("No slaves found (wkc %d). Check link LEDs and cable.\n", n);
        return;
    }
    printf("%d slaves found\n", ctx.slavecount);

    ctx.manualstatechange = 1;   // set SYNC0 up before PRE_OP -> SAFE_OP
    ecx_config_map_group(&ctx, IOmap, 0);
    ecx_configdc(&ctx);

    ec_groupt *grp = &ctx.grouplist[0];
    stats.expected_wkc = grp->outputsWKC * 2 + grp->inputsWKC;
    printf("IOmap: %lu out + %lu in bytes, expected WKC %d\n",
           (unsigned long)ctx.slavelist[0].Obytes, (unsigned long)ctx.slavelist[0].Ibytes,
           stats.expected_wkc);

    int dc_slaves = 0;
    for (int i = 1; i <= ctx.slavecount; i++) {
        ec_slavet *s = &ctx.slavelist[i];
        printf("  %d: %-24s man %08" PRIx32 " id %08" PRIx32 " dc %d delay %" PRId32 " ns\n",
               i, s->name, s->eep_man, s->eep_id, s->hasdc, s->pdelay);
        if (s->hasdc) {
            ecx_dcsync0(&ctx, (uint16)i, TRUE, UFC_CYCLE_NS, UFC_SYNC0_SHIFT_NS);
            dc_slaves++;
        }
    }
    printf("SYNC0 on %d slave(s): cycle %u ns, shift %d ns\n", dc_slaves, UFC_CYCLE_NS, UFC_SYNC0_SHIFT_NS);

    ctx.slavelist[0].state = EC_STATE_SAFE_OP;
    ecx_writestate(&ctx, 0);
    ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE);
    if (ctx.slavelist[0].state != EC_STATE_SAFE_OP) {
        ecx_readstate(&ctx);
        for (int i = 1; i <= ctx.slavecount; i++) {
            if (ctx.slavelist[i].state != EC_STATE_SAFE_OP) {
                printf("  slave %d state %02x AL %04x: %s\n", i, ctx.slavelist[i].state,
                       ctx.slavelist[i].ALstatuscode, ec_ALstatuscode2string(ctx.slavelist[i].ALstatuscode));
            }
        }
        printf("Not all slaves in SAFE_OP; cycling anyway.\n");
    }

    ufc_cycle_cfg_t cfg;
    ufc_cycle_default_cfg(&cfg, UFC_CYCLE_NS);
    cfg.debug_gpio = UFC_PIN_DEBUG;
    cfg.dc_lock = dc_slaves > 0;

    state_cycles = 0;
    app_state = APP_SAFEOP_SETTLE;
    ufc_cycle_run(&ctx, &cfg, &hooks, &stats, &stop_cycle);
}

static const char *state_name(app_state_t s)
{
    switch (s) {
    case APP_INIT: return "INIT";
    case APP_SAFEOP_SETTLE: return "SAFEOP(settling)";
    case APP_OP_REQUESTED: return "OP requested";
    case APP_OP: return "OP";
    case APP_FAULT: return "FAULT";
    case APP_GO_INIT: return "->INIT";
    }
    return "?";
}

int main(void)
{
    ufc_board_init(5000);
    printf("uFlexiCAT DC/SYNC0 timing test: cycle %u ns, SYNC0 shift %d ns\n",
           UFC_CYCLE_NS, UFC_SYNC0_SHIFT_NS);

    multicore_launch_core1(core1_main);

    uint64_t last_cycles = 0;
    for (;;) {
        sleep_ms(1000);
        int c = getchar_timeout_us(0);
        if (c == 'c') {
            stats.wkc_low = stats.no_frame = stats.overruns = 0;
        } else if (c > 0) {
            cmd = c;
        }

        uint64_t cyc = stats.cycles;
        if (cyc == 0) continue;
        static bool told;
        if (!told) {
            told = true;
            printf("cycle timer: %s\n", ufc_cyc_is_dwt() ? "DWT CYCCNT (5 ns)" : "1 MHz TIMER fallback (DWT not counting)");
        }
        printf("[%s AL %02x] %" PRIu64 " cyc (%" PRIu64 "/s) wkc %d/%d low %lu noframe %lu overrun %lu | "
               "late max %lu ns | rtt %lu..%lu us | dc err %ld..%ld ns toff %ld ns\n",
               state_name(app_state), al_state, cyc, cyc - last_cycles,
               stats.last_wkc, stats.expected_wkc,
               (unsigned long)stats.wkc_low, (unsigned long)stats.no_frame, (unsigned long)stats.overruns,
               (unsigned long)stats.late_max_ns,
               (unsigned long)(stats.rtt_min_ns / 1000u), (unsigned long)(stats.rtt_max_ns / 1000u),
               (long)stats.dc_err_min_ns, (long)stats.dc_err_max_ns, (long)stats.toff_ns);
        last_cycles = cyc;
        stats.window_reset = true;
    }
}
