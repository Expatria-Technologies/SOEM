#include "ufc_ec.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "hardware/sync.h"
#include "pico/stdlib.h"

#include "PicoRawRMII_Driver.h"
#include "ufc_board.h"
#include "ufc_lbtest.h"
#include "ufc_param.h"
#include "ufc_shell.h"

// ---------------------------------------------------------------- state --

static ecx_contextt ctx;
static uint8_t IOmap[2048];
static ufc_cycle_stats_t stats;
// kp/ki/sync_offset are read live each cycle, so they are runtime params
static ufc_cycle_cfg_t cyc_cfg = {
    .cycle_ns = 250000,
    .sync_offset_ns = 0,
    .dc_lock = true,
    .recv_timeout_us = 125,
    .debug_gpio = -1,
    .kp = 0.01f,          // ec_sample's ec_sync gains
    .ki = 0.00002f,
};
static volatile bool stop_cycle;
static volatile bool cycling;
static volatile ufc_ec_state_t state = UFC_EC_DOWN;
static uint32_t state_cycles;
static uint32_t lb_seq;

// parameters (see ufc_ec_shell_init for ranges)
static uint32_t p_cycle_ns = 250000;
static int32_t p_sync0_shift_ns = 125000;
static bool p_dc = true;
static bool p_auto_op = true;
static uint32_t p_settle_cycles = 6000;
static int32_t p_debug_gpio = UFC_PIN_DEBUG;
static uint32_t p_rx_delay = UFC_RX_SAMPLE_DELAY;
static uint32_t p_refclk_phase = UFC_REFCLK_PHASE;

// ------------------------------------------------------ request channel --

static ufc_ec_req_t req_slot;
static volatile uint32_t req_posted, req_done;

bool ufc_ec_request(ufc_ec_req_t *r, uint32_t timeout_ms)
{
    if (state == UFC_EC_DOWN) {
        snprintf(r->msg, sizeof(r->msg), "EtherCAT core not up yet");
        r->result = -1;
        return false;
    }
    if (req_posted != req_done) {
        snprintf(r->msg, sizeof(r->msg), "previous request still running");
        r->result = -1;
        return false;
    }
    req_slot = *r;
    req_slot.msg[0] = '\0';
    __dmb();
    req_posted++;

    absolute_time_t until = make_timeout_time_ms(timeout_ms);
    while (req_done != req_posted) {
        if (absolute_time_diff_us(get_absolute_time(), until) <= 0) {
            snprintf(r->msg, sizeof(r->msg), "timed out (still running on core 1)");
            r->result = -1;
            return false;
        }
        sleep_us(100);
    }
    __dmb();
    *r = req_slot;
    return r->result >= 0;
}

ufc_ec_state_t ufc_ec_state(void) { return state; }
bool ufc_ec_is_cycling(void) { return cycling; }
ecx_contextt *ufc_ec_ctx(void) { return &ctx; }
ufc_cycle_stats_t *ufc_ec_stats(void) { return &stats; }
bool ufc_ec_dc_locked(void) { return cycling && cyc_cfg.dc_lock; }

const char *ufc_ec_state_name(ufc_ec_state_t s)
{
    static const char *n[] = {"DOWN", "IDLE", "PRE_OP", "SAFE_OP(settling)", "SAFE_OP",
                              "OP requested", "OP", "FAULT", "DRY"};
    return (unsigned)s < sizeof(n) / sizeof(n[0]) ? n[s] : "?";
}

// ------------------------------------------------------ core-1 handlers --

static bool in_op(void)
{
    return state == UFC_EC_OP || state == UFC_EC_OP_REQUESTED;
}

static void do_scan(ufc_ec_req_t *r)
{
    if (cycling) { snprintf(r->msg, sizeof(r->msg), "stop first"); r->result = -1; return; }
    ctx.manualstatechange = 1;   // SYNC0 must be set before PRE_OP -> SAFE_OP
    // ecx_config_init clears grouplist and creates a new mailbox-queue mutex
    // per group; hand the previous ones back to the OSAL pool first.
    for (int g = 0; g < EC_MAXGROUP; g++) {
        if (ctx.grouplist[g].mbxtxqueue.mbxmutex) {
            osal_mutex_destroy(ctx.grouplist[g].mbxtxqueue.mbxmutex);
            ctx.grouplist[g].mbxtxqueue.mbxmutex = NULL;
        }
    }
    int n = ecx_config_init(&ctx);
    r->result = n > 0 ? n : -1;
    state = n > 0 ? UFC_EC_PREOP : UFC_EC_IDLE;
    snprintf(r->msg, sizeof(r->msg), n > 0 ? "%d slaves in PRE_OP" : "no slaves (wkc %d)", n);
}

// "start dry": cycle a 16-byte LRW with no slaves. With a TX->RX jumper or
// PHY loopback every frame comes back with WKC 0, which exercises the whole
// SOEM cyclic path (datagram build, index stack, nicdrv, RMII, receive
// matching) and the cycle timer at the real rate. With a live but empty
// port, every cycle counts as no_frame.
static void do_start_dry(ufc_ec_req_t *r)
{
    if (state != UFC_EC_IDLE && state != UFC_EC_PREOP) {
        snprintf(r->msg, sizeof(r->msg), "stop first");
        r->result = -1;
        return;
    }
    ec_groupt *grp = &ctx.grouplist[0];
    ec_mbxqueuet q = grp->mbxtxqueue;   // keep its mutex (OSAL pool)
    memset(grp, 0, sizeof(*grp));
    grp->mbxtxqueue = q;
    memset(IOmap, 0, 16);
    grp->logstartaddr = 0x00010000;
    grp->Obytes = 8;
    grp->Ibytes = 8;
    grp->outputs = IOmap;
    grp->inputs = IOmap + 8;
    grp->nsegments = 1;
    grp->IOsegment[0] = 16;
    ctx.slavelist[0].hasdc = FALSE;
    stats.expected_wkc = 0;

    cyc_cfg.cycle_ns = p_cycle_ns;
    cyc_cfg.recv_timeout_us = p_cycle_ns / 2000u;
    cyc_cfg.debug_gpio = p_debug_gpio;
    cyc_cfg.dc_lock = false;

    state_cycles = 0;
    state = UFC_EC_DRY;
    stop_cycle = false;
    cycling = true;
    r->result = 0;
    snprintf(r->msg, sizeof(r->msg), "DRY: cycling a 16 B LRW every %lu ns, no slaves; 'stats', then 'stop'",
             (unsigned long)p_cycle_ns);
}

static void do_start(ufc_ec_req_t *r)
{
    if (r->a[0] == 1) { do_start_dry(r); return; }
    if (state != UFC_EC_PREOP) {
        snprintf(r->msg, sizeof(r->msg), "need PRE_OP (run scan first; after stop, scan again)");
        r->result = -1;
        return;
    }
    ecx_config_map_group(&ctx, IOmap, 0);
    ecx_configdc(&ctx);
    ec_groupt *grp = &ctx.grouplist[0];
    stats.expected_wkc = grp->outputsWKC * 2 + grp->inputsWKC;

    int dc_slaves = 0;
    for (int i = 1; i <= ctx.slavecount; i++) {
        if (ctx.slavelist[i].hasdc) {
            ecx_dcsync0(&ctx, (uint16)i, p_dc, p_cycle_ns, p_sync0_shift_ns);
            if (p_dc) dc_slaves++;
        }
    }

    ctx.slavelist[0].state = EC_STATE_SAFE_OP;
    ecx_writestate(&ctx, 0);
    ecx_statecheck(&ctx, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE);
    bool safe = ctx.slavelist[0].state == EC_STATE_SAFE_OP;

    cyc_cfg.cycle_ns = p_cycle_ns;
    cyc_cfg.recv_timeout_us = p_cycle_ns / 2000u;   // half a cycle
    cyc_cfg.debug_gpio = p_debug_gpio;
    cyc_cfg.dc_lock = dc_slaves > 0;

    state_cycles = 0;
    state = p_auto_op ? UFC_EC_SAFEOP_SETTLE : UFC_EC_SAFEOP;
    stop_cycle = false;
    cycling = true;   // core 1's loop enters ufc_cycle_run after this request
    r->result = stats.expected_wkc;
    snprintf(r->msg, sizeof(r->msg), "%s; %lu+%lu B IO, WKC %d, SYNC0 on %d slave(s)",
             safe ? "SAFE_OP" : "NOT all in SAFE_OP (cycling anyway, see slaves)",
             (unsigned long)ctx.slavelist[0].Obytes, (unsigned long)ctx.slavelist[0].Ibytes,
             stats.expected_wkc, dc_slaves);
}

static void do_stop(ufc_ec_req_t *r)
{
    ctx.slavelist[0].state = EC_STATE_INIT;
    ecx_writestate(&ctx, 0);
    stop_cycle = true;
    state = UFC_EC_IDLE;
    r->result = 0;
    snprintf(r->msg, sizeof(r->msg), "INIT requested, cycling stopped; scan to start again");
}

static void do_state(ufc_ec_req_t *r)
{
    if (!cycling) { snprintf(r->msg, sizeof(r->msg), "not cycling (start first)"); r->result = -1; return; }
    uint16 target = (uint16)r->a[0];
    ctx.slavelist[0].state = target;
    ecx_writestate(&ctx, 0);
    state_cycles = 0;
    state = target == EC_STATE_OPERATIONAL ? UFC_EC_OP_REQUESTED : UFC_EC_SAFEOP;
    r->result = 0;
    snprintf(r->msg, sizeof(r->msg), "%s requested", target == EC_STATE_OPERATIONAL ? "OP" : "SAFE_OP");
}

static void do_sdo(ufc_ec_req_t *r, bool write)
{
    if (in_op()) {
        snprintf(r->msg, sizeof(r->msg), "SDO refused in OP (go to safeop first)");
        r->result = -1;
        return;
    }
    if (state < UFC_EC_PREOP || r->a[0] < 1 || r->a[0] > ctx.slavecount) {
        snprintf(r->msg, sizeof(r->msg), "no such slave (scan first)");
        r->result = -1;
        return;
    }
    int size = r->a[3];
    if (size < 1 || size > (int)sizeof(r->data)) size = sizeof(r->data);
    int wkc;
    if (write) {
        wkc = ecx_SDOwrite(&ctx, (uint16)r->a[0], (uint16)r->a[1], (uint8)r->a[2], FALSE,
                           size, r->data, EC_TIMEOUTRXM);
    } else {
        wkc = ecx_SDOread(&ctx, (uint16)r->a[0], (uint16)r->a[1], (uint8)r->a[2], FALSE,
                          &size, r->data, EC_TIMEOUTRXM);
    }
    if (wkc > 0) {
        r->result = size;
        snprintf(r->msg, sizeof(r->msg), "ok");
    } else {
        r->result = -1;
        ec_errort err;
        if (ecx_poperror(&ctx, &err) && err.Etype == EC_ERR_TYPE_SDO_ERROR) {
            snprintf(r->msg, sizeof(r->msg), "abort %08" PRIx32 ": %s", (uint32_t)err.AbortCode,
                     ec_sdoerror2string(err.AbortCode));
        } else {
            snprintf(r->msg, sizeof(r->msg), "no response (wkc %d)", wkc);
        }
    }
}

static void service_request(void)
{
    if (req_done == req_posted) return;
    __dmb();
    ufc_ec_req_t *r = &req_slot;
    r->result = -1;
    switch (r->type) {
    case UFC_REQ_SCAN:       do_scan(r); break;
    case UFC_REQ_START:      do_start(r); break;
    case UFC_REQ_STOP:       do_stop(r); break;
    case UFC_REQ_STATE:      do_state(r); break;
    case UFC_REQ_READSTATE:
        r->result = ecx_readstate(&ctx);
        snprintf(r->msg, sizeof(r->msg), "ok");
        break;
    case UFC_REQ_SDO_READ:   do_sdo(r, false); break;
    case UFC_REQ_SDO_WRITE:  do_sdo(r, true); break;
    case UFC_REQ_REFCLK_PHASE:
        if (cycling) { snprintf(r->msg, sizeof(r->msg), "stop first"); break; }
        r->result = rmii_set_refclk_phase((uint8_t)r->a[0]) ? 0 : -1;
        snprintf(r->msg, sizeof(r->msg), r->result ? "PIO REF_CLK not in use" : "ok");
        break;
    case UFC_REQ_LBTEST: {
        if (cycling) { snprintf(r->msg, sizeof(r->msg), "stop first"); break; }
        ufc_lbtest_stats_t st = {0};
        ufc_lbtest_run((uint32_t)r->a[0], &lb_seq, &st);
        memcpy(r->data, &st, sizeof(st));
        r->result = (int32_t)st.ok;
        snprintf(r->msg, sizeof(r->msg), "ok");
        break;
    }
    default:
        snprintf(r->msg, sizeof(r->msg), "unknown request");
        break;
    }
    __dmb();
    req_done = req_posted;
}

// ----------------------------------------------------------- cyclic hooks --

static void pre_send(ecx_contextt *c, void *user)
{
    (void)c; (void)user;
    // Later: copy setpoints from the grblHAL SPI image into the outputs.
}

static void post_recv(ecx_contextt *c, int wkc, void *user)
{
    (void)c; (void)wkc; (void)user;
    // Later: copy feedback into the SPI image (the SPI transfer is the sync).
}

static void slack(ecx_contextt *c, void *user)
{
    (void)user;
    state_cycles++;

    switch (state) {
    case UFC_EC_SAFEOP_SETTLE:
        if (state_cycles >= p_settle_cycles) {
            c->slavelist[0].state = EC_STATE_OPERATIONAL;
            ecx_writestate(c, 0);
            state = UFC_EC_OP_REQUESTED;
            state_cycles = 0;
        }
        break;
    case UFC_EC_OP_REQUESTED:
    case UFC_EC_OP:
    case UFC_EC_SAFEOP:
    case UFC_EC_FAULT:
    case UFC_EC_DRY:
        // AL status at ~10 Hz at 4 kHz: a few datagrams, fits in the slack
        if ((state_cycles % 400u) == 0) {
            ecx_readstate(c);
            uint16 al = c->slavelist[0].state;
            if (state == UFC_EC_OP_REQUESTED && al == EC_STATE_OPERATIONAL) state = UFC_EC_OP;
            else if (state == UFC_EC_OP && al != EC_STATE_OPERATIONAL) state = UFC_EC_FAULT;
            else if (state == UFC_EC_OP_REQUESTED && state_cycles > 4u * 4000u) state = UFC_EC_FAULT;
        }
        break;
    default:
        break;
    }

    service_request();   // may set stop_cycle
}

static const ufc_cycle_hooks_t hooks = {
    .pre_send = pre_send,
    .post_recv = post_recv,
    .slack = slack,
};

void ufc_ec_core1_main(void)
{
    if (!ufc_board_rmii_init((uint8_t)p_refclk_phase, (uint8_t)p_rx_delay)) return;
    if (!ecx_init(&ctx, "rmii0")) {
        printf("ecx_init failed\n");
        return;
    }
    state = UFC_EC_IDLE;

    for (;;) {
        service_request();
        if (cycling) {
            ufc_cycle_run(&ctx, &cyc_cfg, &hooks, &stats, &stop_cycle);
            cycling = false;
        }
        tight_loop_contents();
    }
}

// -------------------------------------------------------------- params --

static bool apply_rx_delay(const ufc_param_t *p)
{
    (void)p;
    if (state == UFC_EC_DOWN) return true;   // used at init
    return rmii_set_rx_sample_delay((uint8_t)p_rx_delay);
}

static bool apply_refclk_phase(const ufc_param_t *p)
{
    (void)p;
    if (state == UFC_EC_DOWN) return true;
    ufc_ec_req_t r = { .type = UFC_REQ_REFCLK_PHASE, .a = { (int32_t)p_refclk_phase } };
    bool ok = ufc_ec_request(&r, 1000);
    if (!ok) printf("refclk: %s\n", r.msg);
    return ok;
}

static const ufc_param_t ec_params[] = {
    UFC_PARAM_U32("ec.cycle_ns", &p_cycle_ns, 62500, 10000000, UFC_PARAM_IDLE_ONLY, NULL,
                  "process-data cycle and SYNC0 period"),
    UFC_PARAM_I32("ec.sync0_shift_ns", &p_sync0_shift_ns, -1000000, 10000000, UFC_PARAM_IDLE_ONLY, NULL,
                  "SYNC0 shift after the DC cycle boundary"),
    UFC_PARAM_BOOL("ec.dc", &p_dc, UFC_PARAM_IDLE_ONLY, NULL,
                   "enable SYNC0 on DC slaves at start"),
    UFC_PARAM_BOOL("ec.auto_op", &p_auto_op, UFC_PARAM_ANYTIME, NULL,
                   "request OP after ec.settle_cycles in SAFE_OP"),
    UFC_PARAM_U32("ec.settle_cycles", &p_settle_cycles, 0, 400000, UFC_PARAM_ANYTIME, NULL,
                  "SAFE_OP cycles before auto OP (DC convergence)"),
    UFC_PARAM_I32("ec.sync_offset_ns", &cyc_cfg.sync_offset_ns, -1000000, 1000000, UFC_PARAM_ANYTIME, NULL,
                  "DC phase at which the frame passes the reference clock"),
    UFC_PARAM_FLOAT("ec.kp", &cyc_cfg.kp, 0, 1, UFC_PARAM_ANYTIME, NULL,
                    "DC follow loop proportional gain"),
    UFC_PARAM_FLOAT("ec.ki", &cyc_cfg.ki, 0, 0.01, UFC_PARAM_ANYTIME, NULL,
                    "DC follow loop integral gain"),
    UFC_PARAM_I32("ec.debug_gpio", &p_debug_gpio, -1, 29, UFC_PARAM_IDLE_ONLY, NULL,
                  "scope marker GPIO, -1 = off"),
    UFC_PARAM_U32("rmii.rx_delay", &p_rx_delay, 0, 31, UFC_PARAM_ANYTIME, apply_rx_delay,
                  "RX sample point after SFD, sysclk cycles (5 ns)"),
    UFC_PARAM_U32("rmii.refclk_phase", &p_refclk_phase, 0, 3, UFC_PARAM_IDLE_ONLY, apply_refclk_phase,
                  "REF_CLK phase vs TX data, 5 ns steps"),
};

// --------------------------------------------------------- shell commands --

static int run(ufc_ec_req_t *r, uint32_t timeout_ms)
{
    bool ok = ufc_ec_request(r, timeout_ms);
    printf("%s\n", r->msg);
    return ok ? 0 : UFC_SHELL_EFAIL;
}

static int cmd_scan(int argc, char **argv)
{
    ufc_ec_req_t r = { .type = UFC_REQ_SCAN };
    return run(&r, 10000);
}

static int cmd_start(int argc, char **argv)
{
    ufc_ec_req_t r = { .type = UFC_REQ_START };
    if (argc > 1) {
        if (strcmp(argv[1], "dry")) return UFC_SHELL_EUSAGE;
        r.a[0] = 1;
    }
    return run(&r, 15000);
}

static int cmd_stop(int argc, char **argv)
{
    ufc_ec_req_t r = { .type = UFC_REQ_STOP };
    return run(&r, 2000);
}

static int cmd_state(int argc, char **argv)
{
    if (argc != 2) return UFC_SHELL_EUSAGE;
    if (!strcmp(argv[1], "init")) return cmd_stop(argc, argv);
    ufc_ec_req_t r = { .type = UFC_REQ_STATE };
    if (!strcmp(argv[1], "op")) r.a[0] = EC_STATE_OPERATIONAL;
    else if (!strcmp(argv[1], "safeop")) r.a[0] = EC_STATE_SAFE_OP;
    else return UFC_SHELL_EUSAGE;
    return run(&r, 2000);
}

static int cmd_slaves(int argc, char **argv)
{
    if (!cycling && state >= UFC_EC_PREOP) {
        ufc_ec_req_t r = { .type = UFC_REQ_READSTATE };
        ufc_ec_request(&r, 2000);
    }
    printf("state %s, %d slave(s)\n", ufc_ec_state_name(state), ctx.slavecount);
    for (int i = 1; i <= ctx.slavecount; i++) {
        ec_slavet *s = &ctx.slavelist[i];
        printf("%2d %-24s man %08" PRIx32 " id %08" PRIx32 " rev %08" PRIx32
               " AL %02x/%04x dc %d delay %" PRId32 " ns  out %u in %u bits\n",
               i, s->name, s->eep_man, s->eep_id, s->eep_rev, s->state, s->ALstatuscode,
               s->hasdc, s->pdelay, s->Obits, s->Ibits);
        if (s->ALstatuscode) printf("     %s\n", ec_ALstatuscode2string(s->ALstatuscode));
    }
    return 0;
}

static int cmd_sdo(int argc, char **argv)
{
    // sdo r <slave> <index> <sub> [size]      sdo w <slave> <index> <sub> <size> <value>
    if (argc < 5) return UFC_SHELL_EUSAGE;
    bool write = argv[1][0] == 'w';
    if (!write && argv[1][0] != 'r') return UFC_SHELL_EUSAGE;
    uint32_t slave, idx, sub, size = 4;
    if (!ufc_parse_u32(argv[2], &slave) || !ufc_parse_u32(argv[3], &idx) || !ufc_parse_u32(argv[4], &sub))
        return UFC_SHELL_EUSAGE;
    if (argc > 5 && !ufc_parse_u32(argv[5], &size)) return UFC_SHELL_EUSAGE;
    if (size == 0 || size > 32 || (write && size > 4)) {
        printf("size: 1..4 for write, 1..32 for read\n");
        return UFC_SHELL_EFAIL;
    }
    if (cycling) printf("note: cycling, the SDO transfer stalls process data (overruns expected)\n");

    ufc_ec_req_t r = { .type = write ? UFC_REQ_SDO_WRITE : UFC_REQ_SDO_READ,
                       .a = { (int32_t)slave, (int32_t)idx, (int32_t)sub, (int32_t)size } };
    if (write) {
        if (argc != 7) return UFC_SHELL_EUSAGE;
        int32_t v;
        uint32_t uv;
        if (ufc_parse_i32(argv[6], &v)) uv = (uint32_t)v;
        else if (!ufc_parse_u32(argv[6], &uv)) return UFC_SHELL_EUSAGE;
        for (uint32_t i = 0; i < size; i++) r.data[i] = (uint8_t)(uv >> (8 * i));   // little endian
    }
    if (!ufc_ec_request(&r, 5000)) {
        printf("%s\n", r.msg);
        return UFC_SHELL_EFAIL;
    }
    if (write) {
        printf("ok\n");
    } else {
        int n = r.result;
        printf("%u bytes:", n);
        for (int i = 0; i < n; i++) printf(" %02x", r.data[i]);
        if (n <= 4) {
            uint32_t v = 0;
            for (int i = 0; i < n; i++) v |= (uint32_t)r.data[i] << (8 * i);
            printf("  = 0x%lx (%lu)", (unsigned long)v, (unsigned long)v);
        }
        printf("\n");
    }
    return 0;
}

static int cmd_stats(int argc, char **argv)
{
    if (argc > 1 && !strcmp(argv[1], "clear")) {
        stats.wkc_low = stats.no_frame = stats.overruns = 0;
        stats.window_reset = true;
        printf("cleared\n");
        return 0;
    }
    printf("state %s  cycling %d  timer %s\n", ufc_ec_state_name(state), cycling,
           ufc_cyc_timer_name());
    printf("cycles %" PRIu64 "  wkc %d/%d  wkc_low %lu  no_frame %lu  overruns %lu\n",
           stats.cycles, stats.last_wkc, stats.expected_wkc, (unsigned long)stats.wkc_low,
           (unsigned long)stats.no_frame, (unsigned long)stats.overruns);
    printf("window: late max %lu ns  ", (unsigned long)stats.late_max_ns);
    if (stats.rtt_min_ns <= stats.rtt_max_ns)
        printf("rtt %lu..%lu ns  ", (unsigned long)stats.rtt_min_ns, (unsigned long)stats.rtt_max_ns);
    else
        printf("rtt - (no frames back)  ");
    if (stats.dc_err_min_ns <= stats.dc_err_max_ns)
        printf("dc err %ld..%ld ns  toff %ld ns\n", (long)stats.dc_err_min_ns,
               (long)stats.dc_err_max_ns, (long)stats.toff_ns);
    else
        printf("dc err - (no DC samples)\n");
    rmii_stats_t rs;
    rmii_get_stats(&rs);
    printf("rmii: rx %lu ok %lu crc_bad %lu short %lu too_long %lu  tx %lu dropped %lu\n",
           (unsigned long)rs.rx_total, (unsigned long)rs.rx_crc_ok, (unsigned long)rs.rx_crc_bad,
           (unsigned long)rs.rx_short, (unsigned long)rs.rx_too_long, (unsigned long)rs.tx_total,
           (unsigned long)rs.tx_dropped);
    stats.window_reset = true;   // next "stats" shows the window since this one
    return 0;
}

static const ufc_shell_cmd_t ec_cmds[] = {
    { "scan",   "",                     "find slaves (-> PRE_OP)", cmd_scan },
    { "start",  "[dry]",                "map, DC/SYNC0, SAFE_OP, start cycling (auto OP if ec.auto_op); dry = no slaves, dummy LRW", cmd_start },
    { "stop",   "",                     "INIT and stop cycling", cmd_stop },
    { "state",  "<init|safeop|op>",     "request an AL state while cycling", cmd_state },
    { "slaves", "",                     "list slaves with AL state/status", cmd_slaves },
    { "sdo",    "r|w <slave> <index> <sub> [size] [value]", "CoE SDO read/write (refused in OP)", cmd_sdo },
    { "stats",  "[clear]",              "cycle counters, timing window, rmii counters", cmd_stats },
};

void ufc_ec_shell_init(void)
{
    UFC_SHELL_REGISTER_GROUP(ec_cmds, "ethercat");
    UFC_PARAM_REGISTER(ec_params);
}
