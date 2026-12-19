/*
 * DC-locked cyclic process-data engine for the uFlexiCAT coprocessor.
 *
 * Runs on a dedicated core (core 1) and spin-waits on the Cortex-M33 cycle
 * counter, so the send time has sysclk resolution (5 ns at 200 MHz) instead
 * of the 1 us system timer. Each cycle:
 *
 *   wait for cycle start
 *   hooks.pre_send()     <- later: copy setpoints from the grblHAL SPI image
 *   ecx_send_processdata()
 *   ecx_receive_processdata()
 *   hooks.post_recv()    <- later: copy feedback into the SPI image
 *   DC follow loop       (master period trimmed to track the reference clock)
 *   hooks.slack()        <- mailbox / state machine / SPI exchange; must end
 *                           before the next cycle start or it counts an overrun
 *
 * The DC loop is the PI scheme from SOEM's ec_sample (ec_sync), applied to
 * ctx->DCtime: it drives (DCtime - sync_offset_ns) mod cycle_ns to zero, so
 * the frame passes the reference clock at sync_offset_ns into each DC cycle.
 * SYNC0 then fires shift_ns into the cycle (ecx_dcsync0), after the frame.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "soem/soem.h"

typedef struct {
    void (*pre_send)(ecx_contextt *ctx, void *user);
    void (*post_recv)(ecx_contextt *ctx, int wkc, void *user);
    void (*slack)(ecx_contextt *ctx, void *user);
    void *user;
} ufc_cycle_hooks_t;

typedef struct {
    uint32_t cycle_ns;         // 250000 for 4 kHz
    int32_t  sync_offset_ns;   // DC phase at which the frame should pass the reference clock
    bool     dc_lock;          // follow the reference clock (needs a DC slave)
    uint32_t recv_timeout_us;  // process-data receive timeout (well under cycle_ns)
    int      debug_gpio;       // -1 = none
    float    kp;               // PI gains on the DC phase error (ns -> ns)
    float    ki;
} ufc_cycle_cfg_t;

typedef struct {
    // running totals
    volatile uint64_t cycles;
    volatile uint32_t wkc_low;        // wkc < expected (or <= 0)
    volatile uint32_t no_frame;       // wkc == EC_NOFRAME
    volatile uint32_t overruns;       // a cycle start was missed
    volatile int      last_wkc;
    volatile int      expected_wkc;
    // window values, reset by setting window_reset = true
    volatile bool     window_reset;
    volatile uint32_t late_max_ns;    // wake-up lateness vs. target
    volatile uint32_t rtt_min_ns, rtt_max_ns, rtt_last_ns;
    volatile int32_t  dc_err_ns;      // last DC phase error
    volatile int32_t  dc_err_min_ns, dc_err_max_ns;
    volatile int32_t  toff_ns;        // last period correction
    volatile int64_t  dc_time;        // last ctx->DCtime
} ufc_cycle_stats_t;

void ufc_cycle_default_cfg(ufc_cycle_cfg_t *cfg, uint32_t cycle_ns);

// Runs until *stop becomes true. Call on the core that owns the RMII IRQ.
void ufc_cycle_run(ecx_contextt *ctx, const ufc_cycle_cfg_t *cfg,
                   const ufc_cycle_hooks_t *hooks, ufc_cycle_stats_t *stats,
                   volatile bool *stop);

// sysclk-resolution monotonic counter for the calling core (DWT CYCCNT,
// extended to 64 bits; call at least every ~20 s to catch wraps).
uint64_t ufc_cyc_now(void);
uint32_t ufc_cyc_to_ns(uint64_t cyc);
// false if the DWT counter is not counting and the 1 us timer is used instead
bool ufc_cyc_is_dwt(void);
// "DWT", "1us fallback", or not probed yet (the cycle loop probes it on core 1)
const char *ufc_cyc_timer_name(void);
