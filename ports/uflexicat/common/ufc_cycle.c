#include "ufc_cycle.h"

#include <string.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/structs/m33.h"

static uint32_t cyc_per_us;   // sysclk MHz
static bool use_dwt;
static volatile bool cyc_checked;   // set once the cycle loop has probed DWT

// On Armv8-M the DWT cycle counter does not count in Secure state unless
// secure non-invasive debug is allowed. Stock RP2350 parts allow it, but a
// chip with debug locked in OTP would not, so check and fall back to the
// 1 MHz timer (send time then quantised to 1 us).
static void cyc_init(void)
{
    cyc_per_us = clock_get_hz(clk_sys) / 1000000u;
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_cyccnt = 0;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
    uint32_t a = m33_hw->dwt_cyccnt;
    busy_wait_us_32(10);
    uint32_t b = m33_hw->dwt_cyccnt;
    use_dwt = (b - a) > cyc_per_us * 5u;
    cyc_checked = true;
}

bool ufc_cyc_is_dwt(void)
{
    return use_dwt;
}

const char *ufc_cyc_timer_name(void)
{
    if (!cyc_checked) return "not probed yet (first 'start')";
    return use_dwt ? "DWT" : "1us fallback";
}

uint64_t __not_in_flash_func(ufc_cyc_now)(void)
{
    static uint32_t last;
    static uint64_t high;
    if (!use_dwt) {
        return time_us_64() * cyc_per_us;
    }
    uint32_t now = m33_hw->dwt_cyccnt;
    if (now < last) {
        high += 1ull << 32;
    }
    last = now;
    return high | now;
}

uint32_t ufc_cyc_to_ns(uint64_t cyc)
{
    return (uint32_t)((cyc * 1000u) / cyc_per_us);
}

static inline int64_t ns_to_cyc(int64_t ns)
{
    return (ns * (int64_t)cyc_per_us) / 1000;
}

void ufc_cycle_default_cfg(ufc_cycle_cfg_t *cfg, uint32_t cycle_ns)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->cycle_ns = cycle_ns;
    cfg->sync_offset_ns = 0;
    cfg->dc_lock = true;
    cfg->recv_timeout_us = cycle_ns / 2000u;   // half a cycle
    cfg->debug_gpio = -1;
    // ec_sample's gains, which assume one correction per cycle
    cfg->kp = 0.01f;
    cfg->ki = 0.00002f;
}

static void window_clear(ufc_cycle_stats_t *s)
{
    s->late_max_ns = 0;
    s->rtt_min_ns = UINT32_MAX;
    s->rtt_max_ns = 0;
    s->dc_err_min_ns = INT32_MAX;
    s->dc_err_max_ns = INT32_MIN;
    s->window_reset = false;
}

void __not_in_flash_func(ufc_cycle_run)(ecx_contextt *ctx, const ufc_cycle_cfg_t *cfg,
                                         const ufc_cycle_hooks_t *hooks, ufc_cycle_stats_t *stats,
                                         volatile bool *stop)
{
    cyc_init();
    window_clear(stats);

    if (cfg->debug_gpio >= 0) {
        gpio_init((uint)cfg->debug_gpio);
        gpio_set_dir((uint)cfg->debug_gpio, GPIO_OUT);
        gpio_put((uint)cfg->debug_gpio, 0);
    }

    const int64_t cycle_ns = cfg->cycle_ns;
    const int64_t period_cyc = ns_to_cyc(cycle_ns);
    const int64_t toff_limit_ns = cycle_ns / 10;
    float integral = 0.0f;
    int64_t toff_ns = 0;

    uint64_t target = ufc_cyc_now() + (uint64_t)period_cyc;

    while (!*stop) {
        // --- wait for cycle start ---
        uint64_t now;
        while ((int64_t)((now = ufc_cyc_now()) - target) < 0) {
            tight_loop_contents();
        }

        if (cfg->debug_gpio >= 0) gpio_put((uint)cfg->debug_gpio, 1);
        if (stats->window_reset) window_clear(stats);

        uint32_t late = ufc_cyc_to_ns(now - target);
        if (late > stats->late_max_ns) stats->late_max_ns = late;

        // --- exchange ---
        if (hooks && hooks->pre_send) hooks->pre_send(ctx, hooks->user);
        uint64_t t_tx = ufc_cyc_now();
        ecx_send_processdata(ctx);
        int wkc = ecx_receive_processdata(ctx, (int)cfg->recv_timeout_us);
        uint64_t t_rx = ufc_cyc_now();

        if (cfg->debug_gpio >= 0) gpio_put((uint)cfg->debug_gpio, 0);

        uint32_t rtt = ufc_cyc_to_ns(t_rx - t_tx);
        stats->rtt_last_ns = rtt;
        if (wkc != EC_NOFRAME) {
            if (rtt < stats->rtt_min_ns) stats->rtt_min_ns = rtt;
            if (rtt > stats->rtt_max_ns) stats->rtt_max_ns = rtt;
        }
        stats->last_wkc = wkc;
        if (wkc == EC_NOFRAME) {
            stats->no_frame++;
        } else if (wkc < stats->expected_wkc || (wkc <= 0 && stats->expected_wkc > 0)) {
            stats->wkc_low++;
        }

        if (hooks && hooks->post_recv) hooks->post_recv(ctx, wkc, hooks->user);

        // --- follow the DC reference clock ---
        if (cfg->dc_lock && ctx->slavelist[0].hasdc && wkc > 0) {
            int64_t delta = (ctx->DCtime - cfg->sync_offset_ns) % cycle_ns;
            if (delta > cycle_ns / 2) delta -= cycle_ns;
            if (delta < -cycle_ns / 2) delta += cycle_ns;
            float err = (float)(-delta);
            integral += err;
            toff_ns = (int64_t)(err * cfg->kp + integral * cfg->ki);
            if (toff_ns > toff_limit_ns) toff_ns = toff_limit_ns;
            if (toff_ns < -toff_limit_ns) toff_ns = -toff_limit_ns;

            stats->dc_time = ctx->DCtime;
            stats->dc_err_ns = (int32_t)delta;
            if (delta < stats->dc_err_min_ns) stats->dc_err_min_ns = (int32_t)delta;
            if (delta > stats->dc_err_max_ns) stats->dc_err_max_ns = (int32_t)delta;
            stats->toff_ns = (int32_t)toff_ns;
        }

        if (hooks && hooks->slack) hooks->slack(ctx, hooks->user);

        stats->cycles++;

        // --- next cycle start ---
        target += (uint64_t)(period_cyc + ns_to_cyc(toff_ns));
        now = ufc_cyc_now();
        if ((int64_t)(now - target) > 0) {
            // missed one or more starts: skip ahead, keep the phase
            while ((int64_t)(now - target) > 0) {
                target += (uint64_t)period_cyc;
                stats->overruns++;
            }
        }
    }
}
