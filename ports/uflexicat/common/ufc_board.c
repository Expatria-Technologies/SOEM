#include "ufc_board.h"

#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/vreg.h"

#if LIB_PICO_STDIO_USB
#include "pico/stdio_usb.h"
#endif

void ufc_board_init(uint32_t wait_usb_ms)
{
    // 200 MHz is above the RP2350's 150 MHz rating: a small core voltage bump
    // for bring-up. Revisit when the overclock is qualified over temperature.
    vreg_set_voltage(VREG_VOLTAGE_1_15);
    sleep_ms(2);
    set_sys_clock_khz(UFC_SYS_CLOCK_KHZ, true);

    stdio_init_all();

#if LIB_PICO_STDIO_USB
    absolute_time_t until = make_timeout_time_ms(wait_usb_ms);
    while (!stdio_usb_connected() && absolute_time_diff_us(get_absolute_time(), until) > 0) {
        sleep_ms(10);
    }
#else
    (void)wait_usb_ms;
#endif
    printf("\nuFlexiCAT: sysclk %lu Hz\n", (unsigned long)clock_get_hz(clk_sys));
}

void ufc_board_rmii_config(rmii_ethernet_config_t *cfg, uint8_t refclk_phase, uint8_t rx_sample_delay)
{
    rmii_get_default_config(cfg);
    cfg->pio = pio0;
    cfg->sm_tx = 0;
    cfg->sm_rx = 1;
    cfg->sm_refclk = 2;
    cfg->pin_tx_base = UFC_PIN_RMII_TX_BASE;
    cfg->pin_rx_base = UFC_PIN_RMII_RX_BASE;
    cfg->pin_refclk = UFC_PIN_RMII_REFCLK;
    cfg->pin_reset = UFC_PIN_PHY_NRST;
    cfg->init_sys_clock = false;   // done in ufc_board_init()
    cfg->init_stdio = false;
    cfg->sys_clock_khz = UFC_SYS_CLOCK_KHZ;
    cfg->refclk_mode = RMII_REFCLK_PIO;
    cfg->refclk_phase = refclk_phase;
    cfg->rx_mode = RMII_RX_OVERSAMPLED;
    cfg->rx_sample_delay = rx_sample_delay;
    cfg->phy_reset_us = 1000;      // > 100 us of stable REF_CLK before nRST rises
    cfg->fast_io = true;           // 12 mA fast-slew REF_CLK, 8 mA fast TX pads
}

bool ufc_board_rmii_init(uint8_t refclk_phase, uint8_t rx_sample_delay)
{
    rmii_ethernet_config_t cfg;
    ufc_board_rmii_config(&cfg, refclk_phase, rx_sample_delay);
    if (!rmii_init_with_config(&cfg)) {
        printf("rmii: init failed (sysclk must be 200 MHz for PIO REF_CLK)\n");
        return false;
    }
    return true;
}

#include "pico/multicore.h"

#ifndef UFC_CORE1_STACK_BYTES
#define UFC_CORE1_STACK_BYTES 8192
#endif
static uint32_t ufc_core1_stack[UFC_CORE1_STACK_BYTES / sizeof(uint32_t)];

void ufc_launch_core1(void (*entry)(void))
{
    multicore_launch_core1_with_stack(entry, ufc_core1_stack, sizeof(ufc_core1_stack));
}
