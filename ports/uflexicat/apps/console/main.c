/*
 * uFlexiCAT coprocessor firmware with a USB-CDC command shell.
 *
 * Core 0: USB shell and the I2C command channel to grblHAL. Core 1: EtherCAT
 * (ufc_ec_core1_main), which owns RMII and SOEM. Type "help".
 *
 * Typical session:
 *   phy                      PHY alive, straps right?
 *   sweep                    loopback timing sweep, sets rmii.* params
 *   loopback off
 *   scan                     slaves -> PRE_OP
 *   sdo r 1 0x1018 1         vendor id
 *   set ec.cycle_ns 250000
 *   start                    SAFE_OP, DC settle, then OP (ec.auto_op)
 *   stats                    counters + timing window
 *   stop
 *
 * Adding commands: write a module with a ufc_shell_cmd_t table (and
 * optionally a ufc_param_t table), register it in an init function, and
 * call that init below. See ufc_shell.h and ufc_param.h.
 */
#include <stdio.h>

#include "pico/multicore.h"
#include "PicoRawRMII_MDIO.h"
#include "pico/stdlib.h"

#include "ufc_board.h"
#include "ufc_ec.h"
#include "ufc_i2c.h"
#include "ufc_param.h"
#include "ufc_phy_cmds.h"
#include "ufc_shell.h"
#include "ufc_sys_cmds.h"

int main(void)
{
    ufc_board_init(3000);

    ufc_shell_init("ufc> ");
    ufc_sys_shell_init();
    ufc_param_shell_init();
    ufc_phy_shell_init();
    ufc_ec_shell_init();
    ufc_i2c_init();   // grblHAL command/debug channel, docs/i2c_protocol.md

    ufc_launch_core1(ufc_ec_core1_main);
    // PHY reset + RMII bring-up on core 1
    absolute_time_t until = make_timeout_time_ms(3000);
    while (ufc_ec_state() == UFC_EC_DOWN && absolute_time_diff_us(get_absolute_time(), until) > 0) sleep_ms(1);
    if (ufc_ec_state() == UFC_EC_DOWN) printf("EtherCAT core did not come up (RMII init failed?)\n");

    // RMII init cannot tell whether a PHY is attached (it only starts PIO and
    // DMA), so ask the PHY over MDIO. Re-checked once a second below.
    bool phy_ok = rmii_mdio_read(UFC_PHY_ADDR, RMII_PHY_REG_ID1) != 0xFFFF;
    ufc_i2c_set_phy_present(phy_ok);
    printf("I2C target at 0x%02x on GP%d/GP%d\n", UFC_I2C_ADDR, UFC_PIN_SDA, UFC_PIN_SCL);
    printf("PHY at MDIO %d: %s\n", UFC_PHY_ADDR,
           phy_ok ? "present" : "NOT FOUND (no LAN8720, nRST low, or MDIO wiring)");

    printf("type 'help'\nufc> ");

#ifdef PICO_DEFAULT_LED_PIN
    // Heartbeat on the Pico 2's LED (GP25, unused by the daughtercard):
    //   solid on        EtherCAT core down (RMII init failed)
    //   short blip/1 s  no PHY answering on MDIO
    //   1 Hz blink      PHY present, idle
    //   4 Hz blink      process data cycling
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
#endif
    absolute_time_t next_blink = get_absolute_time();
    absolute_time_t next_phy_check = make_timeout_time_ms(1000);
    bool led = false;

    for (;;) {
        ufc_shell_poll();
        ufc_i2c_poll();
        if (absolute_time_diff_us(get_absolute_time(), next_phy_check) <= 0) {
            next_phy_check = make_timeout_time_ms(1000);
            phy_ok = rmii_mdio_read(UFC_PHY_ADDR, RMII_PHY_REG_ID1) != 0xFFFF;
            ufc_i2c_set_phy_present(phy_ok);
        }
#ifdef PICO_DEFAULT_LED_PIN
        if (absolute_time_diff_us(get_absolute_time(), next_blink) <= 0) {
            uint32_t ms;
            if (ufc_ec_state() == UFC_EC_DOWN) { led = true; ms = 500; }
            else if (ufc_ec_is_cycling())      { led = !led; ms = 125; }
            else if (phy_ok)                   { led = !led; ms = 500; }
            else                               { led = !led; ms = led ? 50 : 950; }
            gpio_put(PICO_DEFAULT_LED_PIN, led);
            next_blink = make_timeout_time_ms(ms);
        }
#endif
        sleep_us(500);
    }
}
