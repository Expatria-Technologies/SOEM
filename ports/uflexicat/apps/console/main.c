/*
 * uFlexiCAT coprocessor firmware with a USB-CDC command shell.
 *
 * Core 0: shell (and later the I2C config channel). Core 1: EtherCAT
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
#include "pico/stdlib.h"

#include "ufc_board.h"
#include "ufc_ec.h"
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

    multicore_launch_core1(ufc_ec_core1_main);
    // PHY reset + RMII bring-up on core 1
    absolute_time_t until = make_timeout_time_ms(3000);
    while (ufc_ec_state() == UFC_EC_DOWN && absolute_time_diff_us(get_absolute_time(), until) > 0) sleep_ms(1);
    if (ufc_ec_state() == UFC_EC_DOWN) printf("EtherCAT core did not come up (RMII init failed?)\n");

    printf("type 'help'\nufc> ");

#ifdef PICO_DEFAULT_LED_PIN
    // Heartbeat on the Pico 2's LED (GP25, unused by the daughtercard):
    // 1 Hz while idle, 4 Hz while cycling, solid on if the EtherCAT core is down.
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
#endif
    absolute_time_t next_blink = get_absolute_time();
    bool led = false;

    for (;;) {
        ufc_shell_poll();
#ifdef PICO_DEFAULT_LED_PIN
        if (absolute_time_diff_us(get_absolute_time(), next_blink) <= 0) {
            ufc_ec_state_t st = ufc_ec_state();
            led = (st == UFC_EC_DOWN) ? true : !led;
            gpio_put(PICO_DEFAULT_LED_PIN, led);
            next_blink = make_timeout_time_ms(ufc_ec_is_cycling() ? 125 : 500);
        }
#endif
        sleep_us(500);
    }
}
