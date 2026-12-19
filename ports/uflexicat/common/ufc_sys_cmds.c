#include "ufc_sys_cmds.h"

#include <stdio.h>
#include "hardware/clocks.h"
#include "hardware/watchdog.h"
#include "pico/bootrom.h"
#include "pico/stdlib.h"

#include "ufc_shell.h"

static int cmd_version(int argc, char **argv)
{
    printf("uFlexiCAT coprocessor, built " __DATE__ " " __TIME__ "\n");
    return 0;
}

static int cmd_uptime(int argc, char **argv)
{
    uint64_t us = time_us_64();
    printf("%lu.%03lu s\n", (unsigned long)(us / 1000000u), (unsigned long)((us / 1000u) % 1000u));
    return 0;
}

static int cmd_clocks(int argc, char **argv)
{
    printf("sys %lu Hz  peri %lu Hz  usb %lu Hz\n", (unsigned long)clock_get_hz(clk_sys),
           (unsigned long)clock_get_hz(clk_peri), (unsigned long)clock_get_hz(clk_usb));
    return 0;
}

static int cmd_reboot(int argc, char **argv)
{
    printf("rebooting\n");
    sleep_ms(50);
    watchdog_reboot(0, 0, 0);
    for (;;) tight_loop_contents();
    return 0;
}

static int cmd_bootsel(int argc, char **argv)
{
    printf("rebooting to BOOTSEL (USB mass storage)\n");
    sleep_ms(50);
    reset_usb_boot(0, 0);
    return 0;
}

static const ufc_shell_cmd_t sys_cmds[] = {
    { "version", "", "firmware build", cmd_version },
    { "uptime",  "", "time since boot", cmd_uptime },
    { "clocks",  "", "sys/peri/usb clock frequencies", cmd_clocks },
    { "reboot",  "", "watchdog reboot", cmd_reboot },
    { "bootsel", "", "reboot into the UF2 bootloader", cmd_bootsel },
};

void ufc_sys_shell_init(void)
{
    UFC_SHELL_REGISTER_GROUP(sys_cmds, "system");
}
