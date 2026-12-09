/*
 * Bring-up stage 6: SOEM's own slaveinfo sample, unchanged, on the
 * coprocessor. The output can be diffed field by field against slaveinfo
 * run on Linux against the same slave.
 *
 * samples/slaveinfo/slaveinfo.c is compiled with -Dmain=soem_slaveinfo_main.
 * Keys after the first run: 'm' = re-run with -map, 's' = with -sdo,
 * any other key = plain.
 */
#include <stdio.h>
#include "pico/stdlib.h"
#include "ufc_board.h"

int soem_slaveinfo_main(int argc, char *argv[]);

int main(void)
{
    ufc_board_init(5000);
    if (!ufc_board_rmii_init(UFC_REFCLK_PHASE, UFC_RX_SAMPLE_DELAY)) {
        for (;;) tight_loop_contents();
    }
    sleep_ms(3000);   // auto-negotiation with the first slave

    char *argv_map[] = {"slaveinfo", "rmii0", "-map", NULL};
    char *argv_sdo[] = {"slaveinfo", "rmii0", "-sdo", NULL};
    char *argv_plain[] = {"slaveinfo", "rmii0", NULL};

    soem_slaveinfo_main(3, argv_map);

    for (;;) {
        printf("\n[m] -map  [s] -sdo  [any] plain\n");
        int c;
        while ((c = getchar_timeout_us(100000)) == PICO_ERROR_TIMEOUT) { }
        if (c == 'm') soem_slaveinfo_main(3, argv_map);
        else if (c == 's') soem_slaveinfo_main(3, argv_sdo);
        else soem_slaveinfo_main(2, argv_plain);
    }
}
