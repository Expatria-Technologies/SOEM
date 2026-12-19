#include "ufc_phy_cmds.h"

#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"

#include "PicoRawRMII_MDIO.h"
#include "ufc_board.h"
#include "ufc_ec.h"
#include "ufc_lbtest.h"
#include "ufc_param.h"
#include "ufc_shell.h"

static uint32_t phy_addr = UFC_PHY_ADDR;

static int cmd_phy(int argc, char **argv)
{
    uint16_t id1 = rmii_mdio_read((uint8_t)phy_addr, RMII_PHY_REG_ID1);
    uint16_t id2 = rmii_mdio_read((uint8_t)phy_addr, RMII_PHY_REG_ID2);
    if (id1 == 0xFFFF) {
        printf("no PHY at %lu; scanning\n", (unsigned long)phy_addr);
        for (uint8_t a = 0; a < 32; a++) {
            if (rmii_mdio_read(a, RMII_PHY_REG_ID1) != 0xFFFF) printf("  PHY answers at %u (set phy.addr %u)\n", a, a);
        }
        return UFC_SHELL_EFAIL;
    }
    uint16_t smr = rmii_mdio_read((uint8_t)phy_addr, RMII_PHY_REG_SMR);
    uint16_t mcsr = rmii_mdio_read((uint8_t)phy_addr, RMII_PHY_REG_MCSR);
    uint16_t bmcr = rmii_mdio_read((uint8_t)phy_addr, RMII_PHY_REG_BMCR);
    uint16_t bmsr = rmii_mdio_read((uint8_t)phy_addr, RMII_PHY_REG_BMSR);
    uint16_t pscsr = rmii_mdio_read((uint8_t)phy_addr, RMII_PHY_REG_PSCSR);
    uint16_t secr = rmii_mdio_read((uint8_t)phy_addr, RMII_PHY_REG_SECR);
    static const char *spd[8] = {"?", "10HD", "100HD", "?", "?", "10FD", "100FD", "?"};
    printf("PHY @%lu ID %04x/%04x %s (mdio rev %d)\n", (unsigned long)phy_addr, id1, id2,
           (id1 == 0x0007 && (id2 & 0xFFF0) == 0xC0F0) ? "LAN8720A" : "UNEXPECTED", RMII_MDIO_REV);
    printf("  BMCR %04x%s  BMSR %04x link %u an_done %u  speed %s\n", bmcr,
           (bmcr & RMII_BMCR_LOOPBACK) ? " (LOOPBACK)" : "", bmsr,
           (bmsr & RMII_BMSR_LINK) ? 1 : 0, (bmsr & RMII_BMSR_ANDONE) ? 1 : 0, spd[(pscsr >> 2) & 7]);
    printf("  SMR %04x MODE=%u%u%u PHYAD=%u  MCSR %04x EDPWRDOWN=%u  symbol errors %u\n",
           smr, (smr >> 7) & 1, (smr >> 6) & 1, (smr >> 5) & 1, smr & 0x1F, mcsr, (mcsr >> 13) & 1, secr);
    return 0;
}

static int cmd_mdio(int argc, char **argv)
{
    // mdio r <reg>   |   mdio w <reg> <value>
    uint32_t reg, val;
    if (argc < 3 || !ufc_parse_u32(argv[2], &reg) || reg > 31) return UFC_SHELL_EUSAGE;
    if (argv[1][0] == 'r' && argc == 3) {
        printf("reg %lu = 0x%04x\n", (unsigned long)reg, rmii_mdio_read((uint8_t)phy_addr, (uint8_t)reg));
        return 0;
    }
    if (argv[1][0] == 'w' && argc == 4 && ufc_parse_u32(argv[3], &val) && val <= 0xFFFF) {
        if (ufc_ec_is_cycling()) {
            printf("refused while cycling (a PHY write can drop the link)\n");
            return UFC_SHELL_EFAIL;
        }
        rmii_mdio_write((uint8_t)phy_addr, (uint8_t)reg, (uint16_t)val);
        printf("reg %lu <= 0x%04lx, reads back 0x%04x\n", (unsigned long)reg, (unsigned long)val,
               rmii_mdio_read((uint8_t)phy_addr, (uint8_t)reg));
        return 0;
    }
    return UFC_SHELL_EUSAGE;
}

#define LAN8720_REG_SCSIR 27   // special control/status indications (auto-MDIX control)

static bool no_phy_noted;   // print the no-PHY hint once per command

static bool loopback_set(bool on)
{
    if (on && ufc_ec_is_cycling()) {
        printf("refused while cycling\n");
        return false;
    }
    if (rmii_mdio_read((uint8_t)phy_addr, RMII_PHY_REG_ID1) == 0xFFFF) {
        if (on && !no_phy_noted) printf("no PHY on MDIO %ld: running without PHY loopback (needs TX->RX jumpers "
                       "GP12->15, GP13->16, GP14->17)\n", (long)phy_addr);
        no_phy_noted = true;
        return true;
    }
    if (!on) {   // auto-MDIX back on (AMDIXCTRL bit 15 = 0); other bits kept
        uint16_t v = rmii_mdio_read((uint8_t)phy_addr, LAN8720_REG_SCSIR);
        rmii_mdio_write((uint8_t)phy_addr, LAN8720_REG_SCSIR, (uint16_t)(v & ~0x8000u));
    }
    rmii_mdio_write((uint8_t)phy_addr, RMII_PHY_REG_BMCR,
                    on ? (RMII_BMCR_LOOPBACK | RMII_BMCR_SPEED100 | RMII_BMCR_FULLDPLX)
                       : (RMII_BMCR_ANEN | 0x0200 /* restart AN */));
    sleep_ms(20);
    return true;
}

// External loop (RJ45 loopback plug, pins 1->3 and 2->6): a PHY can't
// autonegotiate with itself, so force 100FD, and pin MDI so auto-MDIX
// doesn't keep swapping pairs.
static bool ext_loop_set(void)
{
    if (ufc_ec_is_cycling()) { printf("refused while cycling\n"); return false; }
    uint16_t v = rmii_mdio_read((uint8_t)phy_addr, LAN8720_REG_SCSIR);
    v = (uint16_t)((v | 0x8000u) & ~0x2000u);   // AMDIXCTRL=1 (manual), CH_SELECT=0 (MDI)
    rmii_mdio_write((uint8_t)phy_addr, LAN8720_REG_SCSIR, v);
    rmii_mdio_write((uint8_t)phy_addr, RMII_PHY_REG_BMCR, RMII_BMCR_SPEED100 | RMII_BMCR_FULLDPLX);
    sleep_ms(20);
    return true;
}

static int cmd_loopback(int argc, char **argv)
{
    if (argc != 2) return UFC_SHELL_EUSAGE;
    if (!strcmp(argv[1], "ext")) {
        if (!ext_loop_set()) return UFC_SHELL_EFAIL;
        printf("external loop mode: 100FD forced, AN off, MDI fixed. Fit the loopback plug,\n"
               "check 'phy' shows link 1, then 'lbtest <n> ext'\n");
        return 0;
    }
    bool on = !strcmp(argv[1], "on");
    if (!on && strcmp(argv[1], "off")) return UFC_SHELL_EUSAGE;
    if (!loopback_set(on)) return UFC_SHELL_EFAIL;
    printf("loopback %s\n", on ? "on (100FD, AN off)" : "off (AN restarted)");
    return 0;
}

static bool lbtest(uint32_t n, ufc_lbtest_stats_t *st)
{
    ufc_ec_req_t r = { .type = UFC_REQ_LBTEST, .a = { (int32_t)n } };
    bool ok = ufc_ec_request(&r, 2000 + n);
    if (!ok) { printf("lbtest: %s\n", r.msg); return false; }
    memcpy(st, r.data, sizeof(*st));
    return true;
}

static int cmd_lbtest(int argc, char **argv)
{
    uint32_t n = 10000;
    bool ext = argc > 2 && !strcmp(argv[2], "ext");
    if (argc > 1 && !ufc_parse_u32(argv[1], &n)) return UFC_SHELL_EUSAGE;
    if (argc > 2 && !ext) return UFC_SHELL_EUSAGE;
    no_phy_noted = false;
    if (!ext && !loopback_set(true)) return UFC_SHELL_EFAIL;
    ufc_lbtest_stats_t total = {0};
    // chunks keep each core-1 request short
    for (uint32_t done = 0; done < n;) {
        uint32_t chunk = n - done > 5000 ? 5000 : n - done;
        ufc_lbtest_stats_t st;
        if (!lbtest(chunk, &st)) break;
        total.sent += st.sent; total.ok += st.ok; total.bad_data += st.bad_data;
        total.bad_len += st.bad_len; total.lost += st.lost;
        done += chunk;
    }
    printf("sent %lu ok %lu bad_data %lu bad_len %lu lost %lu %s\n",
           (unsigned long)total.sent, (unsigned long)total.ok, (unsigned long)total.bad_data,
           (unsigned long)total.bad_len, (unsigned long)total.lost,
           total.ok == total.sent ? "PASS" : "FAIL");
    if (!ext && rmii_mdio_read((uint8_t)phy_addr, RMII_PHY_REG_ID1) != 0xFFFF)
        printf("PHY left in loopback; 'loopback off' before scan\n");
    return total.ok == total.sent ? 0 : UFC_SHELL_EFAIL;
}

static int cmd_sweep(int argc, char **argv)
{
    uint32_t n = 1000, dmax = 12;
    if (argc > 1 && !ufc_parse_u32(argv[1], &n)) return UFC_SHELL_EUSAGE;
    if (argc > 2 && (!ufc_parse_u32(argv[2], &dmax) || dmax > 31)) return UFC_SHELL_EUSAGE;
    no_phy_noted = false;
    if (!loopback_set(true)) return UFC_SHELL_EFAIL;

    const ufc_param_t *p_ph = ufc_param_find("rmii.refclk_phase");
    const ufc_param_t *p_rx = ufc_param_find("rmii.rx_delay");
    printf("ok/%lu frames. rows: rmii.refclk_phase, cols: rmii.rx_delay\nph |", (unsigned long)n);
    for (uint32_t d = 0; d <= dmax; d++) printf(" %5lu", (unsigned long)d);
    printf("\n");

    int best_ph = -1, best_lo = 0, best_len = 0;
    for (int ph = 0; ph < 4; ph++) {
        if (ufc_param_set_value(p_ph, ph) != UFC_PARAM_OK) { printf("cannot set phase\n"); return UFC_SHELL_EFAIL; }
        loopback_set(true);   // the REF_CLK gap can upset the PHY
        printf("%2d |", ph);
        int run = 0;
        for (uint32_t d = 0; d <= dmax + 1; d++) {
            bool pass = false;
            if (d <= dmax) {
                ufc_param_set_value(p_rx, d);
                ufc_lbtest_stats_t st;
                if (!lbtest(n, &st)) return UFC_SHELL_EFAIL;
                pass = st.ok == st.sent;
                printf(" %5lu", (unsigned long)st.ok);
            }
            if (pass) { run++; continue; }
            if (run > best_len) { best_len = run; best_lo = (int)d - run; best_ph = ph; }
            run = 0;
        }
        printf("\n");
    }
    if (best_ph < 0) {
        printf("no passing point\n");
        return UFC_SHELL_EFAIL;
    }
    int best_d = best_lo + (best_len - 1) / 2;
    ufc_param_set_value(p_ph, best_ph);
    loopback_set(true);
    ufc_param_set_value(p_rx, best_d);
    printf("set rmii.refclk_phase %d, rmii.rx_delay %d (window %d..%d%s)\n", best_ph, best_d,
           best_lo, best_lo + best_len - 1, best_len < 2 ? ", NO MARGIN" : "");
    return 0;
}

static const ufc_param_t phy_params[] = {
    UFC_PARAM_U32("phy.addr", &phy_addr, 0, 31, UFC_PARAM_ANYTIME, NULL, "MDIO address of the PHY"),
};

static const ufc_shell_cmd_t phy_cmds[] = {
    { "phy",      "",                 "LAN8720A ID, straps, link, speed, errors", cmd_phy },
    { "mdio",     "r <reg> | w <reg> <val>", "raw PHY register access", cmd_mdio },
    { "loopback", "on|off|ext",       "PHY near-end loopback (BMCR 0x6100); ext = forced 100FD for an RJ45 loopback plug", cmd_loopback },
    { "lbtest",   "[frames] [ext]",   "loopback frame test (default 10000); ext = leave PHY mode alone", cmd_lbtest },
    { "sweep",    "[frames] [max_rx_delay]", "REF_CLK phase x RX delay sweep, sets the best", cmd_sweep },
};

void ufc_phy_shell_init(void)
{
    rmii_mdio_init(UFC_PIN_MDC, UFC_PIN_MDIO);
    UFC_SHELL_REGISTER_GROUP(phy_cmds, "phy");
    UFC_PARAM_REGISTER(phy_params);
}
