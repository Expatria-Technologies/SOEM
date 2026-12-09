/*
 * Bring-up stages 3 + 4: MDIO register check and PHY near-end loopback.
 *
 * 1. Reads LAN8720A ID, strap and status registers over bit-banged MDIO
 *    (scans all 32 addresses if address 0 does not answer).
 * 2. Puts the PHY in loopback (BMCR = 0x6100: loopback, 100 Mb/s, full
 *    duplex, auto-negotiation off) so no cable is needed.
 * 3. Sweeps REF_CLK phase (0..3) x RX sample delay (0..UFC_SWEEP_RX_MAX):
 *    sends PRBS frames of random length 60..1514 and compares what comes
 *    back byte for byte. Prints a pass/fail matrix.
 * 4. Picks the middle of the widest passing RX window and soaks there,
 *    printing totals every second. Pass criterion: 10^6 frames, 0 errors.
 *
 * Console: USB CDC. Keys: 's' re-run sweep, 'r' dump PHY registers,
 * 'c' clear soak counters.
 */
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "ufc_board.h"
#include "PicoRawRMII_Driver.h"
#include "PicoRawRMII_MDIO.h"

#ifndef UFC_SWEEP_RX_MAX
#define UFC_SWEEP_RX_MAX   12
#endif
#ifndef UFC_SWEEP_FRAMES
#define UFC_SWEEP_FRAMES   2000
#endif

#define ETHERTYPE_TEST     0x88B5   // IEEE local experimental
#define RX_TIMEOUT_US      500    // 1514 B is ~122 us on the wire

static uint8_t mac[6];
static uint8_t tx_buf[RMII_MAX_FRAME_NOFCS];
static uint8_t rx_buf[RMII_MAX_FRAME_NOFCS];
static uint8_t phy_addr = UFC_PHY_ADDR;

typedef struct {
    uint32_t sent, ok, bad_data, bad_len, lost;
} lb_stats_t;

static uint32_t xorshift32(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return *s = x;
}

static uint16_t build_frame(uint32_t seq, uint32_t *len_rng)
{
    uint16_t len = (uint16_t)(60 + xorshift32(len_rng) % (1514 - 60 + 1));
    memset(tx_buf, 0xFF, 6);
    memcpy(tx_buf + 6, mac, 6);
    tx_buf[12] = ETHERTYPE_TEST >> 8;
    tx_buf[13] = ETHERTYPE_TEST & 0xFF;
    memcpy(tx_buf + 14, &seq, 4);
    tx_buf[18] = (uint8_t)len;
    tx_buf[19] = (uint8_t)(len >> 8);
    uint32_t prbs = seq * 2654435761u + 1u;
    for (uint16_t i = 20; i < len; i++) {
        tx_buf[i] = (uint8_t)xorshift32(&prbs);
    }
    return len;
}

// Send one frame and wait for it to come back through the PHY.
static void loop_one(uint32_t seq, uint32_t *len_rng, lb_stats_t *st)
{
    uint16_t len = build_frame(seq, len_rng);
    st->sent++;
    if (!rmii_send_frame(tx_buf, len)) {
        st->lost++;
        return;
    }
    absolute_time_t until = make_timeout_time_us(RX_TIMEOUT_US);
    while (absolute_time_diff_us(get_absolute_time(), until) > 0) {
        uint16_t n = rmii_recv_frame(rx_buf, sizeof(rx_buf));
        if (n == 0) continue;
        if (n < 20 || rx_buf[12] != (ETHERTYPE_TEST >> 8) || rx_buf[13] != (ETHERTYPE_TEST & 0xFF)) {
            continue;   // not ours
        }
        uint32_t rseq;
        memcpy(&rseq, rx_buf + 14, 4);
        if (rseq != seq) continue;  // stale frame from an earlier timeout
        if (n != len) { st->bad_len++; return; }
        if (memcmp(rx_buf, tx_buf, len) != 0) { st->bad_data++; return; }
        st->ok++;
        return;
    }
    st->lost++;   // includes frames dropped for bad FCS (see rmii stats)
}

static void dump_phy(void)
{
    uint16_t id1 = rmii_mdio_read(phy_addr, RMII_PHY_REG_ID1);
    uint16_t id2 = rmii_mdio_read(phy_addr, RMII_PHY_REG_ID2);
    uint16_t smr = rmii_mdio_read(phy_addr, RMII_PHY_REG_SMR);
    uint16_t mcsr = rmii_mdio_read(phy_addr, RMII_PHY_REG_MCSR);
    uint16_t bmcr = rmii_mdio_read(phy_addr, RMII_PHY_REG_BMCR);
    uint16_t bmsr = rmii_mdio_read(phy_addr, RMII_PHY_REG_BMSR);
    uint16_t pscsr = rmii_mdio_read(phy_addr, RMII_PHY_REG_PSCSR);
    uint16_t secr = rmii_mdio_read(phy_addr, RMII_PHY_REG_SECR);

    printf("PHY @%u: ID %04x/%04x %s\n", phy_addr, id1, id2,
           (id1 == 0x0007 && (id2 & 0xFFF0) == 0xC0F0) ? "(LAN8720A ok)" : "(UNEXPECTED, expect 0007/c0fx)");
    printf("  SMR(18)  %04x  MODE[7:5]=%u%u%u (expect 111) PHYAD=%u (expect 0)\n", smr,
           (smr >> 7) & 1, (smr >> 6) & 1, (smr >> 5) & 1, smr & 0x1F);
    printf("  MCSR(17) %04x  EDPWRDOWN=%u (expect 0)\n", mcsr, (mcsr >> 13) & 1);
    printf("  BMCR(0)  %04x  BMSR(1) %04x link=%u an_done=%u\n", bmcr, bmsr,
           (bmsr & RMII_BMSR_LINK) ? 1 : 0, (bmsr & RMII_BMSR_ANDONE) ? 1 : 0);
    static const char *spd[8] = {"?", "10HD", "100HD", "?", "?", "10FD", "100FD", "?"};
    printf("  PSCSR(31) %04x speed=%s  SECR(26) symbol errors=%u\n", pscsr, spd[(pscsr >> 2) & 7], secr);
}

static bool find_phy(void)
{
    if (rmii_mdio_read(phy_addr, RMII_PHY_REG_ID1) != 0xFFFF) return true;
    printf("No PHY at address %u, scanning...\n", phy_addr);
    for (uint8_t a = 0; a < 32; a++) {
        uint16_t id1 = rmii_mdio_read(a, RMII_PHY_REG_ID1);
        if (id1 != 0xFFFF) {
            printf("  found PHY at %u (ID1 %04x)\n", a, id1);
            phy_addr = a;
            return true;
        }
    }
    printf("  no PHY answered. Check REF_CLK at XI, nRST (GP1) high, MDIO pull-up.\n");
    return false;
}

static void phy_loopback_on(void)
{
    rmii_mdio_write(phy_addr, RMII_PHY_REG_BMCR,
                    RMII_BMCR_LOOPBACK | RMII_BMCR_SPEED100 | RMII_BMCR_FULLDPLX);
    sleep_ms(20);
}

static int sweep(void)
{
    static bool pass[4][UFC_SWEEP_RX_MAX + 1];
    printf("\nSweep: %u frames per point (ok/sent). Rows: REF_CLK phase, cols: RX delay\n", UFC_SWEEP_FRAMES);
    printf("ph |");
    for (int d = 0; d <= UFC_SWEEP_RX_MAX; d++) printf(" %9d", d);
    printf("\n");

    uint32_t seq = 0x10000;
    for (int ph = 0; ph < 4; ph++) {
        rmii_set_refclk_phase((uint8_t)ph);
        phy_loopback_on();    // clock gap may upset the PHY; re-assert mode
        printf("%2d |", ph);
        for (int d = 0; d <= UFC_SWEEP_RX_MAX; d++) {
            rmii_set_rx_sample_delay((uint8_t)d);
            sleep_us(200);
            while (rmii_recv_frame(rx_buf, sizeof(rx_buf))) { }   // flush
            lb_stats_t st = {0};
            uint32_t len_rng = 0x1234567u + (uint32_t)(ph * 100 + d);
            for (int i = 0; i < UFC_SWEEP_FRAMES; i++) loop_one(seq++, &len_rng, &st);
            pass[ph][d] = (st.ok == st.sent);
            printf(" %4lu/%-4lu", (unsigned long)st.ok, (unsigned long)st.sent);
        }
        printf("\n");
    }

    // Widest passing RX window over all phases; centre of it
    int best_ph = -1, best_lo = 0, best_len = 0;
    for (int ph = 0; ph < 4; ph++) {
        int run = 0;
        for (int d = 0; d <= UFC_SWEEP_RX_MAX + 1; d++) {
            if (d <= UFC_SWEEP_RX_MAX && pass[ph][d]) { run++; continue; }
            if (run > best_len) { best_len = run; best_lo = d - run; best_ph = ph; }
            run = 0;
        }
    }
    if (best_ph < 0) {
        printf("No passing point. Check REF_CLK on a scope, then TX/RX wiring.\n");
        return -1;
    }
    int best_d = best_lo + (best_len - 1) / 2;
    printf("Best: REF_CLK phase %d, RX delay %d (window %d..%d, %d wide%s)\n",
           best_ph, best_d, best_lo, best_lo + best_len - 1, best_len,
           best_len < 2 ? ", NO MARGIN" : "");
    printf("Build with -DUFC_REFCLK_PHASE=%d -DUFC_RX_SAMPLE_DELAY=%d to make it the default.\n",
           best_ph, best_d);
    rmii_set_refclk_phase((uint8_t)best_ph);
    phy_loopback_on();
    rmii_set_rx_sample_delay((uint8_t)best_d);
    return 0;
}

int main(void)
{
    ufc_board_init(3000);
    printf("uFlexiCAT PHY loopback test\n");

    rmii_mdio_init(UFC_PIN_MDC, UFC_PIN_MDIO);
    if (!ufc_board_rmii_init(UFC_REFCLK_PHASE, UFC_RX_SAMPLE_DELAY)) {
        for (;;) tight_loop_contents();
    }
    rmii_get_mac(mac);

    if (find_phy()) dump_phy();
    phy_loopback_on();
    printf("Loopback on: BMCR=%04x\n", rmii_mdio_read(phy_addr, RMII_PHY_REG_BMCR));

    sweep();

    lb_stats_t soak = {0};
    uint32_t seq = 0, len_rng = 0xC0FFEEu;
    absolute_time_t next = make_timeout_time_ms(1000);
    for (;;) {
        loop_one(seq++, &len_rng, &soak);

        if (absolute_time_diff_us(get_absolute_time(), next) <= 0) {
            next = make_timeout_time_ms(1000);
            rmii_stats_t rs;
            rmii_get_stats(&rs);
            printf("soak: sent %lu ok %lu bad_data %lu bad_len %lu lost %lu | rmii crc_bad %lu short %lu%s\n",
                   (unsigned long)soak.sent, (unsigned long)soak.ok, (unsigned long)soak.bad_data,
                   (unsigned long)soak.bad_len, (unsigned long)soak.lost,
                   (unsigned long)rs.rx_crc_bad, (unsigned long)rs.rx_short,
                   (soak.ok >= 1000000u && soak.ok == soak.sent) ? "  PASS (1e6 clean)" : "");
        }

        int c = getchar_timeout_us(0);
        if (c == 's') { sweep(); }
        else if (c == 'r') { dump_phy(); }
        else if (c == 'c') { memset(&soak, 0, sizeof(soak)); }
    }
}
