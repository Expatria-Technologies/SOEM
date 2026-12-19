#include "ufc_lbtest.h"

#include <string.h>
#include "pico/stdlib.h"
#include "PicoRawRMII_Driver.h"

#define ETHERTYPE_TEST  0x88B5   // IEEE local experimental
#define RX_TIMEOUT_US   500      // 1514 B is ~122 us on the wire

static uint8_t tx_buf[RMII_MAX_FRAME_NOFCS];
static uint8_t rx_buf[RMII_MAX_FRAME_NOFCS];

static uint32_t xorshift32(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return *s = x;
}

static uint16_t build_frame(uint32_t seq)
{
    uint32_t r = seq * 2654435761u + 0x9E3779B9u;
    uint16_t len = (uint16_t)(60 + xorshift32(&r) % (1514 - 60 + 1));
    uint8_t mac[6];
    rmii_get_mac(mac);
    memset(tx_buf, 0xFF, 6);
    memcpy(tx_buf + 6, mac, 6);
    tx_buf[12] = ETHERTYPE_TEST >> 8;
    tx_buf[13] = ETHERTYPE_TEST & 0xFF;
    memcpy(tx_buf + 14, &seq, 4);
    tx_buf[18] = (uint8_t)len;
    tx_buf[19] = (uint8_t)(len >> 8);
    for (uint16_t i = 20; i < len; i++) tx_buf[i] = (uint8_t)xorshift32(&r);
    return len;
}

static void loop_one(uint32_t seq, ufc_lbtest_stats_t *st)
{
    uint16_t len = build_frame(seq);
    st->sent++;
    if (!rmii_send_frame(tx_buf, len)) { st->lost++; return; }

    absolute_time_t until = make_timeout_time_us(RX_TIMEOUT_US);
    while (absolute_time_diff_us(get_absolute_time(), until) > 0) {
        uint16_t n = rmii_recv_frame(rx_buf, sizeof(rx_buf));
        if (n == 0) continue;
        if (n < 20 || rx_buf[12] != (ETHERTYPE_TEST >> 8) || rx_buf[13] != (ETHERTYPE_TEST & 0xFF)) continue;
        uint32_t rseq;
        memcpy(&rseq, rx_buf + 14, 4);
        if (rseq != seq) continue;   // late frame from an earlier timeout
        if (n != len) { st->bad_len++; return; }
        if (memcmp(rx_buf, tx_buf, len) != 0) { st->bad_data++; return; }
        st->ok++;
        return;
    }
    st->lost++;   // includes frames dropped for a bad FCS (see rmii stats)
}

void ufc_lbtest_run(uint32_t n, uint32_t *seq, ufc_lbtest_stats_t *st)
{
    while (rmii_recv_frame(rx_buf, sizeof(rx_buf))) { }   // flush
    for (uint32_t i = 0; i < n; i++) loop_one((*seq)++, st);
}
