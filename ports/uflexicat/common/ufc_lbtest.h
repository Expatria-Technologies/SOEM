/*
 * PHY loopback frame test: PRBS frames of random length 60..1514 bytes,
 * sent through rmii-link and compared byte for byte on return. The PHY
 * must already be in loopback (BMCR bit 14) and no other code may be using
 * the RMII port. Call on the core that owns the RMII interrupt.
 */
#pragma once

#include <stdint.h>

typedef struct {
    uint32_t sent, ok, bad_data, bad_len, lost;
} ufc_lbtest_stats_t;

// Runs n frames; seq is advanced so consecutive runs use new payloads.
void ufc_lbtest_run(uint32_t n, uint32_t *seq, ufc_lbtest_stats_t *st);
