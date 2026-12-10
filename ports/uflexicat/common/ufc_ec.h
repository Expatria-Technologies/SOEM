/*
 * EtherCAT manager. Core 1 owns everything that touches the RMII port and
 * SOEM: ufc_ec_core1_main() brings up the PHY, then runs either an idle loop
 * or the cyclic engine. Core 0 (shell, later the I2C config channel) asks
 * for work through ufc_ec_request(); core 1 picks requests up in its idle
 * loop or in the cyclic slack, so core 0 never takes a lock the cycle needs.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "soem/soem.h"
#include "ufc_cycle.h"

typedef enum {
    UFC_EC_DOWN = 0,         // RMII/PHY not up yet
    UFC_EC_IDLE,             // port up, no slaves configured ("scan" next)
    UFC_EC_PREOP,            // scanned, slaves in PRE_OP ("start" next)
    UFC_EC_SAFEOP_SETTLE,    // cycling in SAFE_OP, DC converging
    UFC_EC_SAFEOP,           // cycling in SAFE_OP, holding (auto-OP off)
    UFC_EC_OP_REQUESTED,
    UFC_EC_OP,
    UFC_EC_FAULT,            // cycling, but a slave left OP or OP timed out
    UFC_EC_DRY,              // "start dry": cycling a dummy LRW with no slaves (loopback/timing test)
} ufc_ec_state_t;

typedef enum {
    UFC_REQ_NONE = 0,
    UFC_REQ_SCAN,            // ecx_config_init
    UFC_REQ_START,           // map, DC, SYNC0, SAFE_OP, start cycling
    UFC_REQ_STOP,            // INIT and stop cycling
    UFC_REQ_STATE,           // a0 = EC_STATE_SAFE_OP / EC_STATE_OPERATIONAL
    UFC_REQ_READSTATE,
    UFC_REQ_SDO_READ,        // a0 slave, a1 index, a2 subindex, a3 size
    UFC_REQ_SDO_WRITE,       // a0 slave, a1 index, a2 subindex, a3 size, data
    UFC_REQ_REFCLK_PHASE,    // a0 phase
    UFC_REQ_LBTEST,          // a0 frames
} ufc_ec_req_type_t;

typedef struct {
    ufc_ec_req_type_t type;
    int32_t a[4];
    uint8_t data[32];        // SDO payload in/out
    int32_t result;          // wkc / count / SDO bytes, < 0 on error
    char msg[96];            // human-readable outcome, filled by core 1
} ufc_ec_req_t;

// Launch with ufc_launch_core1(ufc_ec_core1_main) (8 KB stack; see ufc_board.h).
void ufc_ec_core1_main(void);

// Core 0: run a request on core 1 and wait for it (core 0 blocks, core 1
// does not). Returns false on timeout or if the request is refused.
bool ufc_ec_request(ufc_ec_req_t *req, uint32_t timeout_ms);

ufc_ec_state_t ufc_ec_state(void);
const char *ufc_ec_state_name(ufc_ec_state_t s);
bool ufc_ec_is_cycling(void);

// Read-only views for printing on core 0 (values may be mid-update).
ecx_contextt *ufc_ec_ctx(void);
ufc_cycle_stats_t *ufc_ec_stats(void);
bool ufc_ec_dc_locked(void);   // cycling and following a DC reference clock

// Registers the EtherCAT shell commands and ec.* / rmii.* parameters.
void ufc_ec_shell_init(void);
