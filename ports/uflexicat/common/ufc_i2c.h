/*
 * I2C command and debug channel to grblHAL (daughtercard is the target).
 * Protocol: docs/i2c_protocol.md.
 *
 * Core 0 only. The I2C IRQ just moves bytes; requests are handled in
 * ufc_i2c_poll() from core 0's main loop, so they can wait on core 1 (scan,
 * SDO) without holding the bus.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifndef UFC_I2C_ADDR
#define UFC_I2C_ADDR 0x2A          // shared bus: FlexiGPIO expander + EEPROM live there too
#endif
#ifndef UFC_I2C_MAX_PAYLOAD
#define UFC_I2C_MAX_PAYLOAD 60     // frame = 4 + payload
#endif
#define UFC_I2C_FRAME_MAX (UFC_I2C_MAX_PAYLOAD + 4)
#define UFC_I2C_PROTO 1

enum {
    UFC_I2C_CMD_PING = 0x01,
    UFC_I2C_CMD_STATUS = 0x02,
    UFC_I2C_CMD_PARAM_INFO = 0x10,
    UFC_I2C_CMD_PARAM_GET = 0x11,
    UFC_I2C_CMD_PARAM_SET = 0x12,
    UFC_I2C_CMD_PARAM_FIND = 0x13,
    UFC_I2C_CMD_EC = 0x20,
    UFC_I2C_CMD_SDO_READ = 0x21,
    UFC_I2C_CMD_SDO_WRITE = 0x22,
    UFC_I2C_CMD_SHELL_EXEC = 0x30,
    UFC_I2C_CMD_SHELL_READ = 0x31,
};

enum {
    UFC_I2C_OK = 0x00,
    UFC_I2C_BUSY = 0x01,
    UFC_I2C_IDLE = 0x02,
    UFC_I2C_E_CRC = 0x80,
    UFC_I2C_E_LEN = 0x81,
    UFC_I2C_E_CMD = 0x82,
    UFC_I2C_E_ARG = 0x83,
    UFC_I2C_E_STATE = 0x84,
    UFC_I2C_E_FAIL = 0x85,
    UFC_I2C_E_OVERRUN = 0x86,
};

// EC_IRQ / SPI header flags
#define UFC_I2C_FLAG_REPLY  0x01   // a reply is waiting to be read
#define UFC_I2C_FLAG_ATTN   0x02   // attention causes set: read STATUS

// Attention causes (STATUS byte 3), cleared when STATUS is read
#define UFC_I2C_ATTN_STATE  0x01   // EtherCAT state changed
#define UFC_I2C_ATTN_FAULT  0x02   // entered FAULT
#define UFC_I2C_ATTN_ERRORS 0x04   // no_frame / overrun / wkc_low grew while cycling
#define UFC_I2C_ATTN_PHY    0x08   // PHY presence on MDIO changed

uint8_t ufc_i2c_crc8(const uint8_t *p, size_t n);

// For the cyclic SPI header: UFC_I2C_FLAG_* and the seq of the last reply.
uint8_t ufc_i2c_flags(void);
uint8_t ufc_i2c_reply_seq(void);

// Start the I2C target on I2C1 (GP6/GP7) at UFC_I2C_ADDR, set up EC_IRQ
// (GP8, active low) and register the "i2c" shell test command.
void ufc_i2c_init(void);

// Call from core 0's main loop. Handles a pending request, if any.
void ufc_i2c_poll(void);

// The main loop reports PHY presence here (STATUS flags bit 1).
void ufc_i2c_set_phy_present(bool present);

// Handle one request frame and build the response frame. Used by the wire
// path and by the "i2c" shell command. Returns the response length.
size_t ufc_i2c_process(const uint8_t *req, size_t req_len, uint8_t *resp);
