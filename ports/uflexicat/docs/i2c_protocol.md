# uFlexiCAT I2C command and debug protocol (v1)

The daughtercard is an I2C **target** on the FlexiHAL2350's existing I2C bus
(daughtercard I2C1: SDA GP6, SCL GP7). grblHAL is the only controller. The
bus is shared with the FlexiGPIO expander and an EEPROM, so the 7-bit address
is a build option: `-DUFC_I2C_ADDR=0x2A` (default 0x2A).

SPI carries the cyclic process image only. This channel carries everything
else: configuration, status, SDO access, and a tunnel to the text shell.

Everything here runs on the daughtercard's core 0. Requests that need the
EtherCAT port go through the same core-1 request slot as the USB shell, so
the I2C channel cannot disturb the 4 kHz cycle.

## Transactions

The controller **writes a request**, then waits for **EC_IRQ** (or polls)
and **reads the response**. A request never holds the bus while the
daughtercard works, and there is no clock stretching. Polling (reading until
the status is no longer BUSY) always works too, so EC_IRQ is an optimisation,
not a requirement.

```
write:  [cmd] [seq] [len] [payload: len bytes] [crc8]
read:   [status] [seq] [len] [payload: len bytes] [crc8]
```

- `seq` is chosen by the controller and echoed in the response, so a stale
  response is never mistaken for the current one. Use a counter.
- `len` is at most `UFC_I2C_MAX_PAYLOAD` (default 60; frames are then at most
  64 bytes). PING reports the value.
- `crc8` is CRC-8/SMBUS (poly 0x07, init 0x00, no reflection) over every byte
  before it, excluding the I2C address byte.
- Every read starts from the first byte of the current response. Read 3
  bytes to get `len`, then read `4 + len`; or just read `4 + max payload`
  each time. Bytes past the end of the response read as 0xFF.
- Multi-byte values are little-endian. `f32` is IEEE-754 single.
- A request written while the previous one is still BUSY is dropped and the
  response becomes `E_OVERRUN` for the new `seq` once the old one finishes.

### Status codes

| Code | Name | Meaning |
| --- | --- | --- |
| 0x00 | OK | payload is the command's result |
| 0x01 | BUSY | still working; read again (suggest 1-10 ms) |
| 0x02 | IDLE | no request received since boot |
| 0x80 | E_CRC | request CRC mismatch |
| 0x81 | E_LEN | request shorter than its header or `len` too large |
| 0x82 | E_CMD | unknown command |
| 0x83 | E_ARG | bad argument (index out of range, size, value) |
| 0x84 | E_STATE | refused in the current EtherCAT state |
| 0x85 | E_FAIL | command ran and failed; payload is ASCII text |
| 0x86 | E_OVERRUN | request arrived while busy and was dropped |

Errors other than E_FAIL may also carry ASCII text in the payload.

## Commands

| Cmd | Name | Request payload | Response payload (OK) |
| --- | --- | --- | --- |
| 0x01 | PING | - | `proto u8` (=1), `max_payload u8`, `param_count u16`, `ec_state u8` |
| 0x02 | STATUS | - | status block, below |
| 0x10 | PARAM_INFO | `index u16` | `type u8`, `guard u8`, `min f32`, `max f32`, `name` (ASCII, rest of payload, may be truncated) |
| 0x11 | PARAM_GET | `index u16` | `type u8`, `value[4]` |
| 0x12 | PARAM_SET | `index u16`, `value[4]` | - (E_ARG range, E_STATE guard, E_FAIL apply refused) |
| 0x13 | PARAM_FIND | `name` (ASCII) | `index u16` |
| 0x20 | EC | `op u8` | `result i32`, `msg` (ASCII) |
| 0x21 | SDO_READ | `slave u16`, `index u16`, `sub u8`, `size u8` | data bytes |
| 0x22 | SDO_WRITE | `slave u16`, `index u16`, `sub u8`, data bytes (1..32) | - |
| 0x30 | SHELL_EXEC | command line (ASCII) | `rc i8`, `out_len u16`, `truncated u8` |
| 0x31 | SHELL_READ | `offset u16` | output bytes from `offset` (up to max payload; empty at end) |

Parameter `type`: 0 i32, 1 u32, 2 f32, 3 bool (value 0/1 in a u32). `value[4]`
is encoded per type. `guard`: 0 any time, 1 not in OP, 2 only while not
cycling. Parameter indices are stable for a given firmware build; resolve
names with PARAM_FIND once at start-up rather than hard-coding indices.

EC `op`: 1 scan, 2 start, 3 start dry, 4 stop (INIT), 5 SAFE_OP, 6 OP.
`result` is what the shell's command returns (for scan, the slave count).
These can take seconds (scan up to ~10 s); keep polling.

SDO access is refused (E_STATE) while slaves are in OP, as in the shell.

### STATUS block (40 bytes)

| Offset | Type | Field |
| --- | --- | --- |
| 0 | u8 | ec_state (0 DOWN, 1 IDLE, 2 PRE_OP, 3 SAFE_OP settling, 4 SAFE_OP, 5 OP requested, 6 OP, 7 FAULT, 8 DRY) |
| 1 | u8 | flags: bit0 cycling, bit1 PHY answers on MDIO, bit2 DC lock active |
| 2 | u8 | slave count |
| 3 | u8 | attention causes since the last STATUS (see EC_IRQ), cleared by this read |
| 4 | u32 | cycles (low 32 bits) |
| 8 | i16 | last WKC |
| 10 | i16 | expected WKC |
| 12 | u32 | wkc_low count |
| 16 | u32 | no_frame count |
| 20 | u32 | overrun count |
| 24 | u32 | RTT max in the current stats window, ns |
| 28 | u32 | cycle-start late max in the window, ns |
| 32 | i32 | last DC phase error, ns |
| 36 | u32 | cycle time, ns |

## Shell tunnel

SHELL_EXEC runs one line through the same command table as the USB shell
(`help`, `stats`, `sdo r 1 0x6041 0`, ...) and captures its output into a
2 KB buffer. The output is also printed on USB. When it returns OK,
read the text with SHELL_READ at offsets 0, n, 2n, ... until a read returns
an empty payload. Output stays readable until the next SHELL_EXEC.

On the grblHAL side the intended use is a system command, e.g.
`$EC=stats`, that tunnels the line and prints each output line back as
`[EC:...]`, so the daughtercard console is reachable from any grblHAL sender.

## EC_IRQ line (GP8, formerly DAT_RDY)

The SPI transfer itself is the cycle sync (the daughtercard is the SPI
master and pulls motion data from grblHAL each cycle), so GP8 is free for
events. The daughtercard drives it **active low, open-drain style** (driven
low or released, with pull-ups on both sides), so it reads inactive while the
daughtercard resets.

EC_IRQ is asserted while either of these is true:

- **Reply ready:** a response to the last request has been published and
  the controller has not yet read its first 3 bytes. Writing a new request
  also clears it.
- **Attention:** one or more causes are set. They are reported in STATUS
  byte 3 and cleared by reading STATUS.

| Cause bit | Meaning |
| --- | --- |
| 0x01 | EtherCAT state changed (includes DOWN -> IDLE after boot) |
| 0x02 | entered FAULT |
| 0x04 | no_frame / overrun / wkc_low counters grew while cycling |
| 0x08 | PHY presence on MDIO changed |

Suggested grblHAL handling: on an EC_IRQ falling edge (or level, from a
low-priority task, never the stepper ISR), read the response if a request is
outstanding, otherwise read STATUS.

## SPI header flags

The same state rides in the header of every cyclic SPI frame the
daughtercard sends (every 250 us at 4 kHz), so grblHAL's SPI-complete handler
can see it without touching I2C:

| Field | Meaning |
| --- | --- |
| `flags u8` | bit0 reply ready, bit1 attention (same as EC_IRQ's two sources) |
| `reply_seq u8` | `seq` of the last published I2C reply |
| `ec_state u8` | as STATUS byte 0 |

(Firmware: `ufc_i2c_flags()` and `ufc_i2c_reply_seq()`. The SPI frame
itself is specified with the link work.)

## Testing without a controller

The USB shell has `i2c <cmd> [payload bytes...]`, which builds a request
frame (seq and CRC added), runs it through the same handler as the wire, and
prints the decoded response. For example:

```
i2c 0x01                      PING
i2c 0x02                      STATUS
i2c 0x13 "ec.cycle_ns"        PARAM_FIND (quoted text is sent as ASCII)
i2c 0x11 0x00 0x00            PARAM_GET index 0
i2c 0x30 "stats"              SHELL_EXEC, then
i2c 0x31 0x00 0x00            SHELL_READ offset 0
```
