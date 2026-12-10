# uFlexiCAT: SOEM on RP2350 with a PIO RMII MAC

EtherCAT MainDevice firmware for the uFlexiCAT daughtercard: an RP2350
(RP2354) at 200 MHz with a LAN8720A PHY driven by
[pico-raw-rmii-link](https://github.com/andrewmarles/pico-raw-rmii-link)
(PIO + DMA, no hardware MAC). This directory holds the board support, the
DC-locked cyclic engine and the bring-up apps. The SOEM port itself is in
`osal/pico`, `oshw/pico` and `cmake/PICO.cmake`.

Status: builds clean with Pico SDK 2.2.0 and 2.3.1. Tested on a bare Pico 2
with TX->RX jumpers (no PHY, no slaves), see [Hardware test results](#hardware-test-results).
**Not yet run on the daughtercard, with a LAN8720A, or against a real slave.**

## Build

```sh
git submodule update --init ports/uflexicat/lib/pico-raw-rmii-link
cmake -S ports/uflexicat -B build/uflexicat -G Ninja -DPICO_SDK_PATH=/path/to/pico-sdk
ninja -C build/uflexicat
```

**VS Code (Windows):** check out this branch with the submodule, then
`File > Open Folder` on `ports/uflexicat` (not the SOEM root, which is the
host library build). In the Raspberry Pi Pico extension use **Import
Project** on that folder. The extension then supplies SDK 2.2.0, the 14.2
toolchain and its own CMake. SOEM needs CMake 3.28 or newer, so an older
system CMake on the PATH won't work. **Compile Project** builds
`build/ufc_console.uf2`. Tested with SDK 2.2.0 and 2.3.1.

A plain build produces only `ufc_console.uf2`, the main firmware with the
command shell. Add `-DUFC_BUILD_BRINGUP_APPS=ON` to also build the scripted
bring-up apps `ufc_phy_loopback`, `ufc_slaveinfo` and `ufc_dc_sync_test`.
Console is USB CDC. Each app waits a few seconds for the port to open.

Options (pass as `-D...` in `CFLAGS` or add to the target):

| Define | Default | Meaning |
| --- | --- | --- |
| `UFC_REFCLK_PHASE` | 0 | REF_CLK phase vs. TX data, 0..3 × 5 ns |
| `UFC_RX_SAMPLE_DELAY` | 3 | RX sample point after SFD, sysclk cycles (5 ns) |
| `UFC_PIN_DEBUG` | -1 | Scope marker GPIO, high from cycle start to frame back |
| `UFC_CYCLE_NS` | 250000 | Cycle time (4 kHz) |
| `UFC_SYNC0_SHIFT_NS` | 125000 | SYNC0 shift after the DC cycle boundary |
| `UFC_SAFEOP_SETTLE_CYCLES` | 6000 | Cycles in SAFE_OP before requesting OP |

Override the rmii-link checkout with `-DPICO_RMII_LINK_PATH=...`.

Toolchain note: Ubuntu's packaged `arm-none-eabi` newlib does not define the
64-bit `PRIx64` macros. The ARM GNU toolchain (as installed by the Pico VS
Code extension) is fine. With Ubuntu's toolchain, configure with
`CFLAGS=-D__int64_t_defined=1`.

## Board (common/ufc_board.h)

| Function | Pins |
| --- | --- |
| RMII TX (TXD0, TXD1, TX_EN) | GP12, GP13, GP14 |
| RMII RX (RXD0, RXD1, CRS_DV) | GP15, GP16, GP17 |
| REF_CLK (PIO, sysclk/4) | GP18 |
| PHY nRST (pull-down on board) | GP1 |
| MDC / MDIO | GP19 / GP20 |
| SPI0 to grblHAL (later): SCLK, MOSI, MISO, CS0 | GP2, GP3, GP4, GP5 |
| I2C1 SDA / SCL | GP6 / GP7 |
| EC_IRQ (was DAT_RDY) | GP8, active low, to grblHAL |

Checked against schematic rev A3 (2026-12-07). The module is a Pico 2
(RP2350A), so `PICO_BOARD=pico2` is correct.

The PHY is held in reset until the PIO REF_CLK has run for 1 ms.

## Command shell (`ufc_console`)

A USB-CDC shell on core 0. Core 1 owns RMII and SOEM, and the shell reaches
it only through a request channel (`ufc_ec_request`). Core 1 picks requests
up in its idle loop or in the cycle slack, so the shell never holds a lock
the 4 kHz loop needs. Type `help` for the list.

| Group | Commands |
| --- | --- |
| system | `version`, `uptime`, `clocks`, `reboot`, `bootsel` |
| config | `params [prefix]`, `get <name>`, `set <name> <value>` |
| phy | `phy`, `mdio r/w`, `loopback on/off`, `lbtest [n]`, `sweep [n] [max]` |
| i2c | `i2c <cmd> [bytes|"text"]`: run one I2C protocol request locally |
| ethercat | `scan`, `start [dry]`, `stop`, `state safeop/op/init`, `slaves`, `sdo r/w ...`, `stats [clear]` |

Parameters (`params` lists them with ranges): `ec.cycle_ns`,
`ec.sync0_shift_ns`, `ec.dc`, `ec.auto_op`, `ec.settle_cycles`,
`ec.sync_offset_ns`, `ec.kp`, `ec.ki`, `ec.debug_gpio`, `rmii.rx_delay`,
`rmii.refclk_phase`, `phy.addr`. Each one has a guard:
- anytime
- not in OP
- idle only: refused while cycling, and takes effect at the next `start`

SDO transfers are refused in OP. In SAFE_OP they work, but they stall the
process data while they run.

**Extending.** Commands and parameters are registered per module, so a new
feature adds its own table without touching the shell:

```c
static int cmd_foo(int argc, char **argv) { ...; return 0; }
static const ufc_shell_cmd_t foo_cmds[] = {
    { "foo", "<n>", "does foo", cmd_foo },
};
static int32_t foo_gain = 5;
static const ufc_param_t foo_params[] = {
    UFC_PARAM_I32("foo.gain", &foo_gain, 0, 10, UFC_PARAM_NOT_OP, NULL, "foo gain"),
};
void foo_shell_init(void) { UFC_SHELL_REGISTER_GROUP(foo_cmds, "foo"); UFC_PARAM_REGISTER(foo_params); }
```

Then call `foo_shell_init()` from `apps/console/main.c`. Anything that
touches SOEM or RMII becomes a new `UFC_REQ_*` handled in `ufc_ec.c`. The
parameter layer (`ufc_param_set_value` / `ufc_param_get_value`, by name or
index) is also the hook for the planned I2C config channel from grblHAL, so
both paths share the same range checks and state guards.

## I2C command and debug channel

`ufc_console` is also an I2C target on GP6/GP7 (I2C1) for grblHAL: parameter
get/set by index, a status block, EtherCAT state requests, SDO access and a
tunnel to this shell. The address is a build option because the FlexiHAL bus
also carries the FlexiGPIO expander and an EEPROM:
`-DUFC_I2C_ADDR=0x2A` (default). Protocol: [docs/i2c_protocol.md](docs/i2c_protocol.md).

Without a controller, `i2c` runs a request through the same handler, e.g.
`i2c 0x01` (PING), `i2c 0x02` (STATUS), `i2c 0x30 "stats"` then
`i2c 0x31 0 0` (shell tunnel).

## Testing without a PHY

Jumper TX to RX on a bare Pico 2: GP12->GP15, GP13->GP16, GP14->GP17.

- `lbtest 10000` and `sweep` check PIO TX, oversampled RX, DMA ring and CRC.
- `scan` should answer "no slaves" quickly. That is SOEM's full detect path
  (BWR/BRD, index matching, nicdrv), with every datagram returning WKC 0.
- `start dry` cycles a 16-byte LRW at `ec.cycle_ns` with no slaves, plus an
  AL-status read in the slack every 400 cycles. After a while, `stats` should
  show `no_frame 0`, `overruns 0`, a steady `rtt` and `timer DWT`. `stop` ends it.

## Hardware test results

2026-12-09/10, `ufc_console` on a bare Pico 2 (RP2350A, 200 MHz, 1.15 V,
running from SRAM), SDK 2.3.1, TX->RX jumpers as above, no PHY, no slaves.

| Test | Result |
| --- | --- |
| REF_CLK on GP18 (PIO, 12 mA fast slew) | 50 MHz, clean edges on the scope |
| `lbtest 1000` | 1000/1000 ok, 0 CRC errors |
| `sweep` (1000 frames per point) | passes at `rmii.rx_delay` 3..6 for every `rmii.refclk_phase` 0..3, fails at 0..2 and 7+. That is the whole 4-sample bit, as expected with zero-skew jumpers |
| `scan` | "no slaves (wkc 0)", immediately |
| `start dry` at 4 kHz, 76,456 cycles | `no_frame 0`, `overruns 0`, 0 CRC errors; RTT 12.6..14.9 us; cycle-start late max 60 ns (DWT) |
| GP14 (TX_EN) on the scope | one 5.76 us frame (72 B incl. preamble) every 250 us |

Found and fixed during these tests:
- RX left trailing dibits in the ISR, so the next frame was shifted 2 bits
  (exactly 1 frame in 4 passed). Fixed with `mov isr, null` at end of frame
  in both RX programs (pico-raw-rmii-link).
- Running from XIP flash, RTT max was 59..109 us (cache misses when core 0's
  USB/shell code evicted the cycle path). Running from SRAM (`copy_to_ram`)
  brought it to 14.9 us.

What these tests do not cover: TX and RX are only checked against each
other, so a fault mirrored on both sides (bit order, CRC) would pass; the
LAN8720A's timing (the `sweep` window will move); real WKCs, DC and state
changes. Those need the daughtercard: PHY ID over MDIO, `sweep` in PHY
loopback, Wireshark on a PC, then `scan`/`start` against a slave.

## Bring-up apps, mapped to the bring-up plan

**Stages 3–4: `ufc_phy_loopback`.** Reads the LAN8720A over MDIO (ID
0007/C0Fx, straps MODE=111 and PHYAD=0, EDPWRDOWN=0) and scans addresses if
address 0 is silent. It then sets BMCR=0x6100 (near-end loopback, 100FD) and
sweeps REF_CLK phase 0..3 × RX delay 0..12 with PRBS frames of 60–1514 bytes,
comparing every byte. It prints the pass matrix, picks the centre of the
widest passing RX window and soaks there. The pass criterion is 10⁶ frames
with zero errors. Keys: `s` sweep, `r` registers, `c` clear.

**Stage 6: `ufc_slaveinfo`.** SOEM's own `samples/slaveinfo/slaveinfo.c`,
compiled unchanged with `main` renamed, so you can diff its output against
Linux slaveinfo on the same slave. It runs with `-map` first. Keys: `m`, `s`
(`-sdo`), anything else for plain output.

**Stages 7–8: `ufc_dc_sync_test`.** Core 1 owns EtherCAT. It configures the
slaves with manual state change, runs `ecx_configdc`, and sets
`ecx_dcsync0(cycle, shift)` on every DC slave before SAFE_OP. It then cycles
at 4 kHz for 1.5 s in SAFE_OP so the slaves' DC loops converge, and requests
OP. Outputs stay zero, so a CiA 402 drive stays disabled. Core 0 prints once
a second: cycles/s, WKC, missed frames, overruns, worst wake-up lateness,
round trip min..max, and DC phase error min..max with the current period
trim. Keys: `o` re-request OP, `i` INIT, `c` clear.

## Cyclic engine (common/ufc_cycle.c)

- Spin-waits on the M33 DWT cycle counter, so the send time has 5 ns
  resolution. If the counter isn't running (Secure-state counting needs
  debug enabled, which stock parts allow), it falls back to the 1 MHz timer
  and the DC test prints which one it uses. This is the "option 1" timer from the design notes, using the
  CPU counter rather than PWM.
- Each cycle runs `pre_send` → send → receive → `post_recv` → DC follow
  → `slack`. The grblHAL SPI process image will plug into `pre_send` and
  `post_recv`. Mailbox and state handling go in `slack`, which must finish
  before the next cycle start or the cycle counts as an overrun.
- The DC follow loop is SOEM's `ec_sync` PI loop (from ec_sample) on
  `ctx->DCtime`. It trims the master period so the frame passes the
  reference clock at `sync_offset_ns` into each DC cycle, and SYNC0 fires
  `shift_ns` later.

## Port notes

- `osal/pico`: monotonic time is the 1 MHz system timer. `osal_current_time`
  is uptime plus 2000-01-01, so DC system time starts at uptime. Mutexes are
  Pico SDK `mutex_t`, safe across cores. `osal_thread_create` can start one
  thread, on core 1.
- `oshw/pico`: send and receive go straight to `rmii_send_frame` and
  `rmii_recv_frame`. The application initialises the PHY and RMII before
  `ecx_init()`, and the ifname is ignored. There is no cable redundancy (one
  port).
- SOEM is sized down in `CMakeLists.txt` (32 slaves, 8 mailboxes).
  `ufc_console` uses about 218 KB of the 512 KB SRAM, code included (it runs
  from SRAM; `-DUFC_RUN_FROM_FLASH=ON` goes back to XIP). No heap: OSAL
  mutexes come from a static pool and nothing links `malloc`.
- Core 1 runs on an 8 KB stack (`ufc_launch_core1`); SOEM's `ecx_map_sii`
  alone needs about 3.1 KB, more than the SDK's 2 KB default.
- To revisit on the daughtercard: the RX end-of-frame handling against the
  LAN8720A's CRS_DV toggling at end of frame (the ISR clear should cover
  it), and the 1.15 V / 200 MHz overclock over temperature.
