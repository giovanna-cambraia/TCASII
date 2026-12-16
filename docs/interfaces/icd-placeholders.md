# Interface placeholders (v1)

Status date: 2026-12-15.

No interface control document (ICD) exists for this project. Every interface
below is a **placeholder** that was written so that the code and its tests could
be built. Each one is marked `[VERIFY]` in the source. This file lists them in
one place, says where each lives, and says what has to be checked and what
changes when it is.

Rule: a value in this file may be replaced only by a value taken from a real
document (the standard, the installation ICD, the part's manual). It is never
"corrected" from memory.

## 1. Documents that are needed

| Document | Needed for |
|---|---|
| RTCA DO-185B / EUROCAE ED-143 (TCAS II v7.1 MOPS) | thresholds, logic, timing of interrogations, the altitude and range rules |
| ARINC 429 (the specification) and the **ICD of the installation** | label list, scaling, bit order, SSM use, update rates |
| ARINC 735 family (a folder `docs/interfaces/arinc735` exists for it) | TCAS equipment interfaces [VERIFY which part applies] |
| Transceiver / transponder ICD | the Mode S mailbox, timestamp reference points, interrogation schedule |
| Display and audio ICD | the display frame, the audio codes, the annunciations |
| SoC reference manual | device addresses, watchdog, clock, interrupt wiring, memory map |
| Arm Cortex-R52 Technical Reference Manual (document 100026), Cortex-R52 Programmer's Guide (109997), Armv8-R AArch32 architecture supplement | reset state, system registers, MPU encodings, barriers |

## 2. ARINC 429, ownship sensors

*Where:* `src/c/drivers/arinc429/tcas_a429_drv.h`; Ada twin `src/bindings/tcas-a429_port.ads`;
decoder `src/ada/decoder/tcas-a429_decoder.ads`.

**Word layout assumed** (bit 0 is the least significant bit of the 32-bit word):

| Bits | Field | Note |
|---|---|---|
| 0 to 7 | label | arrives bit-reversed; the driver reverses it |
| 8 to 9 | SDI | 0 to 3 |
| 10 to 28 | data | 19-bit BNR, two's complement |
| 29 to 30 | SSM | 00 failure warning, 01 no computed data, 10 functional test, 11 normal |
| 31 | parity | the whole word must have **odd** parity |

*Check:* the bit order that the real ARINC 429 controller delivers.

**Labels and scaling assumed** (placeholders, taken as octal in comments):

| Signal | Label (octal / hex) | Divisor | Resolution |
|---|---|---|---|
| pressure altitude | 203 / `0x83` | 2 | 0.5 ft per count |
| radio altitude | 164 / `0x74` | 32 | 1/32 ft per count |
| altitude rate | 212 / `0x8A` | 8 | 1/8 ft/min per count |

*Check:* each label number, the data format (BNR or not), the scale, the sign and
the range against the installation ICD. The driver accepts only BNR words with
SSM "normal"; every other SSM is rejected with its own code.

**Receive FIFO registers** (8 bytes):

| Offset | Register | Bits |
|---|---|---|
| 0 | status | bit 0 FIFO not empty; bit 1 overrun (words lost since the last read) |
| 4 | data | reading pops one word |

**Limits:** 128 words taken per cycle (`TCAS_A429_MAX_WORDS_PER_CYCLE`, `Max_Words`
in `Tcas.Cycle_Api`); label filter of up to 16 entries.

*Changes when this is verified:* the three label constants in the driver header,
the port package, `tcas_exec_cfg.h` and the decoder's divisors; `test_a429_drv`,
`test_a429_decoder`, `check_a429_layout`, and the ARINC word builder in
`tests/integration/exec_host/test_exec.c`.

## 3. Mode S, intruder replies

*Where:* `src/c/drivers/modes_s/tcas_modes_drv.h`; Ada twins
`src/bindings/tcas-modes_port.ads`, parser `src/ada/decoder/tcas-modes_parser.ads`.

**What the parser accepts (and what it assumes):**

| Item | Assumed value |
|---|---|
| Formats | DF 0 (7 bytes) and DF 16 (14 bytes) only; no DF 11, no DF 17 |
| CRC | CRC-24, generator `0x1FFF409` |
| Address | recovered as CRC xor the AP field; must equal the address interrogated |
| Altitude | 13-bit AC code; only M = 0 and Q = 1 (25 ft steps), altitude = N * 25 - 1 000 ft; N = 0 treated as "no altitude" |
| Range | `(round trip - 128 000 ns)` at c/2, as `49 178 553 / 100 000 000` ft per ns; above 150 000 ft is rejected |

*Check:* every row against DO-185B and the transceiver ICD. In particular the
reply delay (128 000 ns), the reference points of the two timestamps that give the
round trip (the architecture document's RISK-001), the altitude-code rules (the
standard treats N = 0 differently, and Gillham coding is not implemented), and
which formats a TCAS unit must handle.

**Frame handed to the parser** (24 bytes): data (14 bytes) at 0, length at 14,
status at 15, round trip (ns) at 16, bearing (hundredths of a degree) at 20,
valid at 22, reserved at 23.

**Mailbox registers** (36 bytes):

| Offset | Register | Note |
|---|---|---|
| 0 | status | bit 0 reply ready, bit 1 overrun, bit 2 measurement valid |
| 4 | length | reply length in bytes |
| 8 | round trip | nanoseconds |
| 12 | bearing | hundredths of a degree |
| 16 | control | writing 1 acknowledges the reply and frees the mailbox |
| 20 to 33 | data | 14 bytes, first byte received first |
| 34 | reserved | 16 bits |

The transceiver does not change the mailbox while "ready" is set, and a reply that
arrives in the meantime is lost and sets "overrun".

**Interrogation:** v1 has **no transmit side**. The executive walks a fixed list of
four FAKE addresses and pairs reply *n* with entry *n* (`tcas_exec_cfg.h`). The
real interrogation schedule, and how the transceiver reports which aircraft
answered, come from the transceiver ICD (OI-13).

*Changes when this is verified:* the parser, `Tcas.Config` (reply delay, range
conversion), the driver, the mailbox type, `tcas_exec_cfg.h`, `tcas_exec.c` (the
pairing), and `test_modes_drv`, `test_modes_parser`, `check_modes_layout` and the
reply builder in `test_exec.c`.

## 4. Display and audio

*Where:* `src/c/drivers/display/tcas_display_drv.h`; Ada twins
`src/bindings/tcas-display_port.ads`, formatter `src/ada/display/tcas-display.ads`.

**Frame** (20 bytes): slant range (ft, 32 bits) at 0, relative altitude (ft,
signed 32 bits) at 4, bearing (16 bits) at 8, RA target rate (ft/min, signed 16
bits) at 10, mode at 12, advisory at 13, audio at 14, intruder class at 15,
intruder valid at 16, reserved 8 bits at 17, reserved 16 bits at 18.

**Codes assumed:**

| Field | Values |
|---|---|
| mode | 0 standby, 1 TA only, 2 TA and RA |
| advisory | 0 none, 1 climb, 2 descend |
| audio | 0 none, 1 "Traffic, traffic", 2 "Climb, climb", 3 "Descend, descend", 4 "Climb, climb now", 5 "Descend, descend now", 6 "Clear of conflict" |
| intruder class | 0 other, 1 proximate, 2 traffic advisory, 3 resolution advisory |

**Unit registers** (32 bytes):

| Offset | Register | Note |
|---|---|---|
| 0 | status | bit 0 READY |
| 4 | slant | feet |
| 8 | relative altitude | 32-bit two's complement |
| 12 | bearing | low 16 bits |
| 16 | rate | low 16 bits two's complement, upper 16 bits written as 0 |
| 20 | flags | mode in bits 0 to 7, advisory 8 to 15, class 16 to 23, intruder valid 24 to 31 |
| 24 | audio | code 0 to 6 |
| 28 | control | bit 0 COMMIT (written last), bit 1 FAIL |

*Check:* the whole layout, the audio phrases and their repetition, the FAIL
annunciation, how a TA list is shown (v1 shows only the selected intruder), against
the display and audio ICD.

*Changes when this is verified:* the port package, the driver header, `Tcas.Display`
(OI-10) and `test_display`, `test_display_drv`, `check_display_layout`.

## 5. Watchdog and cycle clock

*Where:* `src/c/hal/watchdog/tcas_wdg.h`, `src/c/hal/timer/tcas_timer.h`.

| Device | Assumed |
|---|---|
| Watchdog | one 4-byte write-only register; a kick is the key `0xA5A5A5A5` then the key `0x5A5A5A5A`, with no other write between; the timeout is **unspecified** |
| Clock | one 4-byte read-only register, free-running, 32 bits, 1 tick = 1 microsecond; wraps about every 71.6 minutes |
| Cycle | 1 000 000 microseconds; a start later than the period plus 50 000 microseconds is late |
| Phase deadlines | 150 000, 450 000, 750 000, 900 000, 1 000 000 microseconds after the start; the watchdog may be kicked from 900 000 |

*Check:* the keys and their order, the timeout (it must be longer than a cycle with
margin and short enough to catch a stall), whether the watchdog is already running
at the safe state (OI-22), the tick rate and width against the SoC clock tree.

*Changes when this is verified:* the two headers and their tests (`test_wdg`,
`test_timer`, `check_timer_consts`), `Tcas.Config` windows and `Time_Ms`, and the
executive.

## 6. Memory map and the MPU

*Where:* `src/c/bsp/cortex_r52/tcas_memmap.h`, `src/c/hal/mpu/tcas_mpu.h`,
`config/linker/link.ld`.

| Region | Range | Rights | Holds |
|---|---|---|---|
| CODE_CORE | `0x00000000` to `0x0007FFFF` | read-only, privileged | core code |
| CODE_DRV | `0x00080000` to `0x0008FFFF` | read-only, any | driver code |
| RODATA | `0x00090000` to `0x0009FFFF` | read-only, privileged | core constants, initial data |
| DATA_CORE | `0x20000000` to `0x2000FFFF` | read-write, privileged | core data, core stack |
| DATA_DRV | `0x20010000` to `0x2001FFFF` | read-write, any | driver data, driver stack, boundary frames |
| DEV_IO | `0x40000000` to `0x4000FFFF` | read-write, any, device | ARINC 429, Mode S, display |
| DEV_SUP | `0x40010000` to `0x4001FFFF` | read-write, privileged, device | watchdog, clock |

Limits are inclusive, on 64-byte granules. The addresses are duplicated in
`link.ld`.

**Device addresses used by the executive** (`tcas_exec_cfg.h`): ARINC 429
`0x40000000`, Mode S mailbox `0x40000100`, display `0x40000200`, watchdog
`0x40010000`, clock `0x40010100`.

**MPU words assumed:** base word = base | AP << 2 | XN << 1; limit word = limit
(low 6 bits cleared) | attribute << 1 | enable; attribute word `MAIR0 =
0x000004FF` (index 0 normal memory `0xFF`, index 1 device memory `0x04`);
system-control bits M = 0 and BR = 17; 16 slots.

*Check:* every address and size against the SoC memory map; the base-register bit
layout (OI-18); the attribute encodings; the number of MPU slots; whether the EL1
MPU works with no EL2 MPU set up (OI-19).

*Changes when this is verified:* `tcas_memmap.h`, `link.ld`, `tcas_exec_cfg.h`,
`tcas_mpu.h`/`.c`, `tcas_bsp_mpu.c`, and the hand-worked words in `test_mpu`,
`test_memmap` and `test_bsp_mpu`.

## 7. Processor registers and start-up

*Where:* `startup.c` (checks V1 to V13), `tcas_bsp_mpu.c` (checks M1 to M7).

| ID | Assumed | Check against |
|---|---|---|
| V1 | the core leaves reset in Hyp mode (mode value `0x1A`) | TRM, reset state |
| V2, V3 | vector base for Hyp and `HCR = 0` | TRM, `HVBAR`, `HCR` |
| V4 | return to SVC mode with `0x1D3` through the exception-return register pair | TRM and architecture supplement |
| V5 | `SCTLR` clear mask `0x3005`, vector base for EL1 | TRM, `SCTLR` bit positions |
| V6 | one vector table for both levels, 32-byte aligned, offsets `0x00` to `0x1C` | TRM, exception entry |
| V7, V8 | system mode shares the stack pointer with user mode; user mode is `0x1D0` | architecture supplement |
| V9 | SVC entry state | architecture supplement |
| V10 | soft float, no floating-point state saved | project decision |
| V11 | linker section and symbol names | `link.ld` (checked by `check_map.sh`) |
| V12 | compiler flags | the toolchain actually used |
| V13 | the watchdog is running at the safe state | SoC manual |
| M1 to M5 | the coprocessor encodings of the slot select, base, limit, memory-attribute and system-control registers, and the barrier forms | TRM register pages |
| M6, M7 | the attribute bytes; the compiler option for the CPU | TRM; the toolchain |

## 8. How to close an item

1. Take the value from the named document, and write the document, its revision and
   the page in the source file next to the value.
2. Change the placeholder, remove its `[VERIFY]` mark, and change the hand-worked
   values in the tests listed under "Changes when this is verified".
3. Run the bundle. A cross-check or a test that fails shows what still had the old
   value.
4. Mark the row closed here, and in `docs/verification/open-items.md`.