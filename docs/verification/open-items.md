# Open items of v1

Status date: 2026-12-15. State described: tag `v1-host-green`, plus the
README and licence written after it.

This is the complete list of what v1 does not do, does not prove, or does
with a known weakness. The README (section 7) holds the short version. Every
item has a number (OI-nn) so that the v2 plan and the traceability document
can point at it.

## How to read it

Severity:

| Level | Meaning |
|---|---|
| **High** | Can produce a wrong or lost advisory, invalidates a claim of conformity, or blocks the target build. Must be closed before the software is used for anything beyond development. |
| **Medium** | Reduces the assurance that v1 gives, or can break the build or the target in a way that is understood but not yet shown. |
| **Low** | Simplification with safe behaviour, documentation, housekeeping. |

"Where" names the files that carry the item. "v2 action" is what closes it.
Items marked *[unconfirmed]* are edits or states that the author may already
have done; the list does not know.

Count: 12 High, 16 Medium, 9 Low, 37 in total.

## A. Safety-relevant behaviour

| ID | Sev | Item | Where | v2 action |
|---|---|---|---|---|
| OI-01 | High | **Altitude fail-safe.** When the pressure altitude is invalid, the decoder publishes 0 ft. The scheduler still passes that value to the threat logic. The level falls to 2 (traffic advisories only), but intruders are classified against an ownship at 0 ft, so a real traffic advisory can be lost. A test pins this behaviour. | `Tcas.A429_Decoder`, `Tcas.Scheduler.Run_Cycle`, `tests/integration/test_integration.adb` | Hold the last good altitude with an age limit, or inhibit advisories while the altitude is invalid. Change the test with it. |
| OI-02 | Medium | An invalid ownship vertical rate is treated as level flight (rate 0). | `Tcas.Scheduler`, `Tcas.Cycle_Api` (`Empty_Own`) | Decide the safe behaviour with the safety assessment (inhibit, or hold the last rate with an age limit). |
| OI-03 | Medium | The relative altitude shown on the display is computed against the ownship pressure altitude even when it is invalid (the decoder's 0 ft). | `Tcas.Display.Format`; pinned by `tests/unit/ada/test_display.adb` | Show no relative altitude, or mark it invalid, when the ownship altitude is invalid. |
| OI-04 | Medium | **Ownship data freshness** means only "a decoded word arrived in this cycle". The 200 ms limit `Max_Sensor_Age_Ms` is not applied, because the words carry a cycle number and not a time. When several words with one label arrive, the last decoded one wins. | `Tcas.Cycle_Api.Ownship`, `Tcas.Config` | Timestamp the words in the driver, apply the age limit, and define which word of a label wins. |
| OI-05 | Medium | **Executive refusal policy** (all `[VERIFY]` with the safety assessment). A late cycle or a missed phase deadline is counted and reported as degraded, but the result is still shown. A FAIL annunciation that the display refuses is only counted. A stuck clock ends the cycle without a kick. | `src/c/exec/tcas_exec.c`, `tcas_exec.h` | Decide each case with the safety assessment and document it as a requirement. |

## B. Logic and conformity with DO-185B

| ID | Sev | Item | Where | v2 action |
|---|---|---|---|---|
| OI-06 | High | **The logic is a simplification of DO-185B.** Plain tau with a separate distance test instead of modified tau. No hysteresis in the sensitivity level. Tracks dropped by time, not by missed interrogations. Only Climb and Descend (no Maintain, Level Off, Do Not Climb, Do Not Descend, Increase). No inhibit of Descend near the ground. One threat at a time. No Mode S coordination with the intruder. The reversal test uses the separation goal only. The non-crossing sense uses current, not projected, altitudes. Ties go upward. | `Tcas.Threat`, `Tcas.RA`, `Tcas.RA_State`, `Tcas.Sensitivity`, `Tcas.Tracker` | Implement the standard logic and verify it against DO-185B-style encounter scenarios. |
| OI-07 | High | **Every threshold and constant is a placeholder `[VERIFY]`:** the TA and RA tables for levels 1 to 7, the level boundaries (1 000, 2 350, 5 000, 10 000, 20 000 ft), the pilot response (5 s, 1 500 ft/min), `RA_Clear_Cycles` (2), `Max_Track_Age_Ms` (5 000), the Mode S reply delay (128 000 ns), the proximate limits (36 456 ft, 1 200 ft). | `Tcas.Config` | Check each value, line by line, against the controlled copy of the standard. The tests that quote them change with them. |
| OI-08 | Medium | **Mode S parser simplifications.** Only DF 0 and DF 16. No DF 11 or DF 17. No Gillham (100 ft) altitude. An altitude code of 0 is treated as "no altitude" (the standard says -1 000 ft). The vertical status bit is ignored. One fixed reply delay. | `Tcas.Modes_Parser`, `Tcas.Modes_Port` | Implement the missing formats and the exact altitude rules. |
| OI-09 | Medium | **Table full.** Replies that find no free slot are dropped and counted. The "nearest range first" policy is not implemented. | `Tcas.Tracker.Update`, `Tcas.Scheduler.Run_Cycle` | Implement the priority by range. |
| OI-10 | Medium | **Display simplifications.** Only the selected intruder is shown (no traffic list). An RA phrase is spoken once, with no repetition. A TA present when an RA clears is never announced. A change of the selected TA aircraft does not repeat "Traffic, traffic". The TA phrase can play while an advisory is held. The frame layout is a placeholder. | `Tcas.Display`, `Tcas.Display_Port`; pinned by `test_display.adb` | Build the traffic list, the repetition timer, and the layout from the display ICD. |
| OI-11 | Low | **Structure notes.** `Run_Cycle`'s postcondition does not state that the event agrees with the advisory, so `Output_Ok` cannot be proved after it. `Cycle_Api` tests it at run time. Phases 2 and 3 share one core call (two deadline checks back to back). `Used_Own` is a second copy of the ownship data. The counters of `Cycle_Api` and of the executive are not exported. | `Tcas.Scheduler`, `Tcas.Cycle_Api`, `tcas_exec.c` | Strengthen the postcondition and prove it. Split the call when the schedule needs it. Export the counters for the built-in test. |

## C. Interfaces and hardware

| ID | Sev | Item | Where | v2 action |
|---|---|---|---|---|
| OI-12 | High | **No interface control document exists. Every hardware detail is a placeholder:** the ARINC 429 FIFO, the Mode S mailbox, the display and audio unit, the watchdog registers and keys, the clock (1 MHz, 32-bit), the MPU encodings, the attribute values, the device addresses. | the six C driver and HAL headers, `tcas_memmap.h`, the three `src/bindings/*_port.ads` | Write the ICDs with the real hardware, then replace each value. `docs/interfaces/icd-placeholders.md` lists them. |
| OI-13 | High | **There is no Mode S transmit side.** The driver only receives. The executive makes one receive attempt per entry of a fixed list of fake addresses and pairs reply *n* with entry *n*. A mismatched reply is rejected (safe), but valid traffic can be lost. | `tcas_modes_drv.h`, `tcas_exec_cfg.h`, `tcas_exec.c` | Add the transmit driver (`tcas_modes_interrogate`, a fifth trampoline call) and an interrogation schedule from the transceiver ICD. |
| OI-14 | Medium | **Executive configuration is placeholder:** the five device addresses, the label list, the four fake interrogation addresses. Phase 1 has no start delay and no wait for answers. | `src/c/exec/tcas_exec_cfg.h`, `tcas_exec.c` | Replace with the installation values. Add the windows of a real transceiver. |
| OI-15 | Medium | **The core API cannot test its pointers for NULL.** The parameters are passed by reference, so the C side must never pass NULL. The context block is a placeholder size (8 192 bytes) against 6 368 measured. | `src/bindings/tcas-cycle_api.ads`, `tcas_cycle_api.h`, `tcas_exec.c` | Keep the checks in the C wrapper and add a test that forces each one. Re-measure the context at each release (a floor is checked at compile time). |

## D. Target build, boot and privilege

None of this has run on a target, an emulator, or a real ARM assembler.

| ID | Sev | Item | Where | v2 action |
|---|---|---|---|---|
| OI-16 | High | **The target side has never been assembled, linked or run:** the assembler of the reset handler, the vector table, the EL2 to EL1 drop, the trampoline, the inline assembler of the MPU port, the linker script, the map check. Only the host form of `startup.c` has been compiled (syntax only). | `startup.c`, `tcas_bsp_mpu.c`, `config/linker/link.ld`, `tools/scripts/check_map.sh` | Install the ARM toolchain, run the six target steps of the bundle, and fix what they report. Then boot in an emulator that models the R52. |
| OI-17 | High | **Privilege isolation is unverified.** The drivers are meant to run unprivileged through the trampoline and to fault if they touch the core. The host build has no privilege switch and skips the region checks. Only the POLICY of the memory map is tested (on the host, with a pure function). | `startup.c`, `tcas_el0.h`, `tcas_mpu.c`, `tcas_memmap.c` | Show the fault itself on the target or in an emulator: a driver writing into core data must take a data abort. |
| OI-18 | High | **MPU base register layout doubt.** `tcas_mpu.h` builds the base word as `base + SH<<4 + AP<<2 + XN<<1`. The Armv8-R AArch32 layout may differ (possibly SH in bits 4:3, AP in 2:1, XN in bit 0). If so, `tcas_mpu_prbar` and the hand-worked words of `test_mpu`, `test_memmap` and `test_bsp_mpu` all change. | `tcas_mpu.h`, `tcas_mpu.c`, three tests | Check the register page of the Cortex-R52 manual first. |
| OI-19 | High | **Everything that needs the Cortex-R52 manual is unverified:** the reset state (assumed Hyp mode), `HCR = 0` and whether the EL1 MPU works with no EL2 MPU set up, every register encoding and bit position, the barrier sequence, the MAIR values. These are tables V1 to V13 in `startup.c` and M1 to M7 in `tcas_bsp_mpu.c`. | `startup.c`, `tcas_bsp_mpu.c` | Get Arm document 100026 (Cortex-R52 TRM), 109997 (programmer's guide) and the Armv8-R AArch32 supplement. Check each row of the tables and mark it closed. |
| OI-20 | High | **The Ada core has never been compiled for the target.** There is no bare-board runtime (`runtime/ravenscar_r52` is empty). Whether the runtime needs `adainit` before the first call is open (`TCAS_EXEC_NEEDS_ADAINIT` is 0). | `runtime/`, `tcas_exec_cfg.h`, `Tcas.Cycle_Api` | Build a Ravenscar runtime for the R52, cross-compile the core, and check elaboration. |
| OI-21 | Medium | **The linker script duplicates the memory map** (written once in `link.ld`, once in `tcas_memmap.h`), identifies driver code by object file name, puts `libgcc` in the driver region, and keeps the initial values of `.data` inside the 64 KB constant region. | `link.ld`, `tcas_memmap.h`, `check_map.sh` | Run the map check on a real image. Consider generating one file from the other. |
| OI-22 | Medium | **Fault handling is minimal.** A driver fault halts the unit and relies on the hardware watchdog reset, with no FAIL annunciation on that path. A bad SVC or an unexpected Hyp trap goes to the same halt. The safe state assumes the watchdog is already running, and the hardware timeout is unspecified. | `startup.c`, `tcas_wdg.h` | Decide the behaviour with the safety assessment. Verify the watchdog start-up with the SoC manual. |
| OI-23 | Medium | **Stacks are unmeasured.** Core 16 KB and driver 4 KB are placeholders. The only guard is that each stack sits at the start of its region, so an overflow leaves it. | `link.ld`, `analysis/stack/` (empty) | Run a stack analysis on the target image and size both stacks. |
| OI-24 | Low | **Low-level details.** The privilege switch clears `r2` to `r12` but saves no floating-point state (soft float assumed). Caches are off. There is no data barrier between the last region write and the MPU enable (the sequence is fixed by `test_bsp_mpu`). The 16 MPU slots are the conservative minimum. | `startup.c`, `tcas_bsp_mpu.c` | Revisit with the manual (see OI-19). |

## E. Verification activities and documents

| ID | Sev | Item | Where | v2 action |
|---|---|---|---|---|
| OI-25 | High | **Not done at all:** structural coverage (MC/DC), fuzzing of the parsers, fault injection, worst-case execution time (the 60-slot search per reply times 256 replies, the 64-bit divisions of the tracker), stack analysis, hardware-in-the-loop, DO-185B-style encounter scenarios, system and robustness tests. | `tests/coverage`, `tests/fuzz`, `tests/system`, `tests/robustness`, `sim/`, `analysis/` (all empty) | Plan and run each activity (Level B needs MC/DC and a timing argument). |
| OI-26 | High | **Security is not implemented.** The signed boot and the anti-rollback (REQ-005) do not exist. There is no DO-326A or DO-356A analysis. | `src/c/boot/` (empty), `docs/security/` (empty) | Write the security analysis, then the boot. |
| OI-27 | Medium | **Test limits.** Plain-memory fakes cannot prove that a register is read once or written in a given order (only the MPU recorder tests do); the other driver tests can be upgraded to recorders. In the executive test the FIFO and the mailbox are static, a phase overrun inside a cycle cannot be provoked, and the threat-chain test expectation comes from the specification, not from a worked encounter. | `tests/unit/c`, `tests/integration/exec_host` | Add recorders, a controllable clock, and a worked encounter. |
| OI-28 | Medium | **MISRA conformity is not checked by a tool.** No static analysis has run. The deviations (`DEV-1` to `DEV-8` in `startup.c`, `tcas_exec.c`, `tcas_exec.h`, `tcas_el0.h`; and the two `SPARK_Mode (Off)` size functions of `Tcas.Cycle_Api`) are written in the headers but not recorded in a deviation log. | `analysis/misra/` (empty) | Run a MISRA checker, and keep a deviation log with its justifications. |
| OI-29 | Medium | **Requirements are placeholder IDs.** No requirements document exists (REQ-001 to REQ-006 are named in the file headers only). | `docs/requirements/` (empty) | Write the requirements and keep the traceability file in step. |
| OI-30 | Medium | **An unexamined compiler warning** in the anti-spoofing code: `suspicious "mod" value, was ** intended?` at `tcas-modes_parser.adb:146:43`. The proofs and 273 tests pass, so it is probably harmless, but nobody has read the line. *[unconfirmed]* | `src/ada/decoder/tcas-modes_parser.adb` | Read the line, then fix it or write down why it is correct. |
| OI-31 | Low | **Proof evidence is not archived.** The whole-project proof was reported green; its summary was not kept, and the unit counts are known for only some units. Proofs run at level 2. | `build/obj/gnatprove/gnatprove.out` (not versioned) | Copy the summary into `docs/verification/` with the date and commit at each release. |

## F. Process and housekeeping

| ID | Sev | Item | Where | v2 action |
|---|---|---|---|---|
| OI-32 | Low | **Files were lost or never committed.** `tcas-display.adb`, `test_display.adb` and `test_memmap.c` were never in the repository and were rewritten from their specifications. `test_mpu.c` was truncated on disk and restored from git. | git history | Commit before and after each edit. The v1 files are now committed (tag `v1-host-green`). |
| OI-33 | Low | `TCAS_STATIC_ASSERT` is still defined in six headers (`tcas_mpu.h`, the three drivers, `tcas_wdg.h`, `tcas_timer.h`) as well as in `tcas_common.h`. The copies are identical, so it compiles. The edit that removes them was not applied to the copies seen. *[unconfirmed]* | the six headers | Replace each local definition by `#include "tcas_common.h"`. |
| OI-34 | Low | A stray duplicate of `check_timer_consts.c` sits in a C source folder, which is why `exec_host.gpr` has to exclude that name. | `src/c/hal/timer/` (check with `find`) | Delete the stray copy and drop the exclusion. |
| OI-35 | Low | **Naming and duplication.** The helper `sat_inc` is copied into each C file on purpose. `ERR_TIMESTAMP` means "no valid hardware measurement" (timestamp or bearing) while an Ada comment says "no hardware timestamp". The word "partition" meant two things in the early architecture document (spatial partitions and code layers). | C drivers, `Tcas.Modes_Port` | Align the wording when the ICDs exist. |
| OI-36 | Low | On this machine `gnatprove` needs `TEMP` and `TMP` set to a plain folder (`C:\tmp`), because of the 8.3 short path of the user profile. | environment | Document in the build notes (done in the README). |
| OI-37 | Low | **Small edits whose status is unknown** *[unconfirmed]*: the decoder style lines (`tcas-a429_decoder.adb` line 108, `.ads` line 109), the `.core_rodata` entry in the `nreq` list of `check_map.sh`, and the three comment edits of `tcas_el0.h`. | those files | Apply, or confirm they are done. |

## Fixed during v1 (kept for the record)

| What | How it was found |
|---|---|
| `test_program_twice` expected one differing event in the second MPU program; three differ | `test_bsp_mpu` run (15 of 16) |
| `test_overlap_one_granule_and_adjacent` used a limit that was not 64-byte aligned | `test_mpu` run, read from the failing function |
| `tcas-display.adb` missing | the first full compile of the Ada core |
| `test_display.adb` missed two `use type` clauses | its first compile |
| `exec_host.gpr` compiled a plain program with its own `main` | the first build of the host test |
| `Cycle_Api` termination and `Global` contracts were assumed, not declared | the first `gnatprove` check |
| `check_map.sh` required a section that a minimal link drops | review before the first run |