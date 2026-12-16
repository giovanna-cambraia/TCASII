# Requirements traceability (v1)

Status date: 2026-12-15. State described: tag `v1-host-green` plus the
documents written after it.

## Read this first

No requirements document exists yet (open item OI-29). The IDs REQ-001 to
REQ-006 are placeholders that appear in the header of every source file. The
"statement" of each requirement below is **the author's reading of those
headers and of the project brief. It is not an approved requirement.** When a
real requirements document exists, this file is rewritten against it.

Counts of tests come from the host test bundle (`sh tools/scripts/run_all_tests.sh`).
"Proved" means GNATprove. "Tested" means a program that passes on the host
against fake hardware.

Status words:

| Status | Meaning |
|---|---|
| **Evidenced** | The method of verification was run, and its result is recorded. Gaps are named. |
| **Partial** | Some of the requirement is shown. The rest is named as a gap. |
| **Not started** | No implementation or no evidence. |

## 1. Summary

| ID | Requirement (as read from the headers) | Status | Main gap |
|---|---|---|---|
| REQ-001 | Spatial partitioning: a fault in an I/O driver cannot corrupt the collision-avoidance logic | **Partial** | enforcement never shown on a target (OI-16 to OI-19) |
| REQ-002 | Absence of run-time errors in the SPARK core | **Evidenced** (host, proof level 2) | proof summary not archived (OI-31) |
| REQ-003 | Traffic and resolution advisories follow the TCAS II v7.1 logic | **Partial** | logic is a simplification, thresholds are placeholders (OI-06, OI-07) |
| REQ-004 | The C layer conforms to MISRA C:2012 | **Partial** | no checker has run (OI-28) |
| REQ-005 | Secure (signed) boot with anti-rollback | **Not started** | OI-26 |
| REQ-006 | Structural coverage to MC/DC | **Not started** | OI-25 |

## 2. One requirement at a time

### REQ-001 Spatial partitioning

*Statement.* The I/O drivers (C, MISRA) must be isolated from the collision
avoidance logic (SPARK), so that a fault in a driver cannot corrupt an advisory.
(Source: header of `tcas_mpu.h`.)

*Implemented by.*

| Mechanism | Files |
|---|---|
| Memory map: seven regions, rights per region, W xor X | `src/c/bsp/cortex_r52/tcas_memmap.h`, `tcas_memmap.c` |
| MPU region table, validation, register words, programming order | `src/c/hal/mpu/tcas_mpu.h`, `tcas_mpu.c` |
| The three hardware port functions | `src/c/bsp/cortex_r52/tcas_bsp_mpu.c` |
| Privilege switch: drivers run unprivileged on their own stack | `startup.c`, `tcas_el0.h` |
| Placement of every section in its region | `config/linker/link.ld` |
| "Parse then act": nothing from a driver is trusted before `Is_Well_Formed` | `src/bindings/tcas-a429_port.ads`, `tcas-modes_port.ads`, `tcas-display_port.ads` and the decoders |
| The core's memory is one opaque block in privileged memory | `src/bindings/tcas-cycle_api.ads`, `tcas_cycle_api.h` |

*Verified by.*

| Evidence | Result | What it shows |
|---|---|---|
| `test_mpu` | 40 tests, pass | validation, register words, the pure `would this access be allowed` function, programming order |
| `test_memmap` | 19 tests, pass | the map is the map of the header, is valid, and isolates: a sweep of the whole 32-bit address space (786 432 checks) against a hand-written matrix of rights |
| `test_bsp_mpu` | 16 tests, pass | the port's instruction order and the arithmetic on the system register |
| Layout cross-checks (`check_a429_layout`, `check_modes_layout`, `check_display_layout`) | pass | the records that cross the boundary have the same layout on both sides |
| `exec_host` | 23 tests, pass | the executive reaches drivers only through the trampoline layer (in its host form: no privilege switch) |
| `tools/scripts/check_map.sh` | written, **never run** | would compare a linked image with the map |

*Gaps.* The tests show the POLICY of the map. They do not show that the MPU,
programmed with these words, refuses a real access: that needs a target or an
emulator. The target code has never been assembled or linked (OI-16, OI-17). The
base-register layout and the Hyp-mode start-up rest on doubts that the Cortex-R52
manual must settle (OI-18, OI-19).

### REQ-002 Absence of run-time errors

*Statement.* The SPARK core is proved free of run-time errors (overflow, range,
index, division), with the proof credited under DO-333.

*Implemented by.* Every unit under `src/ada` and `src/bindings`: types with units
and tight ranges (`Tcas.Types`), saturating conversions (`Tcas.Units`), integer
arithmetic only, no package state, bounded loops, `Global => null`.

*Verified by.*

| Evidence | Result |
|---|---|
| `gnatprove -P tcas2.gpr`, level 2, whole project | reported green by the author on 2026-12-15 |
| `tcas-display.adb`, `tcas-cycle_api.adb`, `tcas-scheduler.adb` | 224, 239 and 239 checks proved (runs of 2026-12-14) |
| Common layer and ARINC 429 decoder | 50 checks proved (an earlier run) |
| Ada unit tests, as a complement | 59, 273, 227, 85, 64, 69, 315, 406, 222 checks pass |

*Gaps.* The summary of the whole-project run was not kept (OI-31). Two functions
of `Tcas.Cycle_Api` that report the context size are `SPARK_Mode (Off)` (they
call an Ada attribute), and the tests cover them. An unexamined compiler warning
sits in the parser (OI-30). Level 2 is the only level run. No DO-333 evidence
package exists.

### REQ-003 Resolution-advisory logic

*Statement.* Traffic advisories and resolution advisories are generated by the
TCAS II version 7.1 logic of DO-185B, with a correct life cycle (issue,
maintain, reverse once, clear).

*Implemented by.* `Tcas.Config` (every number), `Tcas.Tracker`, `Tcas.Threat`,
`Tcas.Sensitivity`, `Tcas.RA`, `Tcas.RA_State`, `Tcas.Scheduler`,
`Tcas.Display`, and `Tcas.Cycle_Api` as the door.

*Verified by.*

| Evidence | Result |
|---|---|
| `test_tracker`, `test_threat`, `test_sensitivity`, `test_ra`, `test_ra_state`, `test_scheduler`, `test_display` | 227, 85, 64, 69, 315, 406, 222 checks pass |
| `test_integration` | 126 checks pass: the Ada chain from port records to display frame |
| `exec_host` | 23 tests pass, including one whole RA life cycle (climb issued, held, cleared with the phrases) |
| Proofs of the contracts of these units | see REQ-002 |

*Gaps.* What is tested is **the logic as implemented**, which is a simplification
of DO-185B (OI-06): plain tau with a separate distance test, no hysteresis, only
Climb and Descend, one threat, no coordination. Every number is a placeholder
(OI-07). Conformity with the standard is therefore **not shown**. The RA life
cycle test of the executive gets its expected values from the specification, not
from a worked encounter (OI-27). A safety-relevant behaviour is known and pinned
by a test, not fixed: the altitude fail-safe (OI-01).

### REQ-004 MISRA C:2012

*Statement.* The C layer (drivers, HAL, BSP, executive) conforms to MISRA C:2012
(Amendments 2 and 3), with every deviation recorded.

*Implemented by.* All files under `src/c`. The conventions are fixed-width types,
no dynamic memory, no static variables (except the numbered deviations), status
codes as `uint8_t` constants, a single return per function, flat `if` chains,
`TCAS_STATIC_ASSERT` for every shared size.

*Verified by.*

| Evidence | Result |
|---|---|
| Host compile with `-std=c11 -Wall -Wextra -Wpedantic` | clean for every C file |
| Compile-time asserts on sizes and offsets | build stops on a mismatch |
| The deviations (`DEV-1` to `DEV-8`) | written in the headers of `startup.c`, `tcas_exec.c`, `tcas_exec.h`, `tcas_el0.h` |

*Gaps.* **No MISRA checker has run.** The claim is that the code was written to
the rules, not that a tool agrees (OI-28). No deviation log exists apart from the
headers. The target compile (with the inline assembler) has not run (OI-16).

### REQ-005 Secure boot with anti-rollback

*Statement (from the project brief).* The image is authenticated before it runs,
and an older image cannot be installed.

*Implemented by.* Nothing. `startup.c` implements the reset sequence and the MPU
start-up, with no authentication. `src/c/boot/` is empty.

*Status.* **Not started** (OI-26). The headers of `startup.c` cite REQ-005 for
the boot sequence only.

### REQ-006 Structural coverage (MC/DC)

*Statement (from the project brief).* The tests reach modified condition and
decision coverage, as DO-178C requires at Level B.

*Implemented by.* The **design** supports it: one decision per check, flat chains
instead of nested conditions, one exit per function. No measurement exists.

*Status.* **Not started** (OI-25). `tests/coverage/` is empty and no coverage
tool has run.

## 3. Which requirements each file declares

This is read from the `Requirements:` line of each file header, so a reviewer can
check that no file is orphaned.

| Files | Declares |
|---|---|
| `tcas-types.ads` | REQ-002 |
| `tcas-config.ads`, `tcas-tracker.ads`, `tcas-sensitivity.ads`, `tcas-ra_state.ads`, `tcas-scheduler.ads`, `tcas-display.ads` | REQ-002, REQ-003 |
| `tcas-a429_decoder.ads`, `tcas-modes_parser.ads` | REQ-001, REQ-002 |
| `tcas-a429_port.ads`, `tcas-modes_port.ads`, `tcas-display_port.ads` | REQ-001, REQ-002, REQ-004 |
| `tcas-cycle_api.ads` and `.adb`, `tcas_cycle_api.h` | REQ-001, REQ-002, REQ-003 (the header also REQ-004) |
| `tcas_a429_drv`, `tcas_modes_drv`, `tcas_display_drv`, `tcas_wdg`, `tcas_timer`, `tcas_mpu`, `tcas_memmap`, `tcas_el0.h`, `tcas_bsp_mpu.c`, `link.ld` | REQ-001, REQ-004 |
| `startup.c` | REQ-001, REQ-004, REQ-005 |
| `tcas_exec.h`, `tcas_exec.c`, `tcas_exec_cfg.h` | REQ-001, REQ-002, REQ-003, REQ-004 |
| `tcas_common.h` | REQ-004 |

Not covered by this table: the bodies of the Ada units that were written in
earlier sessions (their headers were not re-read for this file).

## 4. Which tests serve which requirements

| Test | Requirements | Count |
|---|---|---|
| `check_a429_layout`, `check_modes_layout`, `check_display_layout`, `check_timer_consts`, `check_cycle_layout` | REQ-001, REQ-004 | 18, 11, 21, 27, 13 constants |
| `test_a429_drv`, `test_modes_drv`, `test_display_drv`, `test_wdg`, `test_timer` | REQ-001, REQ-004 | 40, 31, 41, 49, 55 tests |
| `test_mpu`, `test_memmap`, `test_bsp_mpu` | REQ-001, REQ-004 | 40, 19, 16 tests |
| `test_a429_decoder`, `test_modes_parser` | REQ-001, REQ-002 | 59, 273 checks |
| `test_tracker`, `test_threat`, `test_sensitivity`, `test_ra`, `test_ra_state`, `test_scheduler`, `test_display` | REQ-002, REQ-003 | 227, 85, 64, 69, 315, 406, 222 checks |
| `test_integration` | REQ-001, REQ-002, REQ-003 | 126 checks |
| `exec_host` (`test_exec.c`) | REQ-001, REQ-002, REQ-003, REQ-004 | 23 tests |
| `gnatprove` | REQ-002 | whole project |

## 5. Keeping this file true

- Rewrite section 1 whenever a status changes, and say why in the commit message.
- Replace the counts from the next bundle run. Do not edit them by hand.
- When a requirements document exists, replace every "Statement" with the
  approved text and add the section number of that document.
- A requirement may be called **Evidenced** only when its method of verification
  was run and its result is recorded in this repository.