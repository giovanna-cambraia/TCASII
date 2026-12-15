# TCAS II (version 7.1) in Ada/SPARK and MISRA C

> **NOT CERTIFIED. NOT FOR FLIGHT USE.**
> This is a development project that is built to DO-178C Level B practices,
> but it has not been through any certification process. Every threshold,
> address, register layout and interface in it is a placeholder marked
> `[VERIFY]` until it has been checked against the controlled standard and
> the real hardware documents. Do not put it in an aircraft, a simulator
> that trains pilots, or any system where a wrong advisory could hurt
> someone.

Author: Giovanna Cambraia. License: MIT (see `LICENSE`).
Status date: 2026-12-15. Tag of the host-verified state: `v1-host-green`.

## 1. What this is

A production-grade (not a demo) software architecture and implementation of
the Traffic Alert and Collision Avoidance System, TCAS II version 7.1:

- the **collision-avoidance core** in Ada 2012 / SPARK 2014, written so that
  GNATprove can prove the absence of run-time errors;
- the **I/O drivers, hardware abstraction and boot code** in C11, written to
  MISRA C:2012;
- a **cyclic executive** (C) that runs a 1 000 ms cycle and talks to the core
  through one narrow API.

Baselines: RTCA DO-185B / EUROCAE ED-143 (logic v7.1), DO-178C Software Level
B (target), DO-333 for the formal-methods credit, DO-326A / DO-356A for
security. Target processor: ARM Cortex-R52 (AArch32). Out of scope: the RF
front end, the antenna, DO-254 hardware, the certification artifacts (PSAC and
the like), and DO-385 (ACAS X).

## 2. Status at a glance (v1)

"Proved" means GNATprove. "Tested" means a test program that passes on the
**host** (x86-64, Windows) against fake hardware. Neither says anything about
the target board.

| Part | Where | Evidence |
|---|---|---|
| Common layer (types, config, units) | `src/ada/common` | proved |
| ARINC 429 decoder | `src/ada/decoder` | proved; 59 checks |
| Mode S parser (CRC, address, altitude, range) | `src/ada/decoder` | proved; 273 checks |
| Tracker, threat logic, sensitivity level | `src/ada/tracker`, `threat` | proved; 227, 85, 64 checks |
| RA generation and life cycle | `src/ada/ra` | proved; 69 and 315 checks |
| Scheduler (one core cycle) | `src/ada/scheduler` | proved; 406 checks |
| Display formatter | `src/ada/display` | proved; 222 checks (body rewritten from its spec) |
| Core API for C (`Tcas.Cycle_Api`) | `src/bindings` | proved; exercised by the executive test |
| C drivers: ARINC 429, Mode S, display | `src/c/drivers` | tested; 40, 31, 41 tests |
| Watchdog, cycle clock, MPU table | `src/c/hal` | tested; 49, 55, 40 tests |
| Board memory map and MPU port | `src/c/bsp/cortex_r52` | tested on the host; 19 and 16 tests (the port against a recorder) |
| Cyclic executive | `src/c/exec` | tested; 23 tests with fake devices and the **real** Ada core |
| Layout cross-checks, C against Ada | `tests/unit/c/check_*.c` | pass; 18, 11, 21, 27, 13 constants |
| Whole-chain integration (Ada) | `tests/integration` | pass; 126 checks |
| **Target build** (`startup.c` assembler, `link.ld`, `tcas_bsp_mpu.c` inline assembler, map check) | `src/c/bsp`, `config/linker`, `tools/scripts` | **not verified**: written without an ARM toolchain |
| **Privilege switch and MPU isolation** | `startup.c`, `tcas_mpu.c` | **not verified**: only the policy is tested, on the host |

The whole-project `gnatprove` run (level 2) was reported green by the author
on 2026-12-15. The final summary was not archived.

Not done at all: coverage (MC/DC), fuzzing, fault injection, WCET and stack
analysis, hardware-in-the-loop, any real traffic data, certification
artifacts. The folders for them exist and are empty.

## 3. Architecture in one page

Four spatial partitions (a partition is a unit isolated by the MPU):

| | Partition | Language | Runs |
|---|---|---|---|
| P1 | I/O drivers | C (MISRA) | unprivileged, through a trampoline |
| P2 | Protocol decoding (ARINC 429, Mode S) | SPARK | privileged |
| P3 | TCAS core: tracker, threat, RA, scheduler | SPARK | privileged |
| P4 | Display and audio formatter | SPARK and C | privileged and unprivileged |

One cycle is 1 000 ms, in five windows. The watchdog is kicked only after all
five phases ran in order.

| Window | Phase |
|---|---|
| 0 to 150 ms | ownship ingestion: drain ARINC 429, decode altitude and rate |
| 150 to 450 ms | Mode S replies, parsed and checked against the address asked |
| 450 to 750 ms | tracks and threats |
| 750 to 900 ms | resolution advisory |
| 900 to 1 000 ms | display, audio, built-in test; watchdog kick |

How the languages meet:

- **Ports.** The C drivers leave fixed-layout records in memory (an ARINC
  word of 16 bytes, a Mode S frame of 24, a display frame of 20). The Ada
  side reads them in place through `Convention C` views in `src/bindings`.
  Every size and every shared constant is checked by a cross-check program.
- **Core API.** C reaches the core only through `Tcas.Cycle_Api`: five calls
  (`init`, `ownship`, `add_reply`, `run`, `format`). The core keeps all its
  memory in one opaque context that C owns and places in privileged memory;
  the Ada context measures 6 368 bytes in an 8 192-byte block.
- **Fail closed.** A value that cannot be trusted becomes zero, a frame that
  cannot be shown becomes the FAIL annunciation, a phase that did not run
  means no watchdog kick.
- **Privilege.** The drivers are called only through a privilege-switch layer
  (`startup.c`) that runs them unprivileged on their own stack. The MPU map
  (seven regions, W xor X) is built and validated at boot.

## 4. Repository map

```
src/ada/              SPARK core: common/ (types, config, units), decoder/,
                      tracker/, threat/, ra/, scheduler/, display/
src/bindings/         Ada views of the C records, and Tcas.Cycle_Api
src/c/common/         tcas_common.h (TCAS_STATIC_ASSERT, C11 check)
src/c/drivers/        arinc429/, modes_s/, display/
src/c/hal/            mpu/, timer/, watchdog/
src/c/bsp/cortex_r52/ memory map, MPU port, startup (reset, vectors, trampoline)
src/c/exec/           cyclic executive, its configuration, the core API header
config/linker/        link.ld
tests/unit/{ada,c}/   unit tests and the layout cross-checks
tests/integration/    test_integration.adb, exec_host/ (executive and real core)
tests/unity/          Unity, copied in (not written here)
tools/scripts/        run_all_tests.sh, check_map.sh
docs/                 verification, traceability, interfaces, plans
tcas2.gpr             the Ada project (proofs and host build)
```

Present but empty for now: `runtime/ravenscar_r52`, `sim/`, `analysis/`,
`tests/fuzz`, `tests/coverage`, `tests/system`, `tests/robustness`,
`src/c/boot`.

## 5. Build, test, prove

Environment used: Windows, Git Bash (MinGW64), GNAT 16.1 and GNATprove 16.1
from Alire, gprbuild 26, host `gcc` (C11). Run every command from the project
root.

```
# everything that runs on the host, one table, logs in build/test_logs/
sh tools/scripts/run_all_tests.sh --no-proof

# the same plus the proofs (several minutes)
sh tools/scripts/run_all_tests.sh

# the proofs alone, failures only
gnatprove -P tcas2.gpr -j0 --report=fail

# the Ada project, syntax and semantics only
gprbuild -P tcas2.gpr -c -gnatc

# the executive against fake devices and the real core
gprbuild -P tests/integration/exec_host/exec_host.gpr
build/bin/exec_host_main.exe
```

Notes:

- On this machine `gnatprove` needs a plain temporary folder:
  `mkdir -p /c/tmp; export TEMP='C:\tmp' TMP='C:\tmp'`.
- The ARM steps of the bundle need a cross compiler on the `PATH`. With the
  Alire crate `gnat_arm_elf` (tools prefixed `arm-eabi-`) run
  `TARGET_CC=arm-eabi-gcc OBJDUMP=arm-eabi-objdump NM=arm-eabi-nm sh tools/scripts/run_all_tests.sh --no-proof`.
  Without a cross compiler they are reported as `SKIP`, never as `PASS`.
- `build/` is not under version control. Test logs and the summary are
  written to `build/test_logs/`.

## 6. Conventions

- Every source file starts with a long header: purpose, numbered design rules
  with their MISRA or DO-178C reason, order of checks, timing budget, usage,
  MISRA notes, the `[VERIFY]` list.
- `[VERIFY]` marks anything that was written from memory or as a placeholder:
  a standard value, a hardware detail, an address. It is never replaced
  silently.
- Ada: pure packages and expression functions where possible, `Global => null`,
  no package state (state is a value the caller owns), integer arithmetic only,
  types that carry units and tight ranges, every conversion saturates or is
  range-checked, one exit per function.
- C: fixed-width types, no dynamic memory, no static variables (the few
  documented exceptions are numbered `DEV-n` in the headers), status codes as
  `uint8_t` constants, a refusal touches no hardware, counters saturate,
  `TCAS_STATIC_ASSERT` for every shared size.
- The Ada tests are plain programs with a check counter and an exit status. The
  C tests use Unity.

## 7. Known limits (the short list)

The complete list, with severities, is in
[docs/verification/open-items.md](docs/verification/open-items.md).

1. **Altitude fail-safe.** When the pressure altitude is invalid the level
   falls to sensitivity level 2, but intruders are still classified against an
   ownship altitude of 0 ft, so a real traffic advisory can be lost. A test
   pins this behaviour. It must be fixed in v2.
2. **The target side is unverified.** The privilege switch, the MPU
   programming, the reset sequence, the linker script and the map check have
   never run on a target, an emulator, or even a real ARM assembler.
3. **All hardware is a placeholder:** register layouts, device addresses, the
   MPU encodings, the watchdog keys, the clock rate. There are no interface
   control documents yet.
4. **The logic is simplified** against DO-185B: plain tau with a separate
   distance test, no hysteresis, Climb and Descend only, one threat at a time,
   no coordination. Every threshold table is a placeholder.
5. **No Mode S transmit side.** The executive pairs reply *n* with entry *n* of
   a fixed list of fake addresses. This is a guess that fails safe (a
   mismatched reply is rejected), but it can lose real traffic.
6. **Two register doubts** that could change files already written: the bit
   layout of the MPU base register, and whether the EL1 MPU works with no EL2
   MPU set up.
7. **No timing evidence.** Worst-case execution time and stack use are not
   analysed.

## 8. Documents

- [Open items](docs/verification/open-items.md)
- [Requirements traceability](docs/traceability/requirements.md)
- [Interface placeholders](docs/interfaces/icd-placeholders.md)
- [Plan for v2](docs/plans/v2-plan.md)

## 9. License

MIT. See `LICENSE`. The license grants the right to use the code. It does not
make the code safe to fly.