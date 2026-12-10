#!/bin/sh
# ===========================================================================
# TCAS II - Traffic Alert and Collision Avoidance System
# ===========================================================================
# File        : tools/scripts/run_all_tests.sh
# Module      : The test bundle: every test, cross-check and proof, one run
# Language    : POSIX sh (no bash features)
# Assurance   : DO-178C Software Level B (target), verification artifact
# Requirements: REQ-001 .. REQ-006 (placeholder IDs)
#
# PURPOSE
#   Runs, in one command and in a fixed order, everything that verifies the
#   v1 code, and prints one line per item and a summary. One command means
#   nobody forgets a test, and the result of a release is one text that can
#   be pasted into a review.
#
# THE STEPS (in this order)
#   1 C cross-checks       C constants and layouts against their Ada twins
#                          (check_*_layout, check_timer_consts)
#   2 C unit tests         drivers, clock, watchdog, MPU, memory map, MPU port
#   3 Ada unit tests       decoder, parser, tracker, threat, sensitivity, RA,
#                          RA state, scheduler, display
#   4 integration          the Ada chain (test_integration) and the executive
#                          against fake devices and the real Ada core
#                          (tests/integration/exec_host)
#   5 proofs               gnatprove on the whole project (slow, can be
#                          skipped with --no-proof)
#   6 target checks        ARM compile of startup.c, tcas_bsp_mpu.c and
#                          tcas_exec.c, a link check with link.ld, and
#                          check_map.sh; skipped when the ARM compiler is
#                          not installed
#
# DESIGN RULES
#   R1  Nothing is skipped silently. A test file that does not exist is
#       reported as MISSING, a step that cannot run as SKIP, with the reason.
#   R2  A step passes only if every command of it exits with status 0. The
#       tests are written so that a failure gives a non-zero exit status.
#   R3  Every step writes its full output to build/test_logs/<name>.log, so
#       a failure can be read without running it again.
#   R4  One include list and one flag set for every C build, so a test never
#       passes only because of its own private flags (except the ones the
#       test itself needs, named in the step).
#   R5  The script changes nothing in src/ or tests/: products go to build/.
#
# EXIT STATUS
#   0  every step ran and passed (skipped steps are listed in the summary)
#   1  at least one step failed
#   2  no step failed, but a test file is MISSING, or the script was not
#      started from the project root
#
# USAGE (from the project root)
#   sh tools/scripts/run_all_tests.sh              everything
#   sh tools/scripts/run_all_tests.sh --no-proof   without gnatprove
#   The ARM tool name can be changed with TARGET_CC (default
#   arm-none-eabi-gcc).
#
# [VERIFY]
#   * gnatprove option --checks-as-errors=on (it makes an unproved check a
#     failure) against your gnatprove version; if it is refused, the step
#     fails and the log says so.
#   * The ARM flags of the target steps (V12 of the brief).
# ===========================================================================

set -u

usage() {
    echo "usage: sh tools/scripts/run_all_tests.sh [--no-proof]"
}

OPT_PROOF=1
for arg in "$@"; do
    case "$arg" in
        --no-proof) OPT_PROOF=0 ;;
        -h|--help)  usage; exit 0 ;;
        *)          echo "run_all_tests: unknown option: $arg" >&2; usage >&2; exit 2 ;;
    esac
done

if [ ! -f tcas2.gpr ] || [ ! -d src ]; then
    echo "run_all_tests: start it from the project root (tcas2.gpr not found here)" >&2
    exit 2
fi

BIN=build/bin
LOG=build/test_logs
SUMMARY="$LOG/summary.txt"
mkdir -p "$BIN" build/obj_test build/target "$LOG"
rm -f "$LOG"/*.log
: > "$SUMMARY"

# one include list and one flag set for every C build (rule R4)
INC="-I src/c/common -I src/c/hal/mpu -I src/c/hal/timer -I src/c/hal/watchdog -I src/c/bsp/cortex_r52 -I src/c/exec -I src/c/drivers/arinc429 -I src/c/drivers/modes_s -I src/c/drivers/display -I tests/unity"
CF="-std=c11 -Wall -Wextra -Wpedantic"
UNITY=tests/unity/unity.c

# every Ada source folder, for the gnatmake builds of the unit tests
AINC="-Isrc/ada/common -Isrc/ada/common/types -Isrc/ada/common/config -Isrc/ada/common/units -Isrc/ada/decoder -Isrc/ada/tracker -Isrc/ada/threat -Isrc/ada/ra -Isrc/ada/scheduler -Isrc/ada/display -Isrc/bindings"

TARGET_CC="${TARGET_CC:-arm-none-eabi-gcc}"

PASS_N=0
FAIL_N=0
MISS_N=0
SKIP_N=0
FAILED_LIST=""
MISSING_LIST=""
SKIPPED_LIST=""

# prints a line and keeps it in the summary file
say() {
    echo "$1"
    echo "$1" >> "$SUMMARY"
}

heading() {
    say ""
    say "== $1 =="
}

# the line of a log that says the most: a count of tests or checks, else the
# last line
summary_of() {
    s=$(grep -E '[0-9]+ (Tests|checks|constants)|proved|check_map: ' "$1" 2>/dev/null | tail -n 1)
    if [ -z "$s" ]; then
        s=$(grep -v '^[[:space:]]*$' "$1" 2>/dev/null | tail -n 1)
    fi
    echo "$s"
}

# record STATUS NAME DETAIL
record() {
    status="$1"
    name="$2"
    detail="$3"
    say "$(printf '  %-8s %-26s %s' "$status" "$name" "$detail")"
    case "$status" in
        PASS)    PASS_N=$((PASS_N + 1)) ;;
        FAIL)    FAIL_N=$((FAIL_N + 1));  FAILED_LIST="$FAILED_LIST $name" ;;
        MISSING) MISS_N=$((MISS_N + 1));  MISSING_LIST="$MISSING_LIST $name" ;;
        SKIP)    SKIP_N=$((SKIP_N + 1));  SKIPPED_LIST="$SKIPPED_LIST $name" ;;
    esac
}

# c_test NAME MAIN EXTRA_FLAGS SOURCES...   build with gcc, then run
c_test() {
    name="$1"
    main="$2"
    flags="$3"
    shift 3
    log="$LOG/$name.log"
    if [ ! -f "$main" ]; then
        record MISSING "$name" "$main"
        return
    fi
    # the flag lists are meant to split into words
    if gcc $CF $INC $flags "$main" "$@" -o "$BIN/$name.exe" > "$log" 2>&1 \
       && "$BIN/$name.exe" >> "$log" 2>&1; then
        record PASS "$name" "$(summary_of "$log")"
    else
        record FAIL "$name" "$(summary_of "$log")  [$log]"
    fi
}

# ada_test NAME SOURCE   build with gnatmake, then run
ada_test() {
    name="$1"
    src="$2"
    log="$LOG/$name.log"
    if [ ! -f "$src" ]; then
        record MISSING "$name" "$src"
        return
    fi
    if gnatmake "$src" -gnat2012 -gnatwa -D build/obj_test -o "$BIN/$name.exe" $AINC > "$log" 2>&1 \
       && "$BIN/$name.exe" >> "$log" 2>&1; then
        record PASS "$name" "$(summary_of "$log")"
    else
        record FAIL "$name" "$(summary_of "$log")  [$log]"
    fi
}

# ---- 1 C cross-checks -----------------------------------------------------

heading "1 C cross-checks"
c_test check_a429_layout    tests/unit/c/check_a429_layout.c    ""
c_test check_modes_layout   tests/unit/c/check_modes_layout.c   ""
c_test check_display_layout tests/unit/c/check_display_layout.c ""
c_test check_timer_consts   tests/unit/c/check_timer_consts.c   ""
c_test check_cycle_layout   tests/unit/c/check_cycle_layout.c   ""

# ---- 2 C unit tests -------------------------------------------------------

heading "2 C unit tests"
c_test test_a429_drv    tests/unit/c/test_a429_drv.c    "" src/c/drivers/arinc429/tcas_a429_drv.c $UNITY
c_test test_modes_drv   tests/unit/c/test_modes_drv.c   "" src/c/drivers/modes_s/tcas_modes_drv.c $UNITY
c_test test_display_drv tests/unit/c/test_display_drv.c "" src/c/drivers/display/tcas_display_drv.c $UNITY
c_test test_wdg         tests/unit/c/test_wdg.c         "" src/c/hal/watchdog/tcas_wdg.c $UNITY
c_test test_timer       tests/unit/c/test_timer.c       "" src/c/hal/timer/tcas_timer.c $UNITY
c_test test_mpu         tests/unit/c/test_mpu.c         "" src/c/hal/mpu/tcas_mpu.c $UNITY
c_test test_memmap      tests/unit/c/test_memmap.c      "-Wl,--wrap=tcas_mpu_validate" \
    src/c/bsp/cortex_r52/tcas_memmap.c src/c/hal/mpu/tcas_mpu.c $UNITY
c_test test_bsp_mpu     tests/unit/c/test_bsp_mpu.c     "-DTCAS_BSP_HOST_TEST" \
    src/c/bsp/cortex_r52/tcas_bsp_mpu.c src/c/bsp/cortex_r52/tcas_memmap.c \
    src/c/hal/mpu/tcas_mpu.c $UNITY

# ---- 3 Ada unit tests -----------------------------------------------------

heading "3 Ada unit tests"
ada_test test_a429_decoder tests/unit/ada/test_a429_decoder.adb
ada_test test_modes_parser tests/unit/ada/test_modes_parser.adb
ada_test test_tracker      tests/unit/ada/test_tracker.adb
ada_test test_threat       tests/unit/ada/test_threat.adb
ada_test test_sensitivity  tests/unit/ada/test_sensitivity.adb
ada_test test_ra           tests/unit/ada/test_ra.adb
ada_test test_ra_state     tests/unit/ada/test_ra_state.adb
ada_test test_scheduler    tests/unit/ada/test_scheduler.adb
ada_test test_display      tests/unit/ada/test_display.adb

# ---- 4 integration --------------------------------------------------------

heading "4 integration"
ada_test test_integration tests/integration/test_integration.adb

log="$LOG/exec_host.log"
if gprbuild -P tests/integration/exec_host/exec_host.gpr > "$log" 2>&1 \
   && "$BIN/exec_host_main.exe" >> "$log" 2>&1; then
    record PASS exec_host "$(summary_of "$log")"
else
    record FAIL exec_host "$(summary_of "$log")  [$log]"
fi

# ---- 5 proofs -------------------------------------------------------------

heading "5 proofs"
if [ "$OPT_PROOF" -eq 0 ]; then
    record SKIP gnatprove "--no-proof was given"
else
    log="$LOG/gnatprove.log"
    if gnatprove -P tcas2.gpr --checks-as-errors=on > "$log" 2>&1; then
        record PASS gnatprove "$(summary_of "$log")"
    else
        record FAIL gnatprove "$(summary_of "$log")  [$log]"
    fi
fi

# ---- 6 target checks ------------------------------------------------------

heading "6 target checks (ARM)"

# t_compile NAME SOURCE
t_compile() {
    name="$1"
    src="$2"
    log="$LOG/$name.log"
    if "$TARGET_CC" -std=c11 -mcpu=cortex-r52 -marm -mfloat-abi=soft -ffreestanding \
           -fno-tree-loop-distribute-patterns -ffunction-sections -fdata-sections \
           -Wall -Wextra -Wpedantic $INC -c "$src" -o "build/target/$name.o" > "$log" 2>&1; then
        record PASS "$name" "compiled"
    else
        record FAIL "$name" "$(summary_of "$log")  [$log]"
    fi
}

if ! command -v "$TARGET_CC" >/dev/null 2>&1; then
    record SKIP target_startup  "$TARGET_CC not found"
    record SKIP target_bsp_mpu  "$TARGET_CC not found"
    record SKIP target_exec     "$TARGET_CC not found"
    record SKIP target_link     "$TARGET_CC not found"
    record SKIP check_map       "$TARGET_CC not found"
else
    t_compile target_startup src/c/bsp/cortex_r52/startup.c
    t_compile target_bsp_mpu src/c/bsp/cortex_r52/tcas_bsp_mpu.c
    t_compile target_exec    src/c/exec/tcas_exec.c

    log="$LOG/target_link.log"
    if "$TARGET_CC" -nostdlib -nostartfiles -ffreestanding \
           -Wl,-T,config/linker/link.ld -Wl,--orphan-handling=error \
           -Wl,--unresolved-symbols=ignore-all -Wl,--gc-sections \
           -Wl,-Map,build/target/check.map \
           build/target/target_startup.o -o build/target/check.elf > "$log" 2>&1; then
        record PASS target_link "linked build/target/check.elf"
        log="$LOG/check_map.log"
        if sh tools/scripts/check_map.sh build/target/check.elf > "$log" 2>&1; then
            record PASS check_map "$(summary_of "$log")"
        else
            record FAIL check_map "$(summary_of "$log")  [$log]"
        fi
    else
        record FAIL target_link "$(summary_of "$log")  [$log]"
        record SKIP check_map   "no linked image"
    fi
fi

# ---- summary ---------------------------------------------------------------

heading "summary"
say "passed $PASS_N, failed $FAIL_N, missing $MISS_N, skipped $SKIP_N"
[ -z "$FAILED_LIST" ]  || say "failed :$FAILED_LIST"
[ -z "$MISSING_LIST" ] || say "missing:$MISSING_LIST"
[ -z "$SKIPPED_LIST" ] || say "skipped:$SKIPPED_LIST"
say "logs   : $LOG/   (summary: $SUMMARY)"

if [ "$FAIL_N" -gt 0 ]; then
    say "RESULT: FAIL"
    exit 1
fi

if [ "$MISS_N" -gt 0 ]; then
    say "RESULT: INCOMPLETE (a test file is missing)"
    exit 2
fi

if [ "$SKIP_N" -gt 0 ]; then
    say "RESULT: GREEN, with skipped steps"
    exit 0
fi

say "RESULT: ALL GREEN"
exit 0