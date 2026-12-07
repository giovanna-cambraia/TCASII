/* ===========================================================================
 * TCAS II - Traffic Alert and Collision Avoidance System
 * ===========================================================================
 * File        : src/c/exec/tcas_exec_cfg.h
 * Module      : Configuration of the cyclic executive (constants only)
 * Language    : C11, written to MISRA C:2012 (Amendment 2/3)
 * Assurance   : DO-178C Software Level B (target)
 * Partition   : P1 (cyclic executive, privileged)
 * Requirements: REQ-001, REQ-004 (placeholder IDs)
 *
 * PURPOSE
 *   The cyclic executive (tcas_exec.c) is written once and does not change
 *   from one installation to the next. Everything that does change lives
 *   here: where the devices are, which ARINC 429 labels the receive filter
 *   accepts, whom the executive asks for a reply, and two build switches.
 *   One file to review against the interface control documents when they
 *   exist, instead of numbers spread over the executive.
 *
 *   This header holds macros and compile-time checks only: no function, no
 *   variable, no type. Including it adds nothing to the object code.
 *   EVERY VALUE IN IT IS A PLACEHOLDER [VERIFY] until the SoC memory map, the
 *   ARINC 429 ICD and the transceiver ICD exist.
 *
 * THE DEVICE MAP (placeholder addresses, [VERIFY] with the SoC manual)
 *   device           base         size  region     driver type
 *   ARINC 429 FIFO   0x40000000     8   DEV_IO     tcas_a429_hw_fifo_t
 *   Mode S mailbox   0x40000100    36   DEV_IO     tcas_modes_hw_mailbox_t
 *   display unit     0x40000200    32   DEV_IO     tcas_display_hw_t
 *   watchdog         0x40010000     4   DEV_SUP    tcas_wdg_hw_t
 *   cycle clock      0x40010100     4   DEV_SUP    tcas_timer_hw_t
 *   The drivers run unprivileged and may reach DEV_IO only. The watchdog and
 *   the clock are in DEV_SUP, which only privileged code (the executive)
 *   reaches. The sizes come from sizeof of the driver types, not from this
 *   table: the asserts below use the types.
 *
 * THE INTERROGATION LIST (v1, [VERIFY])
 *   Version 1 has NO transmit side: tcas_modes_drv only receives. The
 *   executive therefore does not know which aircraft answered, and the
 *   SPARK parser needs the address that was interrogated (the anti-spoofing
 *   check of Tcas.Modes_Parser, rule R4). For v1 the executive walks this
 *   fixed list, makes ONE receive attempt per entry, and pairs reply n with
 *   entry n. "No reply" means that aircraft did not answer, and the walk
 *   goes on with the next entry. If the pairing is wrong, the parser rejects
 *   the reply as Wrong_Address (counted, never used): the failure is safe,
 *   but valid traffic can be lost. Replacing this by a real interrogation
 *   schedule needs the transceiver ICD (open item for v2). The addresses
 *   below are FAKE, not assigned ICAO addresses.
 *
 * DESIGN RULES (each one maps to a MISRA or DO-178C argument)
 *   R1  Constants only: no function, no variable (MISRA Rule 8.9 is not
 *       triggered, nothing here has storage).
 *   R2  Every number has a name and a comment. The executive contains no
 *       literal that belongs to the installation.
 *   R3  Checked at COMPILE time (rule R5 of tcas_memmap.h in spirit): every
 *       device lies inside its region, is word aligned and overlaps no
 *       other; the lists fit the limits of the drivers and of the core; the
 *       interrogation addresses are 24 bits; the ARINC labels differ. A bad
 *       edit stops the build with a message that names the item.
 *   R4  Addresses are plain integers. The conversion to a pointer (MISRA
 *       Rule 11.4, advisory) is made in ONE helper in tcas_exec.c.
 *   R5  The two build switches can be overridden with -D, so the host test
 *       can run without waiting a real second per cycle.
 *
 * ORDER OF CHECKS (the compiler reports the first failure)
 *   1 each device inside its region and word aligned
 *   2 the devices do not overlap
 *   3 the ARINC 429 label list and the word limit
 *   4 the interrogation list: size, limit and 24-bit addresses
 *   5 the phase 1 start delay inside the window
 *
 * MISRA NOTES
 *   * Fixed-width constants (Directive 4.6), unsigned (Rule 7.2).
 *   * _Static_assert needs C11. Allowed under MISRA C:2012 Amendment 3.
 *   * The two overridable switches are tested with #if on macros that this
 *     header always defines first (Rule 20.9).
 *   * No deviations are requested by this header.
 *
 * INCLUDE PATH
 *   -I src/c/common -I src/c/hal/mpu -I src/c/bsp/cortex_r52
 *   -I src/c/hal/watchdog -I src/c/hal/timer -I src/c/exec
 *   -I src/c/drivers/arinc429 -I src/c/drivers/modes_s
 *   -I src/c/drivers/display
 * ===========================================================================
 */

#ifndef TCAS_EXEC_CFG_H
#define TCAS_EXEC_CFG_H

#include <stdint.h>

#include "tcas_common.h"
#include "tcas_memmap.h"
#include "tcas_a429_drv.h"
#include "tcas_modes_drv.h"
#include "tcas_display_drv.h"
#include "tcas_wdg.h"
#include "tcas_timer.h"
#include "tcas_cycle_api.h"


/* device base addresses [VERIFY] (see THE DEVICE MAP) */

#define TCAS_EXEC_A429_FIFO_BASE    UINT32_C(0x40000000)
#define TCAS_EXEC_MODES_MBOX_BASE   UINT32_C(0x40000100)
#define TCAS_EXEC_DISPLAY_BASE      UINT32_C(0x40000200)
#define TCAS_EXEC_WDG_BASE          UINT32_C(0x40010000)
#define TCAS_EXEC_TIMER_BASE        UINT32_C(0x40010100)

/* 1 when [base, base + size) lies inside [region base, region limit]
 * (limit inclusive) and base is word aligned */
#define TCAS_EXEC_INSIDE(base, size, rbase, rlimit) \
    ((((base) & UINT32_C(3)) == UINT32_C(0)) && \
     ((base) >= (rbase)) && \
     (((base) + (size) - UINT32_C(1)) <= (rlimit)))

TCAS_STATIC_ASSERT(TCAS_EXEC_INSIDE(TCAS_EXEC_A429_FIFO_BASE,
                                    (uint32_t)sizeof(tcas_a429_hw_fifo_t),
                                    TCAS_MEMMAP_DEV_IO_BASE,
                                    TCAS_MEMMAP_DEV_IO_LIMIT),
                   "ARINC 429 FIFO must lie inside DEV_IO, word aligned");
TCAS_STATIC_ASSERT(TCAS_EXEC_INSIDE(TCAS_EXEC_MODES_MBOX_BASE,
                                    (uint32_t)sizeof(tcas_modes_hw_mailbox_t),
                                    TCAS_MEMMAP_DEV_IO_BASE,
                                    TCAS_MEMMAP_DEV_IO_LIMIT),
                   "Mode S mailbox must lie inside DEV_IO, word aligned");
TCAS_STATIC_ASSERT(TCAS_EXEC_INSIDE(TCAS_EXEC_DISPLAY_BASE,
                                    (uint32_t)sizeof(tcas_display_hw_t),
                                    TCAS_MEMMAP_DEV_IO_BASE,
                                    TCAS_MEMMAP_DEV_IO_LIMIT),
                   "display unit must lie inside DEV_IO, word aligned");
TCAS_STATIC_ASSERT(TCAS_EXEC_INSIDE(TCAS_EXEC_WDG_BASE,
                                    (uint32_t)sizeof(tcas_wdg_hw_t),
                                    TCAS_MEMMAP_DEV_SUP_BASE,
                                    TCAS_MEMMAP_DEV_SUP_LIMIT),
                   "watchdog must lie inside DEV_SUP, word aligned");
TCAS_STATIC_ASSERT(TCAS_EXEC_INSIDE(TCAS_EXEC_TIMER_BASE,
                                    (uint32_t)sizeof(tcas_timer_hw_t),
                                    TCAS_MEMMAP_DEV_SUP_BASE,
                                    TCAS_MEMMAP_DEV_SUP_LIMIT),
                   "cycle clock must lie inside DEV_SUP, word aligned");

/* the devices do not overlap (each one ends below the next one's base) */
TCAS_STATIC_ASSERT((TCAS_EXEC_A429_FIFO_BASE +
                    (uint32_t)sizeof(tcas_a429_hw_fifo_t)) <=
                       TCAS_EXEC_MODES_MBOX_BASE,
                   "ARINC 429 FIFO must end below the Mode S mailbox");
TCAS_STATIC_ASSERT((TCAS_EXEC_MODES_MBOX_BASE +
                    (uint32_t)sizeof(tcas_modes_hw_mailbox_t)) <=
                       TCAS_EXEC_DISPLAY_BASE,
                   "Mode S mailbox must end below the display unit");
TCAS_STATIC_ASSERT((TCAS_EXEC_WDG_BASE +
                    (uint32_t)sizeof(tcas_wdg_hw_t)) <=
                       TCAS_EXEC_TIMER_BASE,
                   "watchdog must end below the cycle clock");


/* ARINC 429 receive filter [VERIFY] with the installation ICD */

#define TCAS_EXEC_A429_NUM_LABELS   (3U)
#define TCAS_EXEC_A429_LABEL_0      TCAS_A429_LABEL_PRESSURE_ALT
#define TCAS_EXEC_A429_LABEL_1      TCAS_A429_LABEL_RADIO_ALT
#define TCAS_EXEC_A429_LABEL_2      TCAS_A429_LABEL_ALT_RATE

/* words taken per drain call: the limit of the core and of the driver */
#define TCAS_EXEC_A429_MAX_WORDS    TCAS_CYCLE_MAX_WORDS

TCAS_STATIC_ASSERT(TCAS_EXEC_A429_NUM_LABELS <= TCAS_A429_MAX_LABELS,
                   "label list longer than the receive filter");
TCAS_STATIC_ASSERT(TCAS_EXEC_A429_MAX_WORDS <= TCAS_A429_MAX_WORDS_PER_CYCLE,
                   "word limit above the driver limit");
TCAS_STATIC_ASSERT((TCAS_EXEC_A429_LABEL_0 != TCAS_EXEC_A429_LABEL_1) &&
                   (TCAS_EXEC_A429_LABEL_0 != TCAS_EXEC_A429_LABEL_2) &&
                   (TCAS_EXEC_A429_LABEL_1 != TCAS_EXEC_A429_LABEL_2),
                   "ARINC 429 labels must all be different");


/* the interrogation list [VERIFY] (see THE INTERROGATION LIST): FAKE values */

#define TCAS_EXEC_INTERROGATE_COUNT   (4U)

#define TCAS_EXEC_INTERROGATE_ADDR_0  UINT32_C(0x00AAAA01)
#define TCAS_EXEC_INTERROGATE_ADDR_1  UINT32_C(0x00AAAA02)
#define TCAS_EXEC_INTERROGATE_ADDR_2  UINT32_C(0x00AAAA03)
#define TCAS_EXEC_INTERROGATE_ADDR_3  UINT32_C(0x00AAAA04)

/* the list as an initializer: tcas_exec.c writes
 *     static const uint32_t list[TCAS_EXEC_INTERROGATE_COUNT] =
 *         TCAS_EXEC_INTERROGATE_LIST;                                      */
#define TCAS_EXEC_INTERROGATE_LIST \
    { TCAS_EXEC_INTERROGATE_ADDR_0, TCAS_EXEC_INTERROGATE_ADDR_1, \
      TCAS_EXEC_INTERROGATE_ADDR_2, TCAS_EXEC_INTERROGATE_ADDR_3 }

TCAS_STATIC_ASSERT(TCAS_EXEC_INTERROGATE_COUNT >= 1U,
                   "the interrogation list must not be empty");
TCAS_STATIC_ASSERT(TCAS_EXEC_INTERROGATE_COUNT <= TCAS_CYCLE_MAX_REPLIES,
                   "more interrogations than replies kept per cycle");
TCAS_STATIC_ASSERT((TCAS_EXEC_INTERROGATE_ADDR_0 <= TCAS_CYCLE_MAX_ADDRESS) &&
                   (TCAS_EXEC_INTERROGATE_ADDR_1 <= TCAS_CYCLE_MAX_ADDRESS) &&
                   (TCAS_EXEC_INTERROGATE_ADDR_2 <= TCAS_CYCLE_MAX_ADDRESS) &&
                   (TCAS_EXEC_INTERROGATE_ADDR_3 <= TCAS_CYCLE_MAX_ADDRESS),
                   "an interrogation address does not fit 24 bits");

/* pairing rule: 1U = reply n belongs to list entry n (the only rule in v1) */
#define TCAS_EXEC_PAIR_BY_ORDER       (1U)

/* wait before the first receive of phase 1, microseconds after the phase
 * began; 0 because v1 sends no interrogation [VERIFY] */
#define TCAS_EXEC_INTERROGATE_START_US  UINT32_C(0)

/* the delay stays inside the window of phase 1 (300 ms) */
TCAS_STATIC_ASSERT(TCAS_EXEC_INTERROGATE_START_US <
                       (TCAS_TIMER_DEADLINE_1_US - TCAS_TIMER_DEADLINE_0_US),
                   "the start delay must fit the interrogation window");


/* build switches (rule R5): override with -D on the command line */

/* 1U: after the last phase, wait until the period has passed, so that the
 * cycle lasts 1 000 ms. The host test builds with 0U */
#ifndef TCAS_EXEC_WAIT_FOR_PERIOD
#define TCAS_EXEC_WAIT_FOR_PERIOD     (1U)
#endif

/* 1U: call adainit before the first Ada call. [VERIFY] when the bare-board
 * runtime exists */
#ifndef TCAS_EXEC_NEEDS_ADAINIT
#define TCAS_EXEC_NEEDS_ADAINIT       (0U)
#endif

#endif