/* ===========================================================================
 * TCAS II - Traffic Alert and Collision Avoidance System
 * ===========================================================================
 * File        : src/c/exec/tcas_exec_cfg.h
 * Module      : Cyclic executive configuration (addresses, interrogation
 *               list, wait limits), constants only
 * Language    : C11, written to MISRA C:2012 (Amendment 2/3)
 * Assurance   : DO-178C Software Level B (target)
 * Partition   : P1 core side (read by tcas_exec.c)
 * Requirements: REQ-001, REQ-004 (placeholder IDs)
 *
 * PURPOSE
 *   Everything the executive needs to know about THE BOARD AND THE AIRSPACE
 *   that is not an algorithm lives here and nowhere else:
 *     1 where the five hardware blocks sit (A429 FIFO, Mode S mailbox,
 *       display unit, watchdog, cycle clock),
 *     2 which Mode S addresses the executive interrogates, in order,
 *     3 how long the executive may wait before it gives up,
 *     4 when phase 1 may start.
 *   tcas_exec.c contains no number from this list. Changing the board or
 *   the interrogation plan means editing THIS file, and the compile-time
 *   checks at the end stop the build if the edit is inconsistent.
 *
 *   EVERY VALUE HERE IS A PLACEHOLDER. The register layouts are placeholders
 *   in the driver headers, the board is not chosen and the transceiver ICD
 *   does not exist. Each value is marked [VERIFY].
 *
 * WHAT IT HOLDS
 *   TCAS_EXEC_*_ADDR              base address of a hardware block
 *   TCAS_EXEC_INTERROGATE_COUNT   number of entries of the fixed list
 *   TCAS_EXEC_ADDR_0 .. _3        the 24-bit Mode S addresses, in order
 *   TCAS_EXEC_INTERROGATE_START_US  earliest start of phase 1 (0 = no wait)
 *   TCAS_EXEC_SPIN_KICK, _PERIOD  iteration limits of the two waits
 *
 * DESIGN RULES (each one maps to a MISRA or DO-178C argument)
 *   R1  Constants only: no variables, no functions, no types. Including this
 *       file adds nothing to the object code (MISRA Rule 8.9 does not
 *       apply: there is no object to scope).
 *   R2  The list is a set of NAMED MACROS, not an array in a header (an
 *       array defined in a header would be defined in every file that
 *       includes it). tcas_exec.c builds the array, once, in core constants.
 *   R3  Hardware addresses are plain 32-bit numbers. The pointer cast is
 *       made in ONE place, tcas_exec_target_env of tcas_exec.c (deviation
 *       DEV-1 there). Nothing in this header is a pointer.
 *   R4  Everything is checked at COMPILE time (see the end of this file):
 *       every block lies inside its MPU region and is word aligned, blocks
 *       do not overlap, the list is non-empty, fits the 256 replies of a
 *       cycle, has 24-bit non-zero addresses and no duplicates, and the
 *       start time and the spin limits are inside their ranges. A bad edit
 *       stops the build with a message that names the value.
 *   R5  The pairing rule. Entry n of the list is the address that reply n
 *       must carry (see PAIRING). The list is therefore ORDERED and the
 *       order is part of the interface to the transceiver.
 *
 * PAIRING (the open item behind the list)
 *   The executive takes replies from the mailbox one at a time and has no
 *   way to learn which interrogation a reply answers: the mailbox of
 *   tcas_modes_drv.h carries no such field. In v1 it ASSUMES that the n-th
 *   reply answers the n-th entry. The parser then checks the assumption
 *   (CRC xor AP field must equal the expected address), so a wrong pairing
 *   is REJECTED, never accepted. The cost: one silent aircraft shifts every
 *   later pair, and the replies that follow are rejected. [VERIFY] with
 *   the transceiver ICD: it must deliver one slot per interrogation, in
 *   order, or report which address a reply belongs to. Open item 15.
 *
 * WAIT LIMITS (rule R2 of tcas_exec.h)
 *   The executive waits twice per cycle: until the watchdog kick is allowed
 *   (900 ms after the cycle began) and until the period is over (1 000 ms).
 *   Each wait re-reads the clock once per iteration and gives up after a
 *   fixed number of iterations. A limit that is too SMALL makes every cycle
 *   fatal (safe but useless); a limit that is too LARGE only delays the
 *   decision, because the hardware watchdog still resets the unit. So the
 *   limit is chosen large: 400 000 000 iterations is 1 000 ms even if one
 *   iteration took only 2.5 ns. [VERIFY] against the CPU clock and the
 *   cost of one clock read.
 *
 * ORDER OF CHECKS (all at compile time, the first one that fails is shown)
 *   1 each block inside its region, word aligned
 *   2 blocks ascending and not overlapping
 *   3 list count 1 .. 256
 *   4 each address 24 bits and non-zero
 *   5 no duplicate address
 *   6 start time not after the interrogation deadline
 *   7 spin limits not zero
 *
 * TIMING BUDGET
 *   None: constants only. The waits are bounded by the limits above.
 *
 * USAGE
 *   #include "tcas_exec_cfg.h" in tcas_exec.c. The values are read there
 *   and nowhere else (the host tests read them to size their fakes).
 *
 * MISRA NOTES
 *   * Fixed-width constants, written with UINT32_C (Directive 4.6).
 *   * _Static_assert needs C11. Allowed under MISRA C:2012 Amendment 3.
 *   * No deviations are requested by this header.
 *
 * [VERIFY]
 *   * Every address and offset against the SoC memory map (they sit at
 *     the start of DEV_IO and DEV_SUP of tcas_memmap.h, which are
 *     placeholders too).
 *   * The four addresses: they are NOT real aircraft addresses.
 *   * The pairing assumption, TCAS_EXEC_INTERROGATE_START_US, the limits.
 *
 * INCLUDE PATH
 *   -I src/c/common -I src/c/exec -I src/c/hal/mpu -I src/c/bsp/cortex_r52
 *   -I src/c/drivers/arinc429 -I src/c/drivers/modes_s
 *   -I src/c/drivers/display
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


// hardware blocks [VERIFY]: DEV_IO for the drivers, DEV_SUP for the core 
#define TCAS_EXEC_A429_ADDR      UINT32_C(0x40000000)  /* 8 bytes   FIFO     */
#define TCAS_EXEC_MODES_ADDR     UINT32_C(0x40000100)  /* 36 bytes  mailbox  */
#define TCAS_EXEC_DISPLAY_ADDR   UINT32_C(0x40000200)  /* 32 bytes  display  */
#define TCAS_EXEC_WDG_ADDR       UINT32_C(0x40010000)  /* 4 bytes   watchdog */
#define TCAS_EXEC_TIMER_ADDR     UINT32_C(0x40010100)  /* 4 bytes   clock    */


// the fixed interrogation list [VERIFY]: placeholders, NOT real addresses 
#define TCAS_EXEC_INTERROGATE_COUNT  (4U)

#define TCAS_EXEC_ADDR_0   UINT32_C(0x00A00001)
#define TCAS_EXEC_ADDR_1   UINT32_C(0x00A00002)
#define TCAS_EXEC_ADDR_2   UINT32_C(0x00A00003)
#define TCAS_EXEC_ADDR_3   UINT32_C(0x00A00004)


// earliest start of phase 1, microseconds after the cycle began [VERIFY] 0 means "no wait: start as soon as phase 0 is done" 
#define TCAS_EXEC_INTERROGATE_START_US  UINT32_C(0)


// iteration limits of the two waits [VERIFY] (see WAIT LIMITS) 
#define TCAS_EXEC_SPIN_KICK     UINT32_C(400000000)
#define TCAS_EXEC_SPIN_PERIOD   UINT32_C(400000000)


//compile-time checks (rule R4) 

// the block [addr, addr + size) lies inside [base, limit] (limit inclusive) and starts on a word: no "end + 1" is computed, so no overflow 
#define TCAS_EXEC_BLOCK_OK(addr, size, base, limit) \
    ((((addr) & UINT32_C(3)) == UINT32_C(0)) && \
     ((addr) >= (base)) && ((addr) <= (limit)) && \
     (((uint32_t)(size) - UINT32_C(1)) <= ((limit) - (addr))))

// check 1: each block inside its region 
TCAS_STATIC_ASSERT(TCAS_EXEC_BLOCK_OK(TCAS_EXEC_A429_ADDR,
                                      sizeof(tcas_a429_hw_fifo_t),
                                      TCAS_MEMMAP_DEV_IO_BASE,
                                      TCAS_MEMMAP_DEV_IO_LIMIT),
                   "A429 FIFO must lie inside DEV_IO, word aligned");
TCAS_STATIC_ASSERT(TCAS_EXEC_BLOCK_OK(TCAS_EXEC_MODES_ADDR,
                                      sizeof(tcas_modes_hw_mailbox_t),
                                      TCAS_MEMMAP_DEV_IO_BASE,
                                      TCAS_MEMMAP_DEV_IO_LIMIT),
                   "Mode S mailbox must lie inside DEV_IO, word aligned");
TCAS_STATIC_ASSERT(TCAS_EXEC_BLOCK_OK(TCAS_EXEC_DISPLAY_ADDR,
                                      sizeof(tcas_display_hw_t),
                                      TCAS_MEMMAP_DEV_IO_BASE,
                                      TCAS_MEMMAP_DEV_IO_LIMIT),
                   "display unit must lie inside DEV_IO, word aligned");
TCAS_STATIC_ASSERT(TCAS_EXEC_BLOCK_OK(TCAS_EXEC_WDG_ADDR,
                                      sizeof(tcas_wdg_hw_t),
                                      TCAS_MEMMAP_DEV_SUP_BASE,
                                      TCAS_MEMMAP_DEV_SUP_LIMIT),
                   "watchdog must lie inside DEV_SUP, word aligned");
TCAS_STATIC_ASSERT(TCAS_EXEC_BLOCK_OK(TCAS_EXEC_TIMER_ADDR,
                                      sizeof(tcas_timer_hw_t),
                                      TCAS_MEMMAP_DEV_SUP_BASE,
                                      TCAS_MEMMAP_DEV_SUP_LIMIT),
                   "cycle clock must lie inside DEV_SUP, word aligned");

// check 2: ascending, no overlap (each block ends at or before the next) 
TCAS_STATIC_ASSERT((TCAS_EXEC_A429_ADDR + (uint32_t)sizeof(tcas_a429_hw_fifo_t))
                       <= TCAS_EXEC_MODES_ADDR,
                   "A429 FIFO must end before the Mode S mailbox");
TCAS_STATIC_ASSERT((TCAS_EXEC_MODES_ADDR +
                    (uint32_t)sizeof(tcas_modes_hw_mailbox_t))
                       <= TCAS_EXEC_DISPLAY_ADDR,
                   "Mode S mailbox must end before the display unit");
TCAS_STATIC_ASSERT((TCAS_EXEC_WDG_ADDR + (uint32_t)sizeof(tcas_wdg_hw_t))
                       <= TCAS_EXEC_TIMER_ADDR,
                   "watchdog must end before the cycle clock");

// check 3: the list is not empty and fits the replies of one cycle 
TCAS_STATIC_ASSERT((TCAS_EXEC_INTERROGATE_COUNT >= 1U) &&
                   (TCAS_EXEC_INTERROGATE_COUNT <= TCAS_CYCLE_MAX_REPLIES),
                   "the interrogation list must have 1 to 256 entries");
TCAS_STATIC_ASSERT(TCAS_EXEC_INTERROGATE_COUNT == 4U,
                   "tcas_exec.c lists exactly TCAS_EXEC_ADDR_0 .. _3");

// check 4: 24 bits, non-zero
#define TCAS_EXEC_ADDR_OK(a) \
    (((a) != UINT32_C(0)) && ((a) <= TCAS_CYCLE_MAX_ADDRESS))

TCAS_STATIC_ASSERT(TCAS_EXEC_ADDR_OK(TCAS_EXEC_ADDR_0) &&
                   TCAS_EXEC_ADDR_OK(TCAS_EXEC_ADDR_1) &&
                   TCAS_EXEC_ADDR_OK(TCAS_EXEC_ADDR_2) &&
                   TCAS_EXEC_ADDR_OK(TCAS_EXEC_ADDR_3),
                   "interrogation addresses must be 24 bits and non-zero");

// check 5: no duplicate (all six pairs of four entries) 
TCAS_STATIC_ASSERT((TCAS_EXEC_ADDR_0 != TCAS_EXEC_ADDR_1) &&
                   (TCAS_EXEC_ADDR_0 != TCAS_EXEC_ADDR_2) &&
                   (TCAS_EXEC_ADDR_0 != TCAS_EXEC_ADDR_3) &&
                   (TCAS_EXEC_ADDR_1 != TCAS_EXEC_ADDR_2) &&
                   (TCAS_EXEC_ADDR_1 != TCAS_EXEC_ADDR_3) &&
                   (TCAS_EXEC_ADDR_2 != TCAS_EXEC_ADDR_3),
                   "interrogation addresses must be distinct");

// check 6: phase 1 must start before its own deadline 
TCAS_STATIC_ASSERT(TCAS_EXEC_INTERROGATE_START_US < TCAS_TIMER_DEADLINE_1_US,
                   "phase 1 must start before the interrogation deadline");

// check 7: a wait that cannot spin at all would be fatal every cycle 
TCAS_STATIC_ASSERT((TCAS_EXEC_SPIN_KICK != UINT32_C(0)) &&
                   (TCAS_EXEC_SPIN_PERIOD != UINT32_C(0)),
                   "the wait limits must not be zero");

#endif