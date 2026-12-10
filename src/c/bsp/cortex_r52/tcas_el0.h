/* ===========================================================================
 * TCAS II - Traffic Alert and Collision Avoidance System
 * ===========================================================================
 * File        : src/c/bsp/cortex_r52/tcas_el0.h
 * Module      : Privilege switch for driver calls (EL0 trampoline), interface
 * Language    : C11, written to MISRA C:2012 (Amendment 2/3)
 * Assurance   : DO-178C Software Level B (target)
 * Partition   : BSP, called by the cyclic executive (privileged)
 * Requirements: REQ-001, REQ-004 (placeholder IDs)
 *
 * PURPOSE
 *   tcas_memmap.h says what unprivileged code MAY do. It does not make the
 *   drivers run unprivileged (open item 2 of the brief). This module does:
 *   the cyclic executive and the SPARK core run privileged (EL1, SVC mode);
 *   every call into a driver goes through this module, which
 *     1 checks that the call and every pointer in it are acceptable,
 *     2 switches to unprivileged mode (USR) on the driver stack,
 *     3 runs the driver function,
 *     4 comes back to privileged mode with an SVC and restores the core.
 *   A driver that writes outside DATA_DRV and DEV_IO now takes a data abort
 *   instead of corrupting the core (REQ-001).
 *
 *   The module offers FOUR typed calls, one per driver entry point that the
 *   executive needs: tcas_a429_drain, tcas_modes_receive, tcas_display_show
 *   and tcas_display_fail. The typed wrappers share one internal path.
 *   Initialization functions of the drivers and all pure helpers run in the
 *   core and are not routed here: they touch only caller-owned state.
 *
 *   WHAT THIS MODULE DOES NOT DO
 *   It does not recover from a driver fault. A data abort, prefetch abort or
 *   undefined instruction in USR mode goes to the safe-state handler of
 *   startup.c, which stops without kicking the watchdog; the hardware
 *   watchdog then resets the unit (fail closed). It does not give the
 *   drivers their own stack protection beyond the DATA_DRV region.
 *
 * THE CALL PATH (details and [VERIFY] list are in startup.c)
 *   core (SVC mode) -> tcas_el0_enter  : save core registers and sp, load
 *                                        the driver stack, set SPSR = USR,
 *                                        "movs pc" into the call stub
 *   call stub (USR) -> driver function : runs unprivileged
 *   call stub (USR) -> SVC #1          : return request
 *   SVC handler (SVC mode)             : restore core sp and registers,
 *                                        return to the core
 *
 * DESIGN RULES (each one maps to a MISRA or DO-178C argument)
 *   R1  No dynamic memory. The only state is tcas_el0_ctx_t, owned by the
 *       CALLER and placed in DATA_CORE (privileged memory), so a driver
 *       cannot alter it (MISRA Rule 21.3).
 *   R2  One deviation from "no static variables": startup.c keeps ONE
 *       static pointer to the registered context, in DATA_CORE, because the
 *       SVC handler has no other way to find it. Documented as DEV-1.
 *   R3  Bounded execution. No loops, no recursion (MISRA Rule 17.2).
 *   R4  Every pointer argument is checked for NULL and the failure is
 *       reported, never ignored.
 *   R5  FAIL CLOSED. A call whose pointers are not all inside DATA_DRV or
 *       DEV_IO is refused and NO driver code runs. A call while another is
 *       running (nesting) is refused.
 *   R6  The argument block of a call is written by the core and READ by the
 *       driver stub; the driver status is written by the stub into the same
 *       block, which therefore lives in DATA_DRV (the only data region the
 *       driver may write).
 *   R7  Counters saturate at UINT32_MAX and never wrap.
 *   R8  A host build (-DTCAS_EL0_HOST_TEST) has NO privilege switch: the
 *       call goes straight to the driver function. It exists so the
 *       executive can be tested on the host. It proves the call plumbing,
 *       never the isolation.
 *       The host build also skips the pointer-region checks (ORDER OF
 *       CHECKS 4 and 5, and the DATA_CORE check of tcas_el0_init),
 *       because host addresses are not target addresses.
 *       tcas_el0_in_driver_region itself still works on the host.
 *
 * ORDER OF CHECKS (internal path, the first failure wins)
 *   1 arguments non-NULL                       ERR_NULL
 *   2 context initialized                      ERR_CONFIG
 *   3 no call in progress                      ERR_NESTED
 *   4 argument block inside DATA_DRV           ERR_POINTER
 *   5 every pointer of the call inside DATA_DRV or DEV_IO
 *                                              ERR_POINTER
 *   The driver status is NOT part of this list: it is returned in
 *   args->driver_status (the call itself succeeded).
 *
 * TIMING BUDGET
 *   One switch round trip: a few dozen instructions plus the driver itself.
 *   Four calls per cycle plus one per Mode S reply (up to 256). [VERIFY]
 *   the cost on the target; it must fit the Mode S window (300 ms).
 *
 * USAGE (the executive, privileged, once per call)
 *   tcas_el0_init(&ctx);                                      once
 *   args.state = &a429_state; args.cfg = &a429_cfg; ...       (DATA_DRV)
 *   status = tcas_el0_a429_drain(&ctx, &args);
 *   if (status == TCAS_EL0_OK) { use args.driver_status; }
 *   The caller must use every return value (MISRA Rule 17.7).
 *
 * MISRA NOTES
 *   * Fixed-width types only (Directive 4.6).
 *   * Status codes are uint8_t constants, not enum values (Rule 10.4).
 *   * The assembler in startup.c is a documented deviation from Directive
 *     4.3 and Rule 1.2 (language extension), one deviation for the whole
 *     BSP start-up.
 *   * Pointer-to-integer conversion is needed to test the address ranges
 *     (Rule 11.4, advisory): done in one helper in startup.c, DEV-2.
 *   * No other deviations are requested by this header.
 *
 * INCLUDE PATH
 *   -I src/c/common -I src/c/hal/mpu -I src/c/bsp/cortex_r52
 *   -I src/c/drivers/arinc429 -I src/c/drivers/modes_s
 *   -I src/c/drivers/display
*/

#ifndef TCAS_EL0_H
#define TCAS_EL0_H

#include <stdint.h>

#include "tcas_common.h"
#include "tcas_memmap.h"
#include "tcas_a429_drv.h"
#include "tcas_modes_drv.h"
#include "tcas_display_drv.h"


// call numbers (rule: one number per driver entry point, no gaps) 
#define TCAS_EL0_CALL_A429_DRAIN     (0U)
#define TCAS_EL0_CALL_MODES_RECEIVE  (1U)
#define TCAS_EL0_CALL_DISPLAY_SHOW   (2U)
#define TCAS_EL0_CALL_DISPLAY_FAIL   (3U)

#define TCAS_EL0_CALL_COUNT          (4U)

// the SVC numbers used by the privilege switch [VERIFY] with startup.c 
#define TCAS_EL0_SVC_RETURN          (1U)

// result codes of the trampoline itself (the driver has its own) 
typedef uint8_t tcas_el0_status_t;

#define TCAS_EL0_OK           ((tcas_el0_status_t)0U)
#define TCAS_EL0_ERR_NULL     ((tcas_el0_status_t)1U)  /* NULL argument       */
#define TCAS_EL0_ERR_CONFIG   ((tcas_el0_status_t)2U)  /* context not init    */
#define TCAS_EL0_ERR_NESTED   ((tcas_el0_status_t)3U)  /* a call is running   */
#define TCAS_EL0_ERR_POINTER  ((tcas_el0_status_t)4U)  /* pointer outside the
                                                          driver regions      */

/*
 * trampoline context (owned by the caller, placed in DATA_CORE)
 * initialize with tcas_el0_init; a zero-filled structure is NOT valid.
 * all counters saturate at UINT32_MAX and never wrap
 *   core_sp    : privileged stack pointer saved while a driver runs
 *   in_call    : 1U while a driver call is running
 */
typedef struct
{
    uint32_t core_sp;           /* saved SVC-mode stack pointer               */
    uint32_t in_call;           /* 1U between enter and return                */
    uint32_t calls_total;       /* calls that reached a driver                */
    uint32_t refused_total;     /* calls refused by a check                   */
    uint32_t initialized;       /* 1U once tcas_el0_init succeeded            */
} tcas_el0_ctx_t;

/*
 * argument blocks (owned by the caller, MUST be in DATA_DRV, rule R6)
 * driver_status is written by the call stub with the driver's own status
 * code; before the call it is set to 0xFFU so a call that never ran is
 * not mistaken for TCAS_*_OK
*/
#define TCAS_EL0_NOT_RUN  UINT32_C(0xFF)

typedef struct
{
    tcas_a429_state_t *         state;
    const tcas_a429_cfg_t *     cfg;
    const tcas_a429_hw_fifo_t * fifo;
    uint32_t                    frame;
    tcas_a429_word_t *          out;
    uint32_t                    capacity;
    uint32_t *                  count;
    uint32_t                    driver_status;
} tcas_el0_a429_args_t;

typedef struct
{
    tcas_modes_state_t *        state;
    tcas_modes_hw_mailbox_t *   hw;
    tcas_modes_frame_t *        out;
    uint32_t                    driver_status;
} tcas_el0_modes_args_t;

typedef struct
{
    tcas_display_state_t *       state;
    tcas_display_hw_t *          hw;
    const tcas_display_frame_t * frame;
    uint32_t                     driver_status;
} tcas_el0_show_args_t;

typedef struct
{
    tcas_display_state_t *       state;
    tcas_display_hw_t *          hw;
    uint32_t                     driver_status;
} tcas_el0_fail_args_t;

// interface 

/*
 * tcas_el0_init
 *   prepares the context (all zero, initialized = 1U) and registers it for
 *   the SVC handler (DEV-1). Returns TCAS_EL0_OK, TCAS_EL0_ERR_NULL or, on
 *   the target build only, TCAS_EL0_ERR_POINTER when ctx is not inside
 *   DATA_CORE; on an error nothing is written
*/
tcas_el0_status_t tcas_el0_init(tcas_el0_ctx_t * ctx);

/*
 * tcas_el0_a429_drain, tcas_el0_modes_receive, tcas_el0_display_show,
 * tcas_el0_display_fail
 *   run the driver function of the same name in unprivileged mode, with the
 *   fields of the argument block as its arguments, and store its return
 *   value in args->driver_status. Return the first failing check of ORDER
 *   OF CHECKS or TCAS_EL0_OK. On any error NO driver code ran. If args
 *   is NULL or its block is not inside DATA_DRV, args is not written;
 *   for every other error args->driver_status is TCAS_EL0_NOT_RUN
*/
tcas_el0_status_t tcas_el0_a429_drain(tcas_el0_ctx_t * ctx,
                                      tcas_el0_a429_args_t * args);
tcas_el0_status_t tcas_el0_modes_receive(tcas_el0_ctx_t * ctx,
                                         tcas_el0_modes_args_t * args);
tcas_el0_status_t tcas_el0_display_show(tcas_el0_ctx_t * ctx,
                                        tcas_el0_show_args_t * args);
tcas_el0_status_t tcas_el0_display_fail(tcas_el0_ctx_t * ctx,
                                        tcas_el0_fail_args_t * args);

/*
 * tcas_el0_in_driver_region
 *   returns 1U when the whole range [ptr, ptr + size) lies inside DATA_DRV
 *   or inside DEV_IO, else 0U; size 0, NULL and a range that wraps give
 *   0U. Pure function; exposed so the tests can check it on its own
 */
uint8_t tcas_el0_in_driver_region(const void * ptr, uint32_t size);

#endif