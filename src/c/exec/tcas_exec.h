/* ===========================================================================
 * TCAS II - Traffic Alert and Collision Avoidance System
 * ===========================================================================
 * File        : src/c/exec/tcas_exec.h
 * Module      : Cyclic executive, public interface
 * Language    : C11, written to MISRA C:2012 (Amendment 2/3)
 * Assurance   : DO-178C Software Level B (target)
 * Partition   : P1 core side (privileged); drives the SPARK core through
 *               tcas_cycle_api.h and the I/O drivers through tcas_el0.h
 * Requirements: REQ-001, REQ-002, REQ-003, REQ-004 (placeholder IDs)
 *
 * PURPOSE
 *   This module is the conductor. Once per 1 000 ms cycle it reads the
 *   ownship words and the Mode S replies through the drivers, hands them
 *   to the SPARK core, runs the core, shows the result (or the FAIL
 *   annunciation) and kicks the watchdog. It owns no algorithm: every
 *   decision about aircraft belongs to the core, every register access
 *   belongs to a driver. What it owns is the ORDER, the TIMING and the
 *   rule "no result, no silence": whatever goes wrong, the cockpit gets
 *   either a checked frame or the FAIL annunciation, and the watchdog is
 *   kicked only when all five phases ran.
 *
 *   tcas_main is the entry point that tcas_boot (startup.c) calls after the
 *   MPU is on. It initializes, then runs cycles until one cannot go on
 *   safely. It returns only in that case, and the boot code then enters
 *   the safe state (no kick, the hardware watchdog resets the unit).
 *
 * THE CYCLE (one call of tcas_exec_cycle)
 *   step  what happens                                        phase marked
 *   0     timer begin_cycle (elapsed_ms), wdg begin_cycle     -
 *   1     tcas_el0_a429_drain into words[], then              0 ownship
 *         tcas_cycle_ownship (ALWAYS called, count 0 when
 *         the drain delivered nothing: it begins the cycle)
 *   2     per entry of the interrogation list (at most 256):  1 interrogate
 *         tcas_el0_modes_receive, stop at ERR_NO_REPLY,
 *         tcas_cycle_add_reply with the expected address
 *   3     tcas_cycle_run (one call covers two windows)        2 threat,
 *                                                             3 advisory
 *   4     tcas_cycle_format, then tcas_el0_display_show, or   4 output
 *         tcas_el0_display_fail on ANY status but OK
 *   5     wait until tcas_timer_kick_allowed is OK, then      -
 *         tcas_wdg_kick
 *   6     wait until the period has elapsed                   -
 *   After every phase: tcas_timer_check_phase (an overrun is counted, the
 *   cycle goes on), then tcas_wdg_phase_done.
 *
 * WHERE EVERYTHING LIVES (the privilege contract of tcas_el0.h)
 *   tcas_exec_core_t  DATA_CORE  privileged only: the trampoline context,
 *                                the watchdog and clock states, the SPARK
 *                                context, the counters.
 *   tcas_exec_drv_t   DATA_DRV   everything an unprivileged driver reads or
 *                                writes: driver states, the label filter
 *                                (NOT const: RODATA is closed to drivers),
 *                                the ARINC 429 words, the Mode S frame, the
 *                                display frame and the four argument blocks.
 *   The hardware pointers (tcas_exec_env_t) point into DEV_IO (A429 FIFO,
 *   Mode S mailbox, display) and DEV_SUP (watchdog, clock). The core calls
 *   the watchdog and the clock directly; drivers never see DEV_SUP.
 *
 * DESIGN RULES (each one maps to a MISRA or DO-178C argument)
 *   R1  No dynamic memory (MISRA Rule 21.3). The caller owns the two state
 *       structures. tcas_exec.c keeps ONE instance of each for tcas_main,
 *       placed by section attribute (deviation DEV-1 there); every other
 *       function receives its state by pointer, so the host tests use
 *       their own instances.
 *   R2  Bounded execution (MISRA Rule 17.2). Every loop has a constant
 *       bound: at most 256 replies, at most the spin limit of
 *       tcas_exec_cfg.h in each wait. The only unbounded loop is the
 *       "for (;;)" of tcas_main, which is the cyclic executive itself.
 *   R3  Every pointer argument is checked for NULL and the failure is
 *       reported, never ignored. No NULL ever reaches tcas_cycle_*: the
 *       Ada side cannot test for it (rule R2 of tcas_cycle_api.h).
 *   R4  FAIL CLOSED. A refused trampoline call, a driver status that means
 *       "programming fault" (ERR_NULL, ERR_CONFIG), a phase mark out of
 *       order, a refused kick and a spin limit that was reached are all
 *       FATAL: no kick for that cycle, and tcas_main returns. A core result
 *       that is not usable is NOT fatal: it ends in the FAIL annunciation
 *       and the cycle completes (status DEGRADED).
 *   R5  Every status is read and acted on (MISRA Rule 17.7).
 *   R6  The executive never routes the SPARK core through the trampoline;
 *       it routes only the four driver calls (rule R4 of tcas_cycle_api.h).
 *   R7  Counters saturate at UINT32_MAX and never wrap.
 *   R8  A host build (-DTCAS_EL0_HOST_TEST) has no region checks and no
 *       fixed hardware addresses: the test builds a tcas_exec_env_t from
 *       fake registers and an idle hook that advances the fake clock.
 *   R9  The label filter (0x83, 0x74, 0x8A) and max_words (128) are set by
 *       tcas_exec_init, in one place. They are the ICD placeholders of
 *       tcas_a429_drv.h, [VERIFY] there.
 *
 * ORDER OF CHECKS
 *   tcas_exec_init (the first failure wins; core->init_step says where)
 *     1 arguments non-NULL                       ERR_NULL
 *     2 pointers in their regions (target)       ERR_INIT (STEP_POINTER)
 *     3 tcas_a429_init, tcas_modes_init, tcas_display_init,
 *       tcas_wdg_init, tcas_timer_init, tcas_el0_init       ERR_INIT
 *     4 tcas_cycle_ctx_size <= TCAS_CYCLE_CTX_BYTES        ERR_INIT
 *     5 tcas_cycle_ctx_align <= TCAS_CYCLE_CTX_ALIGN       ERR_INIT
 *     6 tcas_cycle_init status OK                          ERR_INIT
 *   tcas_exec_cycle
 *     1 arguments non-NULL                       ERR_NULL
 *     2 state initialized                        ERR_CONFIG
 *     3 the steps of THE CYCLE, in order         ERR_FATAL on a fault,
 *                                                DEGRADED on an unusable
 *                                                core result
 *
 * TIMING BUDGET
 *   Phase 0: one drain (about 256 us) and one ownship call. Phase 1: up to
 *   256 receives (about 770 us) and 256 add_reply calls. Phase 2-3: one run
 *   call, dominated by the reply loop of the scheduler. Phase 4: constant.
 *   Everything then waits for 900 ms (kick) and 1 000 ms (period).
 *   [VERIFY] by WCET analysis on the target (RISK-001).
 *
 * USAGE
 *   tcas_main()                          the target: nothing else calls it.
 *   host test:
 *     tcas_exec_init(&core, &drv, &env);
 *     status = tcas_exec_cycle(&core, &drv, &env);   once per cycle
 *   The caller must use every return value (MISRA Rule 17.7).
 *
 * MISRA NOTES
 *   * Fixed-width types only (Directive 4.6).
 *   * Status codes are uint8_t constants, not enum values (Rule 10.4).
 *   * The idle hook is a function pointer with a void * argument (Rule
 *     11.5, advisory): it exists for the host tests and is NULL on the
 *     target. Documented as DEV-2 of tcas_exec.c.
 *   * _Static_assert and _Alignof need C11 (Amendment 3).
 *   * This header requests no deviation of its own.
 *
 * [VERIFY]
 *   * Phases run back to back: a window is a DEADLINE here, not a start
 *     time. Whether phase 1 must wait for the 150 ms mark depends on the
 *     transceiver ICD (there is no interrogation-transmit driver yet).
 *   * A phase overrun is counted, not fatal (the clock module does not
 *     refuse a late kick either). Revisit with the timing analysis.
 *   * The pairing "reply n answers interrogation n" (see tcas_exec_cfg.h).
 *   * The spin limits of tcas_exec_cfg.h against the CPU clock.
 *
 * INCLUDE PATH
 *   -I src/c/common -I src/c/exec -I src/c/hal/mpu -I src/c/hal/watchdog
 *   -I src/c/hal/timer -I src/c/bsp/cortex_r52 -I src/c/drivers/arinc429
 *   -I src/c/drivers/modes_s -I src/c/drivers/display
*/

#ifndef TCAS_EXEC_H
#define TCAS_EXEC_H

#include <stdint.h>

#include "tcas_common.h"
#include "tcas_a429_drv.h"
#include "tcas_modes_drv.h"
#include "tcas_display_drv.h"
#include "tcas_wdg.h"
#include "tcas_timer.h"
#include "tcas_el0.h"
#include "tcas_cycle_api.h"


// result codes of the executive 
typedef uint8_t tcas_exec_status_t;

// cycle complete, frame shown, watchdog kicked 
#define TCAS_EXEC_OK            ((tcas_exec_status_t)0U)
// cycle complete, watchdog kicked, but the cockpit got the FAIL annunciation because the core result was not usable 
#define TCAS_EXEC_DEGRADED      ((tcas_exec_status_t)1U)
#define TCAS_EXEC_ERR_NULL      ((tcas_exec_status_t)2U)  /* NULL argument     */
#define TCAS_EXEC_ERR_CONFIG    ((tcas_exec_status_t)3U)  /* init not done     */
#define TCAS_EXEC_ERR_INIT      ((tcas_exec_status_t)4U)  /* init step failed  */
// the cycle cannot go on safely: the caller enters the safe state 
#define TCAS_EXEC_ERR_FATAL     ((tcas_exec_status_t)5U)

// the init step that failed (core->init_step), 0 when none 
#define TCAS_EXEC_STEP_NONE         (0U)
#define TCAS_EXEC_STEP_POINTER      (1U)
#define TCAS_EXEC_STEP_A429         (2U)
#define TCAS_EXEC_STEP_MODES        (3U)
#define TCAS_EXEC_STEP_DISPLAY      (4U)
#define TCAS_EXEC_STEP_WDG          (5U)
#define TCAS_EXEC_STEP_TIMER        (6U)
#define TCAS_EXEC_STEP_EL0          (7U)
#define TCAS_EXEC_STEP_CYCLE_SIZE   (8U)
#define TCAS_EXEC_STEP_CYCLE_ALIGN  (9U)
#define TCAS_EXEC_STEP_CYCLE_INIT   (10U)


/*
 * the environment: the hardware the executive talks to, and an optional
 * idle hook called once per iteration of every wait (NULL on the target;
 * the host tests use it to advance a fake clock)
*/
typedef void (*tcas_exec_idle_fn)(void * arg);

typedef struct
{
    const tcas_a429_hw_fifo_t * a429;      /* DEV_IO  ARINC 429 FIFO          */
    tcas_modes_hw_mailbox_t *   modes;     /* DEV_IO  Mode S mailbox          */
    tcas_display_hw_t *         display;   /* DEV_IO  display and audio unit  */
    tcas_wdg_hw_t *             wdg;       /* DEV_SUP watchdog                */
    const tcas_timer_hw_t *     timer;     /* DEV_SUP cycle clock             */
    tcas_exec_idle_fn           idle;      /* optional, NULL on the target    */
    void *                      idle_arg;  /* handed to idle                  */
} tcas_exec_env_t;


/*
 * everything an unprivileged driver may touch: lives in DATA_DRV
 * initialize with tcas_exec_init; a zero-filled structure is NOT valid
*/
typedef struct
{
    tcas_a429_state_t     a429;            /* driver state                    */
    tcas_a429_cfg_t       a429_cfg;        /* label filter, NOT const (R9)    */
    tcas_modes_state_t    modes;           /* driver state                    */
    tcas_display_state_t  display;         /* driver state                    */
    tcas_a429_word_t      words[TCAS_CYCLE_MAX_WORDS];  /* drain output       */
    uint32_t              words_count;     /* words delivered by the drain    */
    tcas_modes_frame_t    reply;           /* the frame of the current reply  */
    tcas_display_frame_t  frame;           /* filled by tcas_cycle_format     */
    tcas_el0_a429_args_t  a429_args;       /* argument blocks of the four     */
    tcas_el0_modes_args_t modes_args;      /* trampoline calls (rule R6 of    */
    tcas_el0_show_args_t  show_args;       /* tcas_el0.h)                     */
    tcas_el0_fail_args_t  fail_args;
} tcas_exec_drv_t;


/*
 * everything the drivers must NOT touch: lives in DATA_CORE
 * all counters saturate at UINT32_MAX and never wrap
*/
typedef struct
{
    tcas_cycle_ctx_t  cycle;               /* the SPARK context, 8-aligned    */
    tcas_el0_ctx_t    el0;                 /* trampoline context              */
    tcas_wdg_state_t  wdg;                 /* watchdog supervision            */
    tcas_timer_state_t timer;              /* cycle clock                     */
    uint32_t cycles_total;                 /* cycles begun                    */
    uint32_t late_cycle_total;             /* cycles that began late          */
    uint32_t phase_overrun_total;          /* phase deadlines missed          */
    uint32_t a429_loss_total;              /* drains with overrun or backlog  */
    uint32_t replies_taken_total;          /* replies taken from the mailbox  */
    uint32_t reply_rejected_total;         /* replies the core refused        */
    uint32_t buffer_full_total;            /* valid replies dropped, no room  */
    uint32_t receive_loss_total;           /* replies unusable at the driver  */
    uint32_t run_fail_total;               /* runs with an unusable result    */
    uint32_t format_fail_total;            /* formats with no frame           */
    uint32_t fail_shown_total;             /* FAIL annunciations committed    */
    uint32_t kick_total;                   /* kicks that reached the hardware */
    uint32_t init_step;                    /* TCAS_EXEC_STEP_*, 0 = none      */
    uint32_t initialized;                  /* 1U once tcas_exec_init is OK    */
} tcas_exec_core_t;


// interface 

/*
 * tcas_exec_init
 *   prepares every driver, the clock, the watchdog, the trampoline and the
 *   SPARK context, and checks the size and the alignment of the SPARK
 *   context against the block (rule R3 of tcas_cycle_api.h). Fills the
 *   label filter (rule R9). Returns TCAS_EXEC_OK, TCAS_EXEC_ERR_NULL
 *   (nothing written) or TCAS_EXEC_ERR_INIT (core->init_step says which
 *   step; the structures hold a safe empty value, initialized = 0U)
*/
tcas_exec_status_t tcas_exec_init(tcas_exec_core_t * core,
                                  tcas_exec_drv_t * drv,
                                  const tcas_exec_env_t * env);

/*
 * tcas_exec_cycle
 *   runs ONE cycle, from begin_cycle to the end of the period wait (see
 *   THE CYCLE). Returns TCAS_EXEC_OK, TCAS_EXEC_DEGRADED,
 *   TCAS_EXEC_ERR_NULL, TCAS_EXEC_ERR_CONFIG or TCAS_EXEC_ERR_FATAL. After
 *   ERR_FATAL the caller must not call it again
*/
tcas_exec_status_t tcas_exec_cycle(tcas_exec_core_t * core,
                                   tcas_exec_drv_t * drv,
                                   const tcas_exec_env_t * env);

#if !defined(TCAS_EL0_HOST_TEST)
/*
 * tcas_exec_target_env
 *   fills an environment with the fixed hardware addresses of
 *   tcas_exec_cfg.h and idle = NULL. Target only. Returns TCAS_EXEC_OK or
 *   TCAS_EXEC_ERR_NULL
*/
tcas_exec_status_t tcas_exec_target_env(tcas_exec_env_t * env);

/*
 * tcas_main
 *   the entry point called by tcas_boot: init, then cycles until one is
 *   FATAL. Returns only then (startup.c treats a return as an error)
*/
void tcas_main(void);
#endif


// the maps agree: the sizes fit the regions, the phases are the same 

TCAS_STATIC_ASSERT(((uint32_t)sizeof(tcas_exec_drv_t)) <
                   (TCAS_MEMMAP_DATA_DRV_LIMIT - TCAS_MEMMAP_DATA_DRV_BASE),
                   "driver data must fit DATA_DRV");
TCAS_STATIC_ASSERT(((uint32_t)sizeof(tcas_exec_core_t)) <
                   (TCAS_MEMMAP_DATA_CORE_LIMIT - TCAS_MEMMAP_DATA_CORE_BASE),
                   "core data must fit DATA_CORE");
TCAS_STATIC_ASSERT(_Alignof(tcas_cycle_ctx_t) >= TCAS_CYCLE_CTX_ALIGN,
                   "the SPARK context must be aligned as Ada needs");
TCAS_STATIC_ASSERT((TCAS_TIMER_PHASE_COUNT == TCAS_WDG_PHASE_COUNT) &&
                   ((uint32_t)TCAS_TIMER_PHASE_OWNSHIP ==
                    (uint32_t)TCAS_WDG_PHASE_OWNSHIP) &&
                   ((uint32_t)TCAS_TIMER_PHASE_INTERROGATE ==
                    (uint32_t)TCAS_WDG_PHASE_INTERROGATE) &&
                   ((uint32_t)TCAS_TIMER_PHASE_THREAT ==
                    (uint32_t)TCAS_WDG_PHASE_THREAT) &&
                   ((uint32_t)TCAS_TIMER_PHASE_ADVISORY ==
                    (uint32_t)TCAS_WDG_PHASE_ADVISORY) &&
                   ((uint32_t)TCAS_TIMER_PHASE_OUTPUT ==
                    (uint32_t)TCAS_WDG_PHASE_OUTPUT),
                   "clock and watchdog must number the phases alike");

#endif