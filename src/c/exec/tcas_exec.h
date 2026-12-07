/* ===========================================================================
 * TCAS II - Traffic Alert and Collision Avoidance System
 * ===========================================================================
 * File        : src/c/exec/tcas_exec.h
 * Module      : Cyclic executive, public interface
 * Language    : C11, written to MISRA C:2012 (Amendment 2/3)
 * Assurance   : DO-178C Software Level B (target)
 * Partition   : P1 (cyclic executive, privileged); drivers run unprivileged
 * Requirements: REQ-001, REQ-002, REQ-003, REQ-004 (placeholder IDs)
 *
 * PURPOSE
 *   This is the program that runs the 1 000 ms cycle. It joins the pieces
 *   that exist separately: the cycle clock and the watchdog (HAL), the three
 *   drivers (reached through the EL0 trampoline, unprivileged) and the SPARK
 *   core (reached through tcas_cycle_api.h, privileged). It owns the ORDER
 *   of the work and the decision of what to do when something refuses.
 *
 *   The executive has three public functions. tcas_exec_init prepares
 *   everything once. tcas_exec_cycle runs ONE whole cycle, so a host test
 *   can drive it cycle by cycle against fake hardware. tcas_main (target
 *   only) builds the table of device pointers and calls the other two
 *   forever.
 *
 * THE CYCLE (phase numbers and deadlines are those of tcas_wdg.h and
 * tcas_timer.h)
 *   phase  window         the executive does
 *   begin  0 ms           clock begin_cycle (elapsed), watchdog begin_cycle
 *   0      0..150 ms      drain ARINC 429 (driver), tcas_cycle_ownship
 *   1      150..450 ms    one receive attempt per entry of the interrogation
 *                         list (driver), tcas_cycle_add_reply for each reply
 *   2, 3   450..900 ms    tcas_cycle_run (threats and advisory, one call
 *                         that covers both phases)
 *   4      900..1000 ms   tcas_cycle_format, then display show (driver); on
 *                         ANY refusal, display FAIL (driver)
 *   end                   wait for 900 ms, kick the watchdog, wait for the
 *                         end of the period
 *   After every phase: the clock checks the deadline of that phase and the
 *   watchdog marks the phase done. Phases 2 and 3 are checked and marked
 *   one after the other, once tcas_cycle_run has returned.
 *
 * MEMORY PLACEMENT (the caller places the two blocks)
 *   tcas_exec_core_t  DATA_CORE   section ".bss.tcas_core": privileged only
 *   tcas_exec_drv_t   DATA_DRV    section ".bss.tcas_drv": the drivers write
 *                                 their state, the frames and the counters
 *   The drivers run unprivileged and may write only DATA_DRV and DEV_IO.
 *   So everything a driver reads or writes is in tcas_exec_drv_t: its state,
 *   its configuration (a COPY in RAM: a constant in RODATA would be closed
 *   to it), the words and frames, and the four argument blocks of the
 *   trampoline. The argument blocks are REBUILT before every call, because
 *   a faulty driver can overwrite them.
 *
 * WHAT HAPPENS WHEN SOMETHING REFUSES (the policy of v1, [VERIFY])
 *   * A driver call refused or failed: counted. The cycle goes on with the
 *     data it has (no words means no ownship data, so the core falls to
 *     sensitivity level 2; no reply means no traffic from that aircraft).
 *   * tcas_cycle_format not OK, or the display refuses the frame: the
 *     executive asks for the FAIL annunciation. If that is refused too, it
 *     is counted; the cycle still ends.
 *   * A late cycle or a missed phase deadline: counted and reported with
 *     TCAS_EXEC_ERR_DEGRADED. The result is still shown (v1 trusts the
 *     deadline checks only to report).
 *   * A refused supervision call (clock, watchdog sequence) or a clock that
 *     does not advance: the cycle ENDS without a watchdog kick. The hardware
 *     watchdog resets the unit: the intended safe state.
 *   * A kick that the clock refuses as early: counted, no kick.
 *
 * STATUS CODES (the first failure wins; the most severe is reported)
 *   0 OK            the cycle ran, the frame or FAIL was shown, kick done
 *   1 ERR_NULL      a NULL argument
 *   2 ERR_CONFIG    not initialized, or an init refused it
 *   3 ERR_CONTEXT   the Ada context does not fit its block
 *   4 ERR_CLOCK     the clock refused or did not advance; no kick
 *   5 ERR_SEQUENCE  a watchdog or clock call refused: a programming fault;
 *                   no kick
 *   6 ERR_NO_KICK   all phases ran, but the kick was refused
 *   7 ERR_DEGRADED  the cycle ran and was kicked, with a late start, a
 *                   missed deadline or a FAIL annunciation
 *   Severity order: CLOCK and SEQUENCE, then NO_KICK, then DEGRADED.
 *
 * DESIGN RULES (each one maps to a MISRA or DO-178C argument)
 *   R1  No dynamic memory (MISRA Rule 21.3). Every object is one of the two
 *       blocks of the caller, or a local of one call. The only statics are
 *       the two blocks inside tcas_main (DEV-6).
 *   R2  Bounded execution. Every loop is bounded by a constant: the words
 *       (128), the interrogation list, or TCAS_EXEC_MAX_WAIT_POLLS. No
 *       recursion (MISRA Rule 17.2). The cyclic loop of tcas_main is the
 *       one intended unbounded loop (DEV-7).
 *   R3  Every pointer argument is checked for NULL and the failure is
 *       reported, never ignored. On the target, tcas_exec_init also checks
 *       that the blocks lie in their regions.
 *   R4  FAIL CLOSED. No usable result means FAIL on the display and silence,
 *       never a stale frame. No kick unless every phase ran in order and the
 *       clock allows it. A stuck clock ends in a watchdog reset.
 *   R5  The drivers are reached ONLY through tcas_el0_*, never called
 *       directly. The SPARK core is reached ONLY through tcas_cycle_*.
 *   R6  Every status is read and acted on (MISRA Rule 17.7); an ignored
 *       status is a counter, never a silent drop.
 *   R7  Counters saturate at UINT32_MAX and never wrap.
 *   R8  No literal of the installation in the executive: addresses, labels
 *       and the interrogation list come from tcas_exec_cfg.h.
 *   R9  Phase 1 has no delay in v1 (the build stops if TCAS_EXEC_
 *       INTERROGATE_START_US is not 0), because v1 sends no interrogation.
 *
 * ORDER OF CHECKS
 *   tcas_exec_init
 *     1 arguments non-NULL, hardware table complete     ERR_NULL
 *     2 target only: blocks inside their regions        ERR_CONFIG
 *     3 the Ada context fits its block                  ERR_CONTEXT
 *     4 every init call succeeds                        ERR_CONFIG
 *   tcas_exec_cycle
 *     1 arguments non-NULL                              ERR_NULL
 *     2 initialized                                     ERR_CONFIG
 *     3 clock and watchdog begin the cycle              ERR_CLOCK /
 *                                                       ERR_SEQUENCE
 *     4 the five phases, in order, each checked and marked
 *     5 wait, kick, wait                                ERR_CLOCK /
 *                                                       ERR_NO_KICK
 *
 * TIMING BUDGET
 *   The executive itself is a fixed list of calls and one loop of at most
 *   TCAS_EXEC_INTERROGATE_COUNT receives. It spends the rest of the period
 *   waiting. [VERIFY] by WCET analysis on the target (RISK-001): the
 *   driver calls through the trampoline, the 256 parses and the cycle of
 *   the core.
 *
 * USAGE
 *   host test : tcas_exec_init(&core, &drv, &hw);   then, per cycle,
 *               status = tcas_exec_cycle(&core, &drv, &hw);
 *   target    : startup.c calls tcas_boot, which calls tcas_main, which does
 *               the two calls above forever. The caller must use every
 *               return value (MISRA Rule 17.7).
 *
 * MISRA NOTES (deviations requested by THE EXECUTIVE; see tcas_exec.c)
 *   DEV-2  Integer to pointer conversion of the device addresses (Rule
 *          11.4, advisory), in ONE helper in tcas_exec.c.
 *   DEV-6  Two static objects, the core block and the driver block, placed
 *          by section attributes (Rule 8.9 spirit).
 *   DEV-7  The cyclic loop of tcas_main has no static bound.
 *   DEV-3  GNU attributes (section, noreturn), target only.
 *   No other deviations. Fixed-width types only (Directive 4.6).
 *
 * [VERIFY]
 *   * TCAS_EXEC_MAX_WAIT_POLLS against the time of one poll on the target.
 *   * The policy of WHAT HAPPENS WHEN SOMETHING REFUSES.
 *   * That a timer register that stops is caught: a wait that hits the poll
 *     limit returns ERR_CLOCK without a kick.
 *
 * INCLUDE PATH
 *   -I src/c/common -I src/c/hal/mpu -I src/c/bsp/cortex_r52
 *   -I src/c/hal/watchdog -I src/c/hal/timer -I src/c/exec
 *   -I src/c/drivers/arinc429 -I src/c/drivers/modes_s
 *   -I src/c/drivers/display
 * ===========================================================================
 */

#ifndef TCAS_EXEC_H
#define TCAS_EXEC_H

#include <stdint.h>

#include "tcas_common.h"
#include "tcas_el0.h"
#include "tcas_cycle_api.h"
#include "tcas_exec_cfg.h"


/* the build stops if the configuration asks for what v1 does not do (R9) */
TCAS_STATIC_ASSERT(TCAS_EXEC_INTERROGATE_START_US == UINT32_C(0),
                   "v1 sends no interrogation, so phase 1 has no start delay");
TCAS_STATIC_ASSERT(TCAS_EXEC_PAIR_BY_ORDER == 1U,
                   "v1 pairs reply n with list entry n and nothing else");


/* result codes */

typedef uint8_t tcas_exec_status_t;

#define TCAS_EXEC_OK             ((tcas_exec_status_t)0U)
#define TCAS_EXEC_ERR_NULL       ((tcas_exec_status_t)1U)  /* NULL argument    */
#define TCAS_EXEC_ERR_CONFIG     ((tcas_exec_status_t)2U)  /* not initialized  */
#define TCAS_EXEC_ERR_CONTEXT    ((tcas_exec_status_t)3U)  /* Ada context size */
#define TCAS_EXEC_ERR_CLOCK      ((tcas_exec_status_t)4U)  /* clock failed     */
#define TCAS_EXEC_ERR_SEQUENCE   ((tcas_exec_status_t)5U)  /* supervision fault*/
#define TCAS_EXEC_ERR_NO_KICK    ((tcas_exec_status_t)6U)  /* kick refused     */
#define TCAS_EXEC_ERR_DEGRADED   ((tcas_exec_status_t)7U)  /* late or FAIL     */


/* tuning (override with -D on the command line, like the switches of the
 * configuration header) */

/*
 * the most polls of the clock that one wait may spend. Each wait is bounded
 * by this count (rule R2): a clock that stopped ends the wait with ERR_CLOCK
 * and no kick. [VERIFY] against the time of one poll on the target: it must
 * be longer than one second of polling and short enough to be caught.
 */
#ifndef TCAS_EXEC_MAX_WAIT_POLLS
#define TCAS_EXEC_MAX_WAIT_POLLS  UINT32_C(100000000)
#endif

/*
 * called once per poll of a wait. On the target it does nothing. The host
 * test builds with -DTCAS_EXEC_HOST_POLL: the hook is then
 * tcas_exec_host_poll, a function that the test defines to advance a fake
 * clock
 */
#if defined(TCAS_EXEC_HOST_POLL)
void tcas_exec_host_poll(void);
#define TCAS_EXEC_POLL_HOOK()  tcas_exec_host_poll()
#endif

#ifndef TCAS_EXEC_POLL_HOOK
#define TCAS_EXEC_POLL_HOOK()  ((void)0)
#endif


/*
 * the devices (pointers to volatile hardware, filled by the caller)
 * on the target tcas_main fills it from the addresses of tcas_exec_cfg.h; a
 * host test fills it with fake registers in plain memory. The executive
 * checks only for NULL here: the trampoline checks the regions of the three
 * driver devices, and the watchdog and the clock are privileged.
 */

typedef struct
{
    tcas_a429_hw_fifo_t *     a429;      /* ARINC 429 FIFO, DEV_IO           */
    tcas_modes_hw_mailbox_t * modes;     /* Mode S mailbox, DEV_IO           */
    tcas_display_hw_t *       display;   /* display and audio unit, DEV_IO   */
    tcas_wdg_hw_t *           wdg;       /* watchdog, DEV_SUP                */
    tcas_timer_hw_t *         timer;     /* cycle clock, DEV_SUP             */
} tcas_exec_hw_t;


/*
 * counters of what the executive saw (rule R7: all saturate)
 * "events" are not faults of the executive; "faults" mean that something that
 * should not refuse did refuse
 */

typedef struct
{
    uint32_t cycles_total;          /* cycles begun                           */
    uint32_t late_cycle_total;      /* cycles that began late (the clock)     */
    uint32_t overrun_total;         /* phases that missed their deadline      */
    uint32_t degraded_total;        /* cycles that returned ERR_DEGRADED      */
    uint32_t no_kick_total;         /* cycles that ended without a kick       */
    uint32_t a429_event_total;      /* drains with an overrun or a backlog    */
    uint32_t a429_fault_total;      /* drain calls refused or failed          */
    uint32_t modes_fault_total;     /* receive calls refused or failed        */
    uint32_t reply_total;           /* replies handed to the core             */
    uint32_t reply_rejected_total;  /* replies the parser refused (event)     */
    uint32_t reply_dropped_total;   /* valid replies with no room (event)     */
    uint32_t core_fault_total;      /* a core call that returned a status it
                                       should never return                    */
    uint32_t fail_shown_total;      /* FAIL annunciations committed           */
    uint32_t fail_refused_total;    /* FAIL requests that were refused        */
    uint32_t frames_shown_total;    /* frames committed to the display        */
} tcas_exec_diag_t;


/*
 * the core block (owned by the caller, placed in DATA_CORE)
 * initialize with tcas_exec_init; a zero-filled block is NOT valid
 */

typedef struct
{
    tcas_wdg_state_t   wdg;         /* phase marks and kicks                  */
    tcas_timer_state_t timer;       /* cycle start and deadlines              */
    tcas_el0_ctx_t     el0;         /* the privilege switch                   */
    tcas_cycle_ctx_t   cycle;       /* the Ada context (opaque)               */
    tcas_exec_diag_t   diag;        /* counters                               */
    uint32_t           initialized; /* 1U once tcas_exec_init succeeded       */
} tcas_exec_core_t;


/*
 * the driver block (owned by the caller, placed in DATA_DRV)
 * everything the three drivers read or write is here, so they can run
 * unprivileged. The four argument blocks are rebuilt before every call.
 */

typedef struct
{
    tcas_a429_state_t     a429_state;
    tcas_a429_cfg_t       a429_cfg;      /* a COPY in RAM, see MEMORY PLACEMENT */
    tcas_modes_state_t    modes_state;
    tcas_display_state_t  display_state;

    tcas_a429_word_t      words[TCAS_CYCLE_MAX_WORDS];  /* drained this cycle   */
    uint32_t              word_count;                   /* entries in words[]   */
    tcas_modes_frame_t    modes_frame;                  /* the reply in hand    */
    tcas_display_frame_t  display_frame;                /* what Format fills    */

    tcas_el0_a429_args_t  a429_args;
    tcas_el0_modes_args_t modes_args;
    tcas_el0_show_args_t  show_args;
    tcas_el0_fail_args_t  fail_args;
} tcas_exec_drv_t;


/* interface */

/*
 * tcas_exec_init
 *   prepares both blocks: the clock and the watchdog, the trampoline, the
 *   three drivers (the ARINC 429 configuration is copied into the driver
 *   block), the Ada context, and the counters. Returns TCAS_EXEC_OK, or the
 *   first failing check of ORDER OF CHECKS. On any error the blocks are left
 *   marked "not initialized" and tcas_exec_cycle refuses them
 */
tcas_exec_status_t tcas_exec_init(tcas_exec_core_t * core,
                                  tcas_exec_drv_t * drv,
                                  const tcas_exec_hw_t * hw);

/*
 * tcas_exec_cycle
 *   runs ONE whole cycle (see THE CYCLE), including the waits and the kick.
 *   Returns TCAS_EXEC_OK, or the most severe condition of the cycle (see
 *   STATUS CODES). With TCAS_EXEC_WAIT_FOR_PERIOD set to 0U it does not wait
 *   (and the clock will refuse a kick that early: ERR_NO_KICK)
 */
tcas_exec_status_t tcas_exec_cycle(tcas_exec_core_t * core,
                                   tcas_exec_drv_t * drv,
                                   const tcas_exec_hw_t * hw);

#if !defined(TCAS_EL0_HOST_TEST)
/*
 * tcas_main (target only)
 *   called by tcas_boot with the MPU on. Builds the device table, runs
 *   tcas_exec_init, then tcas_exec_cycle forever. A condition that must end
 *   the program (init failed, a refused supervision call, a stopped clock)
 *   goes to the safe state: no kick, so the hardware watchdog resets the unit
 */
void tcas_main(void);
#endif

#endif