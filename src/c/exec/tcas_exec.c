/* ===========================================================================
 * TCAS II - Traffic Alert and Collision Avoidance System
 * ===========================================================================
 * File        : src/c/exec/tcas_exec.c
 * Module      : Cyclic executive, implementation
 * Language    : C11, written to MISRA C:2012 (Amendment 2/3)
 * Assurance   : DO-178C Software Level B (target)
 * Partition   : P1 (cyclic executive, privileged); drivers run unprivileged
 * Requirements: REQ-001, REQ-002, REQ-003, REQ-004 (placeholder IDs)
 *
 * PURPOSE
 *   Implements tcas_exec.h: the program that runs the 1 000 ms cycle. The
 *   interface file holds the cycle, the status codes, the policy for every
 *   refusal and the placement of the two blocks. This file holds the code
 *   and the reasons for its shape.
 *
 * HOW THE FILE IS BUILT
 *   One public function per step of the life of the executive, and one small
 *   static function per phase of the cycle, so that every function has one
 *   exit and a flat list of checks:
 *     tcas_exec_init       prepares both blocks once
 *     tcas_exec_cycle      one whole cycle, built from the functions below
 *       tcas_exec_begin            clock and watchdog begin the cycle
 *       tcas_exec_phase_ownship    phase 0: drain ARINC 429, ownship
 *       tcas_exec_phase_interrogate phase 1: one receive per list entry
 *       tcas_exec_phase_run        phases 2 and 3: the core cycle
 *       tcas_exec_phase_output     phase 4: format, show, or FAIL
 *       tcas_exec_end_phase        deadline check and watchdog mark
 *       tcas_exec_finish           wait, kick, wait
 *     tcas_main            target only: the device table and the loop
 *
 * WHY THE POINTERS ARE NEVER NULL (rule R2 of tcas_cycle_api.h)
 *   Every pointer that the executive passes to the core or to the trampoline
 *   is the address of a FIELD of one of the two blocks (the Ada context, the
 *   words, the frames, the status locals on the core stack), or a device
 *   pointer that tcas_exec_hw_ok has checked. The address of a field of an
 *   existing object is never NULL. On the target, tcas_exec_init checks that
 *   the blocks lie in DATA_CORE and DATA_DRV, so the same is true of the
 *   regions that the trampoline demands.
 *
 * WHY THE ARGUMENT BLOCKS ARE REBUILT BEFORE EVERY CALL
 *   The drivers run unprivileged and can write the whole of DATA_DRV, which
 *   holds the four argument blocks. A faulty driver could therefore change
 *   a pointer there. Each tcas_exec_phase_* function writes every field of
 *   its block, including driver_status = TCAS_EL0_NOT_RUN, just before the
 *   call, and reads driver_status once, just after it.
 *
 * DESIGN RULES (R1 to R9 are those of tcas_exec.h; the ones below are
 * specific to this file)
 *   F1  One exit per function, flat if / else-if chains. The only loops are
 *       the fixed ones: the label copy, the interrogation list, and the
 *       bounded wait (TCAS_EXEC_MAX_WAIT_POLLS). The cyclic loop of tcas_main
 *       is the one intended exception (DEV-7).
 *   F2  A hard fault (clock refused, supervision call refused) stops the
 *       phases and skips the kick. It never skips the counting.
 *   F3  A driver status that the executive does not know is a FAULT, not an
 *       "other OK": the driver status is compared with the codes it may
 *       return, and everything else, including TCAS_EL0_NOT_RUN, is counted
 *       as a fault and the data is dropped.
 *   F4  A driver result is trusted only for its size: the number of words is
 *       checked against TCAS_CYCLE_MAX_WORDS before the core reads them, and
 *       the core re-checks every word and frame itself (Is_Well_Formed).
 *   F5  The wait functions poll the clock without counting. The only call
 *       that counts an early kick is the single kick_allowed call.
 *   F6  Counters saturate at UINT32_MAX (rule R7), with one helper.
 *
 * ORDER OF CHECKS (as in tcas_exec.h; the details of each function follow)
 *   tcas_exec_init
 *     1 core, drv, hw non-NULL; the five devices non-NULL     ERR_NULL
 *     2 target only: core in DATA_CORE, drv in DATA_DRV       ERR_CONFIG
 *     3 [adainit]; the Ada context fits its block             ERR_CONTEXT
 *     4 wdg, timer, el0, three drivers, Ada context           ERR_CONFIG
 *   tcas_exec_cycle
 *     1 core, drv, hw non-NULL; the five devices non-NULL     ERR_NULL
 *     2 initialized                                           ERR_CONFIG
 *     3 clock begins (late is not an error), watchdog begins  ERR_CLOCK /
 *                                                             ERR_SEQUENCE
 *     4 phases 0, 1, 2 and 3, 4, each checked and marked      ERR_SEQUENCE
 *     5 wait for 900 ms, kick_allowed, kick, wait for 1 000 ms
 *                                    ERR_CLOCK / ERR_SEQUENCE / ERR_NO_KICK
 *     6 a late start, a missed deadline or a FAIL             ERR_DEGRADED
 *
 * TIMING BUDGET
 *   The executive is a fixed list of calls and one loop of at most
 *   TCAS_EXEC_INTERROGATE_COUNT receives; it spends the rest of the period
 *   waiting. [VERIFY] by WCET analysis on the target (RISK-001).
 *
 * USAGE
 *   See tcas_exec.h. The target entry is tcas_main, called by tcas_boot.
 *
 * MISRA NOTES (deviations requested by THIS file)
 *   DEV-2  Integer to pointer conversion of the device addresses (Rule
 *          11.4, advisory), in ONE helper, tcas_exec_dev, target only; and
 *          pointer to integer conversion in tcas_exec_in_region (Rule 11.4).
 *   DEV-3  GNU attributes (section, used, noreturn), target only.
 *   DEV-6  Two static objects in tcas_main, the core block and the driver
 *          block (Rule 8.9 spirit): they must have static storage, and the
 *          linker places them by section.
 *   DEV-7  The cyclic loop of tcas_main has no static bound.
 *   DEV-8  void * to object pointer cast in tcas_main, five times, on the
 *          result of tcas_exec_dev (Rule 11.5, advisory).
 *   No other deviations. Fixed-width types only (Directive 4.6).
 *
 * BUILD
 *   Host check : see the command given with this file
 *                (-DTCAS_EL0_HOST_TEST). Host build: no tcas_main, no
 *                regions check, no static objects.
 *   Target     : arm-none-eabi-gcc -std=c11 -mcpu=cortex-r52 -marm
 *                -mfloat-abi=soft -ffreestanding
 *                -fno-tree-loop-distribute-patterns [V12]
 *
 * INCLUDE PATH
 *   -I src/c/common -I src/c/hal/mpu -I src/c/bsp/cortex_r52
 *   -I src/c/hal/watchdog -I src/c/hal/timer -I src/c/exec
 *   -I src/c/drivers/arinc429 -I src/c/drivers/modes_s
 *   -I src/c/drivers/display
 * ===========================================================================
 */

#include <stddef.h>
#include <stdint.h>

#include "tcas_common.h"
#include "tcas_exec.h"


/* ---------------------------------------------------------------------------
 * target and host differences (DEV-3)
 * ------------------------------------------------------------------------ */

#if defined(TCAS_EL0_HOST_TEST)
#define TCAS_EXEC_TARGET   (0U)
#else
#define TCAS_EXEC_TARGET   (1U)
#define TCAS_EXEC_CORE_BSS __attribute__((used, section(".bss.tcas_core")))
#define TCAS_EXEC_DRV_BSS  __attribute__((used, section(".bss.tcas_drv")))
#endif

#if (TCAS_EXEC_NEEDS_ADAINIT == 1U)
extern void adainit(void);                 /* generated by the Ada binder */
#endif


/* ---------------------------------------------------------------------------
 * compile-time checks
 * ------------------------------------------------------------------------ */

/* the clock and the watchdog number the phases the same way */
TCAS_STATIC_ASSERT((TCAS_TIMER_PHASE_OWNSHIP == TCAS_WDG_PHASE_OWNSHIP) &&
                   (TCAS_TIMER_PHASE_INTERROGATE ==
                        TCAS_WDG_PHASE_INTERROGATE) &&
                   (TCAS_TIMER_PHASE_THREAT == TCAS_WDG_PHASE_THREAT) &&
                   (TCAS_TIMER_PHASE_ADVISORY == TCAS_WDG_PHASE_ADVISORY) &&
                   (TCAS_TIMER_PHASE_OUTPUT == TCAS_WDG_PHASE_OUTPUT) &&
                   (TCAS_TIMER_PHASE_COUNT == TCAS_WDG_PHASE_COUNT),
                   "clock and watchdog must number the phases alike");

/* the ARINC 429 word limit fits the 16-bit field of the configuration */
TCAS_STATIC_ASSERT(TCAS_EXEC_A429_MAX_WORDS <= UINT32_C(0xFFFF),
                   "the word limit must fit tcas_a429_cfg_t.max_words");

/* the word buffer holds what one drain may deliver */
TCAS_STATIC_ASSERT(TCAS_EXEC_A429_MAX_WORDS <= TCAS_CYCLE_MAX_WORDS,
                   "the word limit must fit the word buffer");


/* ---------------------------------------------------------------------------
 * private helpers
 * ------------------------------------------------------------------------ */

/* saturating increment (kept static in every file on purpose, rule F6) */
static uint32_t tcas_exec_sat_inc(uint32_t value)
{
    uint32_t result = value;

    if (value != UINT32_MAX)
    {
        result = value + 1U;
    }

    return result;
}

/* 1U when all five device pointers are present */
static uint8_t tcas_exec_hw_ok(const tcas_exec_hw_t * hw)
{
    uint8_t result = 0U;

    if ((hw->a429 != NULL) && (hw->modes != NULL) &&
        (hw->display != NULL) && (hw->wdg != NULL) && (hw->timer != NULL))
    {
        result = 1U;
    }

    return result;
}

/*
 * 1U when [ptr, ptr + size) lies inside [base, limit] (limit inclusive).
 * No "end + 1" is computed, so a region that ends at 0xFFFFFFFF cannot
 * overflow. Pointer to integer conversion: DEV-2.
 */
static uint8_t tcas_exec_in_region(const void * ptr, uint32_t size,
                                   uint32_t base, uint32_t limit)
{
    uint8_t  result = 0U;
    uint64_t wide;
    uint32_t address;

    if ((ptr != NULL) && (size != 0U))
    {
        wide = (uint64_t)(uintptr_t)ptr;

        if (wide <= UINT64_C(0xFFFFFFFF))
        {
            address = (uint32_t)wide;

            if ((address >= base) && (address <= limit) &&
                ((size - 1U) <= (limit - address)))
            {
                result = 1U;
            }
        }
    }

    return result;
}

static void tcas_exec_diag_clear(tcas_exec_diag_t * diag)
{
    diag->cycles_total         = 0U;
    diag->late_cycle_total     = 0U;
    diag->overrun_total        = 0U;
    diag->degraded_total       = 0U;
    diag->no_kick_total        = 0U;
    diag->a429_event_total     = 0U;
    diag->a429_fault_total     = 0U;
    diag->modes_fault_total    = 0U;
    diag->reply_total          = 0U;
    diag->reply_rejected_total = 0U;
    diag->reply_dropped_total  = 0U;
    diag->core_fault_total     = 0U;
    diag->fail_shown_total     = 0U;
    diag->fail_refused_total   = 0U;
    diag->frames_shown_total   = 0U;
}

/*
 * the ARINC 429 configuration, written into the driver block (a COPY in
 * RAM: the driver runs unprivileged and cannot read RODATA). Unused entries
 * of the label list are 0.
 */
static void tcas_exec_fill_cfg(tcas_a429_cfg_t * cfg)
{
    const uint8_t labels[TCAS_EXEC_A429_NUM_LABELS] =
    {
        TCAS_EXEC_A429_LABEL_0,
        TCAS_EXEC_A429_LABEL_1,
        TCAS_EXEC_A429_LABEL_2
    };
    uint32_t i;

    for (i = 0U; i < TCAS_A429_MAX_LABELS; i++)
    {
        cfg->labels[i] = 0U;
    }

    for (i = 0U; i < TCAS_EXEC_A429_NUM_LABELS; i++)
    {
        cfg->labels[i] = labels[i];
    }

    cfg->num_labels = (uint8_t)TCAS_EXEC_A429_NUM_LABELS;
    cfg->reserved8  = 0U;
    cfg->max_words  = (uint16_t)TCAS_EXEC_A429_MAX_WORDS;
}

/* check 3 of tcas_exec_init: the Ada context fits the block that C has */
static tcas_exec_status_t tcas_exec_check_context(void)
{
    tcas_exec_status_t status = TCAS_EXEC_OK;
    uint32_t           size   = tcas_cycle_ctx_size();
    uint32_t           align  = tcas_cycle_ctx_align();

    if ((size == 0U) || (size > TCAS_CYCLE_CTX_BYTES) ||
        (align == 0U) || (align > TCAS_CYCLE_CTX_ALIGN))
    {
        status = TCAS_EXEC_ERR_CONTEXT;
    }

    return status;
}

/* check 4 of tcas_exec_init: every init call, first failure stops the rest */
static tcas_exec_status_t tcas_exec_init_all(tcas_exec_core_t * core,
                                             tcas_exec_drv_t * drv)
{
    uint8_t             ok      = 1U;
    tcas_cycle_status_t cstatus = TCAS_CYCLE_ERR_NOT_INIT;

    tcas_exec_diag_clear(&core->diag);
    drv->word_count = 0U;
    tcas_exec_fill_cfg(&drv->a429_cfg);

    if (tcas_wdg_init(&core->wdg) != TCAS_WDG_OK)
    {
        ok = 0U;
    }

    if (ok == 1U)
    {
        if (tcas_timer_init(&core->timer) != TCAS_TIMER_OK)
        {
            ok = 0U;
        }
    }

    if (ok == 1U)
    {
        if (tcas_el0_init(&core->el0) != TCAS_EL0_OK)
        {
            ok = 0U;
        }
    }

    if (ok == 1U)
    {
        if (tcas_a429_init(&drv->a429_state, &drv->a429_cfg) != TCAS_A429_OK)
        {
            ok = 0U;
        }
    }

    if (ok == 1U)
    {
        if (tcas_modes_init(&drv->modes_state) != TCAS_MODES_OK)
        {
            ok = 0U;
        }
    }

    if (ok == 1U)
    {
        if (tcas_display_init(&drv->display_state) != TCAS_DISPLAY_OK)
        {
            ok = 0U;
        }
    }

    if (ok == 1U)
    {
        tcas_cycle_init(&core->cycle, &cstatus);

        if (cstatus != TCAS_CYCLE_OK)
        {
            ok = 0U;
        }
    }

    return (ok == 1U) ? TCAS_EXEC_OK : TCAS_EXEC_ERR_CONFIG;
}


/* ---------------------------------------------------------------------------
 * public: init
 * ------------------------------------------------------------------------ */

tcas_exec_status_t tcas_exec_init(tcas_exec_core_t * core,
                                  tcas_exec_drv_t * drv,
                                  const tcas_exec_hw_t * hw)
{
    tcas_exec_status_t status = TCAS_EXEC_OK;

    if ((core == NULL) || (drv == NULL) || (hw == NULL))
    {
        status = TCAS_EXEC_ERR_NULL;
    }
    else if (tcas_exec_hw_ok(hw) == 0U)
    {
        status = TCAS_EXEC_ERR_NULL;
    }
    else
    {
        core->initialized = 0U;                 /* refused until it succeeds */

        if (TCAS_EXEC_TARGET == 1U)
        {
            if ((tcas_exec_in_region(core, (uint32_t)sizeof(*core),
                                     TCAS_MEMMAP_DATA_CORE_BASE,
                                     TCAS_MEMMAP_DATA_CORE_LIMIT) == 0U) ||
                (tcas_exec_in_region(drv, (uint32_t)sizeof(*drv),
                                     TCAS_MEMMAP_DATA_DRV_BASE,
                                     TCAS_MEMMAP_DATA_DRV_LIMIT) == 0U))
            {
                status = TCAS_EXEC_ERR_CONFIG;
            }
        }

        if (status == TCAS_EXEC_OK)
        {
#if (TCAS_EXEC_NEEDS_ADAINIT == 1U)
            adainit();
#endif
            status = tcas_exec_check_context();
        }

        if (status == TCAS_EXEC_OK)
        {
            status = tcas_exec_init_all(core, drv);
        }

        if (status == TCAS_EXEC_OK)
        {
            core->initialized = 1U;
        }
    }

    return status;
}


/* ---------------------------------------------------------------------------
 * the supervision of the cycle
 * ------------------------------------------------------------------------ */

/*
 * begin: the clock first (it stamps the start), then the watchdog. A late
 * cycle is not an error: it is counted, marked degraded, and the cycle goes
 * on with the elapsed time that the clock delivers.
 */
static tcas_exec_status_t tcas_exec_begin(tcas_exec_core_t * core,
                                          const tcas_exec_hw_t * hw,
                                          uint32_t * elapsed_ms,
                                          uint8_t * degraded)
{
    tcas_exec_status_t  status = TCAS_EXEC_OK;
    tcas_timer_status_t ts;

    ts = tcas_timer_begin_cycle(&core->timer, hw->timer, elapsed_ms);

    if (ts == TCAS_TIMER_ERR_OVERRUN)
    {
        core->diag.late_cycle_total =
            tcas_exec_sat_inc(core->diag.late_cycle_total);
        *degraded = 1U;
    }
    else if (ts != TCAS_TIMER_OK)
    {
        status = TCAS_EXEC_ERR_CLOCK;
    }
    else
    {
        /* on time */
    }

    if (status == TCAS_EXEC_OK)
    {
        if (tcas_wdg_begin_cycle(&core->wdg) != TCAS_WDG_OK)
        {
            status = TCAS_EXEC_ERR_SEQUENCE;
        }
    }

    if (status == TCAS_EXEC_OK)
    {
        core->diag.cycles_total = tcas_exec_sat_inc(core->diag.cycles_total);
    }

    return status;
}

/*
 * end of a phase: the clock checks its deadline, then the watchdog marks it
 * done. A missed deadline is counted and marked degraded (the phase DID run,
 * so it is still marked). A refusal by either returns 0U: a programming
 * fault, the cycle must end without a kick.
 */
static uint8_t tcas_exec_end_phase(tcas_exec_core_t * core,
                                   const tcas_exec_hw_t * hw,
                                   uint8_t phase,
                                   uint8_t * degraded)
{
    uint8_t             ok = 1U;
    tcas_timer_status_t ts;

    ts = tcas_timer_check_phase(&core->timer, hw->timer,
                                (tcas_timer_phase_t)phase);

    if (ts == TCAS_TIMER_ERR_OVERRUN)
    {
        core->diag.overrun_total =
            tcas_exec_sat_inc(core->diag.overrun_total);
        *degraded = 1U;
    }
    else if (ts != TCAS_TIMER_OK)
    {
        ok = 0U;
    }
    else
    {
        /* in time */
    }

    if (ok == 1U)
    {
        if (tcas_wdg_phase_done(&core->wdg, (tcas_wdg_phase_t)phase) !=
            TCAS_WDG_OK)
        {
            ok = 0U;
        }
    }

    return ok;
}

/*
 * waits until the clock shows "target_us" since the cycle began. Bounded by
 * TCAS_EXEC_MAX_WAIT_POLLS (rule R2). Polls with tcas_timer_elapsed_us, which
 * does not count (rule F5). Returns 1U when the time was reached, 0U when the
 * poll limit ran out or the clock refused (a stopped clock).
 */
static uint8_t tcas_exec_wait_until(tcas_exec_core_t * core,
                                    const tcas_exec_hw_t * hw,
                                    uint32_t target_us)
{
    uint8_t             reached = 0U;
    uint8_t             done    = 0U;
    uint32_t            polls   = 0U;
    uint32_t            now_us  = 0U;
    tcas_timer_status_t ts;

    while ((done == 0U) && (polls < TCAS_EXEC_MAX_WAIT_POLLS))
    {
        ts = tcas_timer_elapsed_us(&core->timer, hw->timer, &now_us);

        if (ts != TCAS_TIMER_OK)
        {
            done = 1U;
        }
        else if (now_us >= target_us)
        {
            reached = 1U;
            done    = 1U;
        }
        else
        {
            TCAS_EXEC_POLL_HOOK();
        }

        polls = polls + 1U;
    }

    return reached;
}

/*
 * the end of the cycle: wait for the start of the last window, ask the clock
 * (once), kick, wait for the end of the period. Called only when every phase
 * ran in order. Any failure before the kick counts "no kick".
 */
static tcas_exec_status_t tcas_exec_finish(tcas_exec_core_t * core,
                                           const tcas_exec_hw_t * hw)
{
    tcas_exec_status_t  status = TCAS_EXEC_OK;
    tcas_timer_status_t ts;

    if (TCAS_EXEC_WAIT_FOR_PERIOD == 1U)
    {
        if (tcas_exec_wait_until(core, hw, TCAS_TIMER_KICK_EARLIEST_US) == 0U)
        {
            status = TCAS_EXEC_ERR_CLOCK;
        }
    }

    if (status == TCAS_EXEC_OK)
    {
        ts = tcas_timer_kick_allowed(&core->timer, hw->timer);

        if (ts == TCAS_TIMER_OK)
        {
            if (tcas_wdg_kick(&core->wdg, hw->wdg) != TCAS_WDG_OK)
            {
                status = TCAS_EXEC_ERR_NO_KICK;
            }
        }
        else if (ts == TCAS_TIMER_ERR_EARLY)
        {
            status = TCAS_EXEC_ERR_NO_KICK;
        }
        else
        {
            status = TCAS_EXEC_ERR_SEQUENCE;
        }
    }

    if (status != TCAS_EXEC_OK)
    {
        core->diag.no_kick_total = tcas_exec_sat_inc(core->diag.no_kick_total);
    }
    else if (TCAS_EXEC_WAIT_FOR_PERIOD == 1U)
    {
        if (tcas_exec_wait_until(core, hw, TCAS_TIMER_PERIOD_US) == 0U)
        {
            status = TCAS_EXEC_ERR_CLOCK;     /* kicked, but the clock stopped */
        }
    }
    else
    {
        /* kicked, and the host build does not wait for the period */
    }

    return status;
}


/* ---------------------------------------------------------------------------
 * the phases
 * ------------------------------------------------------------------------ */

/* phase 0: drain ARINC 429 through the trampoline, then the ownship data */
static void tcas_exec_phase_ownship(tcas_exec_core_t * core,
                                    tcas_exec_drv_t * drv,
                                    const tcas_exec_hw_t * hw)
{
    tcas_el0_status_t   r;
    tcas_cycle_status_t cs     = TCAS_CYCLE_ERR_NOT_INIT;
    uint32_t            d;
    uint8_t             usable = 0U;

    drv->word_count = 0U;                       /* fail closed: no words */

    drv->a429_args.state         = &drv->a429_state;
    drv->a429_args.cfg           = &drv->a429_cfg;
    drv->a429_args.fifo          = hw->a429;
    drv->a429_args.frame         = core->timer.cycle;
    drv->a429_args.out           = drv->words;
    drv->a429_args.capacity      = TCAS_EXEC_A429_MAX_WORDS;
    drv->a429_args.count         = &drv->word_count;
    drv->a429_args.driver_status = TCAS_EL0_NOT_RUN;

    r = tcas_el0_a429_drain(&core->el0, &drv->a429_args);

    if (r != TCAS_EL0_OK)
    {
        core->diag.a429_fault_total =
            tcas_exec_sat_inc(core->diag.a429_fault_total);
    }
    else
    {
        d = drv->a429_args.driver_status;           /* read once (rule F3) */

        if (d == (uint32_t)TCAS_A429_OK)
        {
            usable = 1U;
        }
        else if ((d == (uint32_t)TCAS_A429_ERR_OVERRUN) ||
                 (d == (uint32_t)TCAS_A429_ERR_BACKLOG))
        {
            core->diag.a429_event_total =
                tcas_exec_sat_inc(core->diag.a429_event_total);
            usable = 1U;                        /* the words were delivered */
        }
        else
        {
            core->diag.a429_fault_total =
                tcas_exec_sat_inc(core->diag.a429_fault_total);
        }
    }

    if (usable == 0U)
    {
        drv->word_count = 0U;
    }
    else if (drv->word_count > TCAS_CYCLE_MAX_WORDS)    /* rule F4 */
    {
        core->diag.a429_fault_total =
            tcas_exec_sat_inc(core->diag.a429_fault_total);
        drv->word_count = 0U;
    }
    else
    {
        /* a usable count */
    }

    tcas_cycle_ownship(&core->cycle, drv->words, drv->word_count, &cs);

    if (cs != TCAS_CYCLE_OK)
    {
        core->diag.core_fault_total =
            tcas_exec_sat_inc(core->diag.core_fault_total);
    }
}

/* hands one received reply to the core and counts what came back */
static void tcas_exec_hand_over(tcas_exec_core_t * core,
                                const tcas_exec_drv_t * drv,
                                uint32_t address)
{
    tcas_cycle_status_t cs = TCAS_CYCLE_ERR_NOT_INIT;

    core->diag.reply_total = tcas_exec_sat_inc(core->diag.reply_total);

    tcas_cycle_add_reply(&core->cycle, &drv->modes_frame, address, &cs);

    if (cs == TCAS_CYCLE_OK)
    {
        /* kept for the next run */
    }
    else if (cs == TCAS_CYCLE_ERR_REPLY_REJECTED)
    {
        core->diag.reply_rejected_total =
            tcas_exec_sat_inc(core->diag.reply_rejected_total);
    }
    else if (cs == TCAS_CYCLE_ERR_BUFFER_FULL)
    {
        core->diag.reply_dropped_total =
            tcas_exec_sat_inc(core->diag.reply_dropped_total);
    }
    else
    {
        core->diag.core_fault_total =
            tcas_exec_sat_inc(core->diag.core_fault_total);
    }
}

/*
 * one receive attempt, paired with the list entry "address" (v1 pairing:
 * reply n belongs to entry n). A reply that was taken is handed to the core
 * even if the driver marked it invalid: the parser refuses it and counts it,
 * and the pairing of the following replies is kept.
 */
static void tcas_exec_one_reply(tcas_exec_core_t * core,
                                tcas_exec_drv_t * drv,
                                const tcas_exec_hw_t * hw,
                                uint32_t address)
{
    tcas_el0_status_t r;
    uint32_t          d;
    uint8_t           taken = 0U;

    drv->modes_args.state         = &drv->modes_state;
    drv->modes_args.hw            = hw->modes;
    drv->modes_args.out           = &drv->modes_frame;
    drv->modes_args.driver_status = TCAS_EL0_NOT_RUN;

    r = tcas_el0_modes_receive(&core->el0, &drv->modes_args);

    if (r != TCAS_EL0_OK)
    {
        core->diag.modes_fault_total =
            tcas_exec_sat_inc(core->diag.modes_fault_total);
    }
    else
    {
        d = drv->modes_args.driver_status;              /* read once (F3) */

        if (d == (uint32_t)TCAS_MODES_ERR_NO_REPLY)
        {
            /* the aircraft did not answer: nothing was taken */
        }
        else if ((d == (uint32_t)TCAS_MODES_OK) ||
                 (d == (uint32_t)TCAS_MODES_ERR_OVERRUN) ||
                 (d == (uint32_t)TCAS_MODES_ERR_TIMESTAMP) ||
                 (d == (uint32_t)TCAS_MODES_ERR_LENGTH))
        {
            taken = 1U;                    /* a reply was taken, valid or not */
        }
        else
        {
            core->diag.modes_fault_total =
                tcas_exec_sat_inc(core->diag.modes_fault_total);
        }
    }

    if (taken == 1U)
    {
        tcas_exec_hand_over(core, drv, address);
    }
}

/* phase 1: one receive attempt per entry of the interrogation list */
static void tcas_exec_phase_interrogate(tcas_exec_core_t * core,
                                        tcas_exec_drv_t * drv,
                                        const tcas_exec_hw_t * hw)
{
    const uint32_t list[TCAS_EXEC_INTERROGATE_COUNT] =
        TCAS_EXEC_INTERROGATE_LIST;
    uint32_t i;

    for (i = 0U; i < TCAS_EXEC_INTERROGATE_COUNT; i++)
    {
        tcas_exec_one_reply(core, drv, hw, list[i]);
    }
}

/*
 * phases 2 and 3: the core cycle (threats and advisory, one call). An output
 * that is not usable (TCAS_CYCLE_ERR_OUTPUT) is an expected condition: the
 * format call that follows refuses it and the display shows FAIL.
 */
static void tcas_exec_phase_run(tcas_exec_core_t * core, uint32_t elapsed_ms)
{
    tcas_cycle_status_t cs = TCAS_CYCLE_ERR_NOT_INIT;

    tcas_cycle_run(&core->cycle, elapsed_ms, &cs);

    if ((cs != TCAS_CYCLE_OK) && (cs != TCAS_CYCLE_ERR_OUTPUT))
    {
        core->diag.core_fault_total =
            tcas_exec_sat_inc(core->diag.core_fault_total);
    }
}

/*
 * phase 4: format, then show; ANY refusal ends in the FAIL annunciation
 * (rule R4). Returns 1U when FAIL was asked for (the cycle is degraded).
 */
static uint8_t tcas_exec_phase_output(tcas_exec_core_t * core,
                                      tcas_exec_drv_t * drv,
                                      const tcas_exec_hw_t * hw)
{
    tcas_el0_status_t   r;
    tcas_cycle_status_t cs        = TCAS_CYCLE_ERR_NOT_INIT;
    uint8_t             need_fail = 0U;

    tcas_cycle_format(&core->cycle, &drv->display_frame, &cs);

    if (cs == TCAS_CYCLE_OK)
    {
        drv->show_args.state         = &drv->display_state;
        drv->show_args.hw            = hw->display;
        drv->show_args.frame         = &drv->display_frame;
        drv->show_args.driver_status = TCAS_EL0_NOT_RUN;

        r = tcas_el0_display_show(&core->el0, &drv->show_args);

        if ((r == TCAS_EL0_OK) &&
            (drv->show_args.driver_status == (uint32_t)TCAS_DISPLAY_OK))
        {
            core->diag.frames_shown_total =
                tcas_exec_sat_inc(core->diag.frames_shown_total);
        }
        else
        {
            need_fail = 1U;
        }
    }
    else
    {
        need_fail = 1U;

        if ((cs != TCAS_CYCLE_ERR_NO_RESULT) && (cs != TCAS_CYCLE_ERR_OUTPUT))
        {
            core->diag.core_fault_total =
                tcas_exec_sat_inc(core->diag.core_fault_total);
        }
    }

    if (need_fail == 1U)
    {
        drv->fail_args.state         = &drv->display_state;
        drv->fail_args.hw            = hw->display;
        drv->fail_args.driver_status = TCAS_EL0_NOT_RUN;

        r = tcas_el0_display_fail(&core->el0, &drv->fail_args);

        if ((r == TCAS_EL0_OK) &&
            (drv->fail_args.driver_status == (uint32_t)TCAS_DISPLAY_OK))
        {
            core->diag.fail_shown_total =
                tcas_exec_sat_inc(core->diag.fail_shown_total);
        }
        else
        {
            core->diag.fail_refused_total =
                tcas_exec_sat_inc(core->diag.fail_refused_total);
        }
    }

    return need_fail;
}


/* ---------------------------------------------------------------------------
 * public: one whole cycle
 * ------------------------------------------------------------------------ */

tcas_exec_status_t tcas_exec_cycle(tcas_exec_core_t * core,
                                   tcas_exec_drv_t * drv,
                                   const tcas_exec_hw_t * hw)
{
    tcas_exec_status_t status     = TCAS_EXEC_OK;
    uint8_t            degraded   = 0U;
    uint32_t           elapsed_ms = 0U;

    if ((core == NULL) || (drv == NULL) || (hw == NULL))
    {
        status = TCAS_EXEC_ERR_NULL;
    }
    else if (tcas_exec_hw_ok(hw) == 0U)
    {
        status = TCAS_EXEC_ERR_NULL;
    }
    else if (core->initialized != 1U)
    {
        status = TCAS_EXEC_ERR_CONFIG;
    }
    else
    {
        status = tcas_exec_begin(core, hw, &elapsed_ms, &degraded);

        /* phase 0: ownship */
        if (status == TCAS_EXEC_OK)
        {
            tcas_exec_phase_ownship(core, drv, hw);

            if (tcas_exec_end_phase(core, hw,
                                    (uint8_t)TCAS_TIMER_PHASE_OWNSHIP,
                                    &degraded) == 0U)
            {
                status = TCAS_EXEC_ERR_SEQUENCE;
            }
        }

        /* phase 1: interrogation */
        if (status == TCAS_EXEC_OK)
        {
            tcas_exec_phase_interrogate(core, drv, hw);

            if (tcas_exec_end_phase(core, hw,
                                    (uint8_t)TCAS_TIMER_PHASE_INTERROGATE,
                                    &degraded) == 0U)
            {
                status = TCAS_EXEC_ERR_SEQUENCE;
            }
        }

        /* phases 2 and 3: one core call, two deadlines, in order */
        if (status == TCAS_EXEC_OK)
        {
            tcas_exec_phase_run(core, elapsed_ms);

            if (tcas_exec_end_phase(core, hw,
                                    (uint8_t)TCAS_TIMER_PHASE_THREAT,
                                    &degraded) == 0U)
            {
                status = TCAS_EXEC_ERR_SEQUENCE;
            }
            else if (tcas_exec_end_phase(core, hw,
                                         (uint8_t)TCAS_TIMER_PHASE_ADVISORY,
                                         &degraded) == 0U)
            {
                status = TCAS_EXEC_ERR_SEQUENCE;
            }
            else
            {
                /* both phases marked */
            }
        }

        /* phase 4: output */
        if (status == TCAS_EXEC_OK)
        {
            if (tcas_exec_phase_output(core, drv, hw) == 1U)
            {
                degraded = 1U;                   /* a FAIL annunciation */
            }

            if (tcas_exec_end_phase(core, hw,
                                    (uint8_t)TCAS_TIMER_PHASE_OUTPUT,
                                    &degraded) == 0U)
            {
                status = TCAS_EXEC_ERR_SEQUENCE;
            }
        }

        /* the end: wait, kick, wait; a hard fault above means no kick */
        if (status == TCAS_EXEC_OK)
        {
            status = tcas_exec_finish(core, hw);
        }
        else
        {
            core->diag.no_kick_total =
                tcas_exec_sat_inc(core->diag.no_kick_total);
        }

        if ((status == TCAS_EXEC_OK) && (degraded == 1U))
        {
            core->diag.degraded_total =
                tcas_exec_sat_inc(core->diag.degraded_total);
            status = TCAS_EXEC_ERR_DEGRADED;
        }
    }

    return status;
}


/* ===========================================================================
 * TARGET ONLY from here: the device table and the cyclic loop
 * ======================================================================== */

#if !defined(TCAS_EL0_HOST_TEST)

/* the safe state of startup.c: interrupts off, wfi loop, NO watchdog kick */
void tcas_safe_state(void) __attribute__((noreturn));

/* the two blocks (DEV-6), placed by the linker script */
static tcas_exec_core_t tcas_exec_core TCAS_EXEC_CORE_BSS;
static tcas_exec_drv_t  tcas_exec_drv  TCAS_EXEC_DRV_BSS;

/* address to pointer, the only place (DEV-2) */
static void * tcas_exec_dev(uint32_t address)
{
    return (void *)(uintptr_t)address;
}

/*
 * 1U for the conditions that end the program: the cycle ended without a kick
 * and cannot be trusted to try again. TCAS_EXEC_ERR_NO_KICK and
 * TCAS_EXEC_ERR_DEGRADED are not among them: the next cycle may succeed, and
 * the hardware watchdog resets the unit if it does not.
 */
static uint8_t tcas_exec_is_fatal(tcas_exec_status_t status)
{
    uint8_t fatal = 0U;

    if ((status == TCAS_EXEC_ERR_NULL) || (status == TCAS_EXEC_ERR_CONFIG) ||
        (status == TCAS_EXEC_ERR_CONTEXT) || (status == TCAS_EXEC_ERR_CLOCK) ||
        (status == TCAS_EXEC_ERR_SEQUENCE))
    {
        fatal = 1U;
    }

    return fatal;
}

void tcas_main(void)
{
    tcas_exec_hw_t     hw;
    tcas_exec_status_t status;

    hw.a429    = (tcas_a429_hw_fifo_t *)
                     tcas_exec_dev(TCAS_EXEC_A429_FIFO_BASE);       /* DEV-8 */
    hw.modes   = (tcas_modes_hw_mailbox_t *)
                     tcas_exec_dev(TCAS_EXEC_MODES_MBOX_BASE);
    hw.display = (tcas_display_hw_t *)
                     tcas_exec_dev(TCAS_EXEC_DISPLAY_BASE);
    hw.wdg     = (tcas_wdg_hw_t *)
                     tcas_exec_dev(TCAS_EXEC_WDG_BASE);
    hw.timer   = (tcas_timer_hw_t *)
                     tcas_exec_dev(TCAS_EXEC_TIMER_BASE);

    status = tcas_exec_init(&tcas_exec_core, &tcas_exec_drv, &hw);

    if (status != TCAS_EXEC_OK)
    {
        tcas_safe_state();
    }

    for (;;)                                                    /* DEV-7 */
    {
        status = tcas_exec_cycle(&tcas_exec_core, &tcas_exec_drv, &hw);

        if (tcas_exec_is_fatal(status) == 1U)
        {
            tcas_safe_state();
        }
    }
}

#endif /* !TCAS_EL0_HOST_TEST */