/* ===========================================================================
 * TCAS II - Traffic Alert and Collision Avoidance System
 * ===========================================================================
 * File        : src/c/bsp/cortex_r52/startup.c
 * Module      : Reset, vectors, memory initialization, MPU start-up and the
 *               EL0 trampoline (privilege switch for driver calls)
 * Language    : C11 with GNU file-scope assembler (documented deviations),
 *               written to MISRA C:2012 (Amendment 2/3)
 * Assurance   : DO-178C Software Level B (target)
 * Partition   : BSP, runs privileged; the call stub runs unprivileged
 * Requirements: REQ-001, REQ-004, REQ-005 (placeholder IDs)
 *
 * STATUS: EVERY register encoding, mode value and instruction form in the
 * assembler of this file is written from memory of the Armv8-R AArch32
 * architecture, WITHOUT the Cortex-R52 TRM at hand. Each is marked [Vn] and
 * listed in the table that accompanies this file. Nothing here has run on
 * hardware, an emulator or the host. The host build proves only the C
 * plumbing (rule R8 of tcas_el0.h).
 *
 * PURPOSE
 *   1 RESET. The Cortex-R52 leaves reset in EL2 (Hyp mode) [V1]. The reset
 *     handler installs the vector table, drops to EL1 (SVC mode) with
 *     interrupts masked, clears the EL1 control bits it depends on, sets the
 *     core stack and calls tcas_boot.
 *   2 BOOT (tcas_boot, C). Initializes .data and .bss of both data regions,
 *     builds the MPU table (tcas_memmap_build), programs the MPU
 *     (tcas_mpu_program) and only then calls tcas_main (the cyclic
 *     executive, tcas_exec.c, not yet written). ANY error ends in the safe
 *     state: interrupts off, wait-for-interrupt loop, NO watchdog kick, so
 *     the hardware watchdog resets the unit [V13].
 *   3 VECTORS. One table for EL2 (HVBAR) and EL1 (VBAR). Every exception
 *     except the one SVC that ends a driver call goes to the safe state and
 *     leaves a cause code and the faulting address in DATA_CORE.
 *   4 EL0 TRAMPOLINE. Implements tcas_el0.h: the four typed calls, the
 *     checks, the switch to USR mode on the driver stack and the SVC that
 *     comes back.
 *
 * HOW A DRIVER CALL RUNS (target)
 *   core (SVC)  tcas_el0_a429_drain(&ctx, &args)        [C, CODE_CORE]
 *     -> gate checks, pointer checks                      [C]
 *     -> tcas_el0_switch(ctx, call, args)                 [asm, CODE_CORE]
 *        push r4-r11 and lr on the core stack, save sp in ctx->core_sp,
 *        set sp_usr to the top of the driver stack (through SYS mode, which
 *        shares sp with USR) [V7], SPSR = USR with A, I, F masked [V8],
 *        clear r2-r12 (no core values leak), "movs pc" to the user entry
 *     -> tcas_el0_user_entry (USR, CODE_DRV)   bl tcas_el0_stub ; svc #1
 *        tcas_el0_stub (USR, CODE_DRV) runs the driver and stores its status
 *        in args->driver_status
 *     -> SVC vector (SVC mode, CODE_CORE): checks that the SVC came from
 *        USR, has number 1 and that a call is in progress; restores sp from
 *        ctx->core_sp, pops the core registers, returns to the C caller.
 *   Code that the USR side executes or reads (the stub, the user entry, the
 *   drivers) must lie in CODE_DRV, because CODE_CORE is privileged-only.
 *
 * LINKER CONTRACT (config/linker/link.ld must provide; names are the ABI)
 *   Section placement
 *     .vectors              first in CODE_CORE, at the reset vector address
 *     .text.tcas_reset      CODE_CORE (reset, fault, SVC, switch code)
 *     .text.tcas_drv        CODE_DRV (user entry and tcas_el0_stub), next to
 *                           the driver objects
 *     .bss.tcas_core        DATA_CORE (the registered context, fault cause)
 *     the core stack        DATA_CORE, NOT inside any bss or data range
 *     the driver stack      DATA_DRV, NOT inside any bss or data range
 *   Symbols (all word aligned; the *_top symbols 8-byte aligned)
 *     tcas_ld_stack_core_top, tcas_ld_stack_drv_top
 *     tcas_ld_core_data_load, tcas_ld_core_data_start, tcas_ld_core_data_end
 *     tcas_ld_core_bss_start, tcas_ld_core_bss_end
 *     tcas_ld_drv_data_load,  tcas_ld_drv_data_start,  tcas_ld_drv_data_end
 *     tcas_ld_drv_bss_start,  tcas_ld_drv_bss_end
 *   (load = where the initial values sit in non-volatile memory, RODATA
 *   region or the flash behind it; start/end = the RAM range, end exclusive.)
 *
 * DESIGN RULES (each one maps to a MISRA or DO-178C argument)
 *   R1  No dynamic memory (MISRA Rule 21.3). The only variables with static
 *       storage are the registered context pointer and the two fault words,
 *       all in DATA_CORE (privileged memory the driver cannot write).
 *   R2  Bounded execution (MISRA Rule 17.2). The only loops are the word
 *       copy and word clear of tcas_boot; their bounds come from the linker
 *       and are checked (order, alignment) before use. No recursion.
 *   R3  Every pointer argument is checked for NULL and the failure is
 *       reported, never ignored.
 *   R4  FAIL CLOSED everywhere. A refused call runs no driver code. A bad
 *       linker symbol, a table that does not validate, an MPU error, an
 *       unexpected exception, an SVC that is not the expected one: all end
 *       in the safe state, never in a "best effort" start.
 *   R5  Boot order is fixed: memory first, then table, then MPU, then the
 *       executive. The application never runs with the MPU off.
 *   R6  Privilege separation: the executive and the SPARK core run in SVC
 *       mode; driver code runs only in USR mode, with interrupts masked and
 *       its own stack, reached only through tcas_el0_*.
 *   R7  The vector handlers use no stack and no C code, so a corrupted
 *       stack cannot hide the fault.
 *   R8  Host build (-DTCAS_EL0_HOST_TEST): no assembler, no boot, no
 *       privilege switch, no region checks; see tcas_el0.h rule R8.
 *   R9  Counters saturate at UINT32_MAX and never wrap.
 *
 * ORDER OF CHECKS
 *   tcas_boot (the first failure ends in the safe state)
 *     1 linker symbols of both regions: order and word alignment
 *     2 tcas_memmap_build == TCAS_MEMMAP_OK
 *     3 tcas_mpu_program  == TCAS_MPU_OK
 *   tcas_el0_init
 *     1 ctx non-NULL                             ERR_NULL
 *     2 ctx inside DATA_CORE (target only)       ERR_POINTER
 *   tcas_el0_* (the four calls)
 *     1 ctx and args non-NULL                    ERR_NULL
 *     2 ctx initialized and the registered one   ERR_CONFIG
 *     3 no call in progress                      ERR_NESTED
 *     4 argument block inside DATA_DRV           ERR_POINTER (target only)
 *     5 every pointer of the call inside DATA_DRV or DEV_IO, and the
 *       capacity of drain at most TCAS_A429_MAX_WORDS_PER_CYCLE
 *                                                ERR_POINTER
 *   SVC vector: from USR, number 1, context registered, call in progress.
 *
 * TIMING BUDGET
 *   Boot: runs once, before the first cycle; copies and clears a few KB.
 *   One driver call: a few dozen instructions of switch plus the driver.
 *   [VERIFY] on the target against the Mode S window (up to 256 calls).
 *
 * USAGE
 *   The reset vector enters tcas_reset_handler; nothing calls it from C.
 *   The executive (tcas_exec.c) calls tcas_el0_init once and then the four
 *   tcas_el0_* functions. tcas_exec.c must place the argument blocks, the
 *   driver states and the boundary frames in DATA_DRV with
 *   __attribute__((section(".bss.tcas_drv"))) (link.ld places that section
 *   in DATA_DRV), and the context in DATA_CORE.
 *
 * MISRA NOTES (deviations requested by THIS file)
 *   DEV-1  One static pointer to the registered context (Rule 8.9 spirit):
 *          the SVC handler has no other way to find the context.
 *   DEV-2  Pointer to integer conversion (Rule 11.4, advisory), in ONE
 *          helper, tcas_addr32, because address ranges must be tested.
 *   DEV-3  File-scope assembler, GNU attributes (section, used, noreturn)
 *          and the target/host split with the preprocessor (Directive 4.3,
 *          Rule 1.2). One deviation for the whole BSP start-up.
 *   DEV-4  void * to object pointer conversion in tcas_el0_stub (Rule 11.5,
 *          advisory): the stub serves four argument types through one
 *          entry point.
 *   No other deviations.
 *
 * BUILD
 *   Host check : see the command given with this file (-DTCAS_EL0_HOST_TEST).
 *   Target     : arm-none-eabi-gcc -std=c11 -mcpu=cortex-r52 -marm
 *                -mfloat-abi=soft -ffreestanding
 *                -fno-tree-loop-distribute-patterns [V12]
 *                (-marm: the assembler is ARM state; soft float: the FPU
 *                context is not saved by the switch [V10]; the last flag
 *                keeps the compiler from turning the init loops into calls
 *                to memcpy and memset, which do not exist here.)
 *
 * INCLUDE PATH
 *   -I src/c/common -I src/c/hal/mpu -I src/c/bsp/cortex_r52
 *   -I src/c/drivers/arinc429 -I src/c/drivers/modes_s
 *   -I src/c/drivers/display
*/

#include <stddef.h>
#include <stdint.h>

#include "tcas_common.h"
#include "tcas_memmap.h"
#include "tcas_mpu.h"
#include "tcas_el0.h"
#include "tcas_a429_drv.h"
#include "tcas_modes_drv.h"
#include "tcas_display_drv.h"


#if !defined(TCAS_EL0_HOST_TEST)
#if !defined(__arm__)
#error "startup.c for the target needs an ARM compiler; use -DTCAS_EL0_HOST_TEST on the host"
#endif
#if defined(__thumb__)
#error "startup.c contains ARM-state assembler: compile with -marm"
#endif
#endif

//target and host differences (DEV-3)/

#if defined(TCAS_EL0_HOST_TEST)
#define TCAS_CORE_BSS
#define TCAS_DRV_TEXT
#define TCAS_CHECK_POINTERS  (0U)
#else
#define TCAS_CORE_BSS  __attribute__((used, section(".bss.tcas_core")))
#define TCAS_DRV_TEXT  __attribute__((section(".text.tcas_drv")))
#define TCAS_CHECK_POINTERS  (1U)
#endif

// compile-time checks: the assembler below uses these numbers

// the SVC handler reads core_sp at offset 0 and in_call at offset 4 
TCAS_STATIC_ASSERT((offsetof(tcas_el0_ctx_t, core_sp) == 0U) &&
                   (offsetof(tcas_el0_ctx_t, in_call) == 4U),
                   "assembler offsets: core_sp at 0, in_call at 4");

// the user entry in the assembler issues "svc #1" 
TCAS_STATIC_ASSERT(TCAS_EL0_SVC_RETURN == 1U,
                   "the assembler issues svc #1");

TCAS_STATIC_ASSERT(TCAS_EL0_CALL_COUNT == 4U,
                   "tcas_el0_stub serves four calls");


// prototypes of the functions that are not static

TCAS_DRV_TEXT void tcas_el0_stub(uint32_t call, void * args);

#if !defined(TCAS_EL0_HOST_TEST)
void tcas_boot(void);
void tcas_main(void);                               /* tcas_exec.c, later   */
void tcas_el0_switch(tcas_el0_ctx_t * ctx, uint32_t call, void * args);
void tcas_safe_state(void) __attribute__((noreturn));
#endif

// the one variable with static storage that the SVC handler needs (DEV-1)

static tcas_el0_ctx_t * tcas_el0_registered TCAS_CORE_BSS;

// private helpers

// saturating increment (kept static in every file on purpose) 
static uint32_t tcas_sat_inc(uint32_t value)
{
    uint32_t result = value;

    if (value != UINT32_MAX)
    {
        result = value + 1U;
    }

    return result;
}

/*
 * pointer to 32-bit address (DEV-2). Returns 1U and the address, or 0U (and
 * address 0) for NULL and for a pointer that does not fit 32 bits (host).
*/
static uint8_t tcas_addr32(const void * ptr, uint32_t * address)
{
    uint8_t  ok = 0U;
    uint64_t wide;

    *address = 0U;

    if (ptr != NULL)
    {
        wide = (uint64_t)(uintptr_t)ptr;

        if (wide <= UINT64_C(0xFFFFFFFF))
        {
            *address = (uint32_t)wide;
            ok = 1U;
        }
    }

    return ok;
}

/*
 * 1U when [address, address + size) lies inside [base, limit] (limit
 * inclusive). No "end + 1" is ever computed, so a region that ends at
 * 0xFFFFFFFF cannot overflow.
*/
static uint8_t tcas_range_in(uint32_t address, uint32_t size,
                             uint32_t base, uint32_t limit)
{
    uint8_t result;

    if (size == 0U)
    {
        result = 0U;
    }
    else if (address < base)
    {
        result = 0U;
    }
    else if (address > limit)
    {
        result = 0U;
    }
    else if ((size - 1U) > (limit - address))
    {
        result = 0U;
    }
    else
    {
        result = 1U;
    }

    return result;
}

static uint8_t tcas_in_region(const void * ptr, uint32_t size,
                              uint32_t base, uint32_t limit)
{
    uint32_t address = 0U;
    uint8_t  result  = 0U;

    if (tcas_addr32(ptr, &address) == 1U)
    {
        result = tcas_range_in(address, size, base, limit);
    }

    return result;
}

// public: region test (pure)

uint8_t tcas_el0_in_driver_region(const void * ptr, uint32_t size)
{
    uint8_t result;

    result = tcas_in_region(ptr, size,
                            TCAS_MEMMAP_DATA_DRV_BASE,
                            TCAS_MEMMAP_DATA_DRV_LIMIT);

    if (result == 0U)
    {
        result = tcas_in_region(ptr, size,
                                TCAS_MEMMAP_DEV_IO_BASE,
                                TCAS_MEMMAP_DEV_IO_LIMIT);
    }

    return result;
}

// the checks below are switched off in the host build (rule R8) 

// argument block: DATA_DRV only (order of checks, 4) 
static uint8_t tcas_el0_block_ok(const void * ptr, uint32_t size)
{
    uint8_t result = 1U;

    if (TCAS_CHECK_POINTERS == 1U)
    {
        result = tcas_in_region(ptr, size,
                                TCAS_MEMMAP_DATA_DRV_BASE,
                                TCAS_MEMMAP_DATA_DRV_LIMIT);
    }

    return result;
}

// pointer inside an argument block: DATA_DRV or DEV_IO (check 5) 
static uint8_t tcas_el0_ptr_ok(const void * ptr, uint32_t size)
{
    uint8_t result = 1U;

    if (TCAS_CHECK_POINTERS == 1U)
    {
        result = tcas_el0_in_driver_region(ptr, size);
    }

    return result;
}

//the context: DATA_CORE 
static uint8_t tcas_el0_core_ok(const void * ptr, uint32_t size)
{
    uint8_t result = 1U;

    if (TCAS_CHECK_POINTERS == 1U)
    {
        result = tcas_in_region(ptr, size,
                                TCAS_MEMMAP_DATA_CORE_BASE,
                                TCAS_MEMMAP_DATA_CORE_LIMIT);
    }

    return result;
}

// public: init

tcas_el0_status_t tcas_el0_init(tcas_el0_ctx_t * ctx)
{
    tcas_el0_status_t status;

    if (ctx == NULL)
    {
        status = TCAS_EL0_ERR_NULL;
    }
    else if (tcas_el0_core_ok(ctx, (uint32_t)sizeof(tcas_el0_ctx_t)) == 0U)
    {
        status = TCAS_EL0_ERR_POINTER;
    }
    else
    {
        ctx->core_sp       = 0U;
        ctx->in_call       = 0U;
        ctx->calls_total   = 0U;
        ctx->refused_total = 0U;
        ctx->initialized   = 1U;
        tcas_el0_registered = ctx;
        status = TCAS_EL0_OK;
    }

    return status;
}


/*
 * the call stub: the ONLY C function that runs unprivileged (target)
 * It lives in CODE_DRV, calls only driver functions, and writes only the
 * argument block (DATA_DRV). On the target, the core has already checked
 * every pointer; the MPU enforces the same limits again.
*/

TCAS_DRV_TEXT void tcas_el0_stub(uint32_t call, void * args)
{
    tcas_el0_a429_args_t *  a429;
    tcas_el0_modes_args_t * modes;
    tcas_el0_show_args_t *  show;
    tcas_el0_fail_args_t *  fail;

    if (args == NULL)
    {
        /* nothing can be done; the status stays TCAS_EL0_NOT_RUN */
    }
    else if (call == TCAS_EL0_CALL_A429_DRAIN)
    {
        a429 = (tcas_el0_a429_args_t *)args;                    /* DEV-4 */
        a429->driver_status = (uint32_t)tcas_a429_drain(a429->state,
                                                        a429->cfg,
                                                        a429->fifo,
                                                        a429->frame,
                                                        a429->out,
                                                        a429->capacity,
                                                        a429->count);
    }
    else if (call == TCAS_EL0_CALL_MODES_RECEIVE)
    {
        modes = (tcas_el0_modes_args_t *)args;                  /* DEV-4 */
        modes->driver_status = (uint32_t)tcas_modes_receive(modes->state,
                                                            modes->hw,
                                                            modes->out);
    }
    else if (call == TCAS_EL0_CALL_DISPLAY_SHOW)
    {
        show = (tcas_el0_show_args_t *)args;                    /* DEV-4 */
        show->driver_status = (uint32_t)tcas_display_show(show->state,
                                                          show->hw,
                                                          show->frame);
    }
    else if (call == TCAS_EL0_CALL_DISPLAY_FAIL)
    {
        fail = (tcas_el0_fail_args_t *)args;                    /* DEV-4 */
        fail->driver_status = (uint32_t)tcas_display_fail(fail->state,
                                                          fail->hw);
    }
    else
    {
        /* unknown call number: no driver runs, status stays NOT_RUN */
    }
}


/*
 * the transfer: the one place where the privilege switch happens (target)
 * or where the stub is called directly (host)
*/

#if defined(TCAS_EL0_HOST_TEST)

static void tcas_el0_transfer(tcas_el0_ctx_t * ctx, uint32_t call, void * args)
{
    (void)ctx;
    tcas_el0_stub(call, args);
}

#else

static void tcas_el0_transfer(tcas_el0_ctx_t * ctx, uint32_t call, void * args)
{
    tcas_el0_switch(ctx, call, args);
}

#endif

static void tcas_el0_run(tcas_el0_ctx_t * ctx, uint32_t call, void * args)
{
    ctx->in_call     = 1U;
    ctx->calls_total = tcas_sat_inc(ctx->calls_total);

    tcas_el0_transfer(ctx, call, args);

    ctx->in_call = 0U;
}

// checks 1 to 4 of the order of checks
static tcas_el0_status_t tcas_el0_gate(const tcas_el0_ctx_t * ctx,
                                       const void * args,
                                       uint32_t args_size)
{
    tcas_el0_status_t status;

    if ((ctx == NULL) || (args == NULL))
    {
        status = TCAS_EL0_ERR_NULL;
    }
    else if (ctx->initialized != 1U)
    {
        status = TCAS_EL0_ERR_CONFIG;
    }
    else if (ctx != tcas_el0_registered)
    {
        status = TCAS_EL0_ERR_CONFIG;
    }
    else if (ctx->in_call != 0U)
    {
        status = TCAS_EL0_ERR_NESTED;
    }
    else if (tcas_el0_block_ok(args, args_size) == 0U)
    {
        status = TCAS_EL0_ERR_POINTER;
    }
    else
    {
        status = TCAS_EL0_OK;
    }

    return status;
}

static void tcas_el0_note(tcas_el0_ctx_t * ctx, tcas_el0_status_t status)
{
    if (ctx != NULL)
    {
        if (status != TCAS_EL0_OK)
        {
            ctx->refused_total = tcas_sat_inc(ctx->refused_total);
        }
    }
}

// public: the four typed calls

tcas_el0_status_t tcas_el0_a429_drain(tcas_el0_ctx_t * ctx,
                                      tcas_el0_a429_args_t * args)
{
    tcas_el0_status_t status;
    uint8_t           ok;

    status = tcas_el0_gate(ctx, args, (uint32_t)sizeof(tcas_el0_a429_args_t));

    if (status == TCAS_EL0_OK)
    {
        args->driver_status = TCAS_EL0_NOT_RUN;

        ok = tcas_el0_ptr_ok(args->state, (uint32_t)sizeof(tcas_a429_state_t));
        if (ok == 1U)
        {
            ok = tcas_el0_ptr_ok(args->cfg, (uint32_t)sizeof(tcas_a429_cfg_t));
        }
        if (ok == 1U)
        {
            ok = tcas_el0_ptr_ok(args->fifo,
                                 (uint32_t)sizeof(tcas_a429_hw_fifo_t));
        }
        if (ok == 1U)
        {
            ok = tcas_el0_ptr_ok(args->count, (uint32_t)sizeof(uint32_t));
        }
        if (ok == 1U)
        {
            if (args->capacity > TCAS_A429_MAX_WORDS_PER_CYCLE)
            {
                ok = 0U;
            }
        }
        if (ok == 1U)
        {
            ok = tcas_el0_ptr_ok(args->out,
                                 args->capacity *
                                 (uint32_t)sizeof(tcas_a429_word_t));
        }
        if (ok == 0U)
        {
            status = TCAS_EL0_ERR_POINTER;
        }
    }

    if (status == TCAS_EL0_OK)
    {
        tcas_el0_run(ctx, TCAS_EL0_CALL_A429_DRAIN, args);
    }

    tcas_el0_note(ctx, status);

    return status;
}

tcas_el0_status_t tcas_el0_modes_receive(tcas_el0_ctx_t * ctx,
                                         tcas_el0_modes_args_t * args)
{
    tcas_el0_status_t status;
    uint8_t           ok;

    status = tcas_el0_gate(ctx, args, (uint32_t)sizeof(tcas_el0_modes_args_t));

    if (status == TCAS_EL0_OK)
    {
        args->driver_status = TCAS_EL0_NOT_RUN;

        ok = tcas_el0_ptr_ok(args->state, (uint32_t)sizeof(tcas_modes_state_t));
        if (ok == 1U)
        {
            ok = tcas_el0_ptr_ok(args->hw,
                                 (uint32_t)sizeof(tcas_modes_hw_mailbox_t));
        }
        if (ok == 1U)
        {
            ok = tcas_el0_ptr_ok(args->out,
                                 (uint32_t)sizeof(tcas_modes_frame_t));
        }
        if (ok == 0U)
        {
            status = TCAS_EL0_ERR_POINTER;
        }
    }

    if (status == TCAS_EL0_OK)
    {
        tcas_el0_run(ctx, TCAS_EL0_CALL_MODES_RECEIVE, args);
    }

    tcas_el0_note(ctx, status);

    return status;
}

tcas_el0_status_t tcas_el0_display_show(tcas_el0_ctx_t * ctx,
                                        tcas_el0_show_args_t * args)
{
    tcas_el0_status_t status;
    uint8_t           ok;

    status = tcas_el0_gate(ctx, args, (uint32_t)sizeof(tcas_el0_show_args_t));

    if (status == TCAS_EL0_OK)
    {
        args->driver_status = TCAS_EL0_NOT_RUN;

        ok = tcas_el0_ptr_ok(args->state,
                             (uint32_t)sizeof(tcas_display_state_t));
        if (ok == 1U)
        {
            ok = tcas_el0_ptr_ok(args->hw, (uint32_t)sizeof(tcas_display_hw_t));
        }
        if (ok == 1U)
        {
            ok = tcas_el0_ptr_ok(args->frame,
                                 (uint32_t)sizeof(tcas_display_frame_t));
        }
        if (ok == 0U)
        {
            status = TCAS_EL0_ERR_POINTER;
        }
    }

    if (status == TCAS_EL0_OK)
    {
        tcas_el0_run(ctx, TCAS_EL0_CALL_DISPLAY_SHOW, args);
    }

    tcas_el0_note(ctx, status);

    return status;
}

tcas_el0_status_t tcas_el0_display_fail(tcas_el0_ctx_t * ctx,
                                        tcas_el0_fail_args_t * args)
{
    tcas_el0_status_t status;
    uint8_t           ok;

    status = tcas_el0_gate(ctx, args, (uint32_t)sizeof(tcas_el0_fail_args_t));

    if (status == TCAS_EL0_OK)
    {
        args->driver_status = TCAS_EL0_NOT_RUN;

        ok = tcas_el0_ptr_ok(args->state,
                             (uint32_t)sizeof(tcas_display_state_t));
        if (ok == 1U)
        {
            ok = tcas_el0_ptr_ok(args->hw, (uint32_t)sizeof(tcas_display_hw_t));
        }
        if (ok == 0U)
        {
            status = TCAS_EL0_ERR_POINTER;
        }
    }

    if (status == TCAS_EL0_OK)
    {
        tcas_el0_run(ctx, TCAS_EL0_CALL_DISPLAY_FAIL, args);
    }

    tcas_el0_note(ctx, status);

    return status;
}

// TARGET ONLY from here: boot, vectors, assembler

#if !defined(TCAS_EL0_HOST_TEST)

// linker symbols (see LINKER CONTRACT); only their ADDRESSES are used 
extern uint32_t tcas_ld_core_data_load[];
extern uint32_t tcas_ld_core_data_start[];
extern uint32_t tcas_ld_core_data_end[];
extern uint32_t tcas_ld_core_bss_start[];
extern uint32_t tcas_ld_core_bss_end[];
extern uint32_t tcas_ld_drv_data_load[];
extern uint32_t tcas_ld_drv_data_start[];
extern uint32_t tcas_ld_drv_data_end[];
extern uint32_t tcas_ld_drv_bss_start[];
extern uint32_t tcas_ld_drv_bss_end[];

// what the last unexpected exception was, written by the assembler only 
static volatile uint32_t tcas_fault_cause TCAS_CORE_BSS;   /* 1 undef 2 bad svc
                                                              3 prefetch 4 data
                                                              5 hyp 6 irq 7 fiq */
static volatile uint32_t tcas_fault_lr    TCAS_CORE_BSS;   /* faulting address+  */


/*
 * copy the initial values of .data and clear .bss of ONE region.
 * Returns 1U, or 0U when a symbol is NULL, the ranges are reversed or an
 * address is not word aligned (rule R4, check 1 of tcas_boot).
 */
static uint8_t tcas_init_region(const uint32_t * data_load,
                                uint32_t * data_start,
                                const uint32_t * data_end,
                                uint32_t * bss_start,
                                const uint32_t * bss_end)
{
    uint32_t load = 0U;
    uint32_t ds   = 0U;
    uint32_t de   = 0U;
    uint32_t bs   = 0U;
    uint32_t be   = 0U;
    uint32_t i;
    uint32_t words;
    uint8_t  ok;

    ok = tcas_addr32(data_load, &load);
    if (ok == 1U) { ok = tcas_addr32(data_start, &ds); }
    if (ok == 1U) { ok = tcas_addr32(data_end,   &de); }
    if (ok == 1U) { ok = tcas_addr32(bss_start,  &bs); }
    if (ok == 1U) { ok = tcas_addr32(bss_end,    &be); }

    if (ok == 1U)
    {
        if ((de < ds) || (be < bs) ||
            (((load | ds | de | bs | be) & UINT32_C(3)) != 0U))
        {
            ok = 0U;
        }
    }

    if (ok == 1U)
    {
        words = (de - ds) / 4U;
        for (i = 0U; i < words; i++)
        {
            data_start[i] = data_load[i];
        }

        words = (be - bs) / 4U;
        for (i = 0U; i < words; i++)
        {
            bss_start[i] = 0U;
        }
    }

    return ok;
}

/*
 * boot: called by the reset handler on the core stack, in SVC mode,
 * interrupts masked, MPU off. Does not return to the reset handler except
 * after tcas_main returned (which the executive never does).
 */
void tcas_boot(void)
{
    tcas_mpu_table_t table = { { { 0U } }, 0U };
    uint8_t          bad   = TCAS_MPU_NO_INDEX;
    uint8_t          ok;

    ok = tcas_init_region(tcas_ld_core_data_load, tcas_ld_core_data_start,
                          tcas_ld_core_data_end,  tcas_ld_core_bss_start,
                          tcas_ld_core_bss_end);

    if (ok == 1U)
    {
        ok = tcas_init_region(tcas_ld_drv_data_load, tcas_ld_drv_data_start,
                              tcas_ld_drv_data_end,  tcas_ld_drv_bss_start,
                              tcas_ld_drv_bss_end);
    }

    if (ok == 1U)
    {
        if (tcas_memmap_build(&table) != TCAS_MEMMAP_OK)
        {
            ok = 0U;
        }
    }

    if (ok == 1U)
    {
        if (tcas_mpu_program(&table, &bad) != TCAS_MPU_OK)
        {
            ok = 0U;
        }
    }

    if (ok == 1U)
    {
        tcas_main();
    }

    tcas_safe_state();
}


/*
 * THE ASSEMBLER (DEV-3). ARM state, GNU unified syntax. Every instruction
 * form and register encoding is [V2] .. [V10]: check against the TRM.
 * Comments in the assembler start with "@".
 */

__asm__(
    ".syntax unified\n"
    ".arm\n"

    /* ---- vector table: one table for HVBAR and VBAR [V6] -------------- */
    ".pushsection .vectors, \"ax\"\n"
    ".balign 32\n"
    ".global tcas_vectors\n"
    "tcas_vectors:\n"
    "    b   tcas_reset_handler\n"        /* 0x00 reset                    */
    "    b   tcas_vec_undef\n"            /* 0x04 undefined instruction    */
    "    b   tcas_vec_svc\n"              /* 0x08 SVC (EL1) or HVC (EL2)   */
    "    b   tcas_vec_pabt\n"             /* 0x0C prefetch abort           */
    "    b   tcas_vec_dabt\n"             /* 0x10 data abort               */
    "    b   tcas_vec_hyp\n"              /* 0x14 hyp trap / reserved      */
    "    b   tcas_vec_irq\n"              /* 0x18 IRQ                      */
    "    b   tcas_vec_fiq\n"              /* 0x1C FIQ                      */
    ".popsection\n"

    /* ---- reset: EL2 to EL1, stack, boot ------------------------------- */
    ".pushsection .text.tcas_reset, \"ax\"\n"
    ".global tcas_reset_handler\n"
    "tcas_reset_handler:\n"
    "    cpsid   aif\n"                   /* mask IRQ, FIQ, async abort    */
    "    mrs     r0, cpsr\n"
    "    and     r0, r0, #0x1F\n"
    "    cmp     r0, #0x1A\n"             /* in Hyp mode? [V1]             */
    "    bne     tcas_el1_entry\n"        /* no: already at EL1, no drop   */
    "    ldr     r0, =tcas_vectors\n"
    "    mcr     p15, 4, r0, c12, c0, 0\n" /* HVBAR [V2]                   */
    "    mov     r0, #0\n"
    "    mcr     p15, 4, r0, c1, c1, 0\n"  /* HCR = 0 [V3] OPEN QUESTION   */
    "    mov     r0, #0x1D3\n"            /* SVC mode, A I F masked [V4]   */
    "    msr     spsr_cxsf, r0\n"         /* SPSR_hyp                      */
    "    ldr     r0, =tcas_el1_entry\n"
    "    msr     elr_hyp, r0\n"           /* banked register form [V4]     */
    "    eret\n"                          /* to SVC mode at tcas_el1_entry */
    "tcas_el1_entry:\n"
    "    cps     #0x13\n"                 /* SVC mode (no-op if already)   */
    "    cpsid   aif\n"
    "    mrc     p15, 0, r0, c1, c0, 0\n" /* SCTLR [V5]                    */
    "    ldr     r1, =0x00003005\n"       /* M, C, I, V bits [V5]          */
    "    bic     r0, r0, r1\n"            /* MPU off, caches off, low vecs */
    "    mcr     p15, 0, r0, c1, c0, 0\n"
    "    isb\n"
    "    ldr     r0, =tcas_vectors\n"
    "    mcr     p15, 0, r0, c12, c0, 0\n" /* VBAR [V5]                    */
    "    ldr     sp, =tcas_ld_stack_core_top\n"
    "    bl      tcas_boot\n"
    "    b       tcas_safe_state\n"       /* tcas_boot never returns       */
    ".ltorg\n"

    /* ---- exceptions: record the cause, then the safe state [R7] ------- */
    "tcas_vec_undef:\n"
    "    mov     r0, #1\n"
    "    b       tcas_fault\n"
    "tcas_svc_bad:\n"
    "    mov     r0, #2\n"
    "    b       tcas_fault\n"
    "tcas_vec_pabt:\n"
    "    mov     r0, #3\n"
    "    b       tcas_fault\n"
    "tcas_vec_dabt:\n"
    "    mov     r0, #4\n"
    "    b       tcas_fault\n"
    "tcas_vec_hyp:\n"
    "    mov     r0, #5\n"
    "    b       tcas_fault\n"
    "tcas_vec_irq:\n"
    "    mov     r0, #6\n"
    "    b       tcas_fault\n"
    "tcas_vec_fiq:\n"
    "    mov     r0, #7\n"
    "    b       tcas_fault\n"
    "tcas_fault:\n"
    "    cpsid   aif\n"
    "    ldr     r1, =tcas_fault_cause\n"
    "    str     r0, [r1]\n"
    "    ldr     r1, =tcas_fault_lr\n"
    "    str     lr, [r1]\n"
    ".global tcas_safe_state\n"
    "tcas_safe_state:\n"
    "    cpsid   aif\n"
    "1:  wfi\n"                           /* no watchdog kick: it resets   */
    "    b       1b\n"
    ".ltorg\n"

    /* ---- SVC vector: the end of a driver call [V9] --------------------- */
    "tcas_vec_svc:\n"
    "    mrs     r0, spsr\n"
    "    and     r0, r0, #0x1F\n"
    "    cmp     r0, #0x10\n"             /* must come from USR mode       */
    "    bne     tcas_svc_bad\n"
    "    ldr     r0, [lr, #-4]\n"         /* the svc instruction itself    */
    "    bic     r0, r0, #0xFF000000\n"   /* its 24-bit number             */
    "    cmp     r0, #1\n"                /* TCAS_EL0_SVC_RETURN           */
    "    bne     tcas_svc_bad\n"
    "    ldr     r0, =tcas_el0_registered\n"
    "    ldr     r0, [r0]\n"
    "    cmp     r0, #0\n"
    "    beq     tcas_svc_bad\n"
    "    ldr     r1, [r0, #4]\n"          /* ctx->in_call                  */
    "    cmp     r1, #1\n"
    "    bne     tcas_svc_bad\n"
    "    ldr     sp, [r0, #0]\n"          /* ctx->core_sp, from DATA_CORE  */
    "    pop     {r4-r11, lr}\n"          /* the core registers            */
    "    bx      lr\n"                    /* back into tcas_el0_transfer   */
    ".ltorg\n"

    /* ---- the switch: SVC mode to USR mode ------------------------------ */
    ".global tcas_el0_switch\n"
    "tcas_el0_switch:\n"                  /* r0 ctx, r1 call, r2 args      */
    "    push    {r4-r11, lr}\n"
    "    str     sp, [r0, #0]\n"          /* ctx->core_sp                  */
    "    cps     #0x1F\n"                 /* SYS mode: shares sp with USR  */
    "    ldr     sp, =tcas_ld_stack_drv_top\n"
    "    cps     #0x13\n"                 /* back to SVC mode [V7]         */
    "    mov     r4, #0x1D0\n"            /* USR mode, A I F masked [V8]   */
    "    msr     spsr_cxsf, r4\n"         /* SPSR_svc                      */
    "    mov     r0, r1\n"                /* stub(call, args)              */
    "    mov     r1, r2\n"
    "    mov     r2, #0\n"                /* no core values reach the      */
    "    mov     r3, #0\n"                /* driver through registers      */
    "    mov     r4, #0\n"
    "    mov     r5, #0\n"
    "    mov     r6, #0\n"
    "    mov     r7, #0\n"
    "    mov     r8, #0\n"
    "    mov     r9, #0\n"
    "    mov     r10, #0\n"
    "    mov     r11, #0\n"
    "    mov     r12, #0\n"
    "    ldr     lr, =tcas_el0_user_entry\n"
    "    movs    pc, lr\n"                /* exception return: CPSR = SPSR */
    ".ltorg\n"
    ".popsection\n"

    /* ---- the user entry: runs in USR mode, in CODE_DRV ----------------- */
    ".pushsection .text.tcas_drv, \"ax\"\n"
    ".global tcas_el0_user_entry\n"
    "tcas_el0_user_entry:\n"
    "    bl      tcas_el0_stub\n"
    "    svc     #1\n"                    /* TCAS_EL0_SVC_RETURN           */
    "1:  b       1b\n"                    /* never reached                 */
    ".popsection\n"
);

#endif