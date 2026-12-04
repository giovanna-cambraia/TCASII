/* ===========================================================================
 * TCAS II - Traffic Alert and Collision Avoidance System
 * ===========================================================================
 * File        : src/c/exec/tcas_cycle_api.h
 * Module      : C view of the SPARK core API (Tcas.Cycle_Api), interface
 * Language    : C11, written to MISRA C:2012 (Amendment 2/3)
 * Assurance   : DO-178C Software Level B (target)
 * Partition   : P1 (cyclic executive, privileged) calling P2, P3, P4 (SPARK)
 * Requirements: REQ-001, REQ-002, REQ-003, REQ-004 (placeholder IDs)
 *
 * PURPOSE
 *   The cyclic executive (tcas_exec.c) owns the clock, the drivers and the
 *   watchdog. The SPARK core owns the decoders, the tracker, the threat
 *   logic, the RA life cycle and the formatter. This header declares the
 *   only door between them: the five calls that src/bindings/
 *   tcas-cycle_api.ads exports, plus the two functions that report the size
 *   of the context. Every name, status code and limit here has a twin in
 *   that specification, and the comment says which.
 *
 *   The core keeps all its memory in ONE block, the context. The executive
 *   allocates it in DATA_CORE (privileged memory, closed to the drivers) and
 *   passes it to every call. C never looks inside: the layout belongs to
 *   Ada. C needs the block only for its size and its alignment, and it asks
 *   Ada for both at boot (rule R3).
 *
 * THE CALLS (one per step of the 1 000 ms cycle)
 *   window        the executive does                   call
 *   boot          check the block size and alignment   tcas_cycle_ctx_size
 *                                                      tcas_cycle_ctx_align
 *   boot          prepare the context                  tcas_cycle_init
 *   0..150 ms     drain ARINC 429 into words[]         tcas_cycle_ownship
 *   150..450 ms   per reply: receive one frame         tcas_cycle_add_reply
 *   450..900 ms   threats and advisory                 tcas_cycle_run
 *   900..1000 ms  show the frame, or FAIL              tcas_cycle_format
 *
 * STATUS CODES (the Status_* constants of the Ada specification)
 *   0 OK                    the call did its job
 *   1 NOT_INITIALIZED       context not ready: nothing was changed
 *   2 BAD_ARGUMENT          a count or an address out of range
 *   3 REPLY_REJECTED        the parser refused this reply
 *   4 BUFFER_FULL           a valid reply was dropped, no room
 *   5 OUTPUT_INCONSISTENT   the cycle output is not usable
 *   6 NO_RESULT             format without a run in this cycle
 *   REPLY_REJECTED and BUFFER_FULL are normal events of a busy sky, not
 *   faults: the executive counts them and goes on. After tcas_cycle_format
 *   returns anything but OK, the executive MUST call tcas_display_fail: no
 *   result always ends in an annunciated failure, never in a stale display.
 *
 * DESIGN RULES (each one maps to a MISRA or DO-178C argument)
 *   R1  No dynamic memory and no state in this header. The context is a
 *       block that the CALLER owns (MISRA Rule 21.3).
 *   R2  NO NULL POINTER, EVER. The Ada side receives these pointers as
 *       by-reference parameters and cannot test them for NULL. So the
 *       CALLER must check every pointer before each call: the context in
 *       DATA_CORE, the words, the frames and the status in DATA_DRV (with
 *       tcas_el0_in_driver_region for the DATA_DRV ones). A call with a
 *       NULL pointer is undefined.
 *   R3  Size and alignment are asked, not assumed. The capacity below is a
 *       placeholder. At boot the executive compares tcas_cycle_ctx_size and
 *       tcas_cycle_ctx_align with the block it has, and goes to the safe
 *       state if the block is too small or too weakly aligned.
 *   R4  These calls run in the core (privileged), NOT through the EL0
 *       trampoline: the Ada code is part of the core. Only the driver
 *       functions are routed through tcas_el0_*.
 *   R5  Every status is read and acted on (MISRA Rule 17.7). There is no
 *       return value to ignore: the status is an output parameter.
 *   R6  The limits are twins. TCAS_CYCLE_MAX_WORDS and
 *       TCAS_CYCLE_MAX_REPLIES are the limits of the two drivers, and a
 *       compile-time assert below stops the build if they drift apart.
 *   R7  The words and frames are read in place. Their layouts are the ones
 *       of the three driver headers, which already mirror the Ada ports.
 *
 * ORDER OF CALLS (the executive, once per cycle)
 *   ownship BEGINS the cycle: it empties the ownship data and the replies.
 *   add_reply may follow any number of times (at most
 *   TCAS_CYCLE_MAX_REPLIES are kept). run then consumes both and makes the
 *   result, and format hands it out once. A cycle that skips a call sees no
 *   data from that phase, never the data of the previous cycle.
 *
 * TIMING BUDGET
 *   ownship: up to 128 words, three decoders each. add_reply: one parse.
 *   run: dominated by the reply loop of the scheduler (256 replies, each a
 *   search of the 60-slot track table). format: constant. [VERIFY] by WCET
 *   analysis on the target (RISK-001).
 *
 * USAGE (the executive)
 *   tcas_cycle_init(&ctx, &status);                             once
 *   tcas_cycle_ownship(&ctx, words, count, &status);            per cycle
 *   tcas_cycle_add_reply(&ctx, &frame, expected, &status);      per reply
 *   tcas_cycle_run(&ctx, elapsed_ms, &status);                  per cycle
 *   tcas_cycle_format(&ctx, &display_frame, &status);           per cycle
 *
 * MISRA NOTES
 *   * Fixed-width types only (Directive 4.6).
 *   * Status codes are uint8_t constants, not enum values (Rule 10.4).
 *   * The context is declared as an array of uint64_t, so its alignment is
 *     the one of the type and no alignment keyword is needed.
 *   * _Static_assert needs C11. Allowed under MISRA C:2012 Amendment 3.
 *   * No deviations are requested by this header.
 *
 * [VERIFY]
 *   * TCAS_CYCLE_CTX_BYTES against the real size that Ada reports.
 *   * That the Ada exports pass the parameters as plain pointers (RM B.3
 *     for Convention C record and array parameters).
 *   * Whether the bare-board Ada runtime needs adainit before the first
 *     call (src/c/exec/tcas_exec.c will call it if so).
 *
 * INCLUDE PATH
 *   -I src/c/common -I src/c/exec -I src/c/drivers/arinc429
 *   -I src/c/drivers/modes_s -I src/c/drivers/display
*/

#ifndef TCAS_CYCLE_API_H
#define TCAS_CYCLE_API_H

#include <stdint.h>

#include "tcas_common.h"
#include "tcas_a429_drv.h"
#include "tcas_modes_drv.h"
#include "tcas_display_drv.h"


// limits (twins of Tcas.Cycle_Api and Tcas.Config) 

// words taken from the ARINC 429 FIFO per cycle: Tcas.Cycle_Api.Max_Words 
#define TCAS_CYCLE_MAX_WORDS     (128U)

// replies kept per cycle: Tcas.Config.Max_Replies_Per_Cycle 
#define TCAS_CYCLE_MAX_REPLIES   (256U)

// largest Mode S address: 24 bits (the check of tcas_cycle_add_reply)
#define TCAS_CYCLE_MAX_ADDRESS   UINT32_C(0x00FFFFFF)

// the limits are those of the drivers (rule R6)
TCAS_STATIC_ASSERT(TCAS_CYCLE_MAX_WORDS == TCAS_A429_MAX_WORDS_PER_CYCLE,
                   "cycle api and ARINC 429 driver must agree on the words");
TCAS_STATIC_ASSERT(TCAS_CYCLE_MAX_REPLIES == TCAS_MODES_MAX_REPLIES_PER_CYCLE,
                   "cycle api and Mode S driver must agree on the replies");


// status codes (the Status_* constants of the Ada specification) 

typedef uint8_t tcas_cycle_status_t;

#define TCAS_CYCLE_OK                   ((tcas_cycle_status_t)0U)
#define TCAS_CYCLE_ERR_NOT_INIT         ((tcas_cycle_status_t)1U)
#define TCAS_CYCLE_ERR_ARGUMENT         ((tcas_cycle_status_t)2U)
#define TCAS_CYCLE_ERR_REPLY_REJECTED   ((tcas_cycle_status_t)3U)
#define TCAS_CYCLE_ERR_BUFFER_FULL      ((tcas_cycle_status_t)4U)
#define TCAS_CYCLE_ERR_OUTPUT           ((tcas_cycle_status_t)5U)
#define TCAS_CYCLE_ERR_NO_RESULT        ((tcas_cycle_status_t)6U)


/*
 * the context block (owned by the caller, placed in DATA_CORE)
 * C never reads or writes its contents: the layout is private to Ada.
 * TCAS_CYCLE_CTX_BYTES is a PLACEHOLDER capacity, a multiple of 8. By hand,
 * the Ada context needs about 6 KB (60 tracks, 256 replies of about 16
 * bytes, a few small records). [VERIFY] with tcas_cycle_ctx_size and make it
 * larger if the boot check of the executive refuses it.
 * TCAS_CYCLE_CTX_ALIGN is the alignment that this block guarantees.
*/

#define TCAS_CYCLE_CTX_BYTES   (8192U)
#define TCAS_CYCLE_CTX_ALIGN   (8U)

TCAS_STATIC_ASSERT((TCAS_CYCLE_CTX_BYTES % 8U) == 0U,
                   "the context capacity must be a multiple of 8 bytes");

typedef struct
{
    uint64_t block[TCAS_CYCLE_CTX_BYTES / 8U];   /* opaque, 8-byte aligned */
} tcas_cycle_ctx_t;

TCAS_STATIC_ASSERT(sizeof(tcas_cycle_ctx_t) == TCAS_CYCLE_CTX_BYTES,
                   "the context block must have no padding");


// interface (each function is exported by Tcas.Cycle_Api, see its C NAMES) 

/*
 * tcas_cycle_ctx_size, tcas_cycle_ctx_align
 *   the size (a multiple of 8) and the alignment, in bytes, that the Ada
 *   context needs. Call both once at boot and compare (rule R3): the size
 *   must not exceed TCAS_CYCLE_CTX_BYTES and the alignment must not exceed
 *   TCAS_CYCLE_CTX_ALIGN. Pure.
*/
uint32_t tcas_cycle_ctx_size(void);
uint32_t tcas_cycle_ctx_align(void);

/*
 * tcas_cycle_init
 *   prepares the context: empty track table, no advisory, no ownship data,
 *   no replies. Always TCAS_CYCLE_OK. Call once, before anything else; a
 *   zero-filled block is NOT a valid context.
*/
void tcas_cycle_init(tcas_cycle_ctx_t * ctx, uint8_t * status);

/*
 * tcas_cycle_ownship
 *   BEGINS the cycle (empties the ownship data, the replies and the result
 *   of the previous cycle, before it looks at its arguments) and decodes
 *   the first "count" words. A value is valid only if a decoded word with
 *   its label arrived in this call. Only the first "count" entries of
 *   "words" are read; the others may hold anything.
 *   TCAS_CYCLE_OK, TCAS_CYCLE_ERR_NOT_INIT or TCAS_CYCLE_ERR_ARGUMENT
 *   (count above TCAS_CYCLE_MAX_WORDS; the ownship data stays empty).
*/
void tcas_cycle_ownship(tcas_cycle_ctx_t * ctx,
                        const tcas_a429_word_t * words,
                        uint32_t count,
                        uint8_t * status);

/*
 * tcas_cycle_add_reply
 *   parses one reply and, if it is valid, keeps its measurement for the
 *   next run. "expected" is the 24-bit address that was interrogated: the
 *   reply is accepted only if its parity field gives that address.
 *   TCAS_CYCLE_OK, TCAS_CYCLE_ERR_NOT_INIT, TCAS_CYCLE_ERR_ARGUMENT
 *   (expected above TCAS_CYCLE_MAX_ADDRESS), TCAS_CYCLE_ERR_REPLY_REJECTED
 *   (counted in the context) or TCAS_CYCLE_ERR_BUFFER_FULL (counted).
*/
void tcas_cycle_add_reply(tcas_cycle_ctx_t * ctx,
                          const tcas_modes_frame_t * reply,
                          uint32_t expected,
                          uint8_t * status);

/*
 * tcas_cycle_run
 *   runs one cycle of the core on the ownship data and the replies kept so
 *   far, then consumes both. "elapsed_ms" is the time since the previous
 *   cycle began; the core saturates a value above 3 600 000 ms.
 *   TCAS_CYCLE_OK, TCAS_CYCLE_ERR_NOT_INIT or TCAS_CYCLE_ERR_OUTPUT (the
 *   cycle ran, but its output is not usable: the executive must show FAIL).
*/
void tcas_cycle_run(tcas_cycle_ctx_t * ctx,
                    uint32_t elapsed_ms,
                    uint8_t * status);

/*
 * tcas_cycle_format
 *   fills the display frame for the last run, once. Any status but
 *   TCAS_CYCLE_OK means: the frame is a blank one (standby, nothing else)
 *   and the executive must call tcas_display_fail instead of tcas_display_show.
 *   TCAS_CYCLE_OK, TCAS_CYCLE_ERR_NOT_INIT, TCAS_CYCLE_ERR_NO_RESULT (no run
 *   since the last format) or TCAS_CYCLE_ERR_OUTPUT.
*/
void tcas_cycle_format(tcas_cycle_ctx_t * ctx,
                       tcas_display_frame_t * frame,
                       uint8_t * status);

#endif