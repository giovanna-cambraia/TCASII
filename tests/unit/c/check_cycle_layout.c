/* ===========================================================================
 * TCAS II - Traffic Alert and Collision Avoidance System
 * ===========================================================================
 * File        : tests/unit/c/check_cycle_layout.c
 * Module      : Constant and layout cross-check, C side versus Ada side, of
 *               the core API
 * Language    : C11
 * Assurance   : DO-178C Software Level B (target), verification artifact
 * Checks      : src/c/exec/tcas_cycle_api.h (and the limits of the drivers)
 *               against src/bindings/tcas-cycle_api.ads and .adb
 *               and the limits in src/ada/common/config/tcas-config.ads
 * Requirements: REQ-001, REQ-004 (placeholder IDs)
 *
 * PURPOSE
 *   The C executive calls the SPARK core through five exported functions.
 *   Their status codes, their limits and the arrays they read in place are
 *   written twice, once in tcas_cycle_api.h and once in Tcas.Cycle_Api. If
 *   the two differ by one value, a refusal can be read as success, or a
 *   buffer can be read past its end, and nothing in either language
 *   notices. This file checks that they agree: every constant that has a
 *   twin, and the sizes of the arrays and of the opaque context block.
 *
 *   The three structures that cross the boundary (tcas_a429_word_t,
 *   tcas_modes_frame_t, tcas_display_frame_t) are checked by their own
 *   programs (check_a429_layout, check_modes_layout, check_display_layout).
 *   This program checks only what is new in the API.
 *
 * WHAT THIS CHECK CANNOT DO
 *   * The exported NAMES (tcas_cycle_init and the others) are checked by the
 *     link of the host test (tests/integration/exec_host): a wrong name is
 *     an undefined reference.
 *   * The size of the Ada context cannot be read here, because this program
 *     does not link the Ada code. It is checked twice at run time: by test 1
 *     of test_exec.c and by tcas_exec_init at every boot (rule R3 of
 *     tcas_cycle_api.h). Here a FLOOR is checked at compile time: the
 *     capacity must not fall below the size that was measured (see below).
 *
 * DESIGN RULES OF THE CHECK
 *   C1  The Ada side is written here as LITERALS, copied from
 *       tcas-cycle_api.ads and .adb. The check never reads the Ada files,
 *       so the two descriptions stay independent.
 *   C2  Layout is checked at COMPILE time (_Static_assert).
 *   C3  Constants are checked at RUN time, one line per constant, so a
 *       failure names the constant that differs.
 *   C4  A table is printed for review by eye.
 *   C5  Exit status is 1 if anything differs, else 0.
 *
 * THE MEASURED CONTEXT SIZE
 *   The Ada context was 6 368 bytes with alignment 4 (first run of the host
 *   test, test 1 of test_exec.c). TCAS_MEASURED_CTX_BYTES below is that
 *   number. When the Ada context grows, update it from the printout of
 *   test 1 and make the block of tcas_cycle_api.h larger if the compile
 *   fails here.
 *
 * WHEN TO RUN IT
 *   After any change to tcas_cycle_api.h, tcas-cycle_api.ads or the Mode S
 *   and ARINC 429 limits, and always before a release.
 *
 * USAGE (from the project root)
 *   gcc -std=c11 -Wall -Wextra -Wpedantic \
 *       -I src/c/common -I src/c/exec -I src/c/drivers/arinc429 \
 *       -I src/c/drivers/modes_s -I src/c/drivers/display \
 *       tests/unit/c/check_cycle_layout.c -o build/bin/check_cycle_layout.exe
 *   build/bin/check_cycle_layout.exe
 *
 * NOTES
 *   * The rules of MISRA C apply to the executive, not to this check, which
 *     uses <stdio.h> for the report.
*/

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "tcas_cycle_api.h"


// the Ada context, as measured by test 1 of test_exec.c (see above) 
#define TCAS_MEASURED_CTX_BYTES  (6368U)

// ayout, checked at compile time (rule C2)

// the status of every call is one byte: Ada U8 
TCAS_STATIC_ASSERT(sizeof(tcas_cycle_status_t) == 1U,
                   "status is Unsigned_8 in Ada");

/*
 * Word_Array in Ada is an array of Tcas.A429_Port.Word, indexed 0 .. 127.
 * Word'Size = 128 bits (16 bytes), so the array is 128 * 16 = 2 048 bytes
 * and the stride between two words is 16 bytes
*/
TCAS_STATIC_ASSERT(sizeof(tcas_a429_word_t) == 16U,
                   "Word is 16 bytes in Ada");
TCAS_STATIC_ASSERT(sizeof(tcas_a429_word_t[TCAS_CYCLE_MAX_WORDS]) == 2048U,
                   "Word_Array is 128 words of 16 bytes");

// the reply and the display frame cross the boundary one at a time 
TCAS_STATIC_ASSERT(sizeof(tcas_modes_frame_t) == 24U,
                   "Frame is 24 bytes in Ada");
TCAS_STATIC_ASSERT(sizeof(tcas_display_frame_t) == 20U,
                   "Display_Frame is 20 bytes in Ada");

// the context block: opaque, no padding, a multiple of 8 bytes, 8-aligned 
TCAS_STATIC_ASSERT(sizeof(tcas_cycle_ctx_t) == TCAS_CYCLE_CTX_BYTES,
                   "the block must be exactly TCAS_CYCLE_CTX_BYTES");
TCAS_STATIC_ASSERT((TCAS_CYCLE_CTX_BYTES % 8U) == 0U,
                   "the block must be a multiple of 8 bytes");
TCAS_STATIC_ASSERT(_Alignof(tcas_cycle_ctx_t) >= TCAS_CYCLE_CTX_ALIGN,
                   "the block must be aligned to TCAS_CYCLE_CTX_ALIGN");

// the floor: the block must hold the context that was measured
TCAS_STATIC_ASSERT(TCAS_CYCLE_CTX_BYTES >= TCAS_MEASURED_CTX_BYTES,
                   "the block is smaller than the Ada context measured");

// constants, checked at run time (rule C3)

static unsigned int failed = 0U;
static unsigned int total  = 0U;

// compares one C constant with its Ada twin and reports a difference
static void check_const(const char * name,
                        unsigned int c_value,
                        unsigned int ada_value)
{
    total++;

    if (c_value != ada_value)
    {
        failed++;
        printf("FAIL: %s  C = %u, Ada = %u\n", name, c_value, ada_value);
    }
}

#define CHECK(c_macro, ada_literal) \
    check_const(#c_macro, (unsigned int)(c_macro), (unsigned int)(ada_literal))

int main(void)
{
    /* status codes: Status_* in tcas-cycle_api.ads */
    CHECK(TCAS_CYCLE_OK,                 0U);   /* Status_OK                  */
    CHECK(TCAS_CYCLE_ERR_NOT_INIT,       1U);   /* Status_Not_Initialized     */
    CHECK(TCAS_CYCLE_ERR_ARGUMENT,       2U);   /* Status_Bad_Argument        */
    CHECK(TCAS_CYCLE_ERR_REPLY_REJECTED, 3U);   /* Status_Reply_Rejected      */
    CHECK(TCAS_CYCLE_ERR_BUFFER_FULL,    4U);   /* Status_Buffer_Full         */
    CHECK(TCAS_CYCLE_ERR_OUTPUT,         5U);   /* Status_Output_Inconsistent */
    CHECK(TCAS_CYCLE_ERR_NO_RESULT,      6U);   /* Status_No_Result           */

    /* words per cycle: Max_Words in tcas-cycle_api.ads */
    CHECK(TCAS_CYCLE_MAX_WORDS,              128U);
    CHECK(TCAS_A429_MAX_WORDS_PER_CYCLE,     128U);   /* the driver's twin */

    /* replies per cycle: Max_Replies_Per_Cycle in tcas-config.ads */
    CHECK(TCAS_CYCLE_MAX_REPLIES,            256U);
    CHECK(TCAS_MODES_MAX_REPLIES_PER_CYCLE,  256U);   /* the driver's twin */

    /* largest address: Max_Address in tcas-cycle_api.adb, 2 ** 24 - 1 */
    CHECK(TCAS_CYCLE_MAX_ADDRESS, 16777215U);

    /* a note on the alignment: Ada reported 4 for Context'Alignment; the C
     * block guarantees 8, which is stronger, so any value from 1 to 8 is
     * accepted by the boot check */
    CHECK(TCAS_CYCLE_CTX_ALIGN, 8U);

    /* table, for review by eye (rule C4) */
    printf("tcas_cycle_ctx_t     block %u bytes, alignment %u\n",
           (unsigned int)sizeof(tcas_cycle_ctx_t),
           (unsigned int)_Alignof(tcas_cycle_ctx_t));
    printf("Ada context          %u bytes measured, margin %u bytes\n",
           (unsigned int)TCAS_MEASURED_CTX_BYTES,
           (unsigned int)(TCAS_CYCLE_CTX_BYTES - TCAS_MEASURED_CTX_BYTES));
    printf("tcas_a429_word_t     stride %u bytes, array of %u = %u bytes\n",
           (unsigned int)sizeof(tcas_a429_word_t),
           (unsigned int)TCAS_CYCLE_MAX_WORDS,
           (unsigned int)sizeof(tcas_a429_word_t[TCAS_CYCLE_MAX_WORDS]));
    printf("tcas_modes_frame_t   %u bytes\n",
           (unsigned int)sizeof(tcas_modes_frame_t));
    printf("tcas_display_frame_t %u bytes\n",
           (unsigned int)sizeof(tcas_display_frame_t));
    printf("tcas_cycle_status_t  %u byte\n",
           (unsigned int)sizeof(tcas_cycle_status_t));

    printf("check_cycle_layout: %u constants checked, %u failed\n",
           total, failed);

    if (failed != 0U)
    {
        printf("FAIL\n");
        return 1;
    }

    printf("OK\n");
    return 0;
}