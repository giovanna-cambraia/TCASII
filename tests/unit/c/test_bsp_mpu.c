/* ===========================================================================
 * TCAS II - Traffic Alert and Collision Avoidance System
 * ===========================================================================
 * File        : tests/unit/c/test_bsp_mpu.c
 * Module      : Unit tests of the Cortex-R52 MPU port functions (Unity)
 * Language    : C11, Unity test framework
 * Assurance   : DO-178C Software Level B (target), verification artifact
 * Tests       : src/c/bsp/cortex_r52/tcas_bsp_mpu.c
 *               with the REAL src/c/hal/mpu/tcas_mpu.c and
 *               src/c/bsp/cortex_r52/tcas_memmap.c
 * Requirements: REQ-001, REQ-004 (placeholder IDs)
 *
 * PURPOSE
 *   tcas_bsp_mpu.c is the only code that touches the MPU registers. It
 *   cannot run on the host as hardware, but its LOGIC can: the order of the
 *   instructions, the arithmetic on SCTLR, the attribute values, and the
 *   guard against a bad region index. This file checks that logic by
 *   defining the nine access functions (tcas_cp15_*) as a recorder with a
 *   FAKE SCTLR, and linking tcas_bsp_mpu.c with -DTCAS_BSP_HOST_TEST.
 *   Each test checks one thing and has a name that says what it is.
 *
 * DESIGN RULES OF THE TESTS
 *   T1  THE TEST IS THE PROCESSOR. The nine tcas_cp15_* functions are
 *       defined HERE: each call is stored with its kind and its value, and
 *       the read and write of SCTLR work on a fake register (fake_sctlr).
 *       The order of the instructions can therefore be checked exactly.
 *   T2  Expected SCTLR values are worked out by hand and written as
 *       literals (see HAND-WORKED VALUES). The sweep has its own oracle
 *       written BIT BY BIT (each output bit is decided on its own), a
 *       different form from the code's mask arithmetic.
 *   T3  Every test starts from a clean recorder and a known fake SCTLR
 *       (setUp), so tests do not depend on each other or on their order.
 *   T4  The count of recorded events is checked in every test, not only the
 *       events that are expected: an instruction that should not be there
 *       (a stray PRSELR, a second DSB) shows up as a wrong count.
 *   T5  The chain tests use the REAL tcas_mpu_program and the REAL map, so
 *       the instruction stream checked here is the one the target would
 *       execute, with the hand-worked register words of the map.
 *
 * HAND-WORKED VALUES
 *   SCTLR bit 0 is M (MPU enable), bit 17 is BR (background region).
 *     disable : bit 0 cleared, every other bit kept
 *     enable  : bit 17 cleared, bit 0 set, every other bit kept
 *   in           after disable   after enable
 *   0x00000000   0x00000000      0x00000001
 *   0xFFFFFFFF   0xFFFFFFFE      0xFFFDFFFF
 *   0x00020000   0x00020000      0x00000001
 *   0x00020001   0x00020000      0x00000001
 *   0x80000000   0x80000000      0x80000001
 *   0x00C70839   0x00C70838      0x00C50839   (0xC7 and 0xFD = 0xC5)
 *   MAIR0 = 0x000004FF (attribute 0 = 0xFF normal, attribute 1 = 0x04
 *   device), MAIR1 = 0.
 *
 *   THE MAP'S REGISTER WORDS (as in test_memmap.c)
 *   i  PRBAR        PRLAR
 *   0  0x00000008   0x0007FFC1
 *   1  0x0008000C   0x0008FFC1
 *   2  0x0009000A   0x0009FFC1
 *   3  0x20000002   0x2000FFC1
 *   4  0x20010006   0x2001FFC1
 *   5  0x40000006   0x4000FFC3
 *   6  0x40010002   0x4001FFC3
 *
 *   THE FULL STREAM of programming the map (74 events)
 *     events  0 ..  3   disable: read SCTLR, write SCTLR, DSB, ISB
 *     events  4 .. 67   16 slots, 4 events each: PRSELR k, ISB, PRBAR,
 *                       PRLAR (slots 0 .. 6 from the map, 7 .. 15 zero)
 *     events 68 .. 73   enable: MAIR0, MAIR1, read SCTLR, write SCTLR,
 *                       DSB, ISB
 *
 * TESTS BY GROUP
 *   disable    : sequence, hand-worked values, MPU already off
 *   region     : sequence, words pass through, index guard
 *   enable     : sequence, hand-worked values, attribute values, order
 *   round trip : disable then enable
 *   chain      : the map's stream, refusals, programming twice
 *   sweeps     : 132 SCTLR cases, 104 region-index cases
 *
 * LIMITS (to be listed as an open item for v2)
 *   This proves the ORDER and the ARITHMETIC. It cannot prove that the
 *   instruction encodings are the right ones for the Cortex-R52 (the
 *   register names, the SCTLR bit positions, the attribute encodings, the
 *   barrier sequence): every one of those is [VERIFY] in tcas_bsp_mpu.c and
 *   can only be shown on the target or in an emulator that models the R52
 *   MPU.
 *
 * USAGE (from the project root; Unity is in tests/unity)
 *   gcc -std=c11 -Wall -Wextra -Wpedantic -DTCAS_BSP_HOST_TEST \
 *       -I src/c/common -I src/c/hal/mpu -I src/c/bsp/cortex_r52 \
 *       -I tests/unity \
 *       tests/unit/c/test_bsp_mpu.c \
 *       src/c/bsp/cortex_r52/tcas_bsp_mpu.c \
 *       src/c/bsp/cortex_r52/tcas_memmap.c \
 *       src/c/hal/mpu/tcas_mpu.c \
 *       tests/unity/unity.c \
 *       -o build/bin/test_bsp_mpu.exe
 *   build/bin/test_bsp_mpu.exe
 *
 * MISRA NOTES
 *   * The rules of MISRA C apply to the BSP, not to its tests. The tests
 *     use <string.h> and <stdio.h> and plain loops for clarity.
 * ===========================================================================
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "unity.h"
#include "tcas_memmap.h"

// the access layer, defined by the test (rule T1) he prototypes are here so that the definitions below have one

void     tcas_cp15_write_prselr(uint32_t value);
void     tcas_cp15_write_prbar(uint32_t value);
void     tcas_cp15_write_prlar(uint32_t value);
uint32_t tcas_cp15_read_sctlr(void);
void     tcas_cp15_write_sctlr(uint32_t value);
void     tcas_cp15_write_mair0(uint32_t value);
void     tcas_cp15_write_mair1(uint32_t value);
void     tcas_cp15_dsb(void);
void     tcas_cp15_isb(void);

#define K_PRSELR  (1U)
#define K_PRBAR   (2U)
#define K_PRLAR   (3U)
#define K_RD_SCTLR (4U)
#define K_WR_SCTLR (5U)
#define K_MAIR0   (6U)
#define K_MAIR1   (7U)
#define K_DSB     (8U)
#define K_ISB     (9U)

#define MAX_EV    (256U)
#define SENT32    UINT32_C(0xDEADBEEF)
#define NOT_FOUND UINT32_MAX

static uint32_t ev_kind[MAX_EV];
static uint32_t ev_val[MAX_EV];
static uint32_t nev;                  /* counts EVERY event, even past 256   */
static uint32_t fake_sctlr;           /* the fake system control register    */

static void record(uint32_t kind, uint32_t value)
{
    if (nev < MAX_EV)
    {
        ev_kind[nev] = kind;
        ev_val[nev]  = value;
    }

    nev++;
}

void tcas_cp15_write_prselr(uint32_t value)
{
    record(K_PRSELR, value);
}

void tcas_cp15_write_prbar(uint32_t value)
{
    record(K_PRBAR, value);
}

void tcas_cp15_write_prlar(uint32_t value)
{
    record(K_PRLAR, value);
}

uint32_t tcas_cp15_read_sctlr(void)
{
    record(K_RD_SCTLR, fake_sctlr);          /* records the value it returns */
    return fake_sctlr;
}

void tcas_cp15_write_sctlr(uint32_t value)
{
    record(K_WR_SCTLR, value);
    fake_sctlr = value;                      /* the write takes effect       */
}

void tcas_cp15_write_mair0(uint32_t value)
{
    record(K_MAIR0, value);
}

void tcas_cp15_write_mair1(uint32_t value)
{
    record(K_MAIR1, value);
}

void tcas_cp15_dsb(void)
{
    record(K_DSB, 0U);
}

void tcas_cp15_isb(void)
{
    record(K_ISB, 0U);
}

// the map's register words (hand-worked, as in test_memmap.c)

static const uint32_t hand_prbar[7] =
{
    UINT32_C(0x00000008), UINT32_C(0x0008000C), UINT32_C(0x0009000A),
    UINT32_C(0x20000002), UINT32_C(0x20010006), UINT32_C(0x40000006),
    UINT32_C(0x40010002)
};
static const uint32_t hand_prlar[7] =
{
    UINT32_C(0x0007FFC1), UINT32_C(0x0008FFC1), UINT32_C(0x0009FFC1),
    UINT32_C(0x2000FFC1), UINT32_C(0x2001FFC1), UINT32_C(0x4000FFC3),
    UINT32_C(0x4001FFC3)
};

// fixtures and helpers

#define NO_IDX  TCAS_MPU_NO_INDEX
#define SENT8   ((uint8_t)0x55U)

static tcas_mpu_table_t tbl;
static uint8_t          bad;

// checks one recorded event: its kind and its value 
static void ev(uint32_t i, uint32_t kind, uint32_t value)
{
    char msg[40];

    (void)snprintf(msg, sizeof(msg), "event %u", (unsigned int)i);

    TEST_ASSERT_TRUE_MESSAGE(i < MAX_EV, msg);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(kind, ev_kind[i], msg);
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(value, ev_val[i], msg);
}

// index of the first recorded event of a kind, or NOT_FOUND 
static uint32_t find_kind(uint32_t kind)
{
    uint32_t i      = 0U;
    uint32_t result = NOT_FOUND;
    uint32_t limit  = (nev < MAX_EV) ? nev : MAX_EV;

    for (i = 0U; i < limit; i++)
    {
        if ((ev_kind[i] == kind) && (result == NOT_FOUND))
        {
            result = i;
        }
    }

    return result;
}

// a clean recorder and a fake SCTLR set to v 
static void start_with(uint32_t v)
{
    nev        = 0U;
    fake_sctlr = v;
}

void setUp(void)
{
    (void)memset(ev_kind, 0, sizeof(ev_kind));
    (void)memset(ev_val, 0, sizeof(ev_val));
    (void)memset(&tbl, 0xFF, sizeof(tbl));
    nev        = 0U;
    fake_sctlr = 0U;
    bad        = SENT8;
}

void tearDown(void)
{
}

// group 1: disable

void test_disable_sequence(void)
{
    start_with(UINT32_C(0xFFFFFFFF));

    tcas_mpu_port_disable();

    TEST_ASSERT_EQUAL_UINT32(4U, nev);                       /* rule T4 */
    ev(0U, K_RD_SCTLR, UINT32_C(0xFFFFFFFF));                /* read first  */
    ev(1U, K_WR_SCTLR, UINT32_C(0xFFFFFFFE));                /* bit 0 off   */
    ev(2U, K_DSB, 0U);
    ev(3U, K_ISB, 0U);                                       /* barriers last */
    TEST_ASSERT_EQUAL_HEX32(UINT32_C(0xFFFFFFFE), fake_sctlr);
}

void test_disable_hand_values(void)
{
    static const uint32_t in[6]  =
    {
        UINT32_C(0x00000000), UINT32_C(0xFFFFFFFF), UINT32_C(0x00000001),
        UINT32_C(0x00020000), UINT32_C(0x80000001), UINT32_C(0x00C70839)
    };
    static const uint32_t out[6] =
    {
        UINT32_C(0x00000000), UINT32_C(0xFFFFFFFE), UINT32_C(0x00000000),
        UINT32_C(0x00020000), UINT32_C(0x80000000), UINT32_C(0x00C70838)
    };
    uint32_t i = 0U;

    for (i = 0U; i < 6U; i++)
    {
        start_with(in[i]);
        tcas_mpu_port_disable();

        TEST_ASSERT_EQUAL_UINT32(4U, nev);
        ev(0U, K_RD_SCTLR, in[i]);
        ev(1U, K_WR_SCTLR, out[i]);
        TEST_ASSERT_EQUAL_HEX32(out[i], fake_sctlr);
    }
}

void test_disable_still_writes_when_already_off(void)
{
    /* the MPU is already off: the write and the barriers still happen, so
     * the state the caller reaches does not depend on the state it found */
    start_with(0U);

    tcas_mpu_port_disable();

    TEST_ASSERT_EQUAL_UINT32(4U, nev);
    ev(1U, K_WR_SCTLR, 0U);
    ev(2U, K_DSB, 0U);
    ev(3U, K_ISB, 0U);
}

// group 2: write region

void test_write_region_sequence(void)
{
    start_with(SENT32);

    tcas_mpu_port_write_region(5U, UINT32_C(0x20000002), UINT32_C(0x2000FFC1));

    TEST_ASSERT_EQUAL_UINT32(4U, nev);
    ev(0U, K_PRSELR, 5U);                                    /* select first  */
    ev(1U, K_ISB, 0U);                                       /* it must take effect */
    ev(2U, K_PRBAR, UINT32_C(0x20000002));
    ev(3U, K_PRLAR, UINT32_C(0x2000FFC1));
    TEST_ASSERT_EQUAL_HEX32(SENT32, fake_sctlr);             /* SCTLR untouched */
}

void test_write_region_words_pass_through(void)
{
    /* the words are written as they are, never masked or changed here */
    start_with(SENT32);
    tcas_mpu_port_write_region(0U, UINT32_C(0xFFFFFFFF), UINT32_C(0xFFFFFFFF));
    TEST_ASSERT_EQUAL_UINT32(4U, nev);
    ev(0U, K_PRSELR, 0U);
    ev(2U, K_PRBAR, UINT32_C(0xFFFFFFFF));
    ev(3U, K_PRLAR, UINT32_C(0xFFFFFFFF));

    start_with(SENT32);
    tcas_mpu_port_write_region(0U, 0U, 0U);
    TEST_ASSERT_EQUAL_UINT32(4U, nev);
    ev(2U, K_PRBAR, 0U);
    ev(3U, K_PRLAR, 0U);
}

void test_write_region_index_guard(void)
{
    /* an index past the last slot writes NOTHING, not even PRSELR (R4) */
    static const uint32_t bad_idx[7] =
    {
        16U, 17U, 31U, 32U, 255U, UINT32_C(0x10000), UINT32_C(0xFFFFFFFF)
    };
    uint32_t i = 0U;

    for (i = 0U; i < 7U; i++)
    {
        start_with(SENT32);
        tcas_mpu_port_write_region(bad_idx[i], UINT32_C(0x11111111),
                                   UINT32_C(0x22222222));
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0U, nev, "an invalid index writes nothing");
        TEST_ASSERT_EQUAL_HEX32(SENT32, fake_sctlr);
    }

    /* the first and the last valid slots still work */
    start_with(SENT32);
    tcas_mpu_port_write_region(15U, UINT32_C(0x11111111), UINT32_C(0x22222222));
    TEST_ASSERT_EQUAL_UINT32(4U, nev);
    ev(0U, K_PRSELR, 15U);

    start_with(SENT32);
    tcas_mpu_port_write_region(0U, UINT32_C(0x11111111), UINT32_C(0x22222222));
    TEST_ASSERT_EQUAL_UINT32(4U, nev);
    ev(0U, K_PRSELR, 0U);
}

// group 3: enable

void test_enable_sequence(void)
{
    start_with(0U);

    tcas_mpu_port_enable();

    TEST_ASSERT_EQUAL_UINT32(6U, nev);
    ev(0U, K_MAIR0, UINT32_C(0x000004FF));                   /* attributes first */
    ev(1U, K_MAIR1, 0U);
    ev(2U, K_RD_SCTLR, 0U);                                  /* then SCTLR */
    ev(3U, K_WR_SCTLR, UINT32_C(0x00000001));
    ev(4U, K_DSB, 0U);
    ev(5U, K_ISB, 0U);
    TEST_ASSERT_EQUAL_HEX32(UINT32_C(0x00000001), fake_sctlr);
}

void test_enable_hand_values(void)
{
    static const uint32_t in[7]  =
    {
        UINT32_C(0x00000000), UINT32_C(0xFFFFFFFF), UINT32_C(0x00020000),
        UINT32_C(0x00020001), UINT32_C(0x80000000), UINT32_C(0x00000001),
        UINT32_C(0x00C70838)
    };
    static const uint32_t out[7] =
    {
        UINT32_C(0x00000001), UINT32_C(0xFFFDFFFF), UINT32_C(0x00000001),
        UINT32_C(0x00000001), UINT32_C(0x80000001), UINT32_C(0x00000001),
        UINT32_C(0x00C50839)
    };
    uint32_t i = 0U;

    for (i = 0U; i < 7U; i++)
    {
        start_with(in[i]);
        tcas_mpu_port_enable();

        TEST_ASSERT_EQUAL_UINT32(6U, nev);
        ev(2U, K_RD_SCTLR, in[i]);
        ev(3U, K_WR_SCTLR, out[i]);
        TEST_ASSERT_EQUAL_HEX32(out[i], fake_sctlr);

        /* the background region is OFF and the MPU is ON (rule R6) */
        TEST_ASSERT_EQUAL_UINT32(0U, (fake_sctlr >> 17U) & 1U);
        TEST_ASSERT_EQUAL_UINT32(1U, fake_sctlr & 1U);
    }
}

void test_enable_mair_values(void)
{
    start_with(0U);
    tcas_mpu_port_enable();

    TEST_ASSERT_EQUAL_UINT32(K_MAIR0, ev_kind[0]);
    TEST_ASSERT_EQUAL_UINT32(K_MAIR1, ev_kind[1]);

    TEST_ASSERT_EQUAL_HEX32(0x000004FFU, ev_val[0]);

    /* byte by byte: attribute 0 (normal, write-back) in the low byte and
     * attribute 1 (device, nGnRE) in the next; nothing above */
    TEST_ASSERT_EQUAL_HEX32(0xFFU, ev_val[0] & 0xFFU);
    TEST_ASSERT_EQUAL_HEX32(0x04U, (ev_val[0] >> 8U) & 0xFFU);
    TEST_ASSERT_EQUAL_HEX32(0x0000U, ev_val[0] >> 16U);

    TEST_ASSERT_EQUAL_HEX32(0x00000000U, ev_val[1]);
}

void test_enable_attributes_before_the_mpu_turns_on(void)
{
    uint32_t first_write = 0U;

    start_with(0U);
    tcas_mpu_port_enable();

    first_write = find_kind(K_WR_SCTLR);

    TEST_ASSERT_TRUE(first_write != NOT_FOUND);
    TEST_ASSERT_TRUE(find_kind(K_MAIR0) < first_write);
    TEST_ASSERT_TRUE(find_kind(K_MAIR1) < first_write);

    /* and the barriers come after the write that turns the MPU on */
    TEST_ASSERT_TRUE(find_kind(K_DSB) > first_write);
    TEST_ASSERT_TRUE(find_kind(K_ISB) > find_kind(K_DSB));
}

// group 4: round trip

void test_disable_then_enable_round_trip(void)
{
    /* all bits set: off, then on with the background region cleared */
    start_with(UINT32_C(0xFFFFFFFF));
    tcas_mpu_port_disable();
    TEST_ASSERT_EQUAL_HEX32(UINT32_C(0xFFFFFFFE), fake_sctlr);
    tcas_mpu_port_enable();
    TEST_ASSERT_EQUAL_HEX32(UINT32_C(0xFFFDFFFF), fake_sctlr);

    /* a named value with the MPU on and the background region on */
    start_with(UINT32_C(0x00C70839));
    tcas_mpu_port_disable();
    TEST_ASSERT_EQUAL_HEX32(UINT32_C(0x00C70838), fake_sctlr);
    tcas_mpu_port_enable();
    TEST_ASSERT_EQUAL_HEX32(UINT32_C(0x00C50839), fake_sctlr);

    /* only the two bits changed: the difference is bit 0 and bit 17 */
    TEST_ASSERT_EQUAL_HEX32(UINT32_C(0x00020000),
                            UINT32_C(0x00C70839) ^ fake_sctlr);
}

// group 5: the whole chain with the real map

void test_program_the_map_instruction_stream(void)
{
    uint32_t k    = 0U;
    uint32_t base = 0U;

    TEST_ASSERT_EQUAL_UINT8(TCAS_MEMMAP_OK, tcas_memmap_build(&tbl));
    start_with(UINT32_C(0x00C70839));

    TEST_ASSERT_EQUAL_UINT8(TCAS_MPU_OK, tcas_mpu_program(&tbl, &bad));
    TEST_ASSERT_EQUAL_UINT8(NO_IDX, bad);
    TEST_ASSERT_EQUAL_UINT32(74U, nev);                      /* rule T4 */

    /* events 0 .. 3: the MPU is turned off first */
    ev(0U, K_RD_SCTLR, UINT32_C(0x00C70839));
    ev(1U, K_WR_SCTLR, UINT32_C(0x00C70838));
    ev(2U, K_DSB, 0U);
    ev(3U, K_ISB, 0U);

    /* events 4 .. 67: all 16 slots, in index order, 4 events each */
    for (k = 0U; k < 16U; k++)
    {
        const uint32_t used = (k < 7U) ? 1U : 0U;

        base = 4U + (4U * k);

        ev(base + 0U, K_PRSELR, k);
        ev(base + 1U, K_ISB, 0U);
        ev(base + 2U, K_PRBAR, (used == 1U) ? hand_prbar[k] : 0U);
        ev(base + 3U, K_PRLAR, (used == 1U) ? hand_prlar[k] : 0U);
    }

    /* events 68 .. 73: the attributes, then the MPU is turned on last */
    ev(68U, K_MAIR0, UINT32_C(0x000004FF));
    ev(69U, K_MAIR1, 0U);
    ev(70U, K_RD_SCTLR, UINT32_C(0x00C70838));
    ev(71U, K_WR_SCTLR, UINT32_C(0x00C50839));
    ev(72U, K_DSB, 0U);
    ev(73U, K_ISB, 0U);

    TEST_ASSERT_EQUAL_HEX32(UINT32_C(0x00C50839), fake_sctlr);
}

void test_program_refuses_invalid_tables(void)
{
    /* no table: not one instruction is executed */
    start_with(SENT32);
    bad = SENT8;
    TEST_ASSERT_EQUAL_UINT8(TCAS_MPU_ERR_NULL, tcas_mpu_program(NULL, &bad));
    TEST_ASSERT_EQUAL_UINT32(0U, nev);

    /* no regions */
    (void)memset(&tbl, 0xFF, sizeof(tbl));
    tbl.count = 0U;
    start_with(SENT32);
    bad = SENT8;
    TEST_ASSERT_EQUAL_UINT8(TCAS_MPU_ERR_COUNT, tcas_mpu_program(&tbl, &bad));
    TEST_ASSERT_EQUAL_UINT8(NO_IDX, bad);
    TEST_ASSERT_EQUAL_UINT32(0U, nev);
    TEST_ASSERT_EQUAL_HEX32(SENT32, fake_sctlr);             /* SCTLR untouched */

    /* a bad attribute in region 2 */
    TEST_ASSERT_EQUAL_UINT8(TCAS_MEMMAP_OK, tcas_memmap_build(&tbl));
    tbl.region[2].access = 9U;
    start_with(SENT32);
    bad = SENT8;
    TEST_ASSERT_EQUAL_UINT8(TCAS_MPU_ERR_ATTR, tcas_mpu_program(&tbl, &bad));
    TEST_ASSERT_EQUAL_UINT8(2U, bad);
    TEST_ASSERT_EQUAL_UINT32(0U, nev);

    /* region 6 moved onto region 5: an overlap, reported on the later one */
    TEST_ASSERT_EQUAL_UINT8(TCAS_MEMMAP_OK, tcas_memmap_build(&tbl));
    tbl.region[6].base = UINT32_C(0x40000000);
    start_with(SENT32);
    bad = SENT8;
    TEST_ASSERT_EQUAL_UINT8(TCAS_MPU_ERR_OVERLAP, tcas_mpu_program(&tbl, &bad));
    TEST_ASSERT_EQUAL_UINT8(6U, bad);
    TEST_ASSERT_EQUAL_UINT32(0U, nev);
    TEST_ASSERT_EQUAL_HEX32(SENT32, fake_sctlr);

    /* a writable and executable region */
    TEST_ASSERT_EQUAL_UINT8(TCAS_MEMMAP_OK, tcas_memmap_build(&tbl));
    tbl.region[4].xn = 0U;
    start_with(SENT32);
    bad = SENT8;
    TEST_ASSERT_EQUAL_UINT8(TCAS_MPU_ERR_WX, tcas_mpu_program(&tbl, &bad));
    TEST_ASSERT_EQUAL_UINT8(4U, bad);
    TEST_ASSERT_EQUAL_UINT32(0U, nev);
}

void test_program_twice(void)
{
    uint32_t first_kind[74];
    uint32_t first_val[74];
    uint32_t i = 0U;

    TEST_ASSERT_EQUAL_UINT8(TCAS_MEMMAP_OK, tcas_memmap_build(&tbl));
    start_with(UINT32_C(0x00C70839));

    TEST_ASSERT_EQUAL_UINT8(TCAS_MPU_OK, tcas_mpu_program(&tbl, &bad));
    TEST_ASSERT_EQUAL_UINT32(74U, nev);

    for (i = 0U; i < 74U; i++)
    {
        first_kind[i] = ev_kind[i];
        first_val[i]  = ev_val[i];
    }

    /* the second program starts from the state the first one left: the MPU
     * is on and the background region is off. The fake SCTLR is NOT reset */
    nev = 0U;
    TEST_ASSERT_EQUAL_UINT8(TCAS_MPU_OK, tcas_mpu_program(&tbl, &bad));
    TEST_ASSERT_EQUAL_UINT32(74U, nev);

    for (i = 0U; i < 74U; i++)
    {
        TEST_ASSERT_EQUAL_UINT32(first_kind[i], ev_kind[i]);

        /* three values differ, because the second program starts from the
         * state the first one left (background region off): events 0 and
         * 1 (the disable reads and writes SCTLR) and event 70 (the enable
         * reads what the disable wrote). Every other event, including
         * the write at event 71, is equal */
        if (i == 1U)
        {
            TEST_ASSERT_EQUAL_HEX32(UINT32_C(0x00C70838), first_val[i]);
            TEST_ASSERT_EQUAL_HEX32(UINT32_C(0x00C50838), ev_val[i]);
        }
        else if (i == 0U)
        {
            TEST_ASSERT_EQUAL_HEX32(UINT32_C(0x00C70839), first_val[i]);
            TEST_ASSERT_EQUAL_HEX32(UINT32_C(0x00C50839), ev_val[i]);
        }
        else if (i == 70U)
        {
            TEST_ASSERT_EQUAL_HEX32(UINT32_C(0x00C70838), first_val[i]);
            TEST_ASSERT_EQUAL_HEX32(UINT32_C(0x00C50838), ev_val[i]);
        }
        else
        {
            TEST_ASSERT_EQUAL_HEX32(first_val[i], ev_val[i]);
        }
    }

    TEST_ASSERT_EQUAL_HEX32(UINT32_C(0x00C50839), fake_sctlr);
}

 // group 6: sweeps (rule T2)

// the oracles, BIT BY BIT: each output bit is decided on its own, a different form from the code's mask arithmetic 
static uint32_t oracle_off(uint32_t v)
{
    uint32_t out = 0U;
    uint32_t b   = 0U;

    for (b = 0U; b < 32U; b++)
    {
        uint32_t bit = (v >> b) & 1U;

        if (b == 0U)
        {
            bit = 0U;                         /* the MPU enable bit goes off  */
        }

        out |= (bit << b);
    }

    return out;
}

static uint32_t oracle_on(uint32_t v)
{
    uint32_t out = 0U;
    uint32_t b   = 0U;

    for (b = 0U; b < 32U; b++)
    {
        uint32_t bit = (v >> b) & 1U;

        if (b == 0U)
        {
            bit = 1U;                         /* the MPU enable bit goes on   */
        }
        else if (b == 17U)
        {
            bit = 0U;                         /* the background region is off */
        }
        else
        {
            /* every other bit is kept */
        }

        out |= (bit << b);
    }

    return out;
}

// the 66 values: 0, all ones, 32 single bits, 32 single bits cleared 
static uint32_t pattern(uint32_t i)
{
    uint32_t v = 0U;

    if (i == 0U)
    {
        v = 0U;
    }
    else if (i == 1U)
    {
        v = UINT32_C(0xFFFFFFFF);
    }
    else if (i < 34U)
    {
        v = UINT32_C(1) << (i - 2U);
    }
    else
    {
        v = ~(UINT32_C(1) << (i - 34U));
    }

    return v;
}

// 66 values x (disable and enable) = 132 cases 
void test_sweep_sctlr_bits(void)
{
    uint32_t combos = 0U;
    uint32_t nbad   = 0U;
    uint32_t i      = 0U;

    for (i = 0U; i < 66U; i++)
    {
        const uint32_t v   = pattern(i);
        const uint32_t off = oracle_off(v);
        const uint32_t on  = oracle_on(v);
        uint32_t ok = 1U;

        /* disable */
        start_with(v);
        tcas_mpu_port_disable();

        if ((nev != 4U) || (ev_kind[0] != K_RD_SCTLR) || (ev_val[0] != v) ||
            (ev_kind[1] != K_WR_SCTLR) || (ev_val[1] != off) ||
            (ev_kind[2] != K_DSB) || (ev_kind[3] != K_ISB) ||
            (fake_sctlr != off))
        {
            ok = 0U;
        }

        combos++;
        if (ok != 1U)
        {
            if (nbad == 0U)
            {
                (void)printf("sweep first mismatch: disable of 0x%08X\n",
                             (unsigned int)v);
            }
            nbad++;
        }

        /* enable */
        ok = 1U;
        start_with(v);
        tcas_mpu_port_enable();

        if ((nev != 6U) || (ev_kind[0] != K_MAIR0) || (ev_kind[1] != K_MAIR1) ||
            (ev_kind[2] != K_RD_SCTLR) || (ev_val[2] != v) ||
            (ev_kind[3] != K_WR_SCTLR) || (ev_val[3] != on) ||
            (ev_kind[4] != K_DSB) || (ev_kind[5] != K_ISB) ||
            (fake_sctlr != on))
        {
            ok = 0U;
        }

        combos++;
        if (ok != 1U)
        {
            if (nbad == 0U)
            {
                (void)printf("sweep first mismatch: enable of 0x%08X\n",
                             (unsigned int)v);
            }
            nbad++;
        }
    }

    TEST_ASSERT_EQUAL_UINT32(132U, combos);
    TEST_ASSERT_EQUAL_UINT32(0U, nbad);
}

// 16 valid indices x 5 word patterns, and 12 invalid indices x 2 word patterns = 80 + 24 = 104 cases 
void test_sweep_region_indices(void)
{
    static const uint32_t words[5][2] =
    {
        { UINT32_C(0x00000000), UINT32_C(0x00000000) },
        { UINT32_C(0xFFFFFFFF), UINT32_C(0xFFFFFFFF) },
        { UINT32_C(0x20000002), UINT32_C(0x2000FFC1) },
        { UINT32_C(0x00000008), UINT32_C(0x0007FFC1) },
        { UINT32_C(0xDEADBEC0), UINT32_C(0xCAFEF0C1) }
    };
    static const uint32_t bad_idx[12] =
    {
        16U, 17U, 31U, 32U, 63U, 64U, 255U, 256U, UINT32_C(0x10000),
        UINT32_C(0x7FFFFFFF), UINT32_C(0x80000000), UINT32_C(0xFFFFFFFF)
    };

    uint32_t combos = 0U;
    uint32_t nbad   = 0U;
    uint32_t idx = 0U;
    uint32_t w   = 0U;

    /* the valid indices */
    for (idx = 0U; idx < 16U; idx++)
    {
        for (w = 0U; w < 5U; w++)
        {
            uint32_t ok = 1U;

            start_with(SENT32);
            tcas_mpu_port_write_region(idx, words[w][0], words[w][1]);

            if ((nev != 4U) ||
                (ev_kind[0] != K_PRSELR) || (ev_val[0] != idx) ||
                (ev_kind[1] != K_ISB) ||
                (ev_kind[2] != K_PRBAR) || (ev_val[2] != words[w][0]) ||
                (ev_kind[3] != K_PRLAR) || (ev_val[3] != words[w][1]) ||
                (fake_sctlr != SENT32))
            {
                ok = 0U;
            }

            combos++;
            if (ok != 1U)
            {
                if (nbad == 0U)
                {
                    (void)printf("sweep first mismatch: valid index %u "
                                 "word pattern %u\n",
                                 (unsigned int)idx, (unsigned int)w);
                }
                nbad++;
            }
        }
    }

    /* the invalid indices: nothing may be written */
    for (idx = 0U; idx < 12U; idx++)
    {
        for (w = 0U; w < 2U; w++)
        {
            uint32_t ok = 1U;

            start_with(SENT32);
            tcas_mpu_port_write_region(bad_idx[idx], words[w][0], words[w][1]);

            if ((nev != 0U) || (fake_sctlr != SENT32))
            {
                ok = 0U;
            }

            combos++;
            if (ok != 1U)
            {
                if (nbad == 0U)
                {
                    (void)printf("sweep first mismatch: invalid index 0x%08X "
                                 "word pattern %u\n",
                                 (unsigned int)bad_idx[idx], (unsigned int)w);
                }
                nbad++;
            }
        }
    }

    TEST_ASSERT_EQUAL_UINT32(104U, combos);
    TEST_ASSERT_EQUAL_UINT32(0U, nbad);
}

// test runner

int main(void)
{
    UNITY_BEGIN();

    /* disable */
    RUN_TEST(test_disable_sequence);
    RUN_TEST(test_disable_hand_values);
    RUN_TEST(test_disable_still_writes_when_already_off);

    /* write region */
    RUN_TEST(test_write_region_sequence);
    RUN_TEST(test_write_region_words_pass_through);
    RUN_TEST(test_write_region_index_guard);

    /* enable */
    RUN_TEST(test_enable_sequence);
    RUN_TEST(test_enable_hand_values);
    RUN_TEST(test_enable_mair_values);
    RUN_TEST(test_enable_attributes_before_the_mpu_turns_on);

    /* round trip */
    RUN_TEST(test_disable_then_enable_round_trip);

    /* the whole chain */
    RUN_TEST(test_program_the_map_instruction_stream);
    RUN_TEST(test_program_refuses_invalid_tables);
    RUN_TEST(test_program_twice);

    /* sweeps */
    RUN_TEST(test_sweep_sctlr_bits);
    RUN_TEST(test_sweep_region_indices);

    return UNITY_END();
}