/* ===========================================================================
 * TCAS II - Traffic Alert and Collision Avoidance System
 * ===========================================================================
 * File        : tests/unit/c/test_mpu.c
 * Module      : Unit tests of the memory protection table (Unity)
 * Language    : C11, Unity test framework
 * Assurance   : DO-178C Software Level B (target), verification artifact
 * Tests       : src/c/hal/mpu/tcas_mpu.c and .h
 * Requirements: REQ-001, REQ-004 (placeholder IDs)
 *
 * PURPOSE
 *   Checks every behavior promised in tcas_mpu.h: the validation of a
 *   region table (attributes, alignment, range, W xor X, overlap), the two
 *   register words of a region, the pure "would this access be allowed?"
 *   function that models the partition isolation (REQ-001), and the exact
 *   order in which a valid table is programmed. Each test checks one thing
 *   and has a name that says what it is.
 *
 * DESIGN RULES OF THE TESTS
 *   T1  THE TEST IS THE HARDWARE. The three port functions that touch the
 *       real MPU (tcas_mpu_port_disable, _write_region and _enable) are
 *       defined HERE, as a recorder: each call is stored with its kind,
 *       index and words. The test is linked with tcas_mpu.c and no BSP, and
 *       it can check the ORDER of the writes, which the plain-memory fakes
 *       of the other driver tests could not.
 *   T2  Expected register words and results are worked out by hand and
 *       written as literals (see the model table below). The sweeps use
 *       hand-written tables (an overlap matrix, a permission matrix, a
 *       field rule) in a different form from the driver's code.
 *   T3  Every test builds its own table (setUp clears the recorder), so
 *       tests do not depend on each other or on their order.
 *   T4  Entries of a table past "count" hold GARBAGE (every byte 0xFF).
 *       Any use of an unused entry shows up: as a validation error, or as
 *       a non-zero word written to an unused slot.
 *   T5  Every refusal also checks that NO port function was called
 *       (rule R4 of the header).
 *   T6  The boundary of every limit is tested on BOTH sides, and the two
 *       ends of the 32-bit address space are tested on purpose: a region
 *       that ends at 0xFFFFFFFF would wrap if the code ever computed
 *       "limit + 1" (rule R8 of the header).
 *
 * LIMITS (to be listed as an open item for v2)
 *   The recorder shows which words are written and in what order. It
 *   cannot show what the hardware does with them: the fault of a denied
 *   access, the meaning of the access-permission and attribute fields, and
 *   the barrier sequence can only be shown on the target, or in an
 *   emulator that models the Cortex-R52 MPU. Every one of those details is
 *   [VERIFY] in tcas_mpu.h.
 *
 * THE MODEL MEMORY MAP (the test's own partition layout, table index i)
 *   i  region           range                      access   xn
 *   0  core code        0x00000000 .. 0x0003FFFF   RO_ANY   0
 *   1  driver code      0x00040000 .. 0x0004FFFF   RO_ANY   0
 *   2  core constants   0x00050000 .. 0x0005FFFF   RO_PRIV  1
 *   3  core data        0x20000000 .. 0x2000FFFF   RW_PRIV  1
 *   4  driver data      0x20010000 .. 0x2001FFFF   RW_ANY   1
 *   5  device registers 0x40000000 .. 0x4000FFFF   RW_ANY   1   (device)
 *   Regions 0, 1 and 2 are adjacent, and so are 3 and 4: an access that
 *   crosses from one into the next is denied even when both would allow
 *   it. The I/O drivers run unprivileged, the core runs privileged.
 *
 *   HAND-WORKED REGISTER WORDS (PRBAR = base | AP << 2 | XN << 1,
 *   PRLAR = (limit with low 6 bits cleared) | ATTR << 1 | 1)
 *   i  PRBAR        PRLAR
 *   0  0x0000000C   0x0003FFC1     AP 3: 0xC
 *   1  0x0004000C   0x0004FFC1     AP 3: 0xC
 *   2  0x0005000A   0x0005FFC1     AP 2 (8) + XN (2) = 0xA
 *   3  0x20000002   0x2000FFC1     AP 0 + XN (2)
 *   4  0x20010006   0x2001FFC1     AP 1 (4) + XN (2) = 6
 *   5  0x40000006   0x4000FFC3     device: ATTR 1 << 1 = 2, plus EN
 *
 * TESTS BY GROUP
 *   validate  : arguments, count, per-region checks, precedence
 *   overlap   : identical, nested, adjacent, edges of memory, index
 *   encode    : the two register words of a region
 *   allows    : model table, edges of memory, invalid tables, isolation
 *   program   : the exact write sequence, refusals, repeated programming
 *   sweeps    : 144 region field combinations, 252 interval combinations,
 *               108 access combinations
 *
 * USAGE (from the project root; UNITY_DIR is the folder that holds
 * unity.c and unity.h, for example the one used by the MIL1553 project)
 *   UNITY_DIR=../MIL1553/tests/unity   (adjust to your path)
 *   gcc -std=c11 -Wall -Wextra -Wpedantic \
 *       -I src/c/hal/mpu -I $UNITY_DIR \
 *       tests/unit/c/test_mpu.c \
 *       src/c/hal/mpu/tcas_mpu.c \
 *       $UNITY_DIR/unity.c -o build/bin/test_mpu.exe
 *   build/bin/test_mpu.exe
 *
 * MISRA NOTES
 *   * The rules of MISRA C apply to the HAL, not to its tests. The tests
 *     use <string.h> and <stdio.h> and plain loops for clarity.
*/

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "unity.h"
#include "tcas_mpu.h"

// names used by the tests

#define NO_IDX   TCAS_MPU_NO_INDEX
#define SENT8    ((uint8_t)0x55U)          /* "this was not written" */

#define P_PRIV   TCAS_MPU_PRIVILEGED
#define P_USER   TCAS_MPU_UNPRIVILEGED
#define OP_RD    TCAS_MPU_OP_READ
#define OP_WR    TCAS_MPU_OP_WRITE
#define OP_EX    TCAS_MPU_OP_EXEC

// the recorder (rule T1): the three port functions, defined by the test

#define KIND_DISABLE  (1U)
#define KIND_WRITE    (2U)
#define KIND_ENABLE   (3U)
#define MAX_CALLS     (64U)

typedef struct
{
    uint32_t kind;
    uint32_t index;
    uint32_t prbar;
    uint32_t prlar;
} port_call_t;

static port_call_t calls[MAX_CALLS];
static uint32_t    ncalls;                 /* counts EVERY call, even past 64 */

static void record(uint32_t kind, uint32_t index, uint32_t prbar,
                   uint32_t prlar)
{
    if (ncalls < MAX_CALLS)
    {
        calls[ncalls].kind  = kind;
        calls[ncalls].index = index;
        calls[ncalls].prbar = prbar;
        calls[ncalls].prlar = prlar;
    }

    ncalls++;
}

void tcas_mpu_port_disable(void)
{
    record(KIND_DISABLE, 0U, 0U, 0U);
}

void tcas_mpu_port_write_region(uint32_t index, uint32_t prbar, uint32_t prlar)
{
    record(KIND_WRITE, index, prbar, prlar);
}

void tcas_mpu_port_enable(void)
{
    record(KIND_ENABLE, 0U, 0U, 0U);
}

// the model memory map (see the header of this file)

static const uint32_t m_base[6] =
{
    UINT32_C(0x00000000), UINT32_C(0x00040000), UINT32_C(0x00050000),
    UINT32_C(0x20000000), UINT32_C(0x20010000), UINT32_C(0x40000000)
};
static const uint32_t m_limit[6] =
{
    UINT32_C(0x0003FFFF), UINT32_C(0x0004FFFF), UINT32_C(0x0005FFFF),
    UINT32_C(0x2000FFFF), UINT32_C(0x2001FFFF), UINT32_C(0x4000FFFF)
};
static const uint8_t m_access[6] = { 3U, 3U, 2U, 0U, 1U, 1U };
static const uint8_t m_attr[6]   = { 0U, 0U, 0U, 0U, 0U, 1U };
static const uint8_t m_xn[6]     = { 0U, 0U, 1U, 1U, 1U, 1U };

// hand-worked register words of the model table 
static const uint32_t hand_prbar[6] =
{
    UINT32_C(0x0000000C), UINT32_C(0x0004000C), UINT32_C(0x0005000A),
    UINT32_C(0x20000002), UINT32_C(0x20010006), UINT32_C(0x40000006)
};
static const uint32_t hand_prlar[6] =
{
    UINT32_C(0x0003FFC1), UINT32_C(0x0004FFC1), UINT32_C(0x0005FFC1),
    UINT32_C(0x2000FFC1), UINT32_C(0x2001FFC1), UINT32_C(0x4000FFC3)
};

// fixtures and helpers

static tcas_mpu_table_t tbl;
static uint8_t          bad;

static void set_region(tcas_mpu_table_t * t, uint32_t i, uint32_t base,
                       uint32_t limit, uint8_t access, uint8_t attr,
                       uint8_t xn)
{
    t->region[i].base     = base;
    t->region[i].limit    = limit;
    t->region[i].access   = access;
    t->region[i].attr     = attr;
    t->region[i].xn       = xn;
    t->region[i].reserved = 0U;
}

// one region on its own (for the encoders) 
static void reg(tcas_mpu_region_t * r, uint32_t base, uint32_t limit,
                uint8_t access, uint8_t attr, uint8_t xn)
{
    r->base     = base;
    r->limit    = limit;
    r->access   = access;
    r->attr     = attr;
    r->xn       = xn;
    r->reserved = 0U;
}

// the six model regions; every other byte of the table is garbage (T4) 
static void make_model(tcas_mpu_table_t * t)
{
    uint32_t i = 0U;

    (void)memset(t, 0xFF, sizeof(*t));

    for (i = 0U; i < 6U; i++)
    {
        set_region(t, i, m_base[i], m_limit[i], m_access[i], m_attr[i],
                   m_xn[i]);
    }

    t->count = 6U;
}

// n regions from two arrays; read-only, executable, normal memory 
static void make_from(tcas_mpu_table_t * t, uint32_t n,
                      const uint32_t * bases, const uint32_t * limits)
{
    uint32_t i = 0U;

    (void)memset(t, 0xFF, sizeof(*t));

    for (i = 0U; i < n; i++)
    {
        set_region(t, i, bases[i], limits[i], TCAS_MPU_ACCESS_RO_ANY,
                   TCAS_MPU_ATTR_NORMAL, 0U);
    }

    t->count = n;
}

static void make_two(tcas_mpu_table_t * t, uint32_t b0, uint32_t l0,
                     uint32_t b1, uint32_t l1)
{
    const uint32_t b[2] = { b0, b1 };
    const uint32_t l[2] = { l0, l1 };

    make_from(t, 2U, b, l);
}

// n adjacent regions of 0x1000 bytes, from address 0 
static void make_flat(tcas_mpu_table_t * t, uint32_t n)
{
    uint32_t i = 0U;

    (void)memset(t, 0xFF, sizeof(*t));

    for (i = 0U; i < n; i++)
    {
        set_region(t, i, i * UINT32_C(0x1000), (i * UINT32_C(0x1000)) + 0xFFFU,
                   TCAS_MPU_ACCESS_RO_ANY, TCAS_MPU_ATTR_NORMAL, 0U);
    }

    t->count = n;
}

// validates and checks the status and the reported index 
static void expect_validate(const tcas_mpu_table_t * t,
                            tcas_mpu_status_t status, uint8_t index)
{
    bad = SENT8;
    TEST_ASSERT_EQUAL_UINT8(status, tcas_mpu_validate(t, &bad));
    TEST_ASSERT_EQUAL_UINT8(index, bad);
}

/* 1U when the recorder holds the exact programming sequence of a table
 * with "used" regions: disable, slots 0 .. 15 in order (the used ones from
 * the table, the rest zero), enable 
*/
static uint32_t sequence_ok(const tcas_mpu_table_t * t, uint32_t used)
{
    uint32_t ok = 1U;
    uint32_t k  = 0U;

    if (ncalls != 18U)
    {
        ok = 0U;
    }
    else
    {
        if ((calls[0].kind != KIND_DISABLE) || (calls[17].kind != KIND_ENABLE))
        {
            ok = 0U;
        }

        for (k = 0U; k < 16U; k++)
        {
            const uint32_t exp_bar =
                (k < used) ? tcas_mpu_prbar(&t->region[k]) : 0U;
            const uint32_t exp_lar =
                (k < used) ? tcas_mpu_prlar(&t->region[k]) : 0U;

            if ((calls[1U + k].kind != KIND_WRITE) ||
                (calls[1U + k].index != k) ||
                (calls[1U + k].prbar != exp_bar) ||
                (calls[1U + k].prlar != exp_lar))
            {
                ok = 0U;
            }
        }
    }

    return ok;
}

// program refused: the status, the index, and NO port call (rule T5) 
static void expect_refused(const tcas_mpu_table_t * t,
                           tcas_mpu_status_t status, uint8_t index)
{
    ncalls = 0U;
    bad    = SENT8;

    TEST_ASSERT_EQUAL_UINT8(status, tcas_mpu_program(t, &bad));
    TEST_ASSERT_EQUAL_UINT8(index, bad);
    TEST_ASSERT_EQUAL_UINT32(0U, ncalls);
}

// a table of accesses worked out by hand 
typedef struct
{
    uint32_t addr;
    uint32_t size;
    uint8_t  op;
    uint32_t priv;
    uint8_t  exp;
} access_row_t;

static void run_rows(const tcas_mpu_table_t * t, const access_row_t * rows,
                     uint32_t n)
{
    char     msg[48];
    uint32_t i = 0U;

    for (i = 0U; i < n; i++)
    {
        (void)snprintf(msg, sizeof(msg), "access row %u", (unsigned int)i);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(
            rows[i].exp,
            tcas_mpu_allows(t, rows[i].addr, rows[i].size, rows[i].op,
                            rows[i].priv),
            msg);
    }
}

void setUp(void)
{
    (void)memset(&tbl, 0, sizeof(tbl));
    (void)memset(calls, 0, sizeof(calls));
    ncalls = 0U;
    bad    = SENT8;
}

void tearDown(void)
{
}

// group 1: validate, arguments and count

void test_validate_null_table(void)
{
    bad = SENT8;

    TEST_ASSERT_EQUAL_UINT8(TCAS_MPU_ERR_NULL, tcas_mpu_validate(NULL, &bad));
    TEST_ASSERT_EQUAL_UINT8(NO_IDX, bad);          /* written: its pointer is usable */
}

void test_validate_null_bad_index(void)
{
    make_model(&tbl);

    TEST_ASSERT_EQUAL_UINT8(TCAS_MPU_ERR_NULL, tcas_mpu_validate(&tbl, NULL));
}

void test_validate_both_null(void)
{
    TEST_ASSERT_EQUAL_UINT8(TCAS_MPU_ERR_NULL, tcas_mpu_validate(NULL, NULL));
}

void test_validate_count_out_of_range(void)
{
    static const uint32_t counts[4] =
        { 0U, 17U, 100U, UINT32_C(0xFFFFFFFF) };
    uint32_t i = 0U;

    for (i = 0U; i < 4U; i++)
    {
        make_model(&tbl);
        tbl.count = counts[i];
        expect_validate(&tbl, TCAS_MPU_ERR_COUNT, NO_IDX);
    }
}

void test_validate_count_one_and_sixteen(void)
{
    make_model(&tbl);
    tbl.count = 1U;
    expect_validate(&tbl, TCAS_MPU_OK, NO_IDX);

    make_flat(&tbl, 16U);
    expect_validate(&tbl, TCAS_MPU_OK, NO_IDX);
}

void test_validate_sixteen_with_overlap(void)
{
    make_flat(&tbl, 16U);
    tbl.region[15].base  = 0U;                      /* the same as region 0 */
    tbl.region[15].limit = 0xFFFU;

    expect_validate(&tbl, TCAS_MPU_ERR_OVERLAP, 15U);
}

void test_validate_ignores_unused_entries(void)
{
    make_model(&tbl);

    TEST_ASSERT_EQUAL_UINT8(0xFFU, tbl.region[6].access);   /* garbage (T4) */
    TEST_ASSERT_EQUAL_UINT8(0xFFU, tbl.region[15].xn);
    expect_validate(&tbl, TCAS_MPU_OK, NO_IDX);
}

void test_validate_does_not_modify_the_table(void)
{
    tcas_mpu_table_t before;

    make_model(&tbl);
    (void)memcpy(&before, &tbl, sizeof(before));

    expect_validate(&tbl, TCAS_MPU_OK, NO_IDX);
    TEST_ASSERT_EQUAL_INT(0, memcmp(&before, &tbl, sizeof(tbl)));

    tbl.region[3].access = 9U;                      /* now it fails: still unchanged */
    (void)memcpy(&before, &tbl, sizeof(before));
    expect_validate(&tbl, TCAS_MPU_ERR_ATTR, 3U);
    TEST_ASSERT_EQUAL_INT(0, memcmp(&before, &tbl, sizeof(tbl)));
}

// group 2: validate, one region at a time

void test_validate_attr_fields(void)
{
    /* per field: two bad values, the first just past the range */
    static const uint8_t bad_values[4][2] =
        { { 4U, 255U }, { 2U, 255U }, { 2U, 255U }, { 1U, 255U } };
    uint32_t field = 0U;
    uint32_t v     = 0U;

    for (field = 0U; field < 4U; field++)
    {
        for (v = 0U; v < 2U; v++)
        {
            make_model(&tbl);

            if (field == 0U)
            {
                tbl.region[2].access = bad_values[field][v];
            }
            else if (field == 1U)
            {
                tbl.region[2].attr = bad_values[field][v];
            }
            else if (field == 2U)
            {
                tbl.region[2].xn = bad_values[field][v];
            }
            else
            {
                tbl.region[2].reserved = bad_values[field][v];
            }

            expect_validate(&tbl, TCAS_MPU_ERR_ATTR, 2U);
        }
    }
}

void test_validate_align(void)
{
    static const uint32_t bad_bases[3] =
        { UINT32_C(0x20000001), UINT32_C(0x2000003F), UINT32_C(0x20000020) };
    static const uint32_t bad_limits[5] =
        { UINT32_C(0x2000FFFE), UINT32_C(0x2000FFC0), UINT32_C(0x2000FFFD),
          UINT32_C(0x2000FF00), UINT32_C(0x00000000) };
    uint32_t i = 0U;

    for (i = 0U; i < 3U; i++)
    {
        make_model(&tbl);
        tbl.region[3].base = bad_bases[i];
        expect_validate(&tbl, TCAS_MPU_ERR_ALIGN, 3U);
    }

    for (i = 0U; i < 5U; i++)
    {
        make_model(&tbl);
        tbl.region[3].limit = bad_limits[i];
        expect_validate(&tbl, TCAS_MPU_ERR_ALIGN, 3U);
    }

    /* one granule in from either end is still aligned */
    make_model(&tbl);
    tbl.region[3].base = UINT32_C(0x20000040);
    expect_validate(&tbl, TCAS_MPU_OK, NO_IDX);

    make_model(&tbl);
    tbl.region[3].limit = UINT32_C(0x2000FFBF);
    expect_validate(&tbl, TCAS_MPU_OK, NO_IDX);
}

void test_validate_range(void)
{
    static const uint32_t b1[1] = { UINT32_C(0x1000) };
    static const uint32_t l1[1] = { UINT32_C(0x103F) };       /* one granule */
    static const uint32_t b2[1] = { UINT32_C(0x1040) };
    static const uint32_t l2[1] = { UINT32_C(0x103F) };       /* one below   */
    static const uint32_t b3[1] = { UINT32_C(0xFFFFFFC0) };
    static const uint32_t l3[1] = { UINT32_C(0x0000003F) };   /* far below   */

    /* the limit is the last byte before the base, both aligned */
    make_model(&tbl);
    tbl.region[4].base  = UINT32_C(0x20010000);
    tbl.region[4].limit = UINT32_C(0x2000FFFF);
    expect_validate(&tbl, TCAS_MPU_ERR_RANGE, 4U);

    make_from(&tbl, 1U, b2, l2);
    expect_validate(&tbl, TCAS_MPU_ERR_RANGE, 0U);

    make_from(&tbl, 1U, b3, l3);
    expect_validate(&tbl, TCAS_MPU_ERR_RANGE, 0U);

    /* the smallest region, one granule, is valid */
    make_from(&tbl, 1U, b1, l1);
    expect_validate(&tbl, TCAS_MPU_OK, NO_IDX);
}

void test_validate_wx(void)
{
    /* access 0, 1 are writable; 2, 3 read only. xn 0 may execute. Only a
     * writable region that may execute is refused */
    static const tcas_mpu_status_t expected[4][2] =
    {
        { TCAS_MPU_ERR_WX, TCAS_MPU_OK },
        { TCAS_MPU_ERR_WX, TCAS_MPU_OK },
        { TCAS_MPU_OK,     TCAS_MPU_OK },
        { TCAS_MPU_OK,     TCAS_MPU_OK }
    };
    uint32_t a = 0U;
    uint32_t x = 0U;

    for (a = 0U; a < 4U; a++)
    {
        for (x = 0U; x < 2U; x++)
        {
            make_model(&tbl);
            tbl.region[3].access = (uint8_t)a;
            tbl.region[3].xn     = (uint8_t)x;

            expect_validate(&tbl, expected[a][x],
                            (expected[a][x] == TCAS_MPU_OK) ? NO_IDX : 3U);
        }
    }
}

void test_validate_precedence_within_a_region(void)
{
    /* attributes before alignment */
    make_model(&tbl);
    tbl.region[1].access = 9U;
    tbl.region[1].base   = UINT32_C(0x00040001);
    expect_validate(&tbl, TCAS_MPU_ERR_ATTR, 1U);

    /* alignment before range: the base is misaligned and the limit is
     * below it */
    make_model(&tbl);
    tbl.region[4].base  = UINT32_C(0x20010001);
    tbl.region[4].limit = UINT32_C(0x2000FFFF);
    expect_validate(&tbl, TCAS_MPU_ERR_ALIGN, 4U);

    /* range before W xor X */
    make_model(&tbl);
    tbl.region[4].base   = UINT32_C(0x20010000);
    tbl.region[4].limit  = UINT32_C(0x2000FFFF);
    tbl.region[4].access = 0U;
    tbl.region[4].xn     = 0U;
    expect_validate(&tbl, TCAS_MPU_ERR_RANGE, 4U);

    /* alignment before W xor X */
    make_model(&tbl);
    tbl.region[4].base   = UINT32_C(0x20010001);
    tbl.region[4].access = 0U;
    tbl.region[4].xn     = 0U;
    expect_validate(&tbl, TCAS_MPU_ERR_ALIGN, 4U);

    /* attributes before W xor X */
    make_model(&tbl);
    tbl.region[4].attr   = 9U;
    tbl.region[4].access = 0U;
    tbl.region[4].xn     = 0U;
    expect_validate(&tbl, TCAS_MPU_ERR_ATTR, 4U);
}

void test_validate_first_failing_region_wins(void)
{
    /* region 1 fails W xor X, region 3 has a bad attribute: the first
     * region in index order is reported */
    make_model(&tbl);
    tbl.region[1].access = 0U;
    tbl.region[1].xn     = 0U;
    tbl.region[3].access = 9U;
    expect_validate(&tbl, TCAS_MPU_ERR_WX, 1U);

    /* region 2 is misaligned, region 4 has a bad attribute */
    make_model(&tbl);
    tbl.region[2].base   = UINT32_C(0x00050001);
    tbl.region[4].access = 9U;
    expect_validate(&tbl, TCAS_MPU_ERR_ALIGN, 2U);
}

void test_validate_single_checks_before_overlap(void)
{
    /* regions 0 and 1 overlap, and region 3 has a bad attribute: the
     * single-region failure is reported, not the overlap */
    make_model(&tbl);
    tbl.region[1].base  = UINT32_C(0x00020000);
    tbl.region[1].limit = UINT32_C(0x0002FFFF);
    tbl.region[3].access = 9U;
    expect_validate(&tbl, TCAS_MPU_ERR_ATTR, 3U);

    /* the same overlap with every region valid: now it is reported */
    make_model(&tbl);
    tbl.region[1].base  = UINT32_C(0x00020000);
    tbl.region[1].limit = UINT32_C(0x0002FFFF);
    expect_validate(&tbl, TCAS_MPU_ERR_OVERLAP, 1U);
}

// group 3: overlap

void test_overlap_identical_and_nested(void)
{
    make_two(&tbl, 0x10000U, 0x1FFFFU, 0x10000U, 0x1FFFFU);
    expect_validate(&tbl, TCAS_MPU_ERR_OVERLAP, 1U);

    make_two(&tbl, 0x10000U, 0x1FFFFU, 0x14000U, 0x14FFFU);   /* inside */
    expect_validate(&tbl, TCAS_MPU_ERR_OVERLAP, 1U);

    make_two(&tbl, 0x14000U, 0x14FFFU, 0x10000U, 0x1FFFFU);   /* around */
    expect_validate(&tbl, TCAS_MPU_ERR_OVERLAP, 1U);
}