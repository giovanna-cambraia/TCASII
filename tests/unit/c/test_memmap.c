/* ===========================================================================
 * TCAS II - Traffic Alert and Collision Avoidance System
 * ===========================================================================
 * File        : tests/unit/c/test_memmap.c
 * Module      : Unit tests of the board memory map (Unity)
 * Language    : C11, Unity test framework
 * Assurance   : DO-178C Software Level B (target), verification artifact
 * Tests       : src/c/bsp/cortex_r52/tcas_memmap.c and .h
 *               with the REAL src/c/hal/mpu/tcas_mpu.c
 * Requirements: REQ-001, REQ-004 (placeholder IDs)
 *
 * PURPOSE
 *   tcas_memmap.h says which address range belongs to which partition and
 *   with which rights. This file proves, on the host, what that map
 *   GUARANTEES, as tcas_memmap.h promises it:
 *     * the table that tcas_memmap_build makes is the table of the header,
 *       region by region, and it is valid;
 *     * unprivileged code (the I/O drivers) cannot read or write the core
 *       data, cannot read the core constants or the core code, and cannot
 *       reach the watchdog or the clock;
 *     * nobody can write any code or any constant, not even the core;
 *     * no data region and no device region can execute (W xor X);
 *     * an access that starts in one region and ends in the next is denied,
 *       even when both regions allow it;
 *     * every address outside the seven regions is denied;
 *     * a failed validation leaves a table that nothing accepts, and
 *       programs no hardware.
 *   The fault itself (the MPU refusing a real access) can only be shown on
 *   the target; here the PURE function tcas_mpu_allows stands in for it.
 *
 * DESIGN RULES OF THE TESTS
 *   T1  THE TEST HAS ITS OWN COPY OF THE MAP. The seven regions are written
 *       below as LITERALS, copied from the table in tcas_memmap.h, not as
 *       its macros. The test and the header agree only if both are right,
 *       and an edit of an address in the header fails the test until the
 *       test is changed on purpose.
 *   T2  THE ORACLE IS A TABLE. Whether an access is allowed is read from a
 *       hand-worked matrix of rights (see HAND-WORKED VALUES), and the
 *       region of an address is found by a plain interval search over the
 *       literals. Neither is a copy of the code under test.
 *   T3  THE HARDWARE IS A RECORDER. tcas_mpu.c needs the three port
 *       functions; they are defined here and only record what is asked of
 *       them, so the test can prove that building the map touches no
 *       hardware and that programming it writes the right words.
 *   T4  THE FAILURE PATH IS FORCED. tcas_memmap_build calls
 *       tcas_mpu_validate on its own result. With -Wl,--wrap that call goes
 *       to __wrap_tcas_mpu_validate below, which either calls the real
 *       function or returns the error that a test chooses. Calls made
 *       inside tcas_mpu.c itself are not wrapped.
 *   T5  setUp puts a sentinel in the table and in the recorder, so "not
 *       written" is provable and no test depends on another.
 *
 * HAND-WORKED VALUES
 *   Access codes: 0 RW privileged, 1 RW any, 2 RO privileged, 3 RO any.
 *   Attributes: 0 normal, 1 device.
 *   i  name       base        limit       access  attr  xn   PRBAR       PRLAR
 *   0  CODE_CORE  0x00000000  0x0007FFFF  2       0     0    0x00000008  0x0007FFC1
 *   1  CODE_DRV   0x00080000  0x0008FFFF  3       0     0    0x0008000C  0x0008FFC1
 *   2  RODATA     0x00090000  0x0009FFFF  2       0     1    0x0009000A  0x0009FFC1
 *   3  DATA_CORE  0x20000000  0x2000FFFF  0       0     1    0x20000002  0x2000FFC1
 *   4  DATA_DRV   0x20010000  0x2001FFFF  1       0     1    0x20010006  0x2001FFC1
 *   5  DEV_IO     0x40000000  0x4000FFFF  1       1     1    0x40000006  0x4000FFC3
 *   6  DEV_SUP    0x40010000  0x4001FFFF  0       1     1    0x40010002  0x4001FFC3
 *   PRBAR = base | AP << 2 | XN << 1 ; PRLAR = (limit with low 6 bits
 *   cleared) | ATTR << 1 | 1. Example, region 5: 0x40000000 | 1 << 2 |
 *   1 << 1 = 0x40000006 ; 0x4000FFC0 | 1 << 1 | 1 = 0x4000FFC3.
 *   [VERIFY] the PRBAR layout against the Cortex-R52 TRM: it is shared with
 *   tcas_mpu.h and test_bsp_mpu.c.
 *
 *   Rights (1 = allowed). Columns: privileged R W X, unprivileged R W X.
 *   0 CODE_CORE   1 0 1   0 0 0       4 DATA_DRV   1 1 0   1 1 0
 *   1 CODE_DRV    1 0 1   1 0 1       5 DEV_IO     1 1 0   1 1 0
 *   2 RODATA      1 0 0   0 0 0       6 DEV_SUP    1 1 0   0 0 0
 *   3 DATA_CORE   1 1 0   0 0 0
 *   Contiguous neighbours (an access can straddle them): 0|1 at 0x7FFFF,
 *   1|2 at 0x8FFFF, 3|4 at 0x2000FFFF, 5|6 at 0x4000FFFF.
 *
 *   THE FULL SWEEP of the address space: addresses k * 0x10000 and
 *   k * 0x10000 + 0xFFFF for k = 0 .. 65 535 (131 072 addresses), 6
 *   combinations of privilege and operation each = 786 432 checks.
 *
 *   THE PROGRAM STREAM of tcas_mpu_program on the map: 18 recorded calls:
 *   disable, 16 slot writes (0 .. 6 from the table, 7 .. 15 all zero),
 *   enable.
 *
 * TESTS BY GROUP (19 tests)
 *   build      1 ok and count  2 NULL  3 regions as hand table
 *              4 entries past the count  5 idempotent  6 no hardware touched
 *   table      7 valid  8 register words  9 indices and order  10 W xor X
 *   failure    11 validate called once  12 every error refused
 *              13 failed table refused downstream
 *   program    14 instruction stream
 *   isolation  15 rights matrix  16 named guarantees  17 straddles and fits
 *              18 degenerate requests  19 sweep of the address space
 *
 * LIMITS (to be listed as an open item for v2)
 *   This proves the POLICY of the map and the arithmetic of the words. It
 *   cannot prove that the MPU, programmed with these words, refuses a real
 *   access: that needs the target or an emulator that models the R52 MPU.
 *
 * USAGE (from the project root; Unity is in tests/unity)
 *   gcc -std=c11 -Wall -Wextra -Wpedantic \
 *       -I src/c/common -I src/c/hal/mpu -I src/c/bsp/cortex_r52 \
 *       -I tests/unity \
 *       tests/unit/c/test_memmap.c \
 *       src/c/bsp/cortex_r52/tcas_memmap.c \
 *       src/c/hal/mpu/tcas_mpu.c \
 *       tests/unity/unity.c \
 *       -Wl,--wrap=tcas_mpu_validate \
 *       -o build/bin/test_memmap.exe
 *   build/bin/test_memmap.exe
 *
 * MISRA NOTES
 *   * The rules of MISRA C apply to the BSP, not to its tests. The tests use
 *     <string.h> and <stdio.h> and plain loops for clarity.
 * ===========================================================================
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "unity.h"
#include "tcas_memmap.h"


#define NREG     (7U)
#define SENT8    ((uint8_t)0xA5U)
#define NO_IDX   TCAS_MPU_NO_INDEX
#define MAX_EV   (64U)


/* ---------------------------------------------------------------------------
 * the hand-worked map (rule T1)
 * ------------------------------------------------------------------------ */

typedef struct
{
    uint32_t base;
    uint32_t limit;
    uint8_t  access;
    uint8_t  attr;
    uint8_t  xn;
} hand_t;

static const hand_t hand[NREG] =
{
    { UINT32_C(0x00000000), UINT32_C(0x0007FFFF), 2U, 0U, 0U },
    { UINT32_C(0x00080000), UINT32_C(0x0008FFFF), 3U, 0U, 0U },
    { UINT32_C(0x00090000), UINT32_C(0x0009FFFF), 2U, 0U, 1U },
    { UINT32_C(0x20000000), UINT32_C(0x2000FFFF), 0U, 0U, 1U },
    { UINT32_C(0x20010000), UINT32_C(0x2001FFFF), 1U, 0U, 1U },
    { UINT32_C(0x40000000), UINT32_C(0x4000FFFF), 1U, 1U, 1U },
    { UINT32_C(0x40010000), UINT32_C(0x4001FFFF), 0U, 1U, 1U }
};

static const char * const reg_name[NREG] =
{
    "CODE_CORE", "CODE_DRV", "RODATA", "DATA_CORE",
    "DATA_DRV", "DEV_IO", "DEV_SUP"
};

static const uint32_t hand_prbar[NREG] =
{
    UINT32_C(0x00000008), UINT32_C(0x0008000C), UINT32_C(0x0009000A),
    UINT32_C(0x20000002), UINT32_C(0x20010006), UINT32_C(0x40000006),
    UINT32_C(0x40010002)
};

static const uint32_t hand_prlar[NREG] =
{
    UINT32_C(0x0007FFC1), UINT32_C(0x0008FFC1), UINT32_C(0x0009FFC1),
    UINT32_C(0x2000FFC1), UINT32_C(0x2001FFC1), UINT32_C(0x4000FFC3),
    UINT32_C(0x4001FFC3)
};

/* rights[region][p * 3 + op]: p = 0 privileged, 1 unprivileged;
 * op = 0 read, 1 write, 2 execute */
static const uint8_t rights[NREG][6] =
{
    { 1U, 0U, 1U,   0U, 0U, 0U },
    { 1U, 0U, 1U,   1U, 0U, 1U },
    { 1U, 0U, 0U,   0U, 0U, 0U },
    { 1U, 1U, 0U,   0U, 0U, 0U },
    { 1U, 1U, 0U,   1U, 1U, 0U },
    { 1U, 1U, 0U,   1U, 1U, 0U },
    { 1U, 1U, 0U,   0U, 0U, 0U }
};

static const char * const op_name[3] = { "read", "write", "exec" };

/* the region of an address by a plain interval search; -1 when none */
static int region_of(uint32_t address)
{
    uint32_t i      = 0U;
    int      result = -1;

    for (i = 0U; i < NREG; i++)
    {
        if ((address >= hand[i].base) && (address <= hand[i].limit))
        {
            result = (int)i;
        }
    }

    return result;
}

static uint32_t priv_of(uint32_t p)
{
    return (p == 0U) ? TCAS_MPU_PRIVILEGED : TCAS_MPU_UNPRIVILEGED;
}


/* ---------------------------------------------------------------------------
 * the hardware, as a recorder (rule T3)
 * ------------------------------------------------------------------------ */

#define K_DISABLE (1U)
#define K_WRITE   (2U)
#define K_ENABLE  (3U)

static uint32_t ev_kind[MAX_EV];
static uint32_t ev_idx[MAX_EV];
static uint32_t ev_prbar[MAX_EV];
static uint32_t ev_prlar[MAX_EV];
static uint32_t nev;

static void record(uint32_t kind, uint32_t idx, uint32_t prbar, uint32_t prlar)
{
    if (nev < MAX_EV)
    {
        ev_kind[nev]  = kind;
        ev_idx[nev]   = idx;
        ev_prbar[nev] = prbar;
        ev_prlar[nev] = prlar;
    }

    nev++;
}

void tcas_mpu_port_disable(void)
{
    record(K_DISABLE, 0U, 0U, 0U);
}

void tcas_mpu_port_write_region(uint32_t index, uint32_t prbar, uint32_t prlar)
{
    record(K_WRITE, index, prbar, prlar);
}

void tcas_mpu_port_enable(void)
{
    record(K_ENABLE, 0U, 0U, 0U);
}


/* ---------------------------------------------------------------------------
 * the wrapped validator (rule T4)
 * ------------------------------------------------------------------------ */

#define WRAP_PASS  (0U)
#define WRAP_FORCE (1U)

static uint32_t          wrap_mode;
static tcas_mpu_status_t wrap_status;
static uint8_t           wrap_bad;
static uint32_t          wrap_calls;
static uint32_t          wrap_seen_count;

tcas_mpu_status_t __real_tcas_mpu_validate(const tcas_mpu_table_t * table,
                                           uint8_t * bad_index);
tcas_mpu_status_t __wrap_tcas_mpu_validate(const tcas_mpu_table_t * table,
                                           uint8_t * bad_index);

tcas_mpu_status_t __wrap_tcas_mpu_validate(const tcas_mpu_table_t * table,
                                           uint8_t * bad_index)
{
    tcas_mpu_status_t status;

    wrap_calls++;
    wrap_seen_count = (table != NULL) ? table->count : UINT32_MAX;

    if (wrap_mode == WRAP_FORCE)
    {
        if (bad_index != NULL)
        {
            *bad_index = wrap_bad;
        }
        status = wrap_status;
    }
    else
    {
        status = __real_tcas_mpu_validate(table, bad_index);
    }

    return status;
}


/* ---------------------------------------------------------------------------
 * fixtures and helpers (rule T5)
 * ------------------------------------------------------------------------ */

static tcas_mpu_table_t tbl;
static uint8_t          bad;

void setUp(void)
{
    (void)memset(&tbl, (int)SENT8, sizeof(tbl));
    bad             = SENT8;
    nev             = 0U;
    wrap_mode       = WRAP_PASS;
    wrap_status     = TCAS_MPU_OK;
    wrap_bad        = NO_IDX;
    wrap_calls      = 0U;
    wrap_seen_count = UINT32_MAX;
}

void tearDown(void)
{
}

static void build_ok(void)
{
    TEST_ASSERT_EQUAL_UINT8(TCAS_MEMMAP_OK, tcas_memmap_build(&tbl));
}

static uint8_t allows(uint32_t address, uint32_t size, uint32_t op,
                      uint32_t priv)
{
    return tcas_mpu_allows(&tbl, address, size, (tcas_mpu_op_t)op, priv);
}


/* ---------------------------------------------------------------------------
 * group 1: build
 * ------------------------------------------------------------------------ */

/* test 1 */
void test_build_ok_and_count(void)
{
    build_ok();

    TEST_ASSERT_EQUAL_UINT32(NREG, tbl.count);
    TEST_ASSERT_EQUAL_UINT32(7U, TCAS_MEMMAP_REGION_COUNT);
    TEST_ASSERT_TRUE(TCAS_MEMMAP_REGION_COUNT <= TCAS_MPU_MAX_REGIONS);
}

/* test 2 */
void test_build_null_table(void)
{
    TEST_ASSERT_EQUAL_UINT8(TCAS_MEMMAP_ERR_NULL, tcas_memmap_build(NULL));
    TEST_ASSERT_EQUAL_UINT32(0U, wrap_calls);      /* it did not even validate */
}

/* test 3: every field of every region is the hand-worked one */
void test_regions_match_hand_table(void)
{
    uint32_t i = 0U;
    char     msg[48];

    build_ok();

    for (i = 0U; i < NREG; i++)
    {
        (void)snprintf(msg, sizeof(msg), "region %u %s", (unsigned int)i,
                       reg_name[i]);

        TEST_ASSERT_EQUAL_HEX32_MESSAGE(hand[i].base, tbl.region[i].base, msg);
        TEST_ASSERT_EQUAL_HEX32_MESSAGE(hand[i].limit, tbl.region[i].limit, msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(hand[i].access, tbl.region[i].access, msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(hand[i].attr, tbl.region[i].attr, msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(hand[i].xn, tbl.region[i].xn, msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0U, tbl.region[i].reserved, msg);
    }
}

/* test 4: slots past the seventh are not touched */
void test_entries_past_count_unchanged(void)
{
    tcas_mpu_region_t sentinel;
    uint32_t          i = 0U;

    (void)memset(&sentinel, (int)SENT8, sizeof(sentinel));

    build_ok();

    for (i = NREG; i < TCAS_MPU_MAX_REGIONS; i++)
    {
        TEST_ASSERT_EQUAL_MEMORY(&sentinel, &tbl.region[i], sizeof(sentinel));
    }
}

/* test 5: the result does not depend on what the table held before */
void test_build_is_idempotent(void)
{
    tcas_mpu_region_t first[NREG];
    uint32_t          i = 0U;

    build_ok();
    (void)memcpy(first, tbl.region, sizeof(first));

    (void)memset(&tbl, 0xFF, sizeof(tbl));
    build_ok();

    TEST_ASSERT_EQUAL_UINT32(NREG, tbl.count);
    TEST_ASSERT_EQUAL_MEMORY(first, tbl.region, sizeof(first));

    /* and a second build over a finished table changes nothing */
    build_ok();
    for (i = 0U; i < NREG; i++)
    {
        TEST_ASSERT_EQUAL_MEMORY(&first[i], &tbl.region[i], sizeof(first[i]));
    }
}

/* test 6: building the map programs no hardware */
void test_build_touches_no_hardware(void)
{
    build_ok();
    TEST_ASSERT_EQUAL_UINT32(0U, nev);
}


/* ---------------------------------------------------------------------------
 * group 2: the table
 * ------------------------------------------------------------------------ */

/* test 7 */
void test_table_passes_the_real_validator(void)
{
    build_ok();

    TEST_ASSERT_EQUAL_UINT8(TCAS_MPU_OK, tcas_mpu_validate(&tbl, &bad));
    TEST_ASSERT_EQUAL_UINT8(NO_IDX, bad);
}

/* test 8 */
void test_register_words(void)
{
    uint32_t i = 0U;
    char     msg[32];

    build_ok();

    for (i = 0U; i < NREG; i++)
    {
        (void)snprintf(msg, sizeof(msg), "region %u", (unsigned int)i);

        TEST_ASSERT_EQUAL_HEX32_MESSAGE(hand_prbar[i],
                                        tcas_mpu_prbar(&tbl.region[i]), msg);
        TEST_ASSERT_EQUAL_HEX32_MESSAGE(hand_prlar[i],
                                        tcas_mpu_prlar(&tbl.region[i]), msg);
    }
}

/* test 9 */
void test_indices_and_order(void)
{
    uint32_t i = 0U;

    TEST_ASSERT_EQUAL_UINT32(0U, TCAS_MEMMAP_CODE_CORE);
    TEST_ASSERT_EQUAL_UINT32(1U, TCAS_MEMMAP_CODE_DRV);
    TEST_ASSERT_EQUAL_UINT32(2U, TCAS_MEMMAP_RODATA);
    TEST_ASSERT_EQUAL_UINT32(3U, TCAS_MEMMAP_DATA_CORE);
    TEST_ASSERT_EQUAL_UINT32(4U, TCAS_MEMMAP_DATA_DRV);
    TEST_ASSERT_EQUAL_UINT32(5U, TCAS_MEMMAP_DEV_IO);
    TEST_ASSERT_EQUAL_UINT32(6U, TCAS_MEMMAP_DEV_SUP);

    build_ok();

    /* ascending, no overlap: each limit is below the next base */
    for (i = 0U; (i + 1U) < NREG; i++)
    {
        TEST_ASSERT_TRUE(tbl.region[i].base < tbl.region[i].limit);
        TEST_ASSERT_TRUE(tbl.region[i].limit < tbl.region[i + 1U].base);
    }

    /* 64-byte granules: bases start one, limits end one */
    for (i = 0U; i < NREG; i++)
    {
        TEST_ASSERT_EQUAL_HEX32(0U, tbl.region[i].base & TCAS_MPU_GRANULE_MASK);
        TEST_ASSERT_EQUAL_HEX32(TCAS_MPU_GRANULE_MASK,
                                tbl.region[i].limit & TCAS_MPU_GRANULE_MASK);
    }
}

/* test 10: a region that can be written is execute-never */
void test_w_xor_x(void)
{
    uint32_t i = 0U;
    char     msg[32];

    build_ok();

    for (i = 0U; i < NREG; i++)
    {
        (void)snprintf(msg, sizeof(msg), "region %u", (unsigned int)i);

        /* access codes 0 and 1 are writable: xn must be 1 */
        if (tbl.region[i].access < 2U)
        {
            TEST_ASSERT_EQUAL_UINT8_MESSAGE(1U, tbl.region[i].xn, msg);
        }

        /* and through the pure function, at the middle of the region, for
         * both privileges, write and execute never go together */
        {
            const uint32_t mid = tbl.region[i].base +
                                 ((tbl.region[i].limit - tbl.region[i].base) / 2U);
            uint32_t       p   = 0U;

            for (p = 0U; p < 2U; p++)
            {
                const uint8_t w = allows(mid, 1U, TCAS_MPU_OP_WRITE, priv_of(p));
                const uint8_t x = allows(mid, 1U, TCAS_MPU_OP_EXEC, priv_of(p));

                TEST_ASSERT_TRUE_MESSAGE((w == 0U) || (x == 0U), msg);
            }
        }
    }
}


/* ---------------------------------------------------------------------------
 * group 3: failure
 * ------------------------------------------------------------------------ */

/* test 11: it validates its own result, once, and the table is full then */
void test_build_validates_once(void)
{
    wrap_calls = 0U;
    build_ok();

    TEST_ASSERT_EQUAL_UINT32(1U, wrap_calls);
    TEST_ASSERT_EQUAL_UINT32(NREG, wrap_seen_count);
}

/* test 12: every kind of validation error ends in ERR_INVALID and count 0 */
void test_every_validation_error_is_refused(void)
{
    uint32_t s = 0U;
    char     msg[48];

    for (s = TCAS_MPU_ERR_NULL; s <= TCAS_MPU_ERR_OVERLAP; s++)
    {
        (void)snprintf(msg, sizeof(msg), "validator error %u", (unsigned int)s);

        (void)memset(&tbl, (int)SENT8, sizeof(tbl));
        wrap_mode   = WRAP_FORCE;
        wrap_status = (tcas_mpu_status_t)s;
        wrap_calls  = 0U;

        TEST_ASSERT_EQUAL_UINT8_MESSAGE(TCAS_MEMMAP_ERR_INVALID,
                                        tcas_memmap_build(&tbl), msg);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0U, tbl.count, msg);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1U, wrap_calls, msg);
    }
}

/* test 13: a failed table is refused by every later step and programs
 * nothing */
void test_failed_table_is_refused_downstream(void)
{
    wrap_mode   = WRAP_FORCE;
    wrap_status = TCAS_MPU_ERR_OVERLAP;
    TEST_ASSERT_EQUAL_UINT8(TCAS_MEMMAP_ERR_INVALID, tcas_memmap_build(&tbl));
    TEST_ASSERT_EQUAL_UINT32(0U, tbl.count);

    wrap_mode = WRAP_PASS;

    TEST_ASSERT_EQUAL_UINT8(TCAS_MPU_ERR_COUNT, tcas_mpu_validate(&tbl, &bad));
    TEST_ASSERT_EQUAL_UINT8(NO_IDX, bad);

    bad = SENT8;
    TEST_ASSERT_EQUAL_UINT8(TCAS_MPU_ERR_COUNT, tcas_mpu_program(&tbl, &bad));
    TEST_ASSERT_EQUAL_UINT8(NO_IDX, bad);
    TEST_ASSERT_EQUAL_UINT32(0U, nev);                 /* no port function */

    /* and the pure function denies everything, even a privileged read of
     * the first byte of the core code */
    TEST_ASSERT_EQUAL_UINT8(0U, allows(0U, 1U, TCAS_MPU_OP_READ,
                                       TCAS_MPU_PRIVILEGED));
}


/* ---------------------------------------------------------------------------
 * group 4: program
 * ------------------------------------------------------------------------ */

/* test 14 */
void test_program_the_map(void)
{
    uint32_t k = 0U;
    char     msg[32];

    build_ok();
    TEST_ASSERT_EQUAL_UINT8(TCAS_MPU_OK, tcas_mpu_program(&tbl, &bad));
    TEST_ASSERT_EQUAL_UINT8(NO_IDX, bad);

    TEST_ASSERT_EQUAL_UINT32(18U, nev);
    TEST_ASSERT_EQUAL_UINT32(K_DISABLE, ev_kind[0]);

    for (k = 0U; k < TCAS_MPU_MAX_REGIONS; k++)
    {
        (void)snprintf(msg, sizeof(msg), "slot %u", (unsigned int)k);

        TEST_ASSERT_EQUAL_UINT32_MESSAGE(K_WRITE, ev_kind[1U + k], msg);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(k, ev_idx[1U + k], msg);
        TEST_ASSERT_EQUAL_HEX32_MESSAGE((k < NREG) ? hand_prbar[k] : 0U,
                                        ev_prbar[1U + k], msg);
        TEST_ASSERT_EQUAL_HEX32_MESSAGE((k < NREG) ? hand_prlar[k] : 0U,
                                        ev_prlar[1U + k], msg);
    }

    TEST_ASSERT_EQUAL_UINT32(K_ENABLE, ev_kind[17]);
}


/* ---------------------------------------------------------------------------
 * group 5: isolation
 * ------------------------------------------------------------------------ */

/* test 15: first byte, middle and last byte of every region, 6 combinations */
void test_isolation_matrix(void)
{
    uint32_t r  = 0U;
    uint32_t k  = 0U;
    uint32_t p  = 0U;
    uint32_t op = 0U;
    char     msg[80];

    build_ok();

    for (r = 0U; r < NREG; r++)
    {
        const uint32_t probe[3] =
        {
            hand[r].base,
            hand[r].base + ((hand[r].limit - hand[r].base) / 2U),
            hand[r].limit
        };

        for (k = 0U; k < 3U; k++)
        {
            for (p = 0U; p < 2U; p++)
            {
                for (op = 0U; op < 3U; op++)
                {
                    (void)snprintf(msg, sizeof(msg), "%s %s %s at 0x%08X",
                                   reg_name[r], (p == 0U) ? "priv" : "unpriv",
                                   op_name[op], (unsigned int)probe[k]);

                    TEST_ASSERT_EQUAL_UINT8_MESSAGE(
                        rights[r][(p * 3U) + op],
                        allows(probe[k], 1U, op, priv_of(p)), msg);
                }
            }
        }
    }
}

/* test 16: the guarantees of the header, one by one, with named addresses */
void test_named_guarantees(void)
{
    build_ok();

    /* the drivers (unprivileged) cannot touch the core data */
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x20000000), 4U, TCAS_MPU_OP_READ,  TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x20000000), 4U, TCAS_MPU_OP_WRITE, TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x2000FFFC), 4U, TCAS_MPU_OP_WRITE, TCAS_MPU_UNPRIVILEGED));

    /* nor read the core constants or the core code */
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x00090000), 4U, TCAS_MPU_OP_READ, TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x00000000), 4U, TCAS_MPU_OP_READ, TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x00000000), 4U, TCAS_MPU_OP_EXEC, TCAS_MPU_UNPRIVILEGED));

    /* nor reach the watchdog or the clock */
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x40010000), 4U, TCAS_MPU_OP_READ,  TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x40010000), 4U, TCAS_MPU_OP_WRITE, TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x40010100), 4U, TCAS_MPU_OP_WRITE, TCAS_MPU_UNPRIVILEGED));

    /* the core (privileged) reaches its own data, constants and the
     * supervision registers */
    TEST_ASSERT_EQUAL_UINT8(1U, allows(UINT32_C(0x20000000), 4U, TCAS_MPU_OP_WRITE, TCAS_MPU_PRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(1U, allows(UINT32_C(0x00090000), 4U, TCAS_MPU_OP_READ,  TCAS_MPU_PRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(1U, allows(UINT32_C(0x40010000), 4U, TCAS_MPU_OP_WRITE, TCAS_MPU_PRIVILEGED));

    /* nobody writes any code or constant, not even the core */
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x00000000), 4U, TCAS_MPU_OP_WRITE, TCAS_MPU_PRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x00080000), 4U, TCAS_MPU_OP_WRITE, TCAS_MPU_PRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x00090000), 4U, TCAS_MPU_OP_WRITE, TCAS_MPU_PRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x00080000), 4U, TCAS_MPU_OP_WRITE, TCAS_MPU_UNPRIVILEGED));

    /* no data and no device region can execute */
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x20000000), 4U, TCAS_MPU_OP_EXEC, TCAS_MPU_PRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x20010000), 4U, TCAS_MPU_OP_EXEC, TCAS_MPU_PRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x20010000), 4U, TCAS_MPU_OP_EXEC, TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x40000000), 4U, TCAS_MPU_OP_EXEC, TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x40010000), 4U, TCAS_MPU_OP_EXEC, TCAS_MPU_PRIVILEGED));

    /* what the drivers MAY do: run their own code, use their own data and
     * the I/O devices */
    TEST_ASSERT_EQUAL_UINT8(1U, allows(UINT32_C(0x00080000), 4U, TCAS_MPU_OP_EXEC,  TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(1U, allows(UINT32_C(0x00080000), 4U, TCAS_MPU_OP_READ,  TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(1U, allows(UINT32_C(0x20010000), 4U, TCAS_MPU_OP_READ,  TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(1U, allows(UINT32_C(0x20010000), 4U, TCAS_MPU_OP_WRITE, TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(1U, allows(UINT32_C(0x40000000), 4U, TCAS_MPU_OP_READ,  TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(1U, allows(UINT32_C(0x40000000), 4U, TCAS_MPU_OP_WRITE, TCAS_MPU_UNPRIVILEGED));
}

/* test 17: the whole access must lie in ONE region */
void test_straddles_and_exact_fits(void)
{
    static const uint32_t edge[4] =
    {
        UINT32_C(0x0007FFFF), UINT32_C(0x0008FFFF),
        UINT32_C(0x2000FFFF), UINT32_C(0x4000FFFF)
    };
    uint32_t e  = 0U;
    uint32_t p  = 0U;
    uint32_t op = 0U;

    build_ok();

    for (e = 0U; e < 4U; e++)
    {
        /* the last byte of a region and the first byte of the next one:
         * both regions allow a privileged read, the pair is still denied */
        TEST_ASSERT_EQUAL_UINT8(1U, allows(edge[e],      1U, TCAS_MPU_OP_READ, TCAS_MPU_PRIVILEGED));
        TEST_ASSERT_EQUAL_UINT8(1U, allows(edge[e] + 1U, 1U, TCAS_MPU_OP_READ, TCAS_MPU_PRIVILEGED));
        TEST_ASSERT_EQUAL_UINT8(1U, allows(edge[e] - 1U, 2U, TCAS_MPU_OP_READ, TCAS_MPU_PRIVILEGED));

        for (p = 0U; p < 2U; p++)
        {
            for (op = 0U; op < 3U; op++)
            {
                TEST_ASSERT_EQUAL_UINT8(0U, allows(edge[e],      2U, op, priv_of(p)));
                TEST_ASSERT_EQUAL_UINT8(0U, allows(edge[e] - 1U, 3U, op, priv_of(p)));
            }
        }
    }

    /* a region exactly filled is allowed, one byte more is not */
    TEST_ASSERT_EQUAL_UINT8(1U, allows(UINT32_C(0x00000000), UINT32_C(0x80000), TCAS_MPU_OP_READ, TCAS_MPU_PRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x00000000), UINT32_C(0x80001), TCAS_MPU_OP_READ, TCAS_MPU_PRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(1U, allows(UINT32_C(0x20010000), UINT32_C(0x10000), TCAS_MPU_OP_READ, TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x20010000), UINT32_C(0x10001), TCAS_MPU_OP_READ, TCAS_MPU_UNPRIVILEGED));

    /* the last 4 bytes of the driver data fit, the last 4 plus one do not */
    TEST_ASSERT_EQUAL_UINT8(1U, allows(UINT32_C(0x2001FFFC), 4U, TCAS_MPU_OP_WRITE, TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x2001FFFC), 5U, TCAS_MPU_OP_WRITE, TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(1U, allows(UINT32_C(0x4000FFFC), 4U, TCAS_MPU_OP_WRITE, TCAS_MPU_UNPRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x4000FFFC), 5U, TCAS_MPU_OP_WRITE, TCAS_MPU_UNPRIVILEGED));

    /* an access that starts one byte before a region is not inside it */
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x1FFFFFFF), 2U, TCAS_MPU_OP_READ, TCAS_MPU_PRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x3FFFFFFF), 2U, TCAS_MPU_OP_READ, TCAS_MPU_PRIVILEGED));
}

/* test 18 */
void test_degenerate_requests(void)
{
    tcas_mpu_table_t copy;

    build_ok();

    /* size 0, wrap past 0xFFFFFFFF, unknown operation */
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x20010000), 0U, TCAS_MPU_OP_READ, TCAS_MPU_PRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0xFFFFFFFF), 2U, TCAS_MPU_OP_READ, TCAS_MPU_PRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0xFFFFFFF0), UINT32_C(0x20), TCAS_MPU_OP_READ, TCAS_MPU_PRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x20010000), 4U, 3U, TCAS_MPU_PRIVILEGED));
    TEST_ASSERT_EQUAL_UINT8(0U, allows(UINT32_C(0x20010000), 4U, 255U, TCAS_MPU_UNPRIVILEGED));

    /* no table */
    TEST_ASSERT_EQUAL_UINT8(0U, tcas_mpu_allows(NULL, UINT32_C(0x20010000), 4U,
                                                TCAS_MPU_OP_READ,
                                                TCAS_MPU_PRIVILEGED));

    /* a table with no regions, and with more than 16 */
    (void)memcpy(&copy, &tbl, sizeof(copy));
    copy.count = 0U;
    TEST_ASSERT_EQUAL_UINT8(0U, tcas_mpu_allows(&copy, UINT32_C(0x20010000), 4U,
                                                TCAS_MPU_OP_READ,
                                                TCAS_MPU_PRIVILEGED));
    copy.count = 17U;
    TEST_ASSERT_EQUAL_UINT8(0U, tcas_mpu_allows(&copy, UINT32_C(0x20010000), 4U,
                                                TCAS_MPU_OP_READ,
                                                TCAS_MPU_PRIVILEGED));

    /* a table that does not validate (a writable region that can also
     * execute) is not trusted for ANY access, not even a privileged read of
     * a region that is fine */
    (void)memcpy(&copy, &tbl, sizeof(copy));
    copy.region[3].xn = 0U;
    TEST_ASSERT_EQUAL_UINT8(0U, tcas_mpu_allows(&copy, UINT32_C(0x00000000), 4U,
                                                TCAS_MPU_OP_READ,
                                                TCAS_MPU_PRIVILEGED));
}

/* test 19: the whole 32-bit address space against the oracle (see HAND-WORKED
 * VALUES for the count) */
void test_sweep_address_space(void)
{
    uint32_t combos = 0U;
    uint32_t nbad   = 0U;
    uint32_t off    = 0U;
    uint32_t a      = 0U;
    uint32_t p      = 0U;
    uint32_t op     = 0U;

    build_ok();

    for (off = 0U; off < 2U; off++)
    {
        for (a = 0U; a < 65536U; a++)
        {
            const uint32_t addr = (a << 16U) | ((off == 0U) ? 0U : UINT32_C(0xFFFF));
            const int      r    = region_of(addr);

            for (p = 0U; p < 2U; p++)
            {
                for (op = 0U; op < 3U; op++)
                {
                    const uint8_t expect = (r < 0) ? 0U : rights[r][(p * 3U) + op];
                    const uint8_t got    = allows(addr, 1U, op, priv_of(p));

                    combos++;

                    if (got != expect)
                    {
                        if (nbad == 0U)
                        {
                            (void)printf("sweep first mismatch: 0x%08X %s %s "
                                         "(expected %u, got %u)\n",
                                         (unsigned int)addr,
                                         (p == 0U) ? "priv" : "unpriv",
                                         op_name[op], (unsigned int)expect,
                                         (unsigned int)got);
                        }
                        nbad++;
                    }
                }
            }
        }
    }

    TEST_ASSERT_EQUAL_UINT32(786432U, combos);
    TEST_ASSERT_EQUAL_UINT32(0U, nbad);
}


/* ---------------------------------------------------------------------------
 * test runner
 * ------------------------------------------------------------------------ */

int main(void)
{
    UNITY_BEGIN();

    /* build */
    RUN_TEST(test_build_ok_and_count);
    RUN_TEST(test_build_null_table);
    RUN_TEST(test_regions_match_hand_table);
    RUN_TEST(test_entries_past_count_unchanged);
    RUN_TEST(test_build_is_idempotent);
    RUN_TEST(test_build_touches_no_hardware);

    /* the table */
    RUN_TEST(test_table_passes_the_real_validator);
    RUN_TEST(test_register_words);
    RUN_TEST(test_indices_and_order);
    RUN_TEST(test_w_xor_x);

    /* failure */
    RUN_TEST(test_build_validates_once);
    RUN_TEST(test_every_validation_error_is_refused);
    RUN_TEST(test_failed_table_is_refused_downstream);

    /* program */
    RUN_TEST(test_program_the_map);

    /* isolation */
    RUN_TEST(test_isolation_matrix);
    RUN_TEST(test_named_guarantees);
    RUN_TEST(test_straddles_and_exact_fits);
    RUN_TEST(test_degenerate_requests);
    RUN_TEST(test_sweep_address_space);

    return UNITY_END();
}