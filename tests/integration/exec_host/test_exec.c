/* ===========================================================================
 * TCAS II - Traffic Alert and Collision Avoidance System
 * ===========================================================================
 * File        : tests/integration/exec_host/test_exec.c
 * Module      : Host test of the cyclic executive with the real Ada core
 * Language    : C11, Unity test framework
 * Assurance   : DO-178C Software Level B (target), verification artifact
 * Tests       : src/c/exec/tcas_exec.c, src/c/bsp/cortex_r52/startup.c (host
 *               form), the three drivers, the watchdog and clock HAL, and
 *               the SPARK core through src/bindings/tcas-cycle_api
 * Requirements: REQ-001, REQ-002, REQ-003, REQ-004 (placeholder IDs)
 *
 * PURPOSE
 *   Runs whole cycles of the executive against FAKE devices and the REAL Ada
 *   core, and checks what comes out: the counters of the executive, the
 *   registers of the fake display unit, the fake watchdog and the fake
 *   clock. It proves the PLUMBING of the chain: the order of the phases, the
 *   hand-over of words and replies, the handling of every status, the waits,
 *   the kick and the FAIL path. It does NOT prove the privilege switch or the
 *   MPU (the host build of startup.c has neither), and it does not replace
 *   the unit tests of each module.
 *
 *   The Ada main program (exec_host_main.adb) calls tcas_exec_test_main, at
 *   the end of this file, and exits with 1 if any test failed.
 *
 * DESIGN RULES OF THE TESTS
 *   T1  THE TEST IS THE HARDWARE. Every device is a structure in plain memory
 *       that the test fills. Plain memory cannot pop a FIFO or clear a
 *       "ready" bit, so the fakes are STATIC: the FIFO always holds the same
 *       word and the mailbox always holds the same reply. A drain therefore
 *       delivers 128 identical words and ends in the "backlog" event, and
 *       each of the four receives of phase 1 gets the same reply. Both are
 *       exactly what the counters below are worked out from.
 *   T2  THE TEST IS THE CLOCK. tcas_exec_host_poll (called once per poll of a
 *       wait, build switch -DTCAS_EXEC_HOST_POLL) advances a fake counter by
 *       1 000 us, so a cycle takes 1 000 polls and no real time. The
 *       stopped-clock test sets the step to 0.
 *   T3  INDEPENDENT ORACLES. The ARINC 429 word and the Mode S reply are
 *       built HERE, in a different form from the code under test: the CRC is
 *       a bit-array long division (the parser uses a shift register), the
 *       parity is a bit count, the label is reversed with a loop. Their
 *       results are first checked against hand-worked values (test 2).
 *   T4  setUp builds everything fresh and puts a SENTINEL in every register
 *       that a refusal must not touch, so "not written" is provable.
 *   T5  Every count is checked, not only the one that is expected: a counter
 *       that should stay 0 is asserted to be 0.
 *
 * HAND-WORKED VALUES
 *   The pressure altitude of the ownship is 10 000 ft.
 *     ARINC 429 word : label 0x83 reversed = 0xC1 in bits 0..7; data = 10 000
 *       ft / (0.5 ft per count) = 20 000 = 0x4E20, shifted to bit 10 =
 *       0x01388000; SSM normal (3) at bit 29 = 0x60000000. The sum
 *       0x613880C1 has 10 bits set (even), so bit 31 is set for ODD parity:
 *       0xE13880C1.
 *     Mode S reply   : DF 0, 7 bytes. The intruder altitude is 10 000 ft, so
 *       N = (10 000 + 1 000) / 25 = 440 = 0b00110111000. The 13-bit AC code is
 *       C1 A1 C2 A2 C4 A4 M B1 Q B2 D2 B4 D4, with M = 0 and Q = 1, so
 *       AC = (N >> 5) << 7 | ((N >> 4) & 1) << 5 | Q << 4 | (N & 15)
 *          = 13 * 128 + 32 + 16 + 8 = 1 720 = 0x6B8.
 *       The bytes are 00 00 06 B8 followed by the 3-byte parity field,
 *       which is CRC-24 of the first four bytes XOR the address.
 *     Round trip     : range r ft needs (r * 100 000 000) / 49 178 553 ns
 *       plus the 128 000 ns reply delay. For 12 600 ft: 25 620 + 128 000 =
 *       153 620 ns. For 12 000 ft: 24 400 + 128 000 = 152 400 ns. The parser
 *       gives back 12 599 and 11 999 ft (truncation), which is why every
 *       range check below has a tolerance of 2 ft.
 *   The CRC oracle is checked on a published vector (the DF 17 message
 *   8D4840D6202CC371C32CE0576098: the CRC of its first 11 bytes is 0x576098).
 *
 * WHAT ONE NORMAL CYCLE DOES WITH THE FAKES (worked out from the executive)
 *   phase 0   128 identical valid words, drain ends in the BACKLOG event
 *             (a429_event_total + 1); ownship: pressure 10 000 ft valid, so
 *             the sensitivity level is 5 (above 5 000 ft, up to 10 000)
 *   phase 1   four receives, each gets the reply built for the FIRST address
 *             of the interrogation list. Entry 0 matches and is kept; entries
 *             1..3 fail the address check (reply_rejected_total + 3)
 *   phase 2,3 one core call; the kept reply becomes a track
 *   phase 4   the frame is shown (mode 2, TA and RA), the kick follows, the
 *             wait ends at 1 000 000 us
 *
 * TESTS BY GROUP (23 tests)
 *   context and init   1 context fits   2 helpers   3 init   4 init NULL
 *                      5 uninitialized  6 cycle NULL
 *   normal cycles      7 counters  8 driver output  9 display registers
 *                      10 intruder altitude  11 ten cycles  12 poll count
 *   timing             13 late cycle  14 clock wraps  15 stopped clock
 *   display            16 display busy  17 destroyed core context
 *   ARINC 429 faults   18 empty FIFO  19 five kinds of bad word
 *   Mode S faults      20 no reply  21 eight kinds of unusable reply
 *   threat chain       22 RA life cycle (spec-derived)
 *   core API           23 direct calls of tcas_cycle_*
 *
 * LIMITS (to be listed as open items for v2)
 *   Plain memory cannot prove the read-once or write-order rules of the
 *   drivers; the unit tests of each driver cover what they can. A phase
 *   overrun inside a cycle cannot be provoked (the clock moves only in the
 *   waits), so only the late START of a cycle is tested. The tests of group
 *   22 and the altitude of test 10 depend on the bodies of the Ada core
 *   (see the note that came with this file).
 *
 * USAGE (from the project root)
 *   gprbuild -P tests/integration/exec_host/exec_host.gpr
 *   build/bin/exec_host_main.exe
 *   Expected last lines:  23 Tests 0 Failures 0 Ignored   and   OK
 *
 * MISRA NOTES
 *   * The rules of MISRA C apply to the BSP and the executive, not to their
 *     tests. The tests use <string.h> and <stdio.h> and plain loops.
*/

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "unity.h"
#include "tcas_exec.h"

// the build must be the one this test was written for

#if !defined(TCAS_EL0_HOST_TEST)
#error "test_exec.c needs -DTCAS_EL0_HOST_TEST (see exec_host.gpr)"
#endif

#if !defined(TCAS_EXEC_HOST_POLL)
#error "test_exec.c needs -DTCAS_EXEC_HOST_POLL (see exec_host.gpr)"
#endif

TCAS_STATIC_ASSERT(TCAS_EXEC_WAIT_FOR_PERIOD == 1U,
                   "this test needs the executive to wait for the period");
TCAS_STATIC_ASSERT((TCAS_EXEC_MAX_WAIT_POLLS >= UINT32_C(2000)) &&
                   (TCAS_EXEC_MAX_WAIT_POLLS <= UINT32_C(1000000)),
                   "add -DTCAS_EXEC_MAX_WAIT_POLLS=20000U to exec_host.gpr");


// constants of the scenario

#define SENT32          UINT32_C(0xDEADBEEF)   /* "never written" pattern      */
#define STEP_US         UINT32_C(1000)         /* fake clock step per poll     */
#define PERIOD_US       UINT32_C(1000000)
#define CLOCK_START     UINT32_C(123456)       /* first reading of the clock   */

#define PRESSURE_RAW    UINT32_C(20000)        /* 10 000 ft at 0.5 ft/count    */
#define INTRUDER_ALT_FT UINT32_C(10000)
#define BEARING_CDEG    UINT32_C(9000)
#define RANGE_A_FT      UINT32_C(12600)
#define RANGE_B_FT      UINT32_C(12000)
#define RANGE_TOL_FT    UINT32_C(2)

#define REPLY_ADDRESS   TCAS_EXEC_INTERROGATE_ADDR_0   /* the entry that matches */
#define OTHER_ADDRESS   UINT32_C(0x00BBBB01)

#define CRC_GENERATOR   UINT32_C(0x1FFF409)    /* 25 bits, x**24 term included */

#define GOOD_WORD_HAND  UINT32_C(0xE13880C1)   /* see HAND-WORKED VALUES       */

// the fake world

static tcas_exec_core_t core;
static tcas_exec_drv_t  drv;
static tcas_exec_hw_t   hw;

static tcas_a429_hw_fifo_t     fake_fifo;
static tcas_modes_hw_mailbox_t fake_mbox;
static tcas_display_hw_t       fake_disp;
static tcas_wdg_hw_t           fake_wdg;
static tcas_timer_hw_t         fake_timer;

static uint32_t poll_step_us;
static uint32_t hook_calls;

// the executive calls this once per poll of a wait (rule T2)
void tcas_exec_host_poll(void)
{
    fake_timer.count = fake_timer.count + poll_step_us;
    hook_calls++;
}

// oracles, written in a different form from the code under test (rule T3)

static uint8_t reverse8(uint8_t v)
{
    uint8_t  r = 0U;
    uint32_t b = 0U;

    for (b = 0U; b < 8U; b++)
    {
        if (((v >> b) & 1U) != 0U)
        {
            r = (uint8_t)(r | (uint8_t)(1U << (7U - b)));
        }
    }

    return r;
}

static uint32_t popcount32(uint32_t v)
{
    uint32_t n = 0U;
    uint32_t b = 0U;

    for (b = 0U; b < 32U; b++)
    {
        n += (v >> b) & 1U;
    }

    return n;
}

// an ARINC 429 BNR word with the label reversed and ODD parity (or not)
static uint32_t make_a429(uint8_t label, uint32_t raw19, uint32_t ssm,
                          uint32_t good_parity)
{
    uint32_t w = (uint32_t)reverse8(label)
               | ((raw19 & UINT32_C(0x7FFFF)) << 10U)
               | ((ssm & 3U) << 29U);

    if ((popcount32(w) & 1U) == 0U)
    {
        w |= UINT32_C(0x80000000);                   /* make the parity odd */
    }

    if (good_parity == 0U)
    {
        w ^= UINT32_C(0x80000000);                   /* and break it        */
    }

    return w;
}

/*
 * CRC-24 by long division: the message bits followed by 24 zero bits, divided
 * by the generator; the remainder is the last 24 bits. (The parser under test
 * uses a shift register.)
*/
static uint32_t crc24_division(const uint8_t * msg, uint32_t nbytes)
{
    uint8_t  bits[(14U * 8U) + 24U];
    uint32_t nbits = nbytes * 8U;
    uint32_t i     = 0U;
    uint32_t j     = 0U;
    uint32_t rem   = 0U;

    (void)memset(bits, 0, sizeof(bits));

    for (i = 0U; i < nbits; i++)
    {
        bits[i] = (uint8_t)((msg[i / 8U] >> (7U - (i % 8U))) & 1U);
    }

    for (i = 0U; i < nbits; i++)
    {
        if (bits[i] != 0U)
        {
            for (j = 0U; j <= 24U; j++)
            {
                bits[i + j] ^= (uint8_t)((CRC_GENERATOR >> (24U - j)) & 1U);
            }
        }
    }

    for (i = 0U; i < 24U; i++)
    {
        rem = (rem << 1U) | bits[nbits + i];
    }

    return rem;
}

// the 13-bit AC code for an altitude code N, with M = 0 and Q = 1
static uint32_t ac_from_n(uint32_t n)
{
    return ((n >> 5U) << 7U) | (((n >> 4U) & 1U) << 5U) | (1U << 4U)
           | (n & 15U);
}

// round trip, in nanoseconds, that gives a slant range of "range_ft" 
static uint32_t rt_for_range(uint32_t range_ft)
{
    uint64_t wide = (uint64_t)range_ft * UINT64_C(100000000);

    return (uint32_t)(UINT32_C(128000) + (uint32_t)(wide / UINT64_C(49178553)));
}

// a DF 0 reply, 7 bytes, for aircraft "address", with the altitude code AC 
static void build_reply(uint8_t d[7], uint32_t address, uint32_t ac)
{
    uint32_t crc = 0U;
    uint32_t ap  = 0U;

    (void)memset(d, 0, 7U);
    d[2] = (uint8_t)((ac >> 8U) & UINT32_C(0x1F));
    d[3] = (uint8_t)(ac & UINT32_C(0xFF));

    crc = crc24_division(d, 4U);
    ap  = (crc ^ address) & UINT32_C(0xFFFFFF);

    d[4] = (uint8_t)((ap >> 16U) & UINT32_C(0xFF));
    d[5] = (uint8_t)((ap >> 8U) & UINT32_C(0xFF));
    d[6] = (uint8_t)(ap & UINT32_C(0xFF));
}

// fixtures and helpers

// the mailbox holds one valid reply from "address", altitude code N 
static void set_mailbox_n(uint32_t address, uint32_t range_ft, uint32_t n,
                          uint32_t bearing)
{
    uint8_t  d[7];
    uint32_t i = 0U;

    build_reply(d, address, ac_from_n(n));

    fake_mbox.status        = TCAS_MODES_HW_READY | TCAS_MODES_HW_MEAS_OK;
    fake_mbox.length        = 7U;
    fake_mbox.round_trip_ns = rt_for_range(range_ft);
    fake_mbox.bearing_cdeg  = bearing;
    fake_mbox.control       = 0U;

    for (i = 0U; i < 14U; i++)
    {
        fake_mbox.data[i] = (i < 7U) ? d[i] : (uint8_t)0U;
    }
}

// the mailbox holds one valid reply from "address" at an altitude in feet
static void set_mailbox(uint32_t address, uint32_t range_ft, uint32_t alt_ft,
                        uint32_t bearing)
{
    set_mailbox_n(address, range_ft, (alt_ft + 1000U) / 25U, bearing);
}

// everything fresh: blocks zero, fakes in their default state (rule T4) 
static void reset_all(void)
{
    (void)memset(&core, 0, sizeof(core));
    (void)memset(&drv, 0, sizeof(drv));
    (void)memset(&fake_fifo, 0, sizeof(fake_fifo));
    (void)memset(&fake_mbox, 0, sizeof(fake_mbox));
    (void)memset(&fake_disp, 0, sizeof(fake_disp));
    (void)memset(&fake_wdg, 0, sizeof(fake_wdg));
    (void)memset(&fake_timer, 0, sizeof(fake_timer));

    fake_fifo.status = TCAS_A429_HW_NOT_EMPTY;
    fake_fifo.data   = make_a429(TCAS_A429_LABEL_PRESSURE_ALT, PRESSURE_RAW,
                                 3U, 1U);

    set_mailbox(REPLY_ADDRESS, RANGE_A_FT, INTRUDER_ALT_FT, BEARING_CDEG);

    fake_disp.status  = TCAS_DISPLAY_HW_READY;
    fake_disp.slant   = SENT32;
    fake_disp.rel_alt = SENT32;
    fake_disp.bearing = SENT32;
    fake_disp.rate    = SENT32;
    fake_disp.flags   = SENT32;
    fake_disp.audio   = SENT32;
    fake_disp.control = SENT32;

    fake_wdg.kick    = 0U;
    fake_timer.count = CLOCK_START;

    hw.a429    = &fake_fifo;
    hw.modes   = &fake_mbox;
    hw.display = &fake_disp;
    hw.wdg     = &fake_wdg;
    hw.timer   = &fake_timer;

    poll_step_us = STEP_US;
    hook_calls   = 0U;
}

void setUp(void)
{
    reset_all();
}

void tearDown(void)
{
}

static void start(void)
{
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, tcas_exec_init(&core, &drv, &hw));
}

static tcas_exec_status_t cycle(void)
{
    return tcas_exec_cycle(&core, &drv, &hw);
}

// what the display unit shows after a frame was committed 
static void check_shown(uint32_t mode, uint32_t advisory, uint32_t audio,
                        uint32_t intruder_valid)
{
    TEST_ASSERT_EQUAL_HEX32(TCAS_DISPLAY_CTRL_COMMIT, fake_disp.control);
    TEST_ASSERT_EQUAL_UINT32(mode, fake_disp.flags & UINT32_C(0xFF));
    TEST_ASSERT_EQUAL_UINT32(advisory,
        (fake_disp.flags >> TCAS_DISPLAY_FLAGS_ADV_SHIFT) & UINT32_C(0xFF));
    TEST_ASSERT_EQUAL_UINT32(intruder_valid,
        (fake_disp.flags >> TCAS_DISPLAY_FLAGS_VALID_SHIFT) & UINT32_C(0xFF));
    TEST_ASSERT_EQUAL_UINT32(audio, fake_disp.audio);
}

// nothing at all reached the display registers 
static void check_display_untouched(void)
{
    TEST_ASSERT_EQUAL_HEX32(SENT32, fake_disp.slant);
    TEST_ASSERT_EQUAL_HEX32(SENT32, fake_disp.rel_alt);
    TEST_ASSERT_EQUAL_HEX32(SENT32, fake_disp.bearing);
    TEST_ASSERT_EQUAL_HEX32(SENT32, fake_disp.rate);
    TEST_ASSERT_EQUAL_HEX32(SENT32, fake_disp.flags);
    TEST_ASSERT_EQUAL_HEX32(SENT32, fake_disp.audio);
    TEST_ASSERT_EQUAL_HEX32(SENT32, fake_disp.control);
}

// group 1: context and init

// test 1
void test_context_fits_block(void)
{
    uint32_t size  = tcas_cycle_ctx_size();
    uint32_t align = tcas_cycle_ctx_align();

    (void)printf("Ada context: %u bytes, alignment %u (block: %u bytes)\n",
                 (unsigned int)size, (unsigned int)align,
                 (unsigned int)TCAS_CYCLE_CTX_BYTES);

    TEST_ASSERT_TRUE(size > 0U);
    TEST_ASSERT_TRUE(size <= TCAS_CYCLE_CTX_BYTES);
    TEST_ASSERT_EQUAL_UINT32(0U, size % 8U);
    TEST_ASSERT_TRUE(align > 0U);
    TEST_ASSERT_TRUE(align <= TCAS_CYCLE_CTX_ALIGN);
}

// test 2: the oracles agree with the hand-worked values (rule T3)
void test_helpers_match_hand_values(void)
{
    static const uint8_t vector[11] =
    {
        0x8DU, 0x48U, 0x40U, 0xD6U, 0x20U, 0x2CU,
        0xC3U, 0x71U, 0xC3U, 0x2CU, 0xE0U
    };
    uint8_t d[7];

    TEST_ASSERT_EQUAL_HEX32(GOOD_WORD_HAND,
        make_a429(TCAS_A429_LABEL_PRESSURE_ALT, PRESSURE_RAW, 3U, 1U));
    TEST_ASSERT_EQUAL_HEX32(UINT32_C(0xC1), reverse8(0x83U));

    TEST_ASSERT_EQUAL_HEX32(UINT32_C(0x6B8), ac_from_n(440U));
    TEST_ASSERT_EQUAL_UINT32(153620U, rt_for_range(12600U));
    TEST_ASSERT_EQUAL_UINT32(152400U, rt_for_range(12000U));

    TEST_ASSERT_EQUAL_HEX32(UINT32_C(0x576098),
                            crc24_division(vector, 11U));

    build_reply(d, REPLY_ADDRESS, ac_from_n(440U));
    TEST_ASSERT_EQUAL_HEX32(0x00U, d[0]);
    TEST_ASSERT_EQUAL_HEX32(0x00U, d[1]);
    TEST_ASSERT_EQUAL_HEX32(0x06U, d[2]);
    TEST_ASSERT_EQUAL_HEX32(0xB8U, d[3]);
    /* the parity field gives the address back: AP xor CRC = address */
    TEST_ASSERT_EQUAL_HEX32(REPLY_ADDRESS,
        (((uint32_t)d[4] << 16U) | ((uint32_t)d[5] << 8U) | d[6])
        ^ crc24_division(d, 4U));
}

// test 3
void test_init_ok(void)
{
    uint32_t i = 0U;

    start();

    TEST_ASSERT_EQUAL_UINT32(1U, core.initialized);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.cycles_total);
    TEST_ASSERT_EQUAL_UINT32(0U, drv.word_count);

    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_A429_NUM_LABELS, drv.a429_cfg.num_labels);
    TEST_ASSERT_EQUAL_HEX32(TCAS_A429_LABEL_PRESSURE_ALT, drv.a429_cfg.labels[0]);
    TEST_ASSERT_EQUAL_HEX32(TCAS_A429_LABEL_RADIO_ALT, drv.a429_cfg.labels[1]);
    TEST_ASSERT_EQUAL_HEX32(TCAS_A429_LABEL_ALT_RATE, drv.a429_cfg.labels[2]);

    for (i = TCAS_EXEC_A429_NUM_LABELS; i < TCAS_A429_MAX_LABELS; i++)
    {
        TEST_ASSERT_EQUAL_UINT8(0U, drv.a429_cfg.labels[i]);
    }

    TEST_ASSERT_EQUAL_UINT32(TCAS_EXEC_A429_MAX_WORDS, drv.a429_cfg.max_words);

    /* nothing was written to any device by the init */
    check_display_untouched();
    TEST_ASSERT_EQUAL_UINT32(0U, fake_wdg.kick);
    TEST_ASSERT_EQUAL_UINT32(0U, fake_mbox.control);
}

// test 4
void test_init_null_arguments(void)
{
    tcas_exec_hw_t bad;

    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_NULL, tcas_exec_init(NULL, &drv, &hw));
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_NULL, tcas_exec_init(&core, NULL, &hw));
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_NULL, tcas_exec_init(&core, &drv, NULL));

    bad = hw;
    bad.a429 = NULL;
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_NULL, tcas_exec_init(&core, &drv, &bad));
    bad = hw;
    bad.modes = NULL;
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_NULL, tcas_exec_init(&core, &drv, &bad));
    bad = hw;
    bad.display = NULL;
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_NULL, tcas_exec_init(&core, &drv, &bad));
    bad = hw;
    bad.wdg = NULL;
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_NULL, tcas_exec_init(&core, &drv, &bad));
    bad = hw;
    bad.timer = NULL;
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_NULL, tcas_exec_init(&core, &drv, &bad));

    /* a refused init leaves the block "not initialized": the cycle refuses it */
    TEST_ASSERT_EQUAL_UINT32(0U, core.initialized);
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_CONFIG, cycle());
}

// test 5: a block that was never initialized touches no device 
void test_cycle_refuses_uninitialized(void)
{
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_CONFIG, cycle());

    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.cycles_total);
    check_display_untouched();
    TEST_ASSERT_EQUAL_UINT32(0U, fake_wdg.kick);
    TEST_ASSERT_EQUAL_UINT32(0U, fake_mbox.control);
    TEST_ASSERT_EQUAL_UINT32(CLOCK_START, fake_timer.count);
    TEST_ASSERT_EQUAL_UINT32(0U, hook_calls);
}

// test 6 
void test_cycle_null_arguments(void)
{
    tcas_exec_hw_t bad;

    start();

    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_NULL, tcas_exec_cycle(NULL, &drv, &hw));
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_NULL, tcas_exec_cycle(&core, NULL, &hw));
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_NULL, tcas_exec_cycle(&core, &drv, NULL));

    bad = hw;
    bad.timer = NULL;
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_NULL, tcas_exec_cycle(&core, &drv, &bad));
    bad = hw;
    bad.display = NULL;
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_NULL, tcas_exec_cycle(&core, &drv, &bad));

    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.cycles_total);
    check_display_untouched();
}

// group 2: normal cycles

// test 7 
void test_first_cycle_counters(void)
{
    start();

    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());

    TEST_ASSERT_EQUAL_UINT32(1U, core.diag.cycles_total);
    TEST_ASSERT_EQUAL_UINT32(1U, core.timer.cycle);

    /* phase 0: the backlog event, nothing else */
    TEST_ASSERT_EQUAL_UINT32(1U, core.diag.a429_event_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.a429_fault_total);

    /* phase 1: four replies handed over, entry 0 kept, three refused */
    TEST_ASSERT_EQUAL_UINT32(4U, core.diag.reply_total);
    TEST_ASSERT_EQUAL_UINT32(3U, core.diag.reply_rejected_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.reply_dropped_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.modes_fault_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.core_fault_total);

    /* phase 4: one frame, no FAIL */
    TEST_ASSERT_EQUAL_UINT32(1U, core.diag.frames_shown_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.fail_shown_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.fail_refused_total);

    /* supervision: on time, in time, kicked once */
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.late_cycle_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.overrun_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.degraded_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.no_kick_total);
    TEST_ASSERT_EQUAL_UINT32(1U, core.wdg.kicks_total);
    TEST_ASSERT_EQUAL_HEX32(TCAS_WDG_KEY_2, fake_wdg.kick);   /* key 2 last */

    /* the clock ran exactly one period */
    TEST_ASSERT_EQUAL_UINT32(PERIOD_US, fake_timer.count - CLOCK_START);
}

// test 8: what the drivers left in the driver block 
void test_first_cycle_drivers_output(void)
{
    uint32_t i = 0U;

    start();
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());

    TEST_ASSERT_EQUAL_UINT32(TCAS_CYCLE_MAX_WORDS, drv.word_count);

    for (i = 0U; i < TCAS_CYCLE_MAX_WORDS; i++)
    {
        TEST_ASSERT_EQUAL_UINT8(1U, drv.words[i].valid);
        TEST_ASSERT_EQUAL_UINT8(TCAS_A429_OK, drv.words[i].status);
        TEST_ASSERT_EQUAL_HEX32(TCAS_A429_LABEL_PRESSURE_ALT, drv.words[i].label);
        TEST_ASSERT_EQUAL_UINT8(TCAS_A429_SSM_NORMAL, drv.words[i].ssm);
        TEST_ASSERT_EQUAL_UINT32(PRESSURE_RAW, drv.words[i].data);
        TEST_ASSERT_EQUAL_UINT32(1U, drv.words[i].frame);   /* cycle number */
    }

    /* the reply in hand is the last one received, valid and acknowledged */
    TEST_ASSERT_EQUAL_UINT8(1U, drv.modes_frame.valid);
    TEST_ASSERT_EQUAL_UINT8(TCAS_MODES_OK, drv.modes_frame.status);
    TEST_ASSERT_EQUAL_UINT8(7U, drv.modes_frame.length);
    TEST_ASSERT_EQUAL_UINT16(BEARING_CDEG, drv.modes_frame.bearing);
    TEST_ASSERT_EQUAL_UINT32(rt_for_range(RANGE_A_FT),
                             drv.modes_frame.round_trip_ns);
    TEST_ASSERT_EQUAL_UINT32(TCAS_MODES_HW_ACK, fake_mbox.control);

    /* the frame that the Ada formatter filled, and the C driver re-checked */
    TEST_ASSERT_EQUAL_UINT8(1U, tcas_display_frame_ok(&drv.display_frame));
    TEST_ASSERT_EQUAL_UINT8(TCAS_DISPLAY_MODE_TA_RA, drv.display_frame.mode);
    TEST_ASSERT_EQUAL_UINT8(1U, drv.display_frame.intruder_valid);
    TEST_ASSERT_EQUAL_UINT16(BEARING_CDEG, drv.display_frame.bearing_cdeg);
    TEST_ASSERT_UINT32_WITHIN(RANGE_TOL_FT, RANGE_A_FT,
                              drv.display_frame.slant_ft);
}

// test 9: the registers of the display unit
void test_first_cycle_display_registers(void)
{
    start();
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());

    /* sensitivity level 5: TA and RA mode, no advisory, no phrase, one
     * intruder shown */
    check_shown(TCAS_DISPLAY_MODE_TA_RA, TCAS_DISPLAY_ADV_NONE,
                TCAS_DISPLAY_AUDIO_NONE, 1U);

    TEST_ASSERT_UINT32_WITHIN(RANGE_TOL_FT, RANGE_A_FT, fake_disp.slant);
    TEST_ASSERT_EQUAL_UINT32(BEARING_CDEG, fake_disp.bearing & UINT32_C(0xFFFF));
    TEST_ASSERT_EQUAL_HEX32(0x0U, fake_disp.rate);       /* no advisory: rate 0 */
    TEST_ASSERT_TRUE(((fake_disp.flags >> TCAS_DISPLAY_FLAGS_CLASS_SHIFT)
                      & UINT32_C(0xFF)) <= 3U);
    TEST_ASSERT_EQUAL_HEX32(TCAS_DISPLAY_HW_READY, fake_disp.status);
}

/* test 10 (spec-derived): the altitude of the intruder came through the
 * parser, the tracker and the formatter. Ownship 10 000 ft, intruder 10 000 ft:
 * relative altitude 0. If this fails, compare make_reply's AC code with
 * Tcas.Modes_Parser.Altitude_Field and Decode_Altitude: test 22 depends on it */
void test_intruder_altitude_decoded(void)
{
    start();
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());

    TEST_ASSERT_EQUAL_INT32_MESSAGE(0, (int32_t)fake_disp.rel_alt,
        "relative altitude is not 0: the altitude code of the reply is "
        "decoded differently from make_reply (see the note in the header)");
}

// test 11
void test_ten_cycles_steady(void)
{
    uint32_t i = 0U;

    start();

    for (i = 0U; i < 10U; i++)
    {
        TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());
    }

    TEST_ASSERT_EQUAL_UINT32(10U, core.diag.cycles_total);
    TEST_ASSERT_EQUAL_UINT32(10U, core.diag.frames_shown_total);
    TEST_ASSERT_EQUAL_UINT32(10U, core.wdg.kicks_total);
    TEST_ASSERT_EQUAL_UINT32(10U, core.diag.a429_event_total);
    TEST_ASSERT_EQUAL_UINT32(40U, core.diag.reply_total);
    TEST_ASSERT_EQUAL_UINT32(30U, core.diag.reply_rejected_total);

    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.late_cycle_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.overrun_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.degraded_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.no_kick_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.core_fault_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.fail_shown_total);

    TEST_ASSERT_EQUAL_UINT32(10U * PERIOD_US, fake_timer.count - CLOCK_START);
    TEST_ASSERT_EQUAL_UINT32(10000U, hook_calls);
}

// test 12: a cycle waits 900 polls for the kick and 100 more for the period
void test_poll_hook_count(void)
{
    start();
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());

    TEST_ASSERT_EQUAL_UINT32(1000U, hook_calls);
}

// group 3: timing

//test 13: a late start is reported, counted, and does not stop the cycle 
void test_late_cycle(void)
{
    start();

    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());

    /* 300 ms of delay: the next cycle begins 1 300 ms after the last one,
     * beyond the 1 000 ms period plus the 50 ms tolerance */
    fake_timer.count = fake_timer.count + UINT32_C(300000);

    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_DEGRADED, cycle());

    TEST_ASSERT_EQUAL_UINT32(2U, core.diag.cycles_total);
    TEST_ASSERT_EQUAL_UINT32(1U, core.diag.late_cycle_total);
    TEST_ASSERT_EQUAL_UINT32(1U, core.diag.degraded_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.no_kick_total);
    TEST_ASSERT_EQUAL_UINT32(2U, core.wdg.kicks_total);       /* still kicked   */
    TEST_ASSERT_EQUAL_UINT32(2U, core.diag.frames_shown_total); /* still shown  */

    /* the cycle after it is on time again */
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());
    TEST_ASSERT_EQUAL_UINT32(1U, core.diag.late_cycle_total);
}

// test 14: the 32-bit counter wraps in the middle of the first cycle
void test_clock_wraps(void)
{
    fake_timer.count = UINT32_MAX - UINT32_C(300000);

    start();

    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());

    TEST_ASSERT_EQUAL_UINT32(2U, core.wdg.kicks_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.late_cycle_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.degraded_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.overrun_total);
}

// test 15: a clock that stops ends the wait, with no kick (rule R4) 
void test_stopped_clock(void)
{
    poll_step_us = 0U;
    start();

    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_CLOCK, cycle());

    TEST_ASSERT_EQUAL_UINT32(TCAS_EXEC_MAX_WAIT_POLLS, hook_calls);
    TEST_ASSERT_EQUAL_UINT32(0U, core.wdg.kicks_total);
    TEST_ASSERT_EQUAL_UINT32(1U, core.diag.no_kick_total);
    TEST_ASSERT_EQUAL_UINT32(0U, fake_wdg.kick);              /* never written */

    /* everything before the wait did happen: the frame was shown */
    TEST_ASSERT_EQUAL_UINT32(1U, core.diag.frames_shown_total);
}

// group 4: display

// test 16: a busy display refuses the frame and the FAIL; nothing is written 
void test_display_busy(void)
{
    fake_disp.status = 0U;                          /* READY bit clear */
    start();

    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_DEGRADED, cycle());

    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.frames_shown_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.fail_shown_total);
    TEST_ASSERT_EQUAL_UINT32(1U, core.diag.fail_refused_total);
    TEST_ASSERT_EQUAL_UINT32(1U, core.diag.degraded_total);

    check_display_untouched();

    /* the supervision does not depend on the display: kicked */
    TEST_ASSERT_EQUAL_UINT32(1U, core.wdg.kicks_total);
}

/*
 * test 17: the Ada context is destroyed (zero bytes). Every core call says
 * "not initialized", the cycle completes, the display shows FAIL and silence
 * (never a stale frame), and the watchdog is still kicked.
 * core faults: ownship 1 + four replies 4 + run 1 + format 1 = 7
 */
void test_destroyed_core_context(void)
{
    start();

    (void)memset(&core.cycle, 0, sizeof(core.cycle));

    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_ERR_DEGRADED, cycle());

    TEST_ASSERT_EQUAL_UINT32(7U, core.diag.core_fault_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.frames_shown_total);
    TEST_ASSERT_EQUAL_UINT32(1U, core.diag.fail_shown_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.fail_refused_total);

    TEST_ASSERT_EQUAL_HEX32(TCAS_DISPLAY_CTRL_COMMIT | TCAS_DISPLAY_CTRL_FAIL,
                            fake_disp.control);
    TEST_ASSERT_EQUAL_UINT32(0U, fake_disp.audio);            /* silence      */
    TEST_ASSERT_EQUAL_HEX32(SENT32, fake_disp.slant);         /* data untouched */
    TEST_ASSERT_EQUAL_HEX32(SENT32, fake_disp.flags);

    TEST_ASSERT_EQUAL_UINT32(1U, core.wdg.kicks_total);
}

// group 5: ARINC 429 faults

// test 18: no ownship altitude at all gives the fail-safe level 2 
void test_empty_fifo_gives_sl2(void)
{
    fake_fifo.status = 0U;                          /* FIFO empty */
    start();

    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());

    TEST_ASSERT_EQUAL_UINT32(0U, drv.word_count);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.a429_event_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.a429_fault_total);

    /* level 2: traffic advisories only; the intruder is still shown */
    check_shown(TCAS_DISPLAY_MODE_TA_ONLY, TCAS_DISPLAY_ADV_NONE,
                TCAS_DISPLAY_AUDIO_NONE, 1U);
}

// test 19: a word that the driver refuses never becomes an altitude
void test_bad_ownship_words_give_sl2(void)
{
    static const struct
    {
        uint8_t  label;
        uint32_t ssm;
        uint32_t good_parity;
        uint8_t  status;
    } variant[5] =
    {
        { 0x83U, 3U, 0U, TCAS_A429_ERR_PARITY  },   /* parity broken         */
        { 0x55U, 3U, 1U, TCAS_A429_ERR_LABEL   },   /* label not accepted    */
        { 0x83U, 0U, 1U, TCAS_A429_ERR_SSM_FW  },   /* failure warning       */
        { 0x83U, 1U, 1U, TCAS_A429_ERR_SSM_NCD },   /* no computed data      */
        { 0x83U, 2U, 1U, TCAS_A429_ERR_SSM_FT  }    /* functional test       */
    };
    char     msg[40];
    uint32_t v = 0U;

    for (v = 0U; v < 5U; v++)
    {
        reset_all();
        fake_fifo.data = make_a429(variant[v].label, PRESSURE_RAW,
                                   variant[v].ssm, variant[v].good_parity);
        start();

        (void)snprintf(msg, sizeof(msg), "ownship variant %u", (unsigned int)v);

        TEST_ASSERT_EQUAL_UINT8_MESSAGE(TCAS_EXEC_OK, cycle(), msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0U, drv.words[0].valid, msg);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(variant[v].status, drv.words[0].status,
                                        msg);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0U, drv.words[0].data, msg);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0U, core.diag.a429_fault_total, msg);

        /* no pressure altitude: level 2, mode TA only */
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(TCAS_DISPLAY_MODE_TA_ONLY,
                                         fake_disp.flags & UINT32_C(0xFF), msg);
    }
}

// group 6: Mode S faults

// test 20: nobody answers: nothing is taken, nothing is acknowledged
void test_no_reply(void)
{
    fake_mbox.status = 0U;                          /* no reply ready */
    start();

    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());

    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.reply_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.modes_fault_total);
    TEST_ASSERT_EQUAL_UINT32(0U, fake_mbox.control);          /* no ack at all */

    /* no track: the frame shows no intruder, all its fields are 0 */
    check_shown(TCAS_DISPLAY_MODE_TA_RA, TCAS_DISPLAY_ADV_NONE,
                TCAS_DISPLAY_AUDIO_NONE, 0U);
    TEST_ASSERT_EQUAL_UINT32(0U, fake_disp.slant);
    TEST_ASSERT_EQUAL_UINT32(0U, fake_disp.bearing & UINT32_C(0xFFFF));
    TEST_ASSERT_EQUAL_INT32(0, (int32_t)fake_disp.rel_alt);
}

// sets the mailbox for one kind of unusable reply (test 21) 
static void apply_reply_variant(uint32_t v)
{
    switch (v)
    {
    case 0U:                                        /* overrun: replies lost   */
        fake_mbox.status = TCAS_MODES_HW_READY | TCAS_MODES_HW_OVERRUN |
                           TCAS_MODES_HW_MEAS_OK;
        break;
    case 1U:                                        /* no valid measurement    */
        fake_mbox.status = TCAS_MODES_HW_READY;
        break;
    case 2U:                                        /* length is not 7 or 14   */
        fake_mbox.length = 9U;
        break;
    case 3U:                                        /* bearing above 359.99    */
        fake_mbox.bearing_cdeg = 36000U;
        break;
    case 4U:                                        /* reply for another plane */
        set_mailbox(OTHER_ADDRESS, RANGE_A_FT, INTRUDER_ALT_FT, BEARING_CDEG);
        break;
    case 5U:                                        /* corrupted on the way    */
        fake_mbox.data[1] = (uint8_t)(fake_mbox.data[1] ^ 0x01U);
        break;
    case 6U:                                        /* shorter than the delay  */
        fake_mbox.round_trip_ns = 100000U;
        break;
    default:                                        /* altitude code N = 0     */
        set_mailbox_n(REPLY_ADDRESS, RANGE_A_FT, 0U, BEARING_CDEG);
        break;
    }
}

/*
 * test 21: every kind of reply that cannot be used is taken, handed to the
 * core, refused there and counted; none becomes a track, and the cycle still
 * ends normally. Variants 5, 6 and 7 are refused even for list entry 0, whose
 * address matches: they fail at the parity, the timing and the altitude.
 */
void test_unusable_replies(void)
{
    char     msg[40];
    uint32_t v = 0U;

    for (v = 0U; v < 8U; v++)
    {
        reset_all();
        apply_reply_variant(v);
        start();

        (void)snprintf(msg, sizeof(msg), "reply variant %u", (unsigned int)v);

        TEST_ASSERT_EQUAL_UINT8_MESSAGE(TCAS_EXEC_OK, cycle(), msg);

        TEST_ASSERT_EQUAL_UINT32_MESSAGE(4U, core.diag.reply_total, msg);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(4U, core.diag.reply_rejected_total, msg);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0U, core.diag.reply_dropped_total, msg);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0U, core.diag.modes_fault_total, msg);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0U, core.diag.core_fault_total, msg);

        /* no track: no intruder on the display */
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0U,
            (fake_disp.flags >> TCAS_DISPLAY_FLAGS_VALID_SHIFT) & UINT32_C(0xFF),
            msg);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1U, core.wdg.kicks_total, msg);
    }
}

// group 7: the whole threat chain (SPEC-DERIVED expectations)

/*
 * test 22: an intruder at the same altitude closes from 12 599 to 11 999 ft
 * in one second: range rate -600 ft/s, tau about 20 s, inside the 25 s of
 * level 5 (above 5 000 ft, up to 10 000). The second update corroborates the
 * track, so a resolution advisory is issued. Both senses reach the goal (20 s
 * minus the 5 s response, at 1 500 ft/min, is 375 ft, above 350), the
 * altitudes are equal, so a tie goes upward: Climb, +1 500 ft/min, "Climb,
 * climb". When the range stops closing the advisory is held for one quiet
 * cycle, then cleared with "Clear of conflict".
 *   cycle 1  range A   no advisory (one update only)
 *   cycle 2  range B   advisory climb, audio 2, class 3, rate 1 500
 *   cycle 3  range B   quiet cycle 1: advisory held, no phrase
 *   cycle 4  range B   quiet cycle 2: advisory cleared, audio 6, rate 0
 */
void test_ra_life_cycle(void)
{
    start();

    /* cycle 1 */
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());
    check_shown(TCAS_DISPLAY_MODE_TA_RA, TCAS_DISPLAY_ADV_NONE,
                TCAS_DISPLAY_AUDIO_NONE, 1U);

    /* cycle 2: the intruder is 600 ft closer */
    set_mailbox(REPLY_ADDRESS, RANGE_B_FT, INTRUDER_ALT_FT, BEARING_CDEG);
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());
    check_shown(TCAS_DISPLAY_MODE_TA_RA, TCAS_DISPLAY_ADV_CLIMB,
                TCAS_DISPLAY_AUDIO_CLIMB, 1U);
    TEST_ASSERT_EQUAL_UINT32(3U,
        (fake_disp.flags >> TCAS_DISPLAY_FLAGS_CLASS_SHIFT) & UINT32_C(0xFF));
    TEST_ASSERT_EQUAL_UINT32(1500U, fake_disp.rate);
    TEST_ASSERT_UINT32_WITHIN(RANGE_TOL_FT, RANGE_B_FT, fake_disp.slant);

    /* cycle 3: the range no longer closes; the advisory is held */
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());
    check_shown(TCAS_DISPLAY_MODE_TA_RA, TCAS_DISPLAY_ADV_CLIMB,
                TCAS_DISPLAY_AUDIO_NONE, 1U);
    TEST_ASSERT_EQUAL_UINT32(1500U, fake_disp.rate);

    /* cycle 4: cleared */
    TEST_ASSERT_EQUAL_UINT8(TCAS_EXEC_OK, cycle());
    check_shown(TCAS_DISPLAY_MODE_TA_RA, TCAS_DISPLAY_ADV_NONE,
                TCAS_DISPLAY_AUDIO_CLEAR, 1U);
    TEST_ASSERT_EQUAL_UINT32(0U, fake_disp.rate);

    TEST_ASSERT_EQUAL_UINT32(4U, core.diag.frames_shown_total);
    TEST_ASSERT_EQUAL_UINT32(4U, core.wdg.kicks_total);
    TEST_ASSERT_EQUAL_UINT32(0U, core.diag.degraded_total);
}

// group 8: the five calls of the core API, directly

// test 23 
void test_cycle_api_direct_calls(void)
{
    static tcas_cycle_ctx_t     ctx;
    static tcas_a429_word_t     words[TCAS_CYCLE_MAX_WORDS];
    static tcas_modes_frame_t   reply;
    static tcas_display_frame_t frame;
    uint8_t                     st = 0xFFU;
    uint8_t                     zero[sizeof(frame)];

    (void)memset(&ctx, 0, sizeof(ctx));
    (void)memset(words, 0, sizeof(words));
    (void)memset(&reply, 0, sizeof(reply));
    (void)memset(zero, 0, sizeof(zero));

    /* a block that was never initialized is refused by every call */
    st = 0xFFU;
    tcas_cycle_ownship(&ctx, words, 0U, &st);
    TEST_ASSERT_EQUAL_UINT8(TCAS_CYCLE_ERR_NOT_INIT, st);
    st = 0xFFU;
    tcas_cycle_add_reply(&ctx, &reply, 1U, &st);
    TEST_ASSERT_EQUAL_UINT8(TCAS_CYCLE_ERR_NOT_INIT, st);
    st = 0xFFU;
    tcas_cycle_run(&ctx, 0U, &st);
    TEST_ASSERT_EQUAL_UINT8(TCAS_CYCLE_ERR_NOT_INIT, st);

    /* a refused format gives the blank frame, every byte zero */
    (void)memset(&frame, 0xFF, sizeof(frame));
    st = 0xFFU;
    tcas_cycle_format(&ctx, &frame, &st);
    TEST_ASSERT_EQUAL_UINT8(TCAS_CYCLE_ERR_NOT_INIT, st);
    TEST_ASSERT_EQUAL_MEMORY(zero, &frame, sizeof(frame));

    /* init */
    st = 0xFFU;
    tcas_cycle_init(&ctx, &st);
    TEST_ASSERT_EQUAL_UINT8(TCAS_CYCLE_OK, st);

    /* arguments out of range */
    st = 0xFFU;
    tcas_cycle_ownship(&ctx, words, TCAS_CYCLE_MAX_WORDS + 1U, &st);
    TEST_ASSERT_EQUAL_UINT8(TCAS_CYCLE_ERR_ARGUMENT, st);
    st = 0xFFU;
    tcas_cycle_add_reply(&ctx, &reply, TCAS_CYCLE_MAX_ADDRESS + 1U, &st);
    TEST_ASSERT_EQUAL_UINT8(TCAS_CYCLE_ERR_ARGUMENT, st);

    /* limits that are inside */
    st = 0xFFU;
    tcas_cycle_ownship(&ctx, words, 0U, &st);
    TEST_ASSERT_EQUAL_UINT8(TCAS_CYCLE_OK, st);
    st = 0xFFU;
    tcas_cycle_ownship(&ctx, words, TCAS_CYCLE_MAX_WORDS, &st);  /* 128 words of 0 */
    TEST_ASSERT_EQUAL_UINT8(TCAS_CYCLE_OK, st);

    /* a frame that the driver never filled is not a valid reply */
    st = 0xFFU;
    tcas_cycle_add_reply(&ctx, &reply, TCAS_CYCLE_MAX_ADDRESS, &st);
    TEST_ASSERT_EQUAL_UINT8(TCAS_CYCLE_ERR_REPLY_REJECTED, st);

    /* format before run: no result */
    (void)memset(&frame, 0xFF, sizeof(frame));
    st = 0xFFU;
    tcas_cycle_format(&ctx, &frame, &st);
    TEST_ASSERT_EQUAL_UINT8(TCAS_CYCLE_ERR_NO_RESULT, st);
    TEST_ASSERT_EQUAL_MEMORY(zero, &frame, sizeof(frame));

    /* run (a huge elapsed time is saturated, never an error), then format */
    st = 0xFFU;
    tcas_cycle_run(&ctx, UINT32_MAX, &st);
    TEST_ASSERT_EQUAL_UINT8(TCAS_CYCLE_OK, st);

    (void)memset(&frame, 0xFF, sizeof(frame));
    st = 0xFFU;
    tcas_cycle_format(&ctx, &frame, &st);
    TEST_ASSERT_EQUAL_UINT8(TCAS_CYCLE_OK, st);
    TEST_ASSERT_EQUAL_UINT8(1U, tcas_display_frame_ok(&frame));
    TEST_ASSERT_EQUAL_UINT8(TCAS_DISPLAY_MODE_TA_ONLY, frame.mode);   /* level 2 */
    TEST_ASSERT_EQUAL_UINT8(0U, frame.intruder_valid);

    /* a result is formatted once */
    (void)memset(&frame, 0xFF, sizeof(frame));
    st = 0xFFU;
    tcas_cycle_format(&ctx, &frame, &st);
    TEST_ASSERT_EQUAL_UINT8(TCAS_CYCLE_ERR_NO_RESULT, st);
    TEST_ASSERT_EQUAL_MEMORY(zero, &frame, sizeof(frame));
}

// the entry point, called by the Ada main program (exec_host_main.adb)

int tcas_exec_test_main(void);

int tcas_exec_test_main(void)
{
    UNITY_BEGIN();

    /* context and init */
    RUN_TEST(test_context_fits_block);
    RUN_TEST(test_helpers_match_hand_values);
    RUN_TEST(test_init_ok);
    RUN_TEST(test_init_null_arguments);
    RUN_TEST(test_cycle_refuses_uninitialized);
    RUN_TEST(test_cycle_null_arguments);

    /* normal cycles */
    RUN_TEST(test_first_cycle_counters);
    RUN_TEST(test_first_cycle_drivers_output);
    RUN_TEST(test_first_cycle_display_registers);
    RUN_TEST(test_intruder_altitude_decoded);
    RUN_TEST(test_ten_cycles_steady);
    RUN_TEST(test_poll_hook_count);

    /* timing */
    RUN_TEST(test_late_cycle);
    RUN_TEST(test_clock_wraps);
    RUN_TEST(test_stopped_clock);

    /* display */
    RUN_TEST(test_display_busy);
    RUN_TEST(test_destroyed_core_context);

    /* ARINC 429 faults */
    RUN_TEST(test_empty_fifo_gives_sl2);
    RUN_TEST(test_bad_ownship_words_give_sl2);

    /* Mode S faults */
    RUN_TEST(test_no_reply);
    RUN_TEST(test_unusable_replies);

    /* the threat chain */
    RUN_TEST(test_ra_life_cycle);

    /* the core API */
    RUN_TEST(test_cycle_api_direct_calls);

    return (int)UNITY_END();
}