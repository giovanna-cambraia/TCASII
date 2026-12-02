/* ===========================================================================
 * TCAS II - Traffic Alert and Collision Avoidance System
 * ===========================================================================
 * File        : src/c/bsp/cortex_r52/tcas_bsp_mpu.c
 * Module      : Cortex-R52 EL1 MPU port: the three port functions of tcas_mpu.h
 * Language    : C11 with GNU inline assembler (documented deviation),
 *               written to MISRA C:2012 (Amendment 2/3)
 * Assurance   : DO-178C Software Level B (target)
 * Partition   : BSP, used once at start-up, in SVC mode (privileged)
 * Requirements: REQ-001, REQ-004 (placeholder IDs)
 *
 * STATUS: the LOGIC of this file (the order of the instructions, the
 * arithmetic on SCTLR, the attribute word, the guard on the region index) is
 * checked on the host by tests/unit/c/test_bsp_mpu.c. Every INSTRUCTION
 * ENCODING (register names, the barrier form, the SCTLR bit numbers, the
 * attribute bytes) is written from memory of the Armv8-R AArch32 architecture
 * WITHOUT the Cortex-R52 TRM, is marked [Mn] and is listed in the table that
 * accompanies this file. Nothing here has run on hardware or in an emulator.
 *
 * PURPOSE
 *   tcas_mpu.c decides WHAT to program (a validated table, in a fixed order).
 *   This file is the only place that says HOW: it implements the three port
 *   functions that tcas_mpu.h declares (tcas_mpu_port_disable,
 *   tcas_mpu_port_write_region, tcas_mpu_port_enable) with the processor
 *   instructions that reach the MPU. Everything else in the project that
 *   concerns the MPU is plain C that runs on the host.
 *
 *   The hardware is reached through NINE tiny access functions, tcas_cp15_*,
 *   and nothing else. On the target each one is a single instruction (plus a
 *   compiler barrier). In the host test they are replaced by a recorder, so
 *   the unit test can check the exact instruction stream (rule T1 of the
 *   test).
 *
 * THE NINE ACCESS FUNCTIONS (tcas_cp15_*)  [M1] .. [M5]
 *   write_prselr  select the MPU slot that PRBAR and PRLAR address
 *   write_prbar   base address word of the selected slot
 *   write_prlar   limit, attribute and enable word of the selected slot
 *   read_sctlr    system control register (read)
 *   write_sctlr   system control register (write)
 *   write_mair0   memory attributes 0 .. 3
 *   write_mair1   memory attributes 4 .. 7
 *   dsb           data synchronization barrier
 *   isb           instruction synchronization barrier
 *
 * THE THREE PORT FUNCTIONS
 *   disable      read SCTLR, write it with bit 0 (M, MPU enable) cleared,
 *                DSB, ISB. Every other bit is kept. The write is made even
 *                when the MPU is already off, so the state reached does not
 *                depend on the state found.
 *   write_region (index < 16) PRSELR = index, ISB, PRBAR, PRLAR. An index of
 *                16 or more writes NOTHING, not even PRSELR (rule R4).
 *   enable       MAIR0, MAIR1, then read SCTLR, write it with bit 17 (BR,
 *                the background region) cleared and bit 0 (M) set, DSB, ISB.
 *                The attributes are written BEFORE the MPU turns on, so no
 *                access ever uses a stale attribute.
 *
 * MEMORY ATTRIBUTES (MAIR0)  [M6]
 *   The two attribute indices of tcas_mpu.h are the BYTE numbers of MAIR0:
 *     TCAS_MPU_ATTR_NORMAL (0)  0xFF  normal memory, write-back, read and
 *                                     write allocate
 *     TCAS_MPU_ATTR_DEVICE (1)  0x04  device memory, nGnRE
 *   so MAIR0 = 0x000004FF and MAIR1 = 0. The word is built from the index
 *   constants, and a compile-time assert checks that the result is exactly
 *   0x000004FF (the value that the unit test writes down by hand). Caches are
 *   OFF in v1 (startup.c clears SCTLR.C and SCTLR.I), so "normal memory"
 *   behaves as non-cacheable; the encoding is ready for the day they are
 *   turned on.
 *
 * DESIGN RULES (each one maps to a MISRA or DO-178C argument)
 *   R1  No dynamic memory and NO STATE: no variable of any kind in this file
 *       (MISRA Rule 21.3). Everything a function needs is its argument or
 *       the hardware register that it reads once.
 *   R2  Bounded execution. There are no loops and no recursion at all
 *       (MISRA Rule 17.2). Each function is a fixed list of instructions.
 *   R3  There is no pointer argument, so there is no NULL check to make. The
 *       access functions take and return values only.
 *   R4  FAIL CLOSED. A region index that does not name one of the 16 slots
 *       touches NO hardware. tcas_mpu_program already refuses a bad table,
 *       so this guard is the second line of defense, never the first.
 *   R5  The hardware is reached ONLY through the nine tcas_cp15_*
 *       functions. The logic above them (which bit, which order) is plain C
 *       and is tested on the host.
 *   R6  SCTLR is read once and written once per port function, and ONLY the
 *       bits named here are changed: bit 0 by disable, bits 0 and 17 by
 *       enable. Any other bit that the start-up code set stays as it was.
 *   R7  Barrier discipline. disable ends with DSB then ISB, so the MPU is
 *       off before the next instruction. write_region has an ISB between the
 *       slot select and the two words, so the select has taken effect.
 *       enable ends with DSB then ISB, so the table is in force before the
 *       next instruction. [M5]
 *   R8  The access functions are not static and have no header: they are the
 *       seam between the logic and the hardware. In the host build this file
 *       only DECLARES them; the unit test defines them.
 *
 * ORDER OF INSTRUCTIONS
 *   tcas_mpu_port_disable        1 read SCTLR   2 write SCTLR   3 DSB  4 ISB
 *   tcas_mpu_port_write_region   1 PRSELR  2 ISB  3 PRBAR  4 PRLAR
 *   tcas_mpu_port_enable         1 MAIR0  2 MAIR1  3 read SCTLR  4 write
 *                                SCTLR  5 DSB  6 ISB
 *   The whole program of the map (tcas_mpu_program) is therefore 74
 *   instructions of these kinds: 4 + 16 x 4 + 6.
 *
 * TIMING BUDGET
 *   Runs once at start-up, before the first cycle, about 80 instructions.
 *   Not part of the 1 Hz cycle.
 *
 * USAGE (the BSP, once, in SVC mode, before any partition starts)
 *   status = tcas_mpu_program(&table, &bad);     (tcas_mpu.c calls these)
 *   Nothing else calls the port functions. The caller must use every return
 *   value (MISRA Rule 17.7).
 *
 * MISRA NOTES (deviations requested by THIS file)
 *   DEV-3  GNU inline assembler (Directive 4.3, Rule 1.2): the nine access
 *          functions on the target. The same deviation number as startup.c,
 *          one deviation for the whole BSP.
 *   DEV-5  The host/target split with the preprocessor (Rule 20.9 is kept:
 *          every controlling macro is defined by the build command).
 *   No other deviations. Fixed-width types only (Directive 4.6). Constants
 *   are unsigned (Rule 7.2).
 *
 * BUILD
 *   Host (the unit test)  : -DTCAS_BSP_HOST_TEST, see tests/unit/c/test_bsp_mpu.c
 *   Target                : arm-none-eabi-gcc -std=c11 -mcpu=cortex-r52
 *                           -mfloat-abi=soft -ffreestanding [M7]
 *
 * INCLUDE PATH
 *   -I src/c/common -I src/c/hal/mpu -I src/c/bsp/cortex_r52
*/

#include <stdint.h>

#include "tcas_common.h"
#include "tcas_mpu.h"


#if !defined(TCAS_BSP_HOST_TEST)
#if !defined(__arm__)
#error "tcas_bsp_mpu.c for the target needs an ARM compiler; use -DTCAS_BSP_HOST_TEST on the host"
#endif
#endif

// SCTLR bits that this file changes  [M4]

#define TCAS_BSP_SCTLR_M    UINT32_C(0x00000001)    /* bit 0: MPU enable        */
#define TCAS_BSP_SCTLR_BR   UINT32_C(0x00020000)    /* bit 17: background region */

TCAS_STATIC_ASSERT(((TCAS_BSP_SCTLR_M & TCAS_BSP_SCTLR_BR) == UINT32_C(0)),
                   "the two SCTLR bits must be different bits");


/* 
 * memory attributes  [M6]
 * the attribute INDEX of tcas_mpu.h is the byte number inside MAIR0
*/

#define TCAS_BSP_MAIR_NORMAL  UINT32_C(0xFF)   /* normal, write-back, RW alloc */
#define TCAS_BSP_MAIR_DEVICE  UINT32_C(0x04)   /* device, nGnRE                */

#define TCAS_BSP_MAIR0_VALUE \
    ((TCAS_BSP_MAIR_NORMAL << (8U * (uint32_t)TCAS_MPU_ATTR_NORMAL)) | \
     (TCAS_BSP_MAIR_DEVICE << (8U * (uint32_t)TCAS_MPU_ATTR_DEVICE)))

#define TCAS_BSP_MAIR1_VALUE  UINT32_C(0x00000000)

// both indices live in MAIR0 (bytes 0 .. 3) and are different
TCAS_STATIC_ASSERT(((uint32_t)TCAS_MPU_ATTR_NORMAL < 4U) &&
                   ((uint32_t)TCAS_MPU_ATTR_DEVICE < 4U) &&
                   (TCAS_MPU_ATTR_NORMAL != TCAS_MPU_ATTR_DEVICE),
                   "attribute indices must be different and inside MAIR0");

// the value that the unit test writes down by hand 
TCAS_STATIC_ASSERT(TCAS_BSP_MAIR0_VALUE == UINT32_C(0x000004FF),
                   "MAIR0 must be 0x000004FF");


/*
 * the nine access functions (rule R5, R8)
 * declared here in BOTH builds, so every definition has a prior declaration
 * (MISRA Rule 8.4); the unit test declares the same prototypes
*/

void     tcas_cp15_write_prselr(uint32_t value);
void     tcas_cp15_write_prbar(uint32_t value);
void     tcas_cp15_write_prlar(uint32_t value);
uint32_t tcas_cp15_read_sctlr(void);
void     tcas_cp15_write_sctlr(uint32_t value);
void     tcas_cp15_write_mair0(uint32_t value);
void     tcas_cp15_write_mair1(uint32_t value);
void     tcas_cp15_dsb(void);
void     tcas_cp15_isb(void);


#if !defined(TCAS_BSP_HOST_TEST)

/*
 * TARGET: the nine access functions (DEV-3)
 * Armv8-R AArch32, EL1 system registers, coprocessor 15. Every register
 * name and encoding below is [M1] .. [M5]: check against the TRM.
 * The "memory" clobber keeps the compiler from moving memory accesses across
 * an instruction, so the order written in C is the order executed.
*/

// [M1] PRSELR: slot select
void tcas_cp15_write_prselr(uint32_t value)
{
    __asm__ volatile ("mcr p15, 0, %0, c6, c2, 1" : : "r" (value) : "memory");
}

// [M2] PRBAR: base word of the selected slot 
void tcas_cp15_write_prbar(uint32_t value)
{
    __asm__ volatile ("mcr p15, 0, %0, c6, c3, 0" : : "r" (value) : "memory");
}

// [M2] PRLAR: limit, attribute index and enable word of the selected slot 
void tcas_cp15_write_prlar(uint32_t value)
{
    __asm__ volatile ("mcr p15, 0, %0, c6, c3, 1" : : "r" (value) : "memory");
}

// [M4] SCTLR read
uint32_t tcas_cp15_read_sctlr(void)
{
    uint32_t value;

    __asm__ volatile ("mrc p15, 0, %0, c1, c0, 0" : "=r" (value) : : "memory");

    return value;
}

// [M4] SCTLR write
void tcas_cp15_write_sctlr(uint32_t value)
{
    __asm__ volatile ("mcr p15, 0, %0, c1, c0, 0" : : "r" (value) : "memory");
}

// [M3] MAIR0 
void tcas_cp15_write_mair0(uint32_t value)
{
    __asm__ volatile ("mcr p15, 0, %0, c10, c2, 0" : : "r" (value) : "memory");
}

// [M3] MAIR1 
void tcas_cp15_write_mair1(uint32_t value)
{
    __asm__ volatile ("mcr p15, 0, %0, c10, c2, 1" : : "r" (value) : "memory");
}

// [M5] data synchronization barrier, full system 
void tcas_cp15_dsb(void)
{
    __asm__ volatile ("dsb sy" : : : "memory");
}

// [M5] instruction synchronization barrier 
void tcas_cp15_isb(void)
{
    __asm__ volatile ("isb sy" : : : "memory");
}

#endif /* !TCAS_BSP_HOST_TEST */


/*
 * the three port functions (declared in tcas_mpu.h, rule R5 there)
 * Same code on the host and on the target: this is what the unit test checks.
*/

// turns the MPU off, then a data and an instruction barrier (rule R7) 
void tcas_mpu_port_disable(void)
{
    uint32_t sctlr;

    sctlr = tcas_cp15_read_sctlr();                       /* read once (R6)  */
    tcas_cp15_write_sctlr(sctlr & (~TCAS_BSP_SCTLR_M));   /* only bit 0 off  */
    tcas_cp15_dsb();
    tcas_cp15_isb();
}

// selects slot "index" and writes its two words (rules R4, R7) 
void tcas_mpu_port_write_region(uint32_t index, uint32_t prbar, uint32_t prlar)
{
    if (index < TCAS_MPU_MAX_REGIONS)
    {
        tcas_cp15_write_prselr(index);
        tcas_cp15_isb();                         /* the select takes effect  */
        tcas_cp15_write_prbar(prbar);
        tcas_cp15_write_prlar(prlar);
    }
}

// attributes first, then the MPU on with the background region OFF (R7) 
void tcas_mpu_port_enable(void)
{
    uint32_t sctlr;

    tcas_cp15_write_mair0(TCAS_BSP_MAIR0_VALUE);
    tcas_cp15_write_mair1(TCAS_BSP_MAIR1_VALUE);

    sctlr = tcas_cp15_read_sctlr();                       /* read once (R6)  */
    sctlr = (sctlr & (~TCAS_BSP_SCTLR_BR)) | TCAS_BSP_SCTLR_M;
    tcas_cp15_write_sctlr(sctlr);                         /* bits 17 off, 0 on */
    tcas_cp15_dsb();
    tcas_cp15_isb();
}