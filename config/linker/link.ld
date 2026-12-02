/* ===========================================================================
 * TCAS II - Traffic Alert and Collision Avoidance System
 * ===========================================================================
 * File        : config/linker/link.ld
 * Module      : Linker script: places every section inside its MPU region
 * Language    : GNU ld script (not C; MISRA C does not apply)
 * Assurance   : DO-178C Software Level B (target)
 * Partition   : BSP, build time
 * Requirements: REQ-001, REQ-004 (placeholder IDs)
 *
 * STATUS: written without running ld. The memory addresses are copied by
 * hand from src/c/bsp/cortex_r52/tcas_memmap.h and are PLACEHOLDERS [VERIFY].
 * The map-check script (written later) compares this script, through the
 * linker map, against tcas_memmap.h, so a mismatch between the two copies is
 * caught at build time, not in the field.
 *
 * PURPOSE
 *   tcas_memmap.h says which address range belongs to which partition. The
 *   MPU enforces it. This script makes the program FIT it: every section is
 *   placed inside the region whose rights it needs, and nothing is placed
 *   anywhere else. A section that this script does not name is an ERROR
 *   (see USAGE: --orphan-handling=error), so new code can never end up in a
 *   region by accident.
 *
 * THE PLACEMENT (names are those of tcas_memmap.h)
 *   CODE_CORE  .vectors, startup code, the SPARK core, the executive, the HAL
 *              (watchdog, timer, MPU) and everything not named below
 *   CODE_DRV   the three drivers (code and constants), the unprivileged
 *              call stub (.text.tcas_drv) and libgcc helpers, because
 *              unprivileged code may not execute from CODE_CORE
 *   RODATA     constants of the core, then the initial values (load images)
 *              of .data of both data regions
 *   DATA_CORE  [core stack] [.data] [.bss]   the context and fault words
 *              live in .bss.tcas_core
 *   DATA_DRV   [driver stack] [.data.tcas_drv] [.bss.tcas_drv]   driver
 *              state, argument blocks and the frames that cross the Ada / C
 *              boundary (the executive and Tcas.Cycle_Api put them there
 *              with a section attribute)
 *   DEV_IO, DEV_SUP   declared for the map check; no section goes there
 *
 * STACK GUARDS (a consequence of the order, not an extra mechanism)
 *   Each stack is the FIRST item of its region and grows down. An overflow
 *   leaves the region: below 0x20000000 no region exists, and below
 *   0x20010000 lies DATA_CORE, which unprivileged code cannot access. In
 *   both cases the MPU raises a data abort and startup.c goes to the safe
 *   state. This catches only an overflow that reaches that memory: it does
 *   not replace the stack analysis (analysis/stack).
 *
 * SYMBOLS GIVEN TO startup.c (the LINKER CONTRACT of startup.c; V11)
 *   tcas_ld_stack_core_top, tcas_ld_stack_drv_top        (8-byte aligned)
 *   tcas_ld_core_data_load, _start, _end                 (word aligned)
 *   tcas_ld_core_bss_start, _end
 *   tcas_ld_drv_data_load,  _start, _end
 *   tcas_ld_drv_bss_start,  _end
 *   (load = where the initial values sit, in RODATA; start/end = the RAM
 *   range, end exclusive.)
 *
 * DESIGN RULES (each one maps to a certification argument)
 *   R1  No heap and no dynamic memory: there is no heap section and no
 *       symbol for one.
 *   R2  FAIL CLOSED at link time. Every check below is an ASSERT or a
 *       memory-region overflow: the link FAILS, it never warns. A build that
 *       does not fit the map does not produce an image.
 *   R3  W xor X by construction. Code regions get only code and constants,
 *       data regions get only data. No section is placed in two regions.
 *   R4  First match wins in ld, so the order of the statements is part of
 *       the design: the driver statements come BEFORE the generic core
 *       statements, otherwise ".text.*" and ".bss.*" would swallow them.
 *   R5  Constructors and destructors are forbidden. Nothing in the boot
 *       sequence runs them; a section that would hold them is collected and
 *       asserted empty. Ada elaboration is a call (adainit), not a section.
 *   R6  Unwind and exception tables are discarded: the code is built without
 *       them (see BUILD in startup.c, plus -fno-unwind-tables).
 *   R7  Each initialized or zeroed range starts with a 4-byte guard word so
 *       that the output section exists, and its start/end symbols are
 *       defined, even when no input section feeds it.
 *   R8  Everything is word aligned, so tcas_boot copies and clears whole
 *       words.
 *
 * ORDER OF CHECKS (the link stops at the first failure)
 *   1 each region is large enough (ld "region overflowed" error)
 *   2 .vectors is at the first address of CODE_CORE, the reset vector
 *   3 the vector table is 32-byte aligned
 *   4 nothing in the constructor/destructor sections
 *   5 the two stack tops are 8-byte aligned and the stacks have a size
 *   6 every range symbol of startup.c is word aligned and its end is not
 *     below its start
 *   7 no orphan section (--orphan-handling=error, in the link command)
 *
 * TIMING BUDGET
 *   None; build time only.
 *
 * USAGE
 *   arm-none-eabi-gcc -nostdlib -nostartfiles -ffreestanding \
 *       -Wl,-T,config/linker/link.ld -Wl,--orphan-handling=error \
 *       -Wl,--gc-sections -Wl,-Map,build/target/tcas2.map \
 *       <objects> -lgcc -o build/target/tcas2.elf
 *   Compile with -ffunction-sections -fdata-sections so that --gc-sections
 *   and the per-file placement of the drivers work.
 *   The three driver objects must be named tcas_a429_drv.o,
 *   tcas_modes_drv.o and tcas_display_drv.o (the file names are the only way
 *   this script tells driver code from core code).
 *
 * NOTES (not C, so no MISRA list; the deviations below are for the README)
 *   * The addresses are written twice: here and in tcas_memmap.h. The map
 *     check is the control for that duplication.
 *   * The Ada runtime and the Ada core go to the generic core statements
 *     (".text", ".rodata", ".data", ".bss"). Ada data that the drivers must
 *     see (Ownship_Data, frames, replies) needs
 *       pragma Linker_Section (Object, ".bss.tcas_drv");
 *     [VERIFY] when Tcas.Cycle_Api is written.
 *   * If the Ada runtime places its task stacks or other data in sections of
 *     its own, the orphan check fails on purpose: add them here by name.
 * ===========================================================================
 */

ENTRY(tcas_vectors)

/* sizes of the two stacks, bytes. [VERIFY] against analysis/stack */
tcas_stack_core_size = 0x4000;     /* 16 KB core stack, DATA_CORE   */
tcas_stack_drv_size  = 0x1000;     /*  4 KB driver stack, DATA_DRV  */

MEMORY
{
    /* the seven regions of tcas_memmap.h, same names, same limits */
    CODE_CORE (rx) : ORIGIN = 0x00000000, LENGTH = 0x00080000
    CODE_DRV  (rx) : ORIGIN = 0x00080000, LENGTH = 0x00010000
    RODATA    (r)  : ORIGIN = 0x00090000, LENGTH = 0x00010000
    DATA_CORE (rw) : ORIGIN = 0x20000000, LENGTH = 0x00010000
    DATA_DRV  (rw) : ORIGIN = 0x20010000, LENGTH = 0x00010000
    DEV_IO    (rw) : ORIGIN = 0x40000000, LENGTH = 0x00010000
    DEV_SUP   (rw) : ORIGIN = 0x40010000, LENGTH = 0x00010000
}

SECTIONS
{
    /* ------------------------------------------------------------------
     * CODE_CORE: the reset vector must be first (address 0), rule R4
     * ---------------------------------------------------------------- */
    .vectors : ALIGN(32)
    {
        KEEP(*(.vectors))
    } > CODE_CORE

    /* ------------------------------------------------------------------
     * CODE_DRV: driver code and constants, BEFORE the generic statements
     * ---------------------------------------------------------------- */
    .drv_text : ALIGN(4)
    {
        KEEP(*(.text.tcas_drv .text.tcas_drv.*))
        *tcas_a429_drv.o(.text .text.* .rodata .rodata.* .rodata1)
        *tcas_modes_drv.o(.text .text.* .rodata .rodata.* .rodata1)
        *tcas_display_drv.o(.text .text.* .rodata .rodata.* .rodata1)
        *libgcc.a:*(.text .text.* .rodata .rodata.*)
        . = ALIGN(4);
    } > CODE_DRV

    /* ------------------------------------------------------------------
     * CODE_CORE: everything else that executes
     * ---------------------------------------------------------------- */
    .core_text : ALIGN(4)
    {
        KEEP(*(.text.tcas_reset))
        *(.text .text.*)
        *(.glue_7 .glue_7t .vfp11_veneer .v4_bx)
        . = ALIGN(4);
    } > CODE_CORE

    /* ------------------------------------------------------------------
     * RODATA: constants of the core, then the load images (rule R8)
     * ---------------------------------------------------------------- */
    .core_rodata : ALIGN(4)
    {
        *(.rodata .rodata.* .rodata1)
        . = ALIGN(4);
    } > RODATA

    /* rule R5: collected only to be asserted empty */
    .tcas_forbidden : ALIGN(4)
    {
        *(.init_array .init_array.* .fini_array .fini_array.*)
        *(.preinit_array .preinit_array.* .ctors .ctors.* .dtors .dtors.*)
        *(.init .fini)
    } > RODATA

    /* ------------------------------------------------------------------
     * DATA_CORE and DATA_DRV: the stacks come FIRST in their regions
     * ---------------------------------------------------------------- */
    .stack_core (NOLOAD) : ALIGN(8)
    {
        . = . + tcas_stack_core_size;
        . = ALIGN(8);
        tcas_ld_stack_core_top = .;
    } > DATA_CORE

    .stack_drv (NOLOAD) : ALIGN(8)
    {
        . = . + tcas_stack_drv_size;
        . = ALIGN(8);
        tcas_ld_stack_drv_top = .;
    } > DATA_DRV

    /* ------------------------------------------------------------------
     * DATA_DRV: driver data, BEFORE the generic data statements (R4)
     * ---------------------------------------------------------------- */
    .drv_data : ALIGN(4)
    {
        tcas_ld_drv_data_start = .;
        . = . + 4;                                   /* guard word, R7   */
        *(.data.tcas_drv .data.tcas_drv.*)
        . = ALIGN(4);
        tcas_ld_drv_data_end = .;
    } > DATA_DRV AT> RODATA
    tcas_ld_drv_data_load = LOADADDR(.drv_data);

    .drv_bss (NOLOAD) : ALIGN(4)
    {
        tcas_ld_drv_bss_start = .;
        . = . + 4;                                   /* guard word, R7   */
        *(.bss.tcas_drv .bss.tcas_drv.*)
        . = ALIGN(4);
        tcas_ld_drv_bss_end = .;
    } > DATA_DRV

    /* ------------------------------------------------------------------
     * DATA_CORE: everything else that is data
     * ---------------------------------------------------------------- */
    .core_data : ALIGN(4)
    {
        tcas_ld_core_data_start = .;
        . = . + 4;                                   /* guard word, R7   */
        *(.data .data.* .data1)
        . = ALIGN(4);
        tcas_ld_core_data_end = .;
    } > DATA_CORE AT> RODATA
    tcas_ld_core_data_load = LOADADDR(.core_data);

    .core_bss (NOLOAD) : ALIGN(4)
    {
        tcas_ld_core_bss_start = .;
        . = . + 4;                                   /* guard word, R7   */
        *(.bss.tcas_core .bss.tcas_core.*)
        *(.bss .bss.* COMMON)
        . = ALIGN(4);
        tcas_ld_core_bss_end = .;
    } > DATA_CORE

    /* ------------------------------------------------------------------
     * discarded (rule R6)
     * ---------------------------------------------------------------- */
    /DISCARD/ :
    {
        *(.ARM.exidx .ARM.exidx.*)
        *(.ARM.extab .ARM.extab.*)
        *(.eh_frame .eh_frame.*)
        *(.note .note.*)
    }
}


/* ---------------------------------------------------------------------------
 * the checks of ORDER OF CHECKS (2 to 6); the link fails on a false one
 * ------------------------------------------------------------------------ */

ASSERT(ADDR(.vectors) == ORIGIN(CODE_CORE),
       "link.ld: .vectors must be at the first address of CODE_CORE")

ASSERT((ADDR(.vectors) & 0x1F) == 0,
       "link.ld: the vector table must be 32-byte aligned")

ASSERT(SIZEOF(.tcas_forbidden) == 0,
       "link.ld: constructors or destructors found; the boot does not run them")

ASSERT((tcas_stack_core_size != 0) && (tcas_stack_drv_size != 0),
       "link.ld: a stack has size 0")

ASSERT(((tcas_ld_stack_core_top | tcas_ld_stack_drv_top) & 7) == 0,
       "link.ld: a stack top is not 8-byte aligned")

ASSERT(((tcas_ld_core_data_load | tcas_ld_core_data_start |
         tcas_ld_core_data_end  | tcas_ld_core_bss_start  |
         tcas_ld_core_bss_end) & 3) == 0,
       "link.ld: a DATA_CORE range symbol is not word aligned")

ASSERT(((tcas_ld_drv_data_load | tcas_ld_drv_data_start |
         tcas_ld_drv_data_end  | tcas_ld_drv_bss_start  |
         tcas_ld_drv_bss_end) & 3) == 0,
       "link.ld: a DATA_DRV range symbol is not word aligned")

ASSERT((tcas_ld_core_data_end >= tcas_ld_core_data_start) &&
       (tcas_ld_core_bss_end  >= tcas_ld_core_bss_start)  &&
       (tcas_ld_drv_data_end  >= tcas_ld_drv_data_start)  &&
       (tcas_ld_drv_bss_end   >= tcas_ld_drv_bss_start),
       "link.ld: a data or bss range ends below its start")