#!/bin/sh
# ===========================================================================
# TCAS II - Traffic Alert and Collision Avoidance System
# ===========================================================================
# File        : tools/scripts/check_map.sh
# Module      : Map check: the linked image against the board memory map
# Language    : POSIX sh and awk (no bash features)
# Assurance   : DO-178C Software Level B (target), verification artifact
# Checks      : a linked ELF (config/linker/link.ld output)
#               against src/c/bsp/cortex_r52/tcas_memmap.h
# Requirements: REQ-001, REQ-004 (placeholder IDs)
#
# PURPOSE
#   The memory map is written twice: as constants in tcas_memmap.h, which the
#   MPU table is built from, and as MEMORY regions in link.ld, which decide
#   where the sections go. If they differ, the program runs from an address
#   that its MPU region forbids, or a section sits in a region with the wrong
#   rights. This script reads the LINKED result, not the script, and checks
#   it against tcas_memmap.h:
#     * every section of the image lies inside the region it belongs to
#     * no section is missing, none is unknown, none overlaps another
#     * read-only regions hold only read-only sections, data regions hold no
#       code (W xor X, as far as the section flags show it)
#     * the initial values of .data (the load images) lie in RODATA
#     * the symbols that startup.c uses (tcas_ld_*) agree with the sections
#       and are aligned
#     * each stack is the FIRST item of its region (the free guard of
#       link.ld: an overflow leaves the region)
#
# DESIGN RULES
#   R1  The regions are READ from tcas_memmap.h, never copied into this
#       script, so there is one place to edit.
#   R2  The table that maps a section to its region is the LINKER CONTRACT of
#       startup.c and link.ld (V11). A section that is not in the table is a
#       failure, so a new section cannot slip into the image unseen.
#   R3  Every check prints a line that names what failed; the exit status is
#       the number of failed runs of the three stages, never hidden.
#   R4  Only standard tools: sh, awk, grep, sed, mktemp, objdump and nm of
#       the ARM toolchain. Hexadecimal is converted in awk itself (no
#       strtonum), so any awk works.
#
# ORDER OF CHECKS (the first stage that cannot run stops the script)
#   1 the tools and files exist
#   2 the seven regions are read from the header
#   3 the sections of the ELF (objdump -h)
#   4 the symbols of the ELF (nm)
#
# USAGE (from the project root)
#   sh tools/scripts/check_map.sh [elf] [memmap.h]
#   defaults: build/target/tcas2.elf  src/c/bsp/cortex_r52/tcas_memmap.h
#   OBJDUMP and NM can be set in the environment to other tool names.
#   Exit status: 0 all checks passed, 1 a check failed, 2 the script could
#   not run (missing file or tool).
#
# [VERIFY]
#   * The column layout of "objdump -h" and "nm" of your binutils version.
#   * The section table below against config/linker/link.ld.
#   * That awk is gawk or mawk with POSIX regular expressions.
# ===========================================================================

set -u

ELF="${1:-build/target/tcas2.elf}"
MEMMAP="${2:-src/c/bsp/cortex_r52/tcas_memmap.h}"
OBJDUMP="${OBJDUMP:-arm-none-eabi-objdump}"
NM="${NM:-arm-none-eabi-nm}"

stop() {
    echo "check_map: $1" >&2
    exit 2
}

# ---- 1 the tools and files ------------------------------------------------

[ -f "$ELF" ] || stop "ELF not found: $ELF"
[ -f "$MEMMAP" ] || stop "memory map header not found: $MEMMAP"
command -v "$OBJDUMP" >/dev/null 2>&1 || stop "$OBJDUMP not found (set OBJDUMP)"
command -v "$NM" >/dev/null 2>&1 || stop "$NM not found (set NM)"
command -v awk >/dev/null 2>&1 || stop "awk not found"

WORK=$(mktemp -d) || stop "cannot create a temporary directory"
trap 'rm -rf "$WORK"' EXIT INT TERM

# ---- the awk programs, written to files so that no quote can break them ----

cat > "$WORK/lib.awk" <<'EOF'
# hexadecimal string to number, -1 when it is not hexadecimal
function hex(s,    i, n, c) {
    n = 0
    s = tolower(s)
    if (s == "") {
        return -1
    }
    for (i = 1; i <= length(s); i++) {
        c = index("0123456789abcdef", substr(s, i, 1))
        if (c == 0) {
            return -1
        }
        n = n * 16 + (c - 1)
    }
    return n
}

# one failed check: counted and named
function bad(msg) {
    fails++
    print "  FAIL: " msg
}

# loads the lines "NAME BASE LIMIT" (decimal) into rbase[] and rlimit[]
function load_regions(file,    line, f) {
    while ((getline line < file) > 0) {
        split(line, f, " ")
        rbase[f[1]] = f[2] + 0
        rlimit[f[1]] = f[3] + 0
    }
    close(file)
}

# 1 when [a, a + n) lies inside region r (n must be above 0)
function inside(a, n, r) {
    return (a >= rbase[r]) && (a + n - 1 <= rlimit[r])
}
EOF

cat > "$WORK/regions.awk" <<'EOF'
# reads TCAS_MEMMAP_<NAME>_BASE and _LIMIT of the header
$1 == "#define" && $2 ~ /^TCAS_MEMMAP_[A-Z_]+_(BASE|LIMIT)$/ && $3 ~ /^UINT32_C\(0x[0-9A-Fa-f]+\)/ {
    name = $2
    sub(/^TCAS_MEMMAP_/, "", name)
    value = $3
    sub(/^UINT32_C\(0x/, "", value)
    sub(/\).*$/, "", value)
    reg = name
    if (name ~ /_BASE$/) {
        sub(/_BASE$/, "", reg)
        base[reg] = hex(value)
    } else {
        sub(/_LIMIT$/, "", reg)
        limit[reg] = hex(value)
    }
    if (!(reg in seen)) {
        seen[reg] = 1
        order[++n] = reg
    }
}
END {
    for (i = 1; i <= n; i++) {
        reg = order[i]
        if ((reg in base) && (reg in limit)) {
            printf "%s %.0f %.0f\n", reg, base[reg], limit[reg]
        }
    }
}
EOF

cat > "$WORK/sections.awk" <<'EOF'
BEGIN {
    load_regions(REG)

    # the LINKER CONTRACT: the section and the region it must lie in
    expect[".vectors"]        = "CODE_CORE"
    expect[".core_text"]      = "CODE_CORE"
    expect[".drv_text"]       = "CODE_DRV"
    expect[".core_rodata"]    = "RODATA"
    expect[".tcas_forbidden"] = "RODATA"
    expect[".stack_core"]     = "DATA_CORE"
    expect[".core_data"]      = "DATA_CORE"
    expect[".core_bss"]       = "DATA_CORE"
    expect[".stack_drv"]      = "DATA_DRV"
    expect[".drv_data"]       = "DATA_DRV"
    expect[".drv_bss"]        = "DATA_DRV"

    # where the initial values of a data section are kept
    loadreg[".core_data"] = "RODATA"
    loadreg[".drv_data"]  = "RODATA"

    nsec = 0
}

# one section entry of "objdump -h": index, name, size, VMA, LMA, offset, align
$1 ~ /^[0-9]+$/ && $2 ~ /^\./ && NF >= 6 {
    name = $2
    size = hex($3)
    vma  = hex($4)
    lma  = hex($5)
    flags = ""
    if ((getline flags) <= 0) {
        flags = ""
    }
    if (flags !~ /ALLOC/) {
        next                      # debug, comment and note sections
    }
    if (size < 0 || vma < 0 || lma < 0) {
        bad("cannot read the numbers of section " name)
        next
    }
    if (!(name in expect)) {
        bad("section " name " is not in the placement table (link.ld)")
        next
    }

    reg = expect[name]
    printf "  %-16s %-10s VMA %08x  LMA %08x  size %08x\n", name, reg, vma, lma, size
    present[name] = 1

    nsec++
    sname[nsec] = name
    svma[nsec]  = vma
    ssz[nsec]   = size
    slma[nsec]  = lma
    sld[nsec]   = (flags ~ /LOAD/) ? 1 : 0
    printf "%s %.0f %.0f %.0f\n", name, vma, size, lma > OUT

    if (name == ".tcas_forbidden" && size != 0) {
        bad("constructors or destructors found: " name " has size " size)
    }
    if (size > 0) {
        if (!inside(vma, size, reg)) {
            bad(name " lies outside region " reg)
        }
        if (reg ~ /^(CODE_CORE|CODE_DRV|RODATA)$/ && flags !~ /READONLY/) {
            bad(name " is writable but placed in read-only region " reg)
        }
        if (reg ~ /^(DATA_CORE|DATA_DRV)$/ && flags ~ /CODE/) {
            bad(name " holds code but is placed in data region " reg)
        }
        if ((name in loadreg) && flags ~ /LOAD/) {
            if (!inside(lma, size, loadreg[name])) {
                bad("the load image of " name " lies outside " loadreg[name])
            }
        }
    }
}

END {
    close(OUT)

    # every section that startup.c and link.ld count on is in the image
    nreq = split(".vectors .core_text .drv_text .core_rodata .stack_core .stack_drv .core_data .core_bss .drv_data .drv_bss", req, " ")
    for (i = 1; i <= nreq; i++) {
        if (!(req[i] in present)) {
            bad("expected section " req[i] " is missing from the image")
        }
    }

    # the reset vector is the first address of CODE_CORE, 32-byte aligned
    for (i = 1; i <= nsec; i++) {
        if (sname[i] == ".vectors") {
            if (svma[i] != rbase["CODE_CORE"]) {
                bad(".vectors is not at the first address of CODE_CORE")
            }
            if ((svma[i] % 32) != 0) {
                bad(".vectors is not 32-byte aligned")
            }
        }
        # each stack is the first item of its region (the free guard)
        if (sname[i] == ".stack_core" && svma[i] != rbase["DATA_CORE"]) {
            bad(".stack_core is not at the first address of DATA_CORE")
        }
        if (sname[i] == ".stack_drv" && svma[i] != rbase["DATA_DRV"]) {
            bad(".stack_drv is not at the first address of DATA_DRV")
        }
    }

    # no two sections overlap, in memory or in the load images
    for (i = 1; i <= nsec; i++) {
        for (j = i + 1; j <= nsec; j++) {
            if (ssz[i] > 0 && ssz[j] > 0) {
                if (svma[i] < svma[j] + ssz[j] && svma[j] < svma[i] + ssz[i]) {
                    bad("sections " sname[i] " and " sname[j] " overlap in memory")
                }
                if (sld[i] && sld[j] && slma[i] < slma[j] + ssz[j] && slma[j] < slma[i] + ssz[i]) {
                    bad("sections " sname[i] " and " sname[j] " overlap in the load image")
                }
            }
        }
    }

    exit (fails > 0) ? 1 : 0
}
EOF

cat > "$WORK/symbols.awk" <<'EOF'
BEGIN {
    load_regions(REG)

    # the sections as the first stage saw them
    while ((getline line < SEC) > 0) {
        split(line, f, " ")
        svma[f[1]] = f[2] + 0
        ssz[f[1]]  = f[3] + 0
        slma[f[1]] = f[4] + 0
    }
    close(SEC)

    nwant = split("stack_core_top stack_drv_top core_data_load core_data_start core_data_end core_bss_start core_bss_end drv_data_load drv_data_start drv_data_end drv_bss_start drv_bss_end", want, " ")
}

# a symbol of the linker contract: "address type name"
NF >= 3 && $3 ~ /^tcas_ld_/ {
    name = $3
    sub(/^tcas_ld_/, "", name)
    value = hex($1)
    if (value < 0) {
        bad("cannot read the address of tcas_ld_" name)
    } else {
        sym[name] = value
    }
}

END {
    missing = 0
    for (i = 1; i <= nwant; i++) {
        if (want[i] in sym) {
            printf "  tcas_ld_%-16s %08x\n", want[i], sym[want[i]]
        } else {
            bad("symbol tcas_ld_" want[i] " is missing from the image")
            missing = 1
        }
    }
    if (missing) {
        exit 1
    }

    # alignment: the stack tops 8 bytes, every other symbol one word
    if ((sym["stack_core_top"] % 8) != 0) { bad("tcas_ld_stack_core_top is not 8-byte aligned") }
    if ((sym["stack_drv_top"] % 8) != 0)  { bad("tcas_ld_stack_drv_top is not 8-byte aligned") }
    for (i = 3; i <= nwant; i++) {
        if ((sym[want[i]] % 4) != 0) {
            bad("tcas_ld_" want[i] " is not word aligned")
        }
    }

    # each stack top is the end of its section and lies in its region
    if (sym["stack_core_top"] != svma[".stack_core"] + ssz[".stack_core"]) {
        bad("tcas_ld_stack_core_top is not the end of .stack_core")
    }
    if (sym["stack_drv_top"] != svma[".stack_drv"] + ssz[".stack_drv"]) {
        bad("tcas_ld_stack_drv_top is not the end of .stack_drv")
    }
    if (sym["stack_core_top"] - 1 > rlimit["DATA_CORE"] || sym["stack_core_top"] <= rbase["DATA_CORE"]) {
        bad("the core stack top is outside DATA_CORE")
    }
    if (sym["stack_drv_top"] - 1 > rlimit["DATA_DRV"] || sym["stack_drv_top"] <= rbase["DATA_DRV"]) {
        bad("the driver stack top is outside DATA_DRV")
    }

    # the ranges that tcas_boot copies and clears agree with the sections
    chk("core_data", ".core_data", "DATA_CORE")
    chk("drv_data",  ".drv_data",  "DATA_DRV")
    chkbss("core_bss", ".core_bss", "DATA_CORE")
    chkbss("drv_bss",  ".drv_bss",  "DATA_DRV")

    # the two load images do not overlap each other
    cl = sym["core_data_load"]; cn = sym["core_data_end"] - sym["core_data_start"]
    dl = sym["drv_data_load"];  dn = sym["drv_data_end"]  - sym["drv_data_start"]
    if (cn > 0 && dn > 0 && cl < dl + dn && dl < cl + cn) {
        bad("the load images of .core_data and .drv_data overlap")
    }

    exit (fails > 0) ? 1 : 0
}

# a data range: start, end and load address agree with the section
function chk(prefix, sec, reg,    s, e, l, n) {
    s = sym[prefix "_start"]
    e = sym[prefix "_end"]
    l = sym[prefix "_load"]
    n = e - s
    if (e < s) { bad("tcas_ld_" prefix "_end is below its start"); return }
    if (s != svma[sec])       { bad("tcas_ld_" prefix "_start is not the start of " sec) }
    if (e != svma[sec] + ssz[sec]) { bad("tcas_ld_" prefix "_end is not the end of " sec) }
    if (l != slma[sec])       { bad("tcas_ld_" prefix "_load is not the load address of " sec) }
    if (n > 0) {
        if (!inside(s, n, reg))     { bad(prefix " lies outside " reg) }
        if (!inside(l, n, "RODATA")) { bad("the load image of " prefix " lies outside RODATA") }
    }
}

# a zeroed range: start and end agree with the section
function chkbss(prefix, sec, reg,    s, e, n) {
    s = sym[prefix "_start"]
    e = sym[prefix "_end"]
    n = e - s
    if (e < s) { bad("tcas_ld_" prefix "_end is below its start"); return }
    if (s != svma[sec])            { bad("tcas_ld_" prefix "_start is not the start of " sec) }
    if (e != svma[sec] + ssz[sec]) { bad("tcas_ld_" prefix "_end is not the end of " sec) }
    if (n > 0 && !inside(s, n, reg)) { bad(prefix " lies outside " reg) }
}
EOF

rc=0

# ---- 2 the regions ---------------------------------------------------------

echo "check_map: image  $ELF"
echo "check_map: map    $MEMMAP"

awk -f "$WORK/lib.awk" -f "$WORK/regions.awk" "$MEMMAP" > "$WORK/regions"
[ -s "$WORK/regions" ] || stop "no regions found in $MEMMAP"

for r in CODE_CORE CODE_DRV RODATA DATA_CORE DATA_DRV DEV_IO DEV_SUP; do
    grep -q "^$r " "$WORK/regions" || stop "region $r is missing in $MEMMAP"
done

echo "regions (from the header):"
awk '{ printf "  %-10s %08x .. %08x\n", $1, $2, $3 }' "$WORK/regions"

# ---- 3 the sections --------------------------------------------------------

"$OBJDUMP" -h "$ELF" > "$WORK/objdump.txt" 2> "$WORK/objdump.err" \
    || stop "$OBJDUMP failed on $ELF: $(cat "$WORK/objdump.err")"

echo "sections (from the image):"
awk -v REG="$WORK/regions" -v OUT="$WORK/sections" \
    -f "$WORK/lib.awk" -f "$WORK/sections.awk" "$WORK/objdump.txt" || rc=1

[ -f "$WORK/sections" ] || : > "$WORK/sections"

# ---- 4 the symbols ---------------------------------------------------------

"$NM" "$ELF" > "$WORK/nm.txt" 2> "$WORK/nm.err" \
    || stop "$NM failed on $ELF: $(cat "$WORK/nm.err")"

echo "symbols (from the image):"
awk -v REG="$WORK/regions" -v SEC="$WORK/sections" \
    -f "$WORK/lib.awk" -f "$WORK/symbols.awk" "$WORK/nm.txt" || rc=1

if [ "$rc" -eq 0 ]; then
    echo "check_map: OK"
else
    echo "check_map: FAIL"
fi

exit "$rc"