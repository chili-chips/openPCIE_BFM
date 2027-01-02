# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# qa-kit lint engine: the phases of run-lint.sh, one copy for every repo.
# A repo's run-lint.sh is its configuration: it sets the variables and hooks
# below, sources this file, and calls lint_main "$@".
#
# Phases, run in this order:
#   tags       every /*LINT:OK*/ sits on an output port, every unique and
#              priority case of our RTL has a default, and our RTL has no
#              `timescale, timeunit or timeprecision (no tool needed)
#   verilator  Verilator --lint-only -Wall
#   yosys      Yosys check on the read_slang netlist: combinational loops,
#              conflicting drivers, used-but-undriven wires, latches
#   reset      run-lint-reset.py: a control flop or flag with no reset
#   init       run-lint-init.py: an initial value on a port or a signal
#   ram        memory_libmap of each family in RAM_FAMILIES and
#              run-lint-ram.py: read-first/transparency logic in fabric, LUT
#              RAM vs block RAM by depth
#   iob        run-lint-iob.py on each chip top (CHIP_TOPS): every data pin
#              reaches its flop directly, so the flop can sit in the I/O tile
#   strobe     run-lint-strobe.py: ticks, strobes and clock enables are a
#              flop's output, not logic
#   checkrtl   the checkrtl Yosys plugin: CDC, RDC, reset synchronizers,
#              clock gating, unreset control (xctrl), constraints (sdc)
#   slang      slang -Wextra: the chip view through read_slang, the
#              simulation view through standalone slang
#   verible    Verible style rules (run-lint.verible) on own_rtl
# Kit modules (LINT_MODULES), each adds phases:
#   vivado     cdc, check-timing, methodology (phase-vivado.sh)
# Repo phases (LINT_EXTRA_PHASES): functions run_<name> of the repo's
# run-lint.sh, run after the kit's phases (e.g. a bench build, GHDL).
#
# usage:  bash run-lint.sh [phase ...]    default: all phases
#         VIEW=sim bash run-lint.sh        the simulation view (LINT_VIEWS)
#         LINT_TOPS="top[@P=V,...] ..." bash run-lint.sh
#
# Configuration (set by the repo's run-lint.sh before lint_main):
#   REPO, HERE          the repository and the directory of run-lint.sh
#   LINT_TOPS           the tops: "module", "module@NAME=VALUE,..." and an
#                       optional "label:" first (its file list)
#   top_rtl <rtl> <label or top>   the files of a top, in compile order
#   own_rtl <rtl>       our own RTL (verible phase, case/timescale rules)
#   LINT_RTL            the source directory given to top_rtl/own_rtl,
#                       relative to the work directory (default 2.rtl)
#   LINT_PATH_RE        regex of the top source folders, to print findings
#                       relative to the work directory (default: LINT_RTL)
#   lint_copy           copies the sources into the work directory (cwd:
#                       $W); default: $REPO/$LINT_RTL
#   LINT_VIEWS          the views VIEW may take (default "chip sim")
#   LINT_DEFINES_<view> macros of a view, "NAME" or "NAME=VALUE" (default
#                       chip: SYNTHESIS; sim: none). Chip-only phases (the
#                       netlist ones) are not applicable in another view
#   LINT_CHIP_VIEWS     the views that are chip views (default "chip")
#   INC_DIRS            include directories (default: LINT_RTL)
#   CHIP_TOPS           the tops with FPGA pins (iob phase)
#   GOWIN_TOPS          top modules that are Gowin designs (ram: Gowin only)
#   RAM_FAMILIES        xilinx gowin gatemate efinix (ram phase; efinix: Yosys
#                       knows Trion only, so the inference check)
#   XILINX_PRIMS, GOWIN_PRIMS, GOWIN_FAMILY   vendor primitive stubs
#   lint_bb_extra       appends more stubs to bb.tmp (optional hook)
#   LINT_THIRD_PARTY    regex of third-party paths the tags rules skip
#   LINT_PORTS_ONLY     files read only for port directions (tags phase)
#   LINT_VLT            extra lines of Verilator's waiver config
#   LINT_VL_ARGS        extra Verilator arguments
#   LINT_SLANG_ARGS     extra read_slang/slang arguments, every top
#   sl_compat <top>     extra read_slang/slang arguments of one top
#   lint_iob_args <top> extra run-lint-iob.py arguments (e.g. --peri)
#   lint_checkrtl_min_clocks <top>  clock domains a top must have (default
#                       LINT_CHECKRTL_MIN_CLOCKS, 1)
#   LINT_CHECKRTL_DATA  checkrtl -data patterns: registers of third-party RTL
#                       (no (* checkrtl_data *) there) that are data, not control
#   LINT_CHECKRTL_ARGS  more checkrtl arguments, both passes (e.g. -clock-buffers
#                       <list>: only these black boxes pass a clock on)
#   lint_tags_files     more files the tags phase checks like the design's (cwd:
#                       the work directory; e.g. library files no top reads)
#   LINT_CHECKRTL_MODELS  plain-RTL models of black boxes (default
#                       $HERE/checkrtl_models when it exists)
#   top_sdc, top_sdc_cat <repo> <top>  timing constraints (rule sdc; optional)
#   LINT_STROBE_TOKENS  name tokens of the strobe phase (run-lint-strobe.py)
#   lint_hook_<phase>   more checks of a phase: tags appends lines to tags.log,
#                       verilator to verilator.out (e.g. a second waiver list),
#                       the netlist phases (reset, init, ram,
#                       iob, strobe, checkrtl): appends lines to <phase>.out
#                       and returns non-zero on failure
#   LINT_MODULES, LINT_EXTRA_PHASES   see above
#   LINT_WAIVERS_FROM_<phase>  a repo phase that also takes the waivers of a
#                       kit phase (e.g. a second Verilator run: verilator)
#                       (a - in the phase name becomes _)
#   LINT_VERIBLE_RULES  Verible rules (default $HERE/run-lint.verible)
#
# A phase whose tool is not found is skipped, and a skipped phase fails the
# run; only LINT_ALLOW_SKIP=1, outside CI, accepts it. A phase that does not
# apply to the view or tops is "not applicable" and does not fail. Tools:
# VERILATOR, YOSYS (+ YOSYS_ARGS), YOSYS_CONFIG, SLANG, PYTHON, VERIBLE,
# CHECKRTL (the plugin .so; default checkrtl in Yosys' plugins directory).
#
# Sources are copied into a work directory (LINT_WORK, default mktemp -d);
# <phase>.log is the tool output, <phase>.findings the findings left after
# the waivers. A mktemp directory is removed when the run passes, kept when
# it fails; a LINT_WORK one is always kept.
#
# Waivers, each one reviewed:
#   - inline, on an unused output of an instance:  .PIN (/*LINT:OK*/)
#   - run-lint-waivers.txt (or LINT_WAIVERS=<file>): "<phase> <regex>" lines
# Exit status is non-zero when any phase has unwaived findings, its tool
# exits abnormally, or it stops before the step it reports on.

# Lists (files, tools' arguments) are split into words on purpose.
# shellcheck disable=SC2046
KIT_LINT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
KIT_VERSION=$(cat "$KIT_LINT/../VERSION" 2>/dev/null || echo unknown)

# ---- defaults of the configuration ------------------------------------------
# applied by lint_main, after the repo has set its values
lint_defaults() {
  : "${LINT_RTL:=2.rtl}"
  : "${LINT_VIEWS:=chip sim}"
  : "${LINT_CHIP_VIEWS:=chip}"
  : "${LINT_THIRD_PARTY:=csr_build/}"
  : "${LINT_PORTS_ONLY:=}"
  : "${LINT_VLT:=}"
  : "${LINT_VL_ARGS:=}"
  : "${LINT_SLANG_ARGS:=}"
  : "${LINT_MODULES:=}"
  : "${LINT_EXTRA_PHASES:=}"
  : "${LINT_CHECKRTL_MIN_CLOCKS:=1}"
  : "${LINT_CHECKRTL_DATA:=}"
  : "${LINT_CHECKRTL_ARGS:=}"
  : "${CHIP_TOPS:=}"
  : "${GOWIN_TOPS:=}"
  : "${RAM_FAMILIES:=xilinx gowin gatemate}"
  : "${XILINX_PRIMS:=}"
  : "${GOWIN_PRIMS:=}"
  : "${GOWIN_FAMILY:=gw2a}"
  [ -n "${LINT_DEFINES_chip+set}" ] || LINT_DEFINES_chip=SYNTHESIS
  [ -n "${LINT_DEFINES_sim+set}" ] || LINT_DEFINES_sim=""

}

lint_copy() { rm -rf "${W:?}/$LINT_RTL" && mkdir -p "$W/$(dirname "$LINT_RTL")" && cp -r "$REPO/$LINT_RTL" "$W/$(dirname "$LINT_RTL")/"; }
sl_compat() { :; }
lint_iob_args() { :; }
lint_checkrtl_min_clocks() { echo "$LINT_CHECKRTL_MIN_CLOCKS"; }
lint_tags_files() { :; }

# ---- helpers ------------------------------------------------------------------
# A top is "module" or "module@NAME=VALUE,NAME=VALUE", with an optional
# "label:" first (its file list, when several tops share a module name)
t_lab() { echo "${1%%@*}"; }
t_mod() { local m=${1%%@*}; echo "${m##*:}"; }
t_par() { [[ $1 == *@* ]] && echo "${1#*@}" | tr ',' ' '; }
t_tag() { echo "$1" | tr -c 'A-Za-z0-9_\n' '_'; }
vl_par() { local p; for p in $(t_par "$1"); do echo -n "-G$p "; done; }
sl_par() { local p; for p in $(t_par "$1"); do echo -n "-G $p "; done; }
top_sv() { local l; l=$(t_lab "$1"); top_rtl "$LINT_RTL" "${l%%:*}" | tr '\n' ' '; }
have() { command -v "$1" >/dev/null 2>&1; }
skip() { RESULT[$1]="skipped ($2)"; echo "-- $1: skipped, $2"; }
na() { RESULT[$1]="not applicable ($2)"; echo "-- $1: not applicable, $2"; }
chip_view() { [[ " $LINT_CHIP_VIEWS " == *" $VIEW "* ]]; }
# the sed that makes a finding's path relative to the work directory
rel_paths() { sed -E "s#^(\.\./)+[^ ]*/(${LINT_PATH_RE:-${LINT_RTL//./\\.}})/#\2/#"; }

# A tool that fails, or stops before the step its findings come from, fails its
# phase: "0 finding(s)" must not stand for "not checked"
failed() {  # $1 phase, $2 reason, $3 its log (default $W/<phase>.log)
  RESULT[$1]="FAILED ($2), see ${3:-$W/$1.log}"
  echo "-- $1: FAILED, $2"
}

# waiver regexes of one phase: the lines "<phase> <regex>" of the waivers file;
# a regex that never matches keeps grep -v -f from dropping every line when
# the phase has no waiver. A "<phase>" line with no regex is an error.
waivers() {
  echo '^$'
  [ -f "$WAIVERS" ] || return 0
  awk -v ph="$1" '{ sub(/\r$/, "") }
       $1 == ph { if (NF < 2) { print "waiver line " FNR " has no regex" > "/dev/stderr"; bad = 1; next }
                  sub(/^[ \t]*[^ \t]+[ \t]+/, ""); print }
       END { exit bad }' "$WAIVERS"
}

found() {  # $1 phase; one finding per line on stdin (not a pipe: RESULT must stay
           # in this shell); $2 optional file of hard findings (no waiver may remove)
  local phase=$1 hard=${2:-} err="" grc t i w n
  if ! awk '!seen[$0]++' > "$phase.all"; then  # dedup across tops
    failed "$phase" "cannot write $phase.all"; return 1
  fi
  # drop findings about a pin waived inline: file:line plus the 'PIN' the tools
  # quote (Windows tools print \ in paths)
  if ! awk 'NR == FNR { ok[$0] = 1; next }
       { l = $0; gsub(/\\/, "/", l)
         if (match(l, /[A-Za-z0-9_.\/&-]+\.s?v:[0-9]+/)) {
           k = substr(l, RSTART, RLENGTH)
           if (match(l, /\047[A-Za-z_][A-Za-z0-9_]*\047/) && (k ":" substr(l, RSTART + 1, RLENGTH - 2)) in ok) next
         }
         print }' lint_ok.txt "$phase.all" > "$phase.inline"; then
    failed "$phase" "cannot write $phase.inline"; return 1
  fi
  if ! waivers "$phase" > "$phase.waivers"; then err="$err waivers-file"; fi
  local from="LINT_WAIVERS_FROM_${phase//[^A-Za-z0-9_]/_}"  # ghdl-verilator: ..._ghdl_verilator
  if [ -n "${!from:-}" ] && ! waivers "${!from}" >> "$phase.waivers"; then err="$err waivers-file"; fi
  grep -E -v -f "$phase.waivers" "$phase.inline" > "$phase.findings"
  grc=$?
  [ $grc -le 1 ] || err="$err waiver-regex"
  if ! t=$(wc -l < "$phase.all"); then failed "$phase" "cannot read $phase.all"; return 1; fi
  if ! i=$(wc -l < "$phase.inline"); then failed "$phase" "cannot read $phase.inline"; return 1; fi
  if ! w=$(wc -l < "$phase.findings"); then failed "$phase" "cannot write $phase.findings"; return 1; fi
  # hard findings are added after the filters, so no waiver line can remove them
  if [ -n "$hard" ] && [ -s "$hard" ]; then
    if ! sed "s|^|$phase: |" "$hard" >> "$phase.findings"; then
      failed "$phase" "cannot read $hard"; return 1
    fi
  fi
  if [ -n "$err" ]; then
    if ! echo "$phase: filter step failed:$err (a bad regex in $WAIVERS?)" >> "$phase.findings"; then
      failed "$phase" "cannot write $phase.findings"; return 1
    fi
    RESULT[$phase]="FAILED (filter:$err), see $W/$phase.findings"
    echo "-- $phase: FAILED, filter:$err"
    return 1
  fi
  if ! n=$(wc -l < "$phase.findings"); then failed "$phase" "cannot read $phase.findings"; return 1; fi
  RESULT[$phase]="$n finding(s), $((t - w)) waived ($((t - i)) inline)"
  [ "$n" -eq 0 ] || RESULT[$phase]+=", see $W/$phase.findings"
  echo "-- $phase: $n finding(s), $((t - w)) waived ($((t - i)) inline)"
}

# after found: a tool that exits non-zero must show why. By default the
# findings left after the waivers must hold an error; "any" (Verible, which
# exits 1 on any rule violation): something must have been reported
exit_check() {  # $1 phase, $2 exit status, $3 "any" (optional)
  [ "$2" -eq 0 ] && return 0
  if [ "${3:-}" = any ]; then
    [ -s "$1.all" ] || failed "$1" "exit $2, nothing reported"
  elif ! grep -q -E '^%Error|^error:|: ?error:' "$1.findings"; then
    failed "$1" "exit $2, no unwaived error reported"
  fi
}

# Vendor primitive stubs as black boxes, for every tool: Xilinx (XILINX_PRIMS),
# Gowin (GOWIN_PRIMS) and the repo's own (lint_bb_extra). A stub that cannot be
# made fails the phase; it never skips it
bb() {
  [ -s bb.sv ] && return 0
  have "$YOSYS_CONFIG" || return 1
  local d
  d=$("$YOSYS_CONFIG" --datdir) || return 1
  : > bb.tmp
  if [ -n "${XILINX_PRIMS// /}" ]; then
    "$PYTHON" "$KIT_LINT/gen_xilinx_bb.py" "$d/xilinx" bb.x.tmp $XILINX_PRIMS >/dev/null &&
      cat bb.x.tmp >> bb.tmp || return 1
  fi
  if [ -n "${GOWIN_PRIMS// /}" ]; then
    "$PYTHON" "$KIT_LINT/gen_gowin_bb.py" "$d/gowin" "$GOWIN_FAMILY" bb.g.tmp $GOWIN_PRIMS >/dev/null &&
      cat bb.g.tmp >> bb.tmp || return 1
  fi
  if declare -F lint_bb_extra >/dev/null; then
    lint_bb_extra "$d" >> bb.tmp || return 1
  fi
  rm -f bb.x.tmp bb.g.tmp
  mv bb.tmp bb.sv
}

# read_slang of one top: its module, parameters and files
slang_read() {  # $1 top
  echo "read_slang --allow-toplevel-iface-ports $SL_DEFS $LINT_SLANG_ARGS $(sl_compat "$1") $(sl_par "$1") \
        --top $(t_mod "$1") $SL_INC bb.sv $(top_sv "$1")"
}

# the netlist of one top after opt_dff (reset, iob, strobe share it)
opt_netlist() {  # $1 top, $2 log
  local g; g=$(t_tag "$1")
  "$YOSYS" $YOSYS_ARGS -q -l "$2" -p "$(slang_read "$1"); hierarchy -check -top $(t_mod "$1"); \
      proc; flatten; opt_expr; opt_clean; opt_dff; opt_clean; write_json reset.$g.json" >/dev/null 2>&1
}

# a repo's extra netlists of a phase (lint_hook_<phase>), appending to <phase>.out
phase_hook() {  # $1 phase
  declare -F "lint_hook_$1" >/dev/null || return 0
  "lint_hook_$1" || { failed "$1" "lint_hook_$1 failed"; return 1; }
}

# ---- phases ------------------------------------------------------------------
# /*LINT:OK*/ on anything but an output port; the port directions come from the
# module headers of the design, the stubs and LINT_PORTS_ONLY. Our RTL rules:
# every unique/priority case has a default; no `timescale/timeunit/timeprecision
run_tags() {
  bb || { failed tags "no vendor stubs (yosys-config)"; return; }
  CASE_RTL="$OWN" THIRD_PARTY="$LINT_THIRD_PARTY" "$PYTHON" - $LINT_PORTS_ONLY -- bb.sv $ALL $(lint_tags_files) > tags.log <<'EOF'
import os, re, sys
ports_only = sys.argv[1:sys.argv.index('--')]
files = list(dict.fromkeys(sys.argv[sys.argv.index('--') + 1:]))
text = {f: open(f, errors='replace').read() for f in ports_only + files}
types = {'logic', 'wire', 'reg', 'signed', 'unsigned', 'var', 'bit', 'integer', 'tri'}
dirs = {}
for t in text.values():
    t = re.sub(r'//[^\n]*|/\*.*?\*/', '', t, flags=re.S)
    for m in re.finditer(r'\bmodule\s+(\w+)(.*?)\bendmodule', t, flags=re.S):
        d = dirs.setdefault(m.group(1), {})
        # ranges first: they can hold ( ), e.g. [$clog2(DEPTH):0]
        for p in re.finditer(r'\b(input|output|inout)\b(.*?)(?=\b(?:input|output|inout)\b|[;()]|$)',
                             re.sub(r'\[[^\]]*\]', ' ', m.group(2)), flags=re.S):
            for part in p.group(2).split(','):
                w = [x for x in re.findall(r'[A-Za-z_]\w*', part) if x not in types]
                if w:
                    d.setdefault(w[-1], p.group(1))
tag  = re.compile(r'\.(\w+)\s*\(\s*/\*LINT:OK\*/\s*\)')
inst = re.compile(r'\s*([A-Za-z_]\w*)\s*(#|\s\w+\s*\()')
kw   = {'if', 'else', 'for', 'begin', 'end', 'case', 'assign', 'module', 'always', 'always_ff',
        'always_comb', 'initial', 'function', 'task', 'return', 'generate', 'unique', 'priority'}
for f in files:
    lines = text[f].split('\n')
    for n, line in enumerate(lines, 1):
        for m in tag.finditer(line):
            typ = next((t.group(1) for i in range(n - 1, -1, -1)
                        for t in [inst.match(lines[i])] if t and t.group(1) not in kw), None)
            d = dirs.get(typ, {}).get(m.group(1))
            if d != 'output':
                print(f'{f}:{n}: LINT:OK on {d or "unknown"} port {typ}.{m.group(1)}')
# every unique and priority case has a default, also a full one; unique0 has
# none (CASE_RTL: our own RTL, also the files no top reads)
third_party = re.compile(os.environ.get('THIRD_PARTY') or r'(?!)')
tok = re.compile(r'\b(?:(unique0|unique|priority)\s+)?(case[zx]?|endcase|default)\b|([{}])')
blank = re.compile(r'"(?:\\.|[^"\\\n])*"|//[^\n]*|/\*.*?\*/', re.S)
for f in dict.fromkeys(files + os.environ.get('CASE_RTL', '').split()):
    if f == 'bb.sv' or third_party.search(f):
        continue
    t = blank.sub(lambda m: re.sub(r'[^\n]', ' ', m.group(0)),
                  text.get(f) or open(f, errors='replace').read())
    stack, braces = [], 0  # one [qualifier, line, brace depth, has default] per open case
    for m in tok.finditer(t):
        if m.group(3):
            braces += 1 if m.group(3) == '{' else -1
        elif m.group(2).startswith('case'):
            stack.append([m.group(1), t.count('\n', 0, m.start()) + 1, braces, False])
        elif m.group(2) == 'default':
            if stack and stack[-1][2] == braces:  # a case label, not '{default: ...}
                stack[-1][3] = True
        elif stack:
            q, n, _, has = stack.pop()
            if q in ('unique', 'priority') and not has:
                print(f'{f}:{n}: {q} case without default')
    for q, n, _, _ in stack:
        print(f'{f}:{n}: case without endcase (an `ifdef around case or endcase?)')
    # no `timescale, timeunit or timeprecision, also not under an `ifdef: the
    # simulator command line gives the timescale
    for m in re.finditer(r'`timescale\b|\btime(?:unit|precision)\b', t):
        print(f'{f}:{t.count(chr(10), 0, m.start()) + 1}: {m.group(0)}: no timescale in our RTL')
EOF
  local rc=$?
  [ $rc -eq 0 ] || { failed tags "exit $rc"; return; }
  phase_hook tags || return
  found tags < tags.log
}

run_verilator() {
  have "$VERILATOR" || { skip verilator "$VERILATOR not found"; return; }
  bb || { failed verilator "no vendor stubs (yosys-config)"; return; }
  { echo '`verilator_config'
    echo 'lint_off -file "*bb.sv"'
    [ -z "$LINT_VLT" ] || printf '%s\n' "$LINT_VLT"
  } > waive.vlt
  local t g rc=0
  for t in $TOPS; do
    g=$(t_tag "$t")
    "$VERILATOR" --lint-only -Wall -Wno-fatal --timing --timescale 1ns/1ns $LINT_VL_ARGS \
      --top-module "$(t_mod "$t")" $(vl_par "$t") $VL_DEFS $VL_INC waive.vlt bb.sv $(top_sv "$t") \
      > verilator.$g.log 2>&1 || rc=$?
  done
  for t in $TOPS; do echo "-- top $t"; cat verilator.$(t_tag "$t").log; done > verilator.log
  : > verilator.out
  phase_hook verilator || return
  # a package parameter is unused only when every top that reads the package
  # reports it
  for t in $TOPS; do top_sv "$t" | tr ' ' '\n'; done |
    awk 'NF { n[$0]++ } END { for (f in n) print n[f], f }' > tops_per_file.txt
  found verilator < <(for t in $TOPS; do grep -E '^%(Warning|Error)' verilator.$(t_tag "$t").log; done |
    awk 'NR == FNR { n[$2] = $1; next }
         /^%Warning-UNUSED[A-Z]*: [^ :]*_pkg\.sv:/ {
           f = $2; sub(/:.*/, "", f)
           if (++seen[$0] == n[f]) print
           next
         }
         { print }' tops_per_file.txt -; cat verilator.out)
  exit_check verilator $rc
}

run_yosys() {
  chip_view || { na yosys "chip view only"; return; }
  have "$YOSYS" || { skip yosys "$YOSYS not found"; return; }
  bb || { failed yosys "no vendor stubs"; return; }
  local t g rc
  : > yosys.log
  for t in $TOPS; do
    g=$(t_tag "$t")
    "$YOSYS" $YOSYS_ARGS -q -l yosys.$g.log -p "$(slang_read "$t"); hierarchy -check -top $(t_mod "$t"); \
        proc; check -nolatches -initdrv; select -set lat t:\$dlatch t:\$adlatch t:\$dlatchsr; \
        tee -q -o yosys.$g.lat dump @lat" >/dev/null 2>&1
    rc=$?
    cat yosys.$g.log >> yosys.log
    if [ $rc -ne 0 ] || ! grep -q 'Executing CHECK pass' yosys.$g.log; then
      failed yosys "top $t: exit $rc, CHECK pass not reached"; return
    fi
  done
  # check's warnings; a latch gets its source line from the dump of the latches
  found yosys < <(for t in $TOPS; do
    g=$(t_tag "$t")
    awk 'FILENAME != "-" { if ($1 == "attribute" && $2 == "\\src") src = $3
                           if ($1 == "cell") { s[$(NF - 1) == "#" ? $NF : $3] = src; src = "" }
                           next }
         /Executing CHECK pass/ { c = 1 }
         c && /^Warning:/ { n = $3; sub(/^.*\./, "", n)
                            if ($0 ~ / is a latch / && (n in s)) $0 = $0 " (src " s[n] ")"
                            print }' yosys.$g.lat - < yosys.$g.log
  done)
}

# Every control flop and flag has a reset; data and address flops need none
# (run-lint-reset.py). Also writes the netlists of the init, iob and strobe phases
run_reset() {
  chip_view || { na reset "chip view only"; return; }
  have "$YOSYS" || { skip reset "$YOSYS not found"; return; }
  bb || { failed reset "no vendor stubs"; return; }
  local t g rc
  : > reset.log; : > reset.out
  for t in $TOPS; do
    g=$(t_tag "$t")
    "$YOSYS" $YOSYS_ARGS -q -l reset.$g.log -p "$(slang_read "$t"); hierarchy -check -top $(t_mod "$t"); \
        proc; write_json init.$g.json; flatten; opt_expr; opt_clean; opt_dff; opt_clean; \
        write_json reset.$g.json" >/dev/null 2>&1
    rc=$?
    cat reset.$g.log >> reset.log
    [ $rc -eq 0 ] && [ -s reset.$g.json ] || { failed reset "top $t: exit $rc, no netlist"; return; }
    "$PYTHON" "$KIT_LINT/run-lint-reset.py" reset.$g.json >> reset.out 2>> reset.log
    rc=$?
    [ $rc -eq 0 ] || { failed reset "top $t: netlist check exit $rc"; return; }
  done
  phase_hook reset || return
  found reset < <(rel_paths < reset.out | sort -u)
}

# No initial value on an output port or a signal; a flop starts from its reset
# (run-lint-init.py)
run_init() {
  chip_view || { na init "chip view only"; return; }
  have "$YOSYS" || { skip init "$YOSYS not found"; return; }
  bb || { failed init "no vendor stubs"; return; }
  local t g rc
  : > init.log; : > init.out
  for t in $TOPS; do
    g=$(t_tag "$t")
    if [[ " $PHASES " != *" reset "* ]] || [ ! -s init.$g.json ]; then
      "$YOSYS" $YOSYS_ARGS -q -l init.$g.log -p "$(slang_read "$t"); hierarchy -check -top $(t_mod "$t"); \
          proc; write_json init.$g.json" >/dev/null 2>&1
      rc=$?
      cat init.$g.log >> init.log
      [ $rc -eq 0 ] && [ -s init.$g.json ] || { failed init "top $t: exit $rc, no netlist"; return; }
    fi
    "$PYTHON" "$KIT_LINT/run-lint-init.py" init.$g.json >> init.out 2>> init.log ||
      { failed init "top $t: netlist check failed"; return; }
  done
  phase_hook init || return
  found init < <(rel_paths < init.out | sort -u)
}

# memory_libmap of each family of RAM_FAMILIES, under debug: read-first or
# transparency logic in fabric, and LUT RAM vs block RAM by depth
# (run-lint-ram.py; RAM_LUT_MAX_DEPTH_<FAMILY>)
ram_steps() {  # $1 family, $2 top module, $3 memory dump
  local mems="tee -q -o $3 dump t:\$mem_v2"
  case $1 in
    xilinx)   echo "synth_xilinx -family xc7 -top $2 -run begin:map_memory; $mems; debug synth_xilinx -family xc7 -top $2 -run map_memory:map_ffram" ;;
    gowin)    echo "synth_gowin -family $GOWIN_FAMILY -top $2 -run begin:map_ram; $mems; debug synth_gowin -family $GOWIN_FAMILY -top $2 -run map_ram:map_ffram" ;;
    gatemate) echo "synth_gatemate -top $2 -run begin:map_bram; $mems; debug synth_gatemate -top $2 -run map_bram:map_ffram" ;;
    efinix)   echo "synth_efinix -top $2 -run begin:map_ram; $mems; debug synth_efinix -top $2 -run map_ram:map_ffram" ;;
    *) return 1 ;;
  esac
}

run_ram() {
  chip_view || { na ram "chip view only"; return; }
  have "$YOSYS" || { skip ram "$YOSYS not found"; return; }
  bb || { failed ram "no vendor stubs"; return; }
  local t g f rc steps
  : > ram.log; : > ram.out
  for f in $RAM_FAMILIES; do
    for t in $TOPS; do
      # a Gowin design (GOWIN_TOPS: its I/O primitives) maps to Gowin only
      if [[ " $(echo $GOWIN_TOPS) " == *" $(t_mod "$t") "* ]] && [ "$f" != gowin ]; then continue; fi
      g=$f.$(t_tag "$t")
      steps=$(ram_steps "$f" "$(t_mod "$t")" ram.$g.mem) || { failed ram "unknown family $f (RAM_FAMILIES)"; return; }
      "$YOSYS" $YOSYS_ARGS -q -l ram.$g.log -p "$(slang_read "$t"); hierarchy -check -top $(t_mod "$t"); \
          proc; flatten; write_json ram.$g.json; $steps" >/dev/null 2>&1
      rc=$?
      cat ram.$g.log >> ram.log
      # LUT RAM asked for (ram_style) on a family with none (GateMate)
      if [ $rc -ne 0 ] && grep -q "forced mapping to distributed RAM" ram.$g.log &&
         grep -q "ERROR: no valid mapping found for memory" ram.$g.log; then
        echo "-- ram: $f, top $t: LUT RAM asked for, $f has none: not mapped"
        continue
      fi
      [ $rc -eq 0 ] && [ -s ram.$g.json ] && [ -e ram.$g.mem ] && grep -q 'Executing MEMORY_LIBMAP' ram.$g.log ||
        { failed ram "$f, top $t: exit $rc, memory_libmap not reached"; return; }
      "$PYTHON" "$KIT_LINT/run-lint-ram.py" ram.$g.log ram.$g.json ram.$g.mem > ram.$g.out 2>> ram.log ||
        { failed ram "$f, top $t: log check failed"; return; }
      sed "s/\$/ [$f]/" ram.$g.out >> ram.out
    done
  done
  phase_hook ram || return
  found ram < <(rel_paths < ram.out | sort -u)
}

# every data pin of a chip top reaches its flop directly (run-lint-iob.py)
run_iob() {
  chip_view || { na iob "chip view only"; return; }
  [ -n "${CHIP_TOPS// /}" ] || { na iob "no chip top (CHIP_TOPS)"; return; }
  have "$YOSYS" || { skip iob "$YOSYS not found"; return; }
  bb || { failed iob "no vendor stubs"; return; }
  local t g rc n=0
  : > iob.out; : > iob.log
  for t in $CHIP_TOPS; do
    [[ " $TOPS " == *" $t "* ]] || continue
    n=$((n + 1))
    g=$(t_tag "$t")
    if [[ " $PHASES " != *" reset "* ]] || [ ! -s reset.$g.json ]; then
      opt_netlist "$t" iob.$g.log; rc=$?
      [ $rc -eq 0 ] && [ -s reset.$g.json ] || { failed iob "top $t: exit $rc, no netlist"; return; }
    fi
    "$PYTHON" "$KIT_LINT/run-lint-iob.py" $(lint_iob_args "$t") reset.$g.json >> iob.out 2>> iob.log ||
      { failed iob "top $t: netlist check failed"; return; }
  done
  [ $n -gt 0 ] || { na iob "no chip top (CHIP_TOPS) among the tops"; return; }
  phase_hook iob || return
  found iob < <(rel_paths < iob.out | sort -u)
}

# ticks, strobes and clock enables come straight from a flop (run-lint-strobe.py)
run_strobe() {
  chip_view || { na strobe "chip view only"; return; }
  have "$YOSYS" || { skip strobe "$YOSYS not found"; return; }
  bb || { failed strobe "no vendor stubs"; return; }
  local t g rc
  : > strobe.log; : > strobe.out
  for t in $TOPS; do
    g=$(t_tag "$t")
    if [[ " $PHASES " != *" reset "* ]] || [ ! -s reset.$g.json ]; then
      opt_netlist "$t" strobe.$g.log; rc=$?
      cat strobe.$g.log >> strobe.log
      [ $rc -eq 0 ] && [ -s reset.$g.json ] || { failed strobe "top $t: exit $rc, no netlist"; return; }
    fi
    STROBE_TOKENS="${LINT_STROBE_TOKENS:-}" "$PYTHON" "$KIT_LINT/run-lint-strobe.py" reset.$g.json \
      >> strobe.out 2>> strobe.log || { failed strobe "top $t: netlist check failed"; return; }
  done
  phase_hook strobe || return
  found strobe < <(rel_paths < strobe.out | sort -u)
}

# CDC, reset and clock checks with the checkrtl plugin, on the netlist of each
# top after opt_dff. checkrtl_models (when the repo has them) puts plain RTL in
# place of black boxes; -cdc-attr none: ASYNC_REG does not excuse a crossing;
# -sdc: the top's constraints (top_sdc), rule sdc; then rstglitch -all. Rules:
# clocks and resets, sdc, xctrl (kinds unreset_self, unreset_control; a data
# register carries (* checkrtl_data *)). Not rstmix (opt_dff makes a sync
# reset pin of any constant select)
CHECKRTL_RULES="cdc cdcbus cdcdup reconv rdc rstsync rstglitch rstclk clkdata clkgate clkedge looppath xctrl"
run_checkrtl() {
  chip_view || { na checkrtl "chip view only"; return; }
  have "$YOSYS" || { skip checkrtl "$YOSYS not found"; return; }
  bb || { failed checkrtl "no vendor stubs"; return; }
  if ! "$YOSYS" -m "$CHECKRTL" -p 'help checkrtl' > checkrtl.log 2>&1 ||
     ! grep -q '^ *checkrtl \[' checkrtl.log; then
    if [ -z "$CHECKRTL_SET" ] && grep -q 'checkrtl\.so: cannot open shared object file' checkrtl.log; then
      skip checkrtl "no checkrtl plugin in $YOSYS (set CHECKRTL=<checkrtl.so>)"
    else
      failed checkrtl "plugin $CHECKRTL does not load"
    fi
    return
  fi
  grep -q '^ *-data <pattern>' checkrtl.log ||
    { failed checkrtl "checkrtl plugin too old, need 17fbba4a or newer (no -data)"; return; }
  local t g rc sdc files models="" mdir=${LINT_CHECKRTL_MODELS:-$HERE/checkrtl_models}
  if [ -z "${NO_CHECKRTL_MODELS:-}" ] && [ -d "$mdir" ]; then
    if ! "$YOSYS" -m "$CHECKRTL" -p 'help checkrtl_models' > checkrtl.log 2>&1 ||
       ! grep -q '^ *checkrtl_models \[' checkrtl.log; then
      failed checkrtl "checkrtl plugin too old, need 8ce297e2 or newer (no checkrtl_models pass)"
      return
    fi
    models="checkrtl_models -dir $mdir"
    [ -f "$mdir/one-clock.txt" ] && models="$models -one-clock-file $mdir/one-clock.txt"
    models="$models;"
  fi
  : > checkrtl.log; : > checkrtl.out
  for t in $TOPS; do
    g=$(t_tag "$t")
    sdc=""
    if declare -F top_sdc >/dev/null; then
      files=$(top_sdc "$REPO" "$t") || { failed checkrtl "top $t: no constraints file (top_sdc)"; return; }
      if [ -n "$files" ]; then
        top_sdc_cat "$REPO" "$t" | sed -E 's#_s[0-9]+/#/#g' > checkrtl.$g.sdc ||
          { failed checkrtl "top $t: cannot read $files"; return; }
        sdc="-rule sdc -sdc checkrtl.$g.sdc"
      fi
    fi
    env -u CHECKRTL_MODELS_PATH \
    "$YOSYS" $YOSYS_ARGS -m "$CHECKRTL" -q -l checkrtl.$g.log -p "$(slang_read "$t"); $models \
        hierarchy -check -top $(t_mod "$t"); \
        proc; flatten; opt_expr; opt_clean; opt_dff; opt_clean; write_json checkrtl.$g.net.json; \
        checkrtl $(printf -- '-rule %s ' $CHECKRTL_RULES) $(set -f; for p in $LINT_CHECKRTL_DATA; do printf -- '-data %s ' "$p"; done) \
        $sdc -cdc-attr none $LINT_CHECKRTL_ARGS \
        -max-violations 0 -json checkrtl.$g.json; \
        checkrtl -rule rstglitch -all -cdc-attr none $LINT_CHECKRTL_ARGS \
        -max-violations 0 -json checkrtl.$g.rstglitch.json" >/dev/null 2>&1
    rc=$?
    cat checkrtl.$g.log >> checkrtl.log
    [ $rc -eq 0 ] && [ "$(grep -c '^==== end of checkrtl report' checkrtl.$g.log)" -eq 2 ] &&
      [ -s checkrtl.$g.json ] && [ -s checkrtl.$g.rstglitch.json ] ||
      { failed checkrtl "top $t: exit $rc, no report"; return; }
    "$PYTHON" "$KIT_LINT/run-lint-checkrtl.py" --min-clocks "$(lint_checkrtl_min_clocks "$t")" \
      checkrtl.$g.json checkrtl.$g.net.json checkrtl.$g.rstglitch.json >> checkrtl.out 2>> checkrtl.log ||
      { failed checkrtl "top $t: report check failed"; return; }
  done
  phase_hook checkrtl || return
  found checkrtl < <(rel_paths < checkrtl.out | sed -E -e "s#^(${LINT_PATH_RE:-${LINT_RTL//./\\.}})/\.\./##" \
    -e 's#^[^ :]*/(checkrtl_models/)#\1#' | sort -u)
}

# The chip view through read_slang (the synthesis front end); the simulation
# view through standalone slang, a full IEEE compiler
run_slang() {
  bb || { failed slang "no vendor stubs"; return; }
  local t g rc=0
  if ! chip_view; then
    have "$SLANG" || { skip slang "$SLANG not found (standalone slang, OSS CAD Suite)"; return; }
    for t in $TOPS; do
      "$SLANG" -q --timescale 1ns/1ns --allow-toplevel-iface-ports $SL_DEFS $LINT_SLANG_ARGS $(sl_compat "$t") \
        $(sl_par "$t") --top "$(t_mod "$t")" $SL_INC -Wextra \
        bb.sv $(top_sv "$t") > slang.$(t_tag "$t").log 2>&1 || rc=$?
    done
  else
    have "$YOSYS" || { skip slang "$YOSYS not found"; return; }
    for t in $TOPS; do
      "$YOSYS" $YOSYS_ARGS -q -l slang.$(t_tag "$t").log -p "$(slang_read "$t") -Wextra" >/dev/null 2>&1 || rc=$?
    done
  fi
  for t in $TOPS; do echo "-- top $t"; cat slang.$(t_tag "$t").log; done > slang.log
  # every form (slang, read_slang, the plugin, elaboration errors) brought to
  # "file:line:col: warning|error:"; a Yosys ERROR with no line is one too
  found slang < <(rel_paths < slang.log | sed -E \
                          's/^([^ :]+:[0-9]+): Warning:/\1:0: warning:/;
                           s/^([^ :]+:[0-9]+): (Error|ERROR):/\1:0: error:/;
                           /^ERROR: Design elaboration failed/d;
                           s/^ERROR: /yosys: error: /' |
                  grep -E '^([^ ]+: )?(warning|error):' |
                  grep -v -E '^bb\.sv:[0-9:]+ warning:')
  exit_check slang $rc
}

run_verible() {
  have "$VERIBLE" || { skip verible "$VERIBLE not found"; return; }
  cp "${LINT_VERIBLE_RULES:-$HERE/run-lint.verible}" run-lint.verible ||
    { failed verible "no ${LINT_VERIBLE_RULES:-$HERE/run-lint.verible}"; return; }
  "$VERIBLE" --rules_config=run-lint.verible $OWN > verible.log 2>&1
  local rc=$?
  # rule findings end in "[Style: <name>] [<rule>]"; anything else is a hard
  # finding no waiver removes (syntax error, config half understood, ...)
  local RULE_RE='^[^ :]+:[0-9]+:[0-9-]+: .* \[Style: [^]]+\] \[[a-z][a-z0-9-]*\]$'
  : > verible.raw; : > verible.hard
  RULE_RE=$RULE_RE awk 'BEGIN { re = ENVIRON["RULE_RE"] } /^[[:space:]]*$/ { next }
       $0 ~ re && $0 !~ /: syntax error/ { print > "verible.raw"; next }
       { print > "verible.hard" }' verible.log ||
    echo "cannot read $W/verible.log" >> verible.hard
  [ $rc = 1 ] && [ ! -s verible.raw ] && echo "exit 1 without a finding line" >> verible.hard
  [ $rc -le 1 ] || { failed verible "exit $rc"; return; }
  found verible < verible.raw verible.hard
}

# ---- set-up and main ----------------------------------------------------------
clean_outputs() {
  local f
  for f in "$W"/*.log "$W"/*.out "$W"/*.findings "$W"/*.all "$W"/*.inline "$W"/*.waivers \
           "$W"/*.raw "$W"/*.hard "$W"/*.json "$W"/*.mem "$W"/*.lat "$W"/*.sdc "$W"/bb.sv "$W"/bb.tmp \
           "$W"/lint_ok.txt "$W"/tops_per_file.txt "$W"/waive.vlt "$W"/run-lint.verible; do
    [ -e "$f" ] || [ -L "$f" ] || continue
    if [ -d "$f" ] && [ ! -L "$f" ]; then
      echo "run-lint.sh: output path $f is a directory; give a new work directory" >&2; exit 2
    fi
    rm -f -- "$f" || { echo "run-lint.sh: cannot remove stale $f" >&2; exit 2; }
  done
}

lint_leave() {
  if [ "$LINT_PASSED" = 0 ]; then echo "run-lint.sh: work directory kept: $W"
  elif [ -z "${LINT_WORK:-}" ]; then rm -rf "$W"; fi
}

lint_main() {
  set -u
  lint_defaults
  [ -n "${REPO:-}" ] && [ -n "${HERE:-}" ] || { echo "run-lint.sh: REPO and HERE must be set" >&2; exit 2; }
  declare -F top_rtl >/dev/null && declare -F own_rtl >/dev/null ||
    { echo "run-lint.sh: top_rtl and own_rtl must be defined (sources.sh)" >&2; exit 2; }
  local m
  for m in $LINT_MODULES; do
    [ -f "$KIT_LINT/phase-$m.sh" ] || { echo "run-lint.sh: no kit module $m" >&2; exit 2; }
    # shellcheck source=/dev/null
    . "$KIT_LINT/phase-$m.sh"
  done
  TOPS=$(echo ${LINT_TOPS:-})
  [ -n "${TOPS//[[:space:]]/}" ] || { echo "run-lint.sh: LINT_TOPS is empty" >&2; exit 2; }
  VERILATOR=${VERILATOR:-verilator}
  YOSYS=${YOSYS:-yosys}
  YOSYS_CONFIG=${YOSYS_CONFIG:-yosys-config}
  PYTHON=${PYTHON:-python3}
  if [ -z "${YOSYS_ARGS+set}" ]; then
    if "$YOSYS" -p 'help read_slang' 2>/dev/null | grep -q 'read_slang \['; then YOSYS_ARGS=""
    else YOSYS_ARGS="-m slang"; fi
  fi
  SLANG=${SLANG:-slang}
  CHECKRTL_SET=${CHECKRTL:+1}
  CHECKRTL=${CHECKRTL:-checkrtl}
  case $CHECKRTL in */*) CHECKRTL=$(realpath -m "$CHECKRTL") ;; esac
  VERIBLE=${VERIBLE:-verible-verilog-lint}
  VIEW=${VIEW:-chip}
  [[ " $LINT_VIEWS " == *" $VIEW "* ]] || { echo "VIEW must be one of: $LINT_VIEWS; got \"$VIEW\""; exit 1; }
  local defs_var="LINT_DEFINES_$VIEW" d
  VL_DEFS=""; SL_DEFS=""
  for d in ${!defs_var:-}; do VL_DEFS+="-D$d "; SL_DEFS+="-D $d "; done

  WAIVERS=${LINT_WAIVERS:-$HERE/run-lint-waivers.txt}
  # absolute now: the script changes into the work directory later
  WAIVERS=$(readlink -m -- "$WAIVERS") || { echo "run-lint.sh: cannot resolve LINT_WAIVERS" >&2; exit 2; }
  if [ -n "${LINT_WAIVERS:-}" ] && [ ! -f "$WAIVERS" ]; then
    echo "run-lint.sh: cannot read LINT_WAIVERS=$WAIVERS" >&2; exit 2
  fi
  PHASE_NAMES="tags verilator yosys reset init ram iob strobe checkrtl slang verible"
  for m in $LINT_MODULES; do PHASE_NAMES+=" $(lint_module_phases_$m)"; done
  PHASE_NAMES+=" $LINT_EXTRA_PHASES"
  PHASES=${*:-$PHASE_NAMES}
  [ -n "${PHASES//[[:space:]]/}" ] || { echo "run-lint.sh: no phases selected" >&2; exit 2; }
  local ph
  for ph in $PHASES; do
    case " $PHASE_NAMES " in *" $ph "*) ;; *) echo "unknown phase: $ph ($PHASE_NAMES)"; exit 2 ;; esac
    declare -F "run_${ph//-/_}" >/dev/null || { echo "run-lint.sh: phase $ph has no run_${ph//-/_}" >&2; exit 2; }
  done

  ALLOW_SKIP=0
  if [ "${LINT_ALLOW_SKIP:-}" = 1 ]; then
    if [ -n "${CI:-}" ] && [ "${CI}" != false ]; then
      echo "LINT_ALLOW_SKIP=1 is ignored under CI (CI=$CI): every phase must run"
    else
      ALLOW_SKIP=1
    fi
  fi

  # A work directory is ours only with our marker; marker and lock are plain
  # files; a foreign non-empty directory is refused, and a second run on the
  # same directory too (flock)
  W=${LINT_WORK:-$(mktemp -d)}
  LINT_PASSED=0
  trap lint_leave EXIT
  trap 'echo; echo "run-lint.sh: stopped"; exit 130' INT TERM
  mkdir -p "$W" || { echo "run-lint.sh: cannot create the work directory $W" >&2; exit 2; }
  W=$(cd "$W" && pwd -P) || exit 2
  local MARK=.run-lint-work LOCK=.run-lint.lock MARK_TOKEN="run-lint.sh work directory v1" own
  for own in "$MARK" "$LOCK"; do
    if [ -L "$W/$own" ] || { [ -e "$W/$own" ] && { [ ! -f "$W/$own" ] || [ "$(stat -c %h -- "$W/$own")" != 1 ]; }; }; then
      echo "run-lint.sh: $W/$own is a link or not a plain file: not a work directory" >&2; exit 2
    fi
  done
  if [ -e "$W/$MARK" ] && [ "$(cat "$W/$MARK" 2>/dev/null)" != "$MARK_TOKEN" ]; then
    echo "run-lint.sh: $W/$MARK is not a run-lint.sh marker; give a new directory" >&2; exit 2
  fi
  if [ ! -e "$W/$MARK" ] && [ -n "$(ls -A "$W")" ]; then
    echo "run-lint.sh: LINT_WORK=$W is not empty and was not made by run-lint.sh; give an empty or new directory" >&2; exit 2
  fi
  case "$WAIVERS" in "$W"/*)
    echo "run-lint.sh: LINT_WAIVERS must be outside LINT_WORK ($W)" >&2; exit 2 ;;
  esac
  command -v flock >/dev/null 2>&1 || { echo "run-lint.sh: flock (util-linux) is needed to lock the work directory" >&2; exit 2; }
  exec 9>>"$W/$LOCK" || { echo "run-lint.sh: cannot create $W/$LOCK" >&2; exit 2; }
  flock -n 9 || { echo "run-lint.sh: LINT_WORK=$W is in use by another run-lint.sh; wait or give another directory" >&2; exit 2; }
  printf '%s\n' "$MARK_TOKEN" > "$W/$MARK" || { echo "run-lint.sh: cannot write $W/$MARK" >&2; exit 2; }

  # the work copy: no stale sources, stubs or netlists
  rm -f "$W/bb.sv" "$W"/reset*.json "$W"/init*.json "$W"/ram*.json || exit 2
  ( cd "$W" && lint_copy ) || { echo "run-lint.sh: cannot copy the sources (lint_copy)" >&2; exit 2; }
  cd "$W" || exit 2
  clean_outputs

  local t
  for t in $TOPS; do
    top_sv "$t" > /dev/null || { echo "run-lint.sh: no file list for top $t" >&2; exit 2; }
  done
  ALL=$(for t in $TOPS; do top_sv "$t"; done | tr ' ' '\n' | awk 'NF && !seen[$0]++' | tr '\n' ' ')
  OWN=$(own_rtl "$LINT_RTL" | tr '\n' ' ')
  [ -n "${ALL//[[:space:]]/}" ] || { echo "run-lint.sh: the design file list is empty" >&2; exit 2; }
  local INC="${INC_DIRS:-$LINT_RTL}"
  VL_INC=$(for d in $INC; do printf -- '-I%s ' "$d"; done)
  SL_INC=$(for d in $INC; do printf -- '-I %s ' "$d"; done)
  declare -gA RESULT

  # inline waivers .PIN (/*LINT:OK*/), as file:line:PIN
  { echo "#"
    grep -n -o -E '\.[A-Za-z_][A-Za-z0-9_]*[[:space:]]*\([[:space:]]*/\*LINT:OK\*/[[:space:]]*\)' $ALL |
      sed -E 's/^([^:]*:[0-9]+):\.([A-Za-z0-9_]*).*/\1:\2/'
  } > lint_ok.txt

  echo "qa-kit $KIT_VERSION; tops: $TOPS"
  for ph in $PHASES; do
    echo "== $ph"; "run_${ph//-/_}"
  done

  echo; echo "== summary  ($VIEW view${LINT_WORK:+, $W})"
  local FAIL=0 SKIPPED=0
  for ph in $PHASES; do
    printf '  %-14s %s\n' "$ph" "${RESULT[$ph]:-FAILED (no result)}"
    case ${RESULT[$ph]:-} in
      "0 finding"*) ;;
      "not applicable"*) ;;
      skipped*) SKIPPED=1; [ $ALLOW_SKIP = 1 ] || FAIL=1 ;;
      *) FAIL=1 ;;
    esac
  done
  [ $SKIPPED = 1 ] && [ $ALLOW_SKIP = 0 ] && echo "  (a skipped phase fails the run; LINT_ALLOW_SKIP=1 accepts it for a partial local check, never under CI)"
  [ $SKIPPED = 1 ] && [ $ALLOW_SKIP = 1 ] && echo "  PARTIAL: skipped phase(s) accepted by LINT_ALLOW_SKIP=1; this is not a full lint"
  [ $FAIL = 1 ] || LINT_PASSED=1
  exit $FAIL
}
