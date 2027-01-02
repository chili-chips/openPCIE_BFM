#!/bin/bash
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# qa-kit self-test: each case runs a kit script on a fixture repo, with a
# fake tool or a broken setup, and checks that it fails when it must (and
# passes when it must). No EDA tool is needed: the tools are fakes; the cases
# that need a real Yosys or Verible run when one is on PATH and are skipped
# otherwise. Run from anywhere:  bash qa-kit/tests/run-tests.sh
# Needs bash, awk, grep, flock, stat, readlink, git and python3.
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
KIT=$(cd "$HERE/.." && pwd)
BASE=$(mktemp -d "${TMPDIR:-/tmp}/qa-kit-tests.XXXXXX") || exit 1
PASS=0; FAIL=0; SKIP=0
trap 'rm -rf "$BASE"' EXIT

pass() { PASS=$((PASS + 1)); echo "ok   $1"; }
fail() { FAIL=$((FAIL + 1)); echo "FAIL $1"; shift; for line in "$@"; do echo "     $line"; done; }
skip() { SKIP=$((SKIP + 1)); echo "skip $1 ($2)"; }
new_work() { rm -rf "$1"; mkdir -p "$1"; }
mark_work() { new_work "$1"; printf '%s\n' "run-lint.sh work directory v1" > "$1/.run-lint-work"; }

# ---- the fixture repo: one top, a run-lint.sh that configures the engine -----
R=$BASE/repo
mkdir -p "$R/2.rtl" "$R/lint"
cat > "$R/2.rtl/top.sv" <<'EOF'
module top (input logic clk, input logic rst_n, input logic d, output logic q);
  always_ff @(posedge clk or negedge rst_n)
    if (!rst_n) q <= 1'b0; else q <= d;
endmodule
EOF
: > "$R/lint/run-lint.verible"
cat > "$R/lint/run-lint.sh" <<EOF
#!/bin/bash
set -u
HERE=\$(cd "\$(dirname "\$0")" && pwd)
REPO=\$(cd "\$HERE/.." && pwd)
. "$KIT/lint/lint-lib.sh"
top_rtl() { echo "\$1/top.sv"; }
own_rtl() { echo "\$1/top.sv"; }
LINT_TOPS=\${LINT_TOPS-top}
LINT_EXTRA_PHASES="extra extra-two"
run_extra() { found extra < <(printf '%s\n' \${EXTRA_FINDINGS:-}); }
run_extra_two() { found extra-two < <(printf '%s\n' \${EXTRA_FINDINGS:-}); }
lint_main "\$@"
EOF
LINT="$R/lint/run-lint.sh"

# ---- fake tools ----------------------------------------------------------------
F=$BASE/fake
mkdir -p "$F/datdir" "$BASE/bin"
cat > "$F/yosys-config" <<EOF
#!/bin/bash
[ "\$1" = --datdir ] && echo "$F/datdir"
EOF
cat > "$F/verible-style" <<'EOF'
#!/bin/bash
printf '%s\n' "2.rtl/top.sv:2:3-8: A fixture style finding [Style: test] [line-length]"
exit 1
EOF
printf '#!/bin/bash\nexit 0\n' > "$F/verible-ok"
printf '#!/bin/bash\nprintf "%%s\\n" "startup failed"\nexit 0\n' > "$F/verible-message"
cat > "$F/verible-rc2" <<'EOF'
#!/bin/bash
printf '%s\n' "2.rtl/top.sv:2:3-8: A fixture style finding [Style: test] [line-length]"
exit 2
EOF
cat > "$F/verible-slow" <<'EOF'
#!/bin/bash
sleep 2
printf '%s\n' "2.rtl/top.sv:2:3-8: A fixture style finding [Style: test] [line-length]"
exit 1
EOF
printf '#!/bin/bash\nprintf "%%s\\n" "%%Warning: fixture verilator finding"\nexit 3\n' > "$F/vl-exit3"
printf '#!/bin/bash\nprintf "%%s\\n" "%%Warning-UNUSED: 2.rtl/top.sv:1:1: fixture"\nexit 0\n' > "$F/vl-warn"
chmod +x "$F"/*
REAL_AWK=$(command -v awk)
cat > "$BASE/bin/awk" <<EOF
#!/bin/bash
# fails found()'s dedup only (awk '!seen[\$0]++')
[ "\$*" = '!seen[\$0]++' ] && exit 1
exec "$REAL_AWK" "\$@"
EOF
chmod +x "$BASE/bin/awk"
export YOSYS_CONFIG="$F/yosys-config"

run_case() {  # name expected work command...
  local name=$1 expected=$2 work=$3
  shift 3
  ( cd "$R" && LINT_WORK="$work" "$@" ) > "$BASE/$name.log" 2>&1
  local rc=$?
  if [ "$rc" -eq "$expected" ]; then pass "$name"
  else fail "$name" "expected exit $expected, got $rc" "$(tail -3 "$BASE/$name.log")"; fi
}
expect_log() {  # name pattern
  if grep -qE "$2" "$BASE/$1.log"; then pass "$1-log"; else fail "$1-log" "missing /$2/"; fi
}

# ---- lint engine: a skipped phase fails; LINT_ALLOW_SKIP only outside CI ------
W="$BASE/w/skip"; new_work "$W"
run_case skip-fails 1 "$W" env -u CI VERIBLE=/nonexistent bash "$LINT" verible
run_case skip-partial 0 "$W" env -u CI LINT_ALLOW_SKIP=1 VERIBLE=/nonexistent bash "$LINT" verible
run_case skip-ci 1 "$W" env CI=true LINT_ALLOW_SKIP=1 VERIBLE=/nonexistent bash "$LINT" verible

# waivers: a bare phase, a bad regex and a trailing space never waive all
printf 'verible   \n' > "$BASE/waiver-space"
printf 'verible\n' > "$BASE/waiver-bare"
printf 'verible [\n' > "$BASE/waiver-bad-regex"
printf 'verible line-length] \n' > "$BASE/waiver-trailing"
printf 'verible line-length\n' > "$BASE/waiver-ok"
for c in space bare bad-regex trailing; do
  W="$BASE/w/waiver-$c"; new_work "$W"
  run_case "waiver-$c" 1 "$W" env LINT_WAIVERS="$BASE/waiver-$c" VERIBLE="$F/verible-style" bash "$LINT" verible
done
W="$BASE/w/waiver-ok"; new_work "$W"
run_case waiver-ok 0 "$W" env LINT_WAIVERS="$BASE/waiver-ok" VERIBLE="$F/verible-style" bash "$LINT" verible

# a tool's other output, or an abnormal exit, is never "0 findings"
W="$BASE/w/tool"; new_work "$W"
run_case verible-message 1 "$W" env VERIBLE="$F/verible-message" bash "$LINT" verible
run_case verible-rc2 1 "$W" env VERIBLE="$F/verible-rc2" bash "$LINT" verible
run_case verilator-exit3 1 "$W" env VERILATOR="$F/vl-exit3" bash "$LINT" verilator
expect_log verilator-exit3 'FAILED.*exit 3'
run_case verilator-warn 1 "$W" env VERILATOR="$F/vl-warn" bash "$LINT" verilator
expect_log verilator-warn 'verilator: 1 finding'

# a broken filter fails the phase (awk fails in found)
W="$BASE/w/awk"; new_work "$W"
run_case awk-fail 1 "$W" env PATH="$BASE/bin:$PATH" VERIBLE="$F/verible-style" bash "$LINT" verible
expect_log awk-fail 'FAILED|cannot write'

# work directory: an output path that is a directory, links, foreign markers,
# waivers inside, a foreign directory, a second run at once
W="$BASE/w/all-dir"; mark_work "$W"; mkdir "$W/verible.all"
run_case output-dir 2 "$W" env VERIBLE="$F/verible-ok" bash "$LINT" verible
W="$BASE/w/symlink"; mark_work "$W"
printf 'sentinel\n' > "$BASE/outside.log"; ln -s "$BASE/outside.log" "$W/verible.log"
run_case symlink-log 0 "$W" env VERIBLE="$F/verible-ok" bash "$LINT" verible
[ "$(cat "$BASE/outside.log")" = sentinel ] && pass symlink-outside-kept || fail symlink-outside-kept "outside file changed"
W="$BASE/w/marker"; new_work "$W"; printf 'foreign\n' > "$W/.run-lint-work"
run_case marker-wrong 2 "$W" env VERIBLE="$F/verible-ok" bash "$LINT" verible
W="$BASE/w/waiver-inside"; mark_work "$W"; printf 'keep\n' > "$W/verible.waivers"
run_case waiver-inside 2 "$W" env LINT_WAIVERS="$W/verible.waivers" VERIBLE="$F/verible-ok" bash "$LINT" verible
[ "$(cat "$W/verible.waivers")" = keep ] && pass waiver-inside-kept || fail waiver-inside-kept "waiver file changed"
W="$BASE/w/foreign"; new_work "$W"; printf 'keep\n' > "$W/notes.txt"
run_case foreign-dir 2 "$W" env VERIBLE="$F/verible-ok" bash "$LINT" verible
[ "$(cat "$W/notes.txt")" = keep ] && pass foreign-kept || fail foreign-kept "notes file changed"
W="$BASE/w/concurrent"; new_work "$W"
( cd "$R" && LINT_WORK="$W" VERIBLE="$F/verible-slow" bash "$LINT" verible ) > "$BASE/concurrent-1.log" 2>&1 &
FIRST=$!
sleep 1
( cd "$R" && LINT_WORK="$W" VERIBLE="$F/verible-ok" bash "$LINT" verible ) > "$BASE/concurrent-2.log" 2>&1
SECOND=$?
wait "$FIRST"
[ "$SECOND" -eq 2 ] && grep -q 'in use' "$BASE/concurrent-2.log" && pass concurrent || fail concurrent "second run exit $SECOND"
W="$BASE/w/reuse"; new_work "$W"
run_case reuse-first 0 "$W" env VERIBLE="$F/verible-ok" bash "$LINT" verible
run_case reuse-second 0 "$W" env VERIBLE="$F/verible-ok" bash "$LINT" verible
REL="$BASE/relative"; mkdir -p "$REL"; printf 'verible line-length\n' > "$REL/waivers.txt"
W="$BASE/w/relative"; new_work "$W"
( cd "$REL" && LINT_WORK="$W" LINT_WAIVERS=waivers.txt VERIBLE="$F/verible-style" bash "$LINT" verible ) > "$BASE/relative.log" 2>&1
[ $? -eq 0 ] && pass relative-waiver || fail relative-waiver "expected exit 0"

# set-up errors: empty phase list, no tops, missing waiver file, unknown phase
W="$BASE/w/setup"; new_work "$W"
run_case empty-phase 2 "$W" bash "$LINT" " "
run_case blank-tops 2 "$W" env LINT_TOPS=" " VERIBLE="$F/verible-ok" bash "$LINT" verible
run_case missing-waiver 2 "$W" env LINT_WAIVERS="$BASE/none" VERIBLE="$F/verible-ok" bash "$LINT" verible
run_case unknown-phase 2 "$W" bash "$LINT" nosuchphase
run_case bad-view 1 "$W" env VIEW=nosuchview bash "$LINT" verible

# applicability first: the chip-only phases in the sim view, no Yosys needed
W="$BASE/w/na"; new_work "$W"
run_case na-sim 0 "$W" env VIEW=sim YOSYS=/nonexistent bash "$LINT" yosys reset init ram iob strobe checkrtl

# a repo phase (LINT_EXTRA_PHASES) reports like a kit phase
W="$BASE/w/extra"; new_work "$W"
run_case extra-clean 0 "$W" bash "$LINT" extra
run_case extra-finding 1 "$W" env EXTRA_FINDINGS=x.sv:1:finding bash "$LINT" extra
# a - in a repo phase name (its LINT_WAIVERS_FROM_ variable takes _)
run_case extra-hyphen-clean 0 "$W" bash "$LINT" extra-two
run_case extra-hyphen-finding 1 "$W" env EXTRA_FINDINGS=x.sv:1:finding bash "$LINT" extra-two
run_case extra-hyphen-from 0 "$W" env LINT_WAIVERS_FROM_extra_two=verilator bash "$LINT" extra-two

# ---- helpers: checkrtl --min-clocks, strobe tokens, iob --peri ------------------
cat > "$BASE/ck.json" <<'EOF'
{"clocks": [{"name": "clk", "bits": 3}], "unknown_clock_bits": 0, "findings": []}
EOF
cat > "$BASE/ck.net.json" <<'EOF'
{"modules": {"top": {"attributes": {"top": 1}, "netnames": {}, "cells": {}}}}
EOF
python3 "$KIT/lint/run-lint-checkrtl.py" "$BASE/ck.json" "$BASE/ck.net.json" > /dev/null 2>&1 &&
  pass checkrtl-one-clock || fail checkrtl-one-clock "one clock, default min 1: must pass"
python3 "$KIT/lint/run-lint-checkrtl.py" --min-clocks 2 "$BASE/ck.json" "$BASE/ck.net.json" > /dev/null 2>&1 &&
  fail checkrtl-min-clocks "one clock with --min-clocks 2 must fail" || pass checkrtl-min-clocks
cat > "$BASE/ck-src.json" <<'EOF'
{"clocks": [{"name": "clk", "bits": 3}], "unknown_clock_bits": 0, "findings": [
 {"rule": "cdc", "kind": "unsync", "waived": false, "wire": "w", "lo": 0, "hi": 0, "range": "w", "text": "t",
  "src": "a.sv:12.3-14.5|b.sv:1.1"}]}
EOF
out=$(python3 "$KIT/lint/run-lint-checkrtl.py" "$BASE/ck-src.json" "$BASE/ck.net.json" 2>/dev/null)
[ "$out" = "a.sv:12: 'w' cdc/unsync: t" ] && pass checkrtl-src-line || fail checkrtl-src-line "got: $out"

# LINT_CHECKRTL_DATA: each pattern reaches checkrtl as one -data, a glob as is
# (a file in the work directory matches it). The fake Yosys keeps its script
cat > "$F/yosys-ckdata" <<'EOF'
#!/bin/bash
case "$*" in *"help checkrtl"*) printf '    checkrtl [options]\n    -data <pattern>\n'; exit 0 ;; esac
printf '%s\n' "$*" > "$CKDATA_OUT"; exit 1
EOF
chmod +x "$F/yosys-ckdata"
W="$BASE/w/ckdata"; mark_work "$W"; : > "$W/x.cpu.dmem_wdat"
run_case ckdata-run 1 "$W" env YOSYS="$F/yosys-ckdata" CKDATA_OUT="$BASE/ckdata.args" \
  LINT_CHECKRTL_DATA='*.cpu.dmem_wdat u_fifo.mem' bash "$LINT" checkrtl
grep -qF -- ' -data *.cpu.dmem_wdat -data u_fifo.mem ' "$BASE/ckdata.args" 2>/dev/null &&
  pass checkrtl-data || fail checkrtl-data "no -data patterns in: $(grep -o -- '-data [^ ]*' "$BASE/ckdata.args" 2>/dev/null | tr '\n' ' ')"

# a net named clk_tick driven by logic: a finding; with STROBE_TOKENS=stb only, none
cat > "$BASE/st.json" <<'EOF'
{"modules": {"top": {"attributes": {"top": 1, "src": "top.sv:1"},
 "ports": {"a": {"direction": "input", "bits": [2]}, "b": {"direction": "input", "bits": [3]}},
 "netnames": {"my_tick": {"bits": [4], "attributes": {"src": "top.sv:5.3-5.9"}}},
 "cells": {
  "and": {"type": "$and", "attributes": {"src": "top.sv:5"}, "port_directions": {"A": "input", "B": "input", "Y": "output"},
          "connections": {"A": [2], "B": [3], "Y": [4]}},
  "ff": {"type": "$dff", "attributes": {"src": "top.sv:6"}, "port_directions": {"CLK": "input", "D": "input", "Q": "output", "EN": "input"},
         "connections": {"CLK": [2], "D": [3], "EN": [4], "Q": [5]}}}}}}
EOF
n1=$(python3 "$KIT/lint/run-lint-strobe.py" "$BASE/st.json" 2>&1 | grep -c "my_tick")
n2=$(STROBE_TOKENS="stb" python3 "$KIT/lint/run-lint-strobe.py" "$BASE/st.json" 2>&1 | grep -c "my_tick")
[ "$n1" -ge 1 ] && [ "$n2" -eq 0 ] && pass strobe-tokens || fail strobe-tokens "default $n1 (want >=1), stb-only $n2 (want 0)"

# iob: input pin into logic first is a finding, unless its register is in the
# GPIO cell (--peri)
cat > "$BASE/iob.json" <<'EOF'
{"modules": {"top": {"attributes": {"top": 1, "src": "top.sv:1"},
 "ports": {"a": {"direction": "input", "bits": [2]}, "clk": {"direction": "input", "bits": [4]}},
 "cells": {
  "n": {"type": "$not", "attributes": {"src": "top.sv:5"}, "port_directions": {"A": "input", "Y": "output"},
        "connections": {"A": [2], "Y": [3]}},
  "ff": {"type": "$dff", "attributes": {"src": "top.sv:6"}, "port_directions": {"CLK": "input", "D": "input", "Q": "output"},
         "connections": {"CLK": [4], "D": [3], "Q": [5]}}}}}}
EOF
printf '<design><gpio_info><input_config name="a" is_register="true"/></gpio_info></design>\n' > "$BASE/peri.xml"
n1=$(python3 "$KIT/lint/run-lint-iob.py" "$BASE/iob.json" 2>&1 | grep -c "'a'")
n2=$(python3 "$KIT/lint/run-lint-iob.py" --peri "$BASE/peri.xml" "$BASE/iob.json" 2>&1 | grep -c "'a'")
[ "$n1" -eq 1 ] && [ "$n2" -eq 0 ] && pass iob-peri || fail iob-peri "plain $n1 (want 1), --peri $n2 (want 0)"

# ---- real-tool cases -----------------------------------------------------------
if command -v yosys >/dev/null 2>&1 && command -v yosys-config >/dev/null 2>&1; then
  W="$BASE/w/yosys"; new_work "$W"
  run_case yosys-clean 0 "$W" env YOSYS_CONFIG=yosys-config bash "$LINT" tags yosys reset init strobe
  printf 'module top (input logic clk, input logic d, output logic q = 1'"'"'b1);\n  always_ff @(posedge clk) q <= d;\nendmodule\n' > "$BASE/init-top.sv"
  cp "$R/2.rtl/top.sv" "$BASE/top.sv.keep"; cp "$BASE/init-top.sv" "$R/2.rtl/top.sv"
  run_case init-finding 1 "$W" env YOSYS_CONFIG=yosys-config bash "$LINT" init
  cp "$BASE/top.sv.keep" "$R/2.rtl/top.sv"
else
  skip yosys-clean "yosys not on PATH"; skip init-finding "yosys not on PATH"
fi

# ---- format engine: its configuration must be complete -----------------------------
( cd "$BASE" && ROOT="$BASE" bash -c ". '$KIT/format/format-lib.sh' --check" ) > "$BASE/fmt.log" 2>&1
[ $? -eq 2 ] && pass format-config || fail format-config "no FILES/HDL: want exit 2"

# fix mode repeats until the file settles: the fake Verible changes nothing,
# the step "grow" adds a line until there are two (a second pass changes the
# first pass's result, as the blank step does to Verible's alignment)
FM=$BASE/fmt; mkdir -p "$FM/helpers"
printf '#!/bin/bash\nfor a; do f=$a; done\nfor a; do [ "$a" = --inplace ] && exit 0; done\ncat "$f"\n' > "$F/vfmt-cat"
printf '#!/bin/bash\necho %s\n' "'{\"x\": {\"tree\": null}}'" > "$F/vsyntax-none"
chmod +x "$F/vfmt-cat" "$F/vsyntax-none"
printf '%s\n' 'import sys' 's = open(sys.argv[1]).read()' "if s.count('// x\\n') < 2: s += '// x\\n'" \
  "open(sys.argv[1], 'w').write(s)" > "$FM/helpers/run-format-grow.py"
printf '%s\n' 'import sys' "open(sys.argv[1], 'a').write('// y\\n')" > "$FM/helpers/run-format-always.py"
cat > "$FM/run-format.sh" <<EOF
#!/bin/bash
ROOT=$FM; FILES=($FM/m.sv); HDL=($FM/m.sv)
VERIBLE_FORMAT=$F/vfmt-cat VERIBLE_SYNTAX=$F/vsyntax-none VERIBLE_LINT=$F/verible-ok
FORMAT_HELPERS=$FM/helpers
. "$KIT/format/format-lib.sh"
EOF
fmtcase() {  # name expected file-content args...; FORMAT_* from the caller
  local name=$1 expected=$2 rc
  printf '%b' "$3" > "$FM/m.sv"; shift 3
  bash "$FM/run-format.sh" "$@" > "$BASE/$name.log" 2>&1; rc=$?
  [ $rc -eq "$expected" ] && pass "$name" || fail "$name" "expected exit $expected, got $rc" "$(tail -3 "$BASE/$name.log")"
}
FORMAT_STEPS=grow fmtcase format-fix 0 'module m;\nendmodule\n'
FORMAT_STEPS=grow bash "$FM/run-format.sh" --check > "$BASE/format-fix-check.log" 2>&1 &&
  pass format-fixed-point || fail format-fixed-point "one fix run must leave the file formatted"
FORMAT_STEPS=always fmtcase format-unsettled 1 'module m;\nendmodule\n'
expect_log format-unsettled 'not settled after 3 passes'

# FORMAT_REPORT_ONLY: a reported rule prints its findings and passes
printf 'pass\n' > "$FM/helpers/run-format-noop.py"
LOGIC='module m (input logic b, output logic a);\n  assign a = !b;\nendmodule\n'
FORMAT_STEPS=noop fmtcase format-logic 1 "$LOGIC" --check
FORMAT_STEPS=noop FORMAT_REPORT_ONLY="imports logic" fmtcase format-report-only 0 "$LOGIC" --check
expect_log format-report-only 'logic: 1 finding\(s\), report only'
FORMAT_STEPS=noop FORMAT_REPORT_ONLY=nosuch fmtcase format-report-bad 2 "$LOGIC" --check

# ---- firmware engine -----------------------------------------------------------
cat > "$BASE/fw.sh" <<EOF
#!/bin/bash
REPO=$BASE/fwrepo
. "$KIT/fw/fw-qa-lib.sh"
FW_SIZE=$F/size
FW_SIZE_CHECKS="$BASE/fw.elf 100 50"
fw_main "\$@"
EOF
mkdir -p "$BASE/fwrepo"; : > "$BASE/fw.elf"
printf '#!/bin/bash\necho "   text    data     bss     dec     hex filename"\necho "     90      20      40     150      96 fw.elf"\n' > "$F/size"; chmod +x "$F/size"
OUT="$BASE/fwout" bash "$BASE/fw.sh" size > "$BASE/fw-size.log" 2>&1
[ $? -eq 1 ] && grep -q 'over budget' "$BASE/fw-size.log" && pass fw-size-over || fail fw-size-over "data+bss 60 > 50 must fail"
OUT="$BASE/fwout" bash "$BASE/fw.sh" nosuchstep > /dev/null 2>&1
[ $? -ge 1 ] && pass fw-unknown-step || fail fw-unknown-step "an unknown step must fail"

# lite build levels: a level that overflows is "does not fit", a failure only
# when required; a compile error at one level fails
printf '%s\n' '#!/bin/bash' 'mkdir -p "$FW_BLD"' \
  '[ "$FW_OPT" = -O1 ] && { echo "ld: region RAM overflowed by 4 bytes"; exit 1; }' \
  '[ "$FW_OPT" = -O2 ] && [ -n "${BREAK_O2:-}" ] && { echo "x.c:1:1: error: broken"; exit 1; }' \
  '[ "$FW_OPT" = -O2 ] && [ -n "${OWN_NOFIT:-}" ] && { echo "ERROR: fw.bin is 9 bytes, IMEM is only 8"; exit 1; }' \
  'exit 0' > "$F/fwbuild"
chmod +x "$F/fwbuild"
cat > "$BASE/fw2.sh" <<EOF
#!/bin/bash
REPO=\${FWREPO:-$BASE/fwrepo}
. "$KIT/fw/fw-qa-lib.sh"
fw_main "\$@"
EOF
OUT="$BASE/fwout" FW_BUILD="$F/fwbuild" bash "$BASE/fw2.sh" build > "$BASE/fw-nofit.log" 2>&1
[ $? -eq 0 ] && grep -q -- '-O1 .*does not fit' "$BASE/fw-nofit.log" && pass fw-build-nofit ||
  fail fw-build-nofit "an overflowing -O1 is reported, not failed"
OUT="$BASE/fwout" FW_BUILD="$F/fwbuild" FW_OLEVEL_REQUIRED="Os O1" bash "$BASE/fw2.sh" build > /dev/null 2>&1
[ $? -eq 1 ] && pass fw-build-required || fail fw-build-required "a required level that does not fit must fail"
OUT="$BASE/fwout" FW_BUILD="$F/fwbuild" BREAK_O2=1 bash "$BASE/fw2.sh" build > /dev/null 2>&1
[ $? -eq 1 ] && pass fw-build-error || fail fw-build-error "a compile error at -O2 must fail"
# the build's own no-fit line: a failure, unless FW_NOFIT_RE names it
OUT="$BASE/fwout" FW_BUILD="$F/fwbuild" OWN_NOFIT=1 bash "$BASE/fw2.sh" build > /dev/null 2>&1
[ $? -eq 1 ] && pass fw-nofit-own-unknown || fail fw-nofit-own-unknown "an unknown no-fit line is a build failure"
OUT="$BASE/fwout" FW_BUILD="$F/fwbuild" OWN_NOFIT=1 FW_NOFIT_RE='is [0-9]+ bytes, IMEM is only' \
  bash "$BASE/fw2.sh" build > "$BASE/fw-nofit-re.log" 2>&1
[ $? -eq 0 ] && grep -q -- '-O2 .*does not fit' "$BASE/fw-nofit-re.log" && pass fw-nofit-re ||
  fail fw-nofit-re "FW_NOFIT_RE: -O2 is reported as does not fit"

# FW_GATE_STEPS: only those steps count; the others report
gatecase() {  # name expected script steps...; FW_GATE_STEPS from the caller
  local name=$1 expected=$2 s=$3 rc
  shift 3
  OUT="$BASE/fwout" FW_BUILD="$F/fwbuild" BREAK_O2=1 bash "$s" "$@" > "$BASE/fw-$name.log" 2>&1; rc=$?
  [ $rc -eq "$expected" ] && pass "fw-$name" || fail "fw-$name" "expected exit $expected, got $rc" "$(tail -3 "$BASE/fw-$name.log")"
}
FW_GATE_STEPS=build gatecase gate-other 0 "$BASE/fw.sh" size
expect_log fw-gate-other 'REPORT: size: .*over budget'
FW_GATE_STEPS=size gatecase gate-named 1 "$BASE/fw.sh" size
FW_GATE_STEPS=none gatecase gate-none 0 "$BASE/fw2.sh" build
FW_GATE_STEPS=lite gatecase gate-lite 1 "$BASE/fw2.sh" build
FW_GATE_STEPS=none gatecase gate-unknown 1 "$BASE/fw2.sh" nosuchstep

# cppcheck: a standard for C and one for C++ (the extension picks the
# language); a hook macro's #ifdef configuration is left out with -U
CK=$(. "$KIT/ci/pins.env"; echo "$CPPCHECK_VERSION")
mkdir -p "$BASE/ccbin" "$BASE/ccrepo"
cat > "$BASE/ccbin/cppcheck" <<EOF
#!/bin/bash
[ "\$1" = --version ] && { echo "Cppcheck $CK"; exit 0; }
printf '%s\n' "\$*" > "$BASE/cc.args"
EOF
chmod +x "$BASE/ccbin/cppcheck"
printf 'int f(void) { return 0; }\n' > "$BASE/ccrepo/a.c"
FWREPO=$BASE/ccrepo OUT=$BASE/ccout FW_SRCS=a.c PATH="$BASE/ccbin:$PATH" bash "$BASE/fw2.sh" cppcheck > /dev/null 2>&1
grep -q -- '--std=c99 --std=c++17 ' "$BASE/cc.args" 2>/dev/null && pass fw-cppcheck-std ||
  fail fw-cppcheck-std "want --std=c99 --std=c++17 in: $(cat "$BASE/cc.args" 2>/dev/null)"
if cppcheck --version 2>/dev/null | grep -q "Cppcheck $CK"; then
  printf '%s\n' '#ifdef HOOK' '#include HOOK' '#endif' \
    'template <typename T> class Box {' ' public:' '  explicit Box(T v) : v_(v) {}' '  T get() const { return v_; }' \
    ' private:' '  T v_;' '};' 'int main() { Box<int> b(1); return b.get() - 1; }' > "$BASE/ccrepo/b.cpp"
  FWREPO=$BASE/ccrepo OUT=$BASE/ccout FW_SRCS=b.cpp bash "$BASE/fw2.sh" cppcheck > "$BASE/fw-cc-hook.log" 2>&1
  [ $? -eq 1 ] && grep -q 'syntaxError' "$BASE/fw-cc-hook.log" && pass fw-cppcheck-hook ||
    fail fw-cppcheck-hook "the HOOK configuration: want a syntaxError" "$(tail -3 "$BASE/fw-cc-hook.log")"
  FWREPO=$BASE/ccrepo OUT=$BASE/ccout FW_SRCS=b.cpp FW_CPPCHECK_ARGS=-UHOOK bash "$BASE/fw2.sh" cppcheck \
    > "$BASE/fw-cc-cxx.log" 2>&1 && pass fw-cppcheck-cxx || fail fw-cppcheck-cxx "$(tail -3 "$BASE/fw-cc-cxx.log")"
else
  skip fw-cppcheck-hook "no cppcheck $CK"; skip fw-cppcheck-cxx "no cppcheck $CK"
fi

# heavy: host suites built by the kit and by a Makefile; a UB the sanitizers
# catch; a bug that only some -O levels show, which the level compare catches
FH=$BASE/fwhost; mkdir -p "$FH/t/mk"
cat > "$FH/t/sum.c" <<'EOF'
#include <stdio.h>
static int sum(const int *a, int n) { int s = 0; for (int i = 0; i < n; i++) s += a[i]; return s; }
int main(void) { int a[4] = {1, 2, 3, 4}; printf("sum %d\n", sum(a, 4)); return sum(a, 4) != 10; }
EOF
# 1 << 40 is undefined: the plain build runs on, UBSan stops it
cat > "$FH/t/shift.c" <<'EOF'
#include <stdio.h>
int shl(int a, int n);
int shl(int a, int n) { return a << n; }
int main(void) { volatile int n = 40; printf("shl %d\n", shl(1, n) != 0); return 0; }
EOF
# strict aliasing: the store through f may not change *i, so a level that
# assumes strict aliasing returns 1, -O0 returns 0; no sanitizer sees it
cat > "$FH/t/alias.c" <<'EOF'
#include <stdio.h>
__attribute__((noinline)) int alias(int *i, float *f) { *i = 1; *f = 0.0f; return *i; }
int main(void) { int x = 5; printf("alias %d\n", alias(&x, (float *)(void *)&x)); return 0; }
EOF
printf 'SANITIZE ?=\nOPT ?= -O1\ntest:\n\t$(CC) $(OPT) $(SANITIZE) ../sum.c -o mk.bin && ./mk.bin\nclean:\n\trm -f mk.bin\n' > "$FH/t/mk/Makefile"
printf '# the fixture shift is the test itself\nshift-exponent:*shift.c\n' > "$FH/supp-ok"
printf 'shift-exponent:*shift.c\n' > "$FH/supp-bare"
hostcase() {  # name expected steps...; FW_* from the caller
  local name=$1 expected=$2 rc
  shift 2
  FWREPO=$FH OUT="$BASE/fwout-$name" HOST_SRCS_sum=t/sum.c HOST_SRCS_shift=t/shift.c HOST_SRCS_alias=t/alias.c \
    bash "$BASE/fw2.sh" "$@" > "$BASE/fw-$name.log" 2>&1
  rc=$?
  if [ $rc -eq "$expected" ]; then pass "fw-$name"
  else fail "fw-$name" "expected exit $expected, got $rc" "$(tail -3 "$BASE/fw-$name.log")"; fi
}
printf 'int main(void) { return 0; }\n' > "$BASE/probe.c"
if ! command -v cc > /dev/null 2>&1; then
  for c in host-clean host-plain-ub olevels-alias olevels-clean host-san-clean host-san-ub san-supp san-supp-bare; do
    skip "fw-$c" "no cc"
  done
else
  FW_HOST_SUITES="sum t/mk" hostcase host-clean 0 host olevels
  FW_HOST_SUITES="shift" hostcase host-plain-ub 0 host
  FW_HOST_SUITES="sum alias" FW_OLEVELS="O0 O2 Os" hostcase olevels-alias 1 olevels
  grep -q -- '-O0: host-alias differs from -Os' "$BASE/fw-olevels-alias.log" && pass fw-olevels-alias-log ||
    fail fw-olevels-alias-log "the -O0 difference must be named"
  FW_HOST_SUITES="sum" hostcase olevels-clean 0 olevels
  if cc -fsanitize=address,undefined "$BASE/probe.c" -o "$BASE/probe" > /dev/null 2>&1 && "$BASE/probe"; then
    FW_HOST_SUITES="sum t/mk" hostcase host-san-clean 0 host-san
    FW_HOST_SUITES="shift" hostcase host-san-ub 1 host-san
    FW_HOST_SUITES="shift" FW_UBSAN_SUPP="$FH/supp-ok" hostcase san-supp 0 host-san
    FW_HOST_SUITES="shift" FW_UBSAN_SUPP="$FH/supp-bare" hostcase san-supp-bare 1 host-san
  else
    for c in host-san-clean host-san-ub san-supp san-supp-bare; do skip "fw-$c" "no ASan/UBSan runtime"; done
  fi
fi
# a Makefile suite gets no OUT from the kit, and its own FW_SUITE_OUT
mkdir -p "$FH/t/mk2"
printf 'test:\n\ttest -z "$(OUT)"\n\techo ok > "$(FW_SUITE_OUT)/mark"\nclean:\n\t@true\n' > "$FH/t/mk2/Makefile"
FW_HOST_SUITES="t/mk2" hostcase suite-out 0 host
[ -f "$BASE/fwout-suite-out/host/t_mk2.d/mark" ] && pass fw-suite-out-dir ||
  fail fw-suite-out-dir "no mark in the suite's FW_SUITE_OUT"

# ---- hygiene -------------------------------------------------------------------------
H=$BASE/hrepo
mkdir -p "$H" && git -C "$H" init -q && git -C "$H" config user.email t@t && git -C "$H" config user.name t
printf 'clean\n' > "$H/a.txt"; printf 'version = 1\n' > "$H/REUSE.toml"
git -C "$H" add -A && git -C "$H" commit -q -m init
bash "$KIT/hygiene/run-hygiene.sh" "$H" eol paths credits > "$BASE/hyg-clean.log" 2>&1 &&
  pass hygiene-clean || fail hygiene-clean "$(tail -3 "$BASE/hyg-clean.log")"
printf 'x\r\n' > "$H/crlf.txt"; printf 'see /%s/someone/x\n' home > "$H/path.txt"
printf '%s-Authored-By: %s <x>\n' Co Claude > "$H/credit.txt"
git -C "$H" -c core.autocrlf=false add -A && git -C "$H" commit -q -m dirty
for c in eol paths credits; do
  bash "$KIT/hygiene/run-hygiene.sh" "$H" $c > "$BASE/hyg-$c.log" 2>&1 &&
    fail "hygiene-$c" "a $c finding must fail" || pass "hygiene-$c"
done
HYGIENE_DENY_RE='secretword' bash "$KIT/hygiene/run-hygiene.sh" "$H" deny > /dev/null 2>&1 &&
  pass hygiene-deny-clean || fail hygiene-deny-clean "no deny word: must pass"

# eol: a -text file keeps its CR; HYGIENE_EOL_OK allows files by name
H2=$BASE/hrepo2
mkdir -p "$H2/vendor" && git -C "$H2" init -q && git -C "$H2" config user.email t@t && git -C "$H2" config user.name t
printf '*.bit -text\n' > "$H2/.gitattributes"; printf 'x\r\n' > "$H2/a.bit"; printf 'x\r\n' > "$H2/vendor/doc.txt"
git -C "$H2" -c core.autocrlf=false add -A && git -C "$H2" commit -q -m init
bash "$KIT/hygiene/run-hygiene.sh" "$H2" eol > "$BASE/hyg-eol-text.log" 2>&1
[ $? -eq 1 ] && grep -q 'vendor/doc.txt' "$BASE/hyg-eol-text.log" && ! grep -q 'a.bit' "$BASE/hyg-eol-text.log" &&
  pass hygiene-eol-text || fail hygiene-eol-text "want vendor/doc.txt only" "$(cat "$BASE/hyg-eol-text.log")"
HYGIENE_EOL_OK='^vendor/' bash "$KIT/hygiene/run-hygiene.sh" "$H2" eol > /dev/null 2>&1 &&
  pass hygiene-eol-ok || fail hygiene-eol-ok "HYGIENE_EOL_OK=^vendor/ must pass"
# every hit is printed, not the first 20
for i in $(seq 25); do printf 'see /%s/someone/x%d\n' home "$i"; done > "$H2/paths.txt"
git -C "$H2" add -A && git -C "$H2" commit -q -m paths
bash "$KIT/hygiene/run-hygiene.sh" "$H2" paths > "$BASE/hyg-all.log" 2>&1
n=$(grep -c '^paths.txt:' "$BASE/hyg-all.log")
[ "$n" -eq 25 ] && pass hygiene-all-hits || fail hygiene-all-hits "want 25 hit lines, got $n"

# ---- CI pins -------------------------------------------------------------------------
P=$BASE/prepo; mkdir -p "$P/.github/workflows"
cat > "$P/.github/workflows/lint.yml" <<'EOF'
env:
  OSS_CAD_SUITE_VERSION: '2026-01-01'
jobs:
  lint:
    steps:
      - name: Install OSS CAD Suite
        uses: YosysHQ/setup-oss-cad-suite@v4

      - name: run-lint
        run: bash run-lint.sh
EOF
bash "$KIT/ci/check-pins.sh" "$P" > "$BASE/pins.log" 2>&1
[ $? -eq 2 ] && pass pins-drift || fail pins-drift "want 2 findings (suite version, Verilator): $(tail -1 "$BASE/pins.log")"
sed -i "s/2026-01-01/$(. "$KIT/ci/pins.env"; echo "$OSS_CAD_SUITE_VERSION")/" "$P/.github/workflows/lint.yml"
python3 "$KIT/ci/pin-verilator.py" "$P/.github/workflows/lint.yml" &&
  bash "$KIT/ci/check-pins.sh" "$P" > "$BASE/pins2.log" 2>&1 && pass pins-fixed || fail pins-fixed "$(cat "$BASE/pins2.log")"
# a workflow env key that is no pin, set in the environment too (CI passes the
# top-level env: to every step), with spaces in its value: no finding
N=$BASE/nrepo; mkdir -p "$N/.github/workflows"
printf 'env:\n  HYGIENE_PATH_OK: '"'"'a b|c d'"'"'\njobs:\n  h:\n    steps:\n      - run: true\n' > "$N/.github/workflows/hygiene.yml"
env HYGIENE_PATH_OK="a b|c d" bash "$KIT/ci/check-pins.sh" "$N" > "$BASE/pins-env.log" 2>&1 && pass pins-env-not-pin || fail pins-env-not-pin "$(cat "$BASE/pins-env.log")"

# a workflow that runs only the verible phase needs no Verilator
V=$BASE/vrepo; mkdir -p "$V/.github/workflows"
printf 'jobs:\n  v:\n    steps:\n      - run: bash run-lint.sh verible\n' > "$V/.github/workflows/verible.yml"
bash "$KIT/ci/check-pins.sh" "$V" > "$BASE/pins3.log" 2>&1 && pass pins-verible-only || fail pins-verible-only "$(cat "$BASE/pins3.log")"
# ... also with Verilator named in a comment and the phase on a continued line;
# a Yosys-only run-lint.sh on the OSS CAD Suite needs none either; a verilator
# command on it does
cat > "$V/.github/workflows/verible.yml" <<'EOF'
jobs:
  v:
    steps:
      # the verilator phase runs in lint.yml
      - name: Install Verible
        run: curl -sSfL https://example.invalid/verible.tar.gz | tar -xz
      - run: |
          bash run-lint.sh \
            verible
EOF
cat > "$V/.github/workflows/yosys.yml" <<'EOF'
jobs:
  y:
    steps:
      - uses: YosysHQ/setup-oss-cad-suite@v4
      - run: |
          bash lint/run-lint.sh \
            yosys reset   # no verilator here
EOF
bash "$KIT/ci/check-pins.sh" "$V" > "$BASE/pins3b.log" 2>&1 && pass pins-named-only || fail pins-named-only "$(cat "$BASE/pins3b.log")"
printf '      - run: verilator --lint-only top.sv\n' >> "$V/.github/workflows/yosys.yml"
bash "$KIT/ci/check-pins.sh" "$V" > "$BASE/pins3c.log" 2>&1
[ $? -eq 1 ] && pass pins-verilator-cmd || fail pins-verilator-cmd "want 1 finding: $(cat "$BASE/pins3c.log")"


# the example workflows (qa-kit/ci/workflows) keep the kit's pins
E=$BASE/erepo; mkdir -p "$E/.github/workflows"; cp "$KIT"/ci/workflows/*.yml "$E/.github/workflows/"
bash "$KIT/ci/check-pins.sh" "$E" > "$BASE/pins4.log" 2>&1 && pass pins-examples || fail pins-examples "$(cat "$BASE/pins4.log")"

# ---- tier runner and doctor (qa-kit/tier): Python unittest, one line per test ----------
if python3 -c 'import sys; sys.exit(sys.version_info < (3, 10))' 2> /dev/null; then
  (cd "$HERE" && TMPDIR=$BASE python3 -B -m unittest -v test_tier test_envcheck) > "$BASE/tier.log" 2>&1
  rc=$?
  while read -r mod name st; do
    case $st in
      ok) pass "$mod:$name" ;;
      skipped*) skip "$mod:$name" "${st#skipped }" ;;
      *) fail "$mod:$name" "$st" ;;
    esac
  done < <(sed -n -E 's/^test_[A-Za-z0-9_]+ \(test_([a-z]+)\.([A-Za-z0-9_]+)\.test_([A-Za-z0-9_]+)\) \.\.\. (.*)$/\1 \2.\3 \4/p' "$BASE/tier.log")
  [ $rc -eq 0 ] || { fail tier-unittest "exit $rc"; sed -n '/^======/,$p' "$BASE/tier.log" | head -60; }
else
  skip tier "python3 older than 3.10"
fi

echo "PASS=$PASS FAIL=$FAIL SKIP=$SKIP"
[ "$FAIL" -eq 0 ]

# -----------------------------------------------------------------------------
# qa-kit: shared QA scripts of the Chili.CHIPS repos (see qa-kit/VERSION).
# Edit it in github.com/chili-chips/chili-qa-kit, never in a vendored copy;
# its sync/qa-kit-sync.sh deploys it.
# -----------------------------------------------------------------------------
