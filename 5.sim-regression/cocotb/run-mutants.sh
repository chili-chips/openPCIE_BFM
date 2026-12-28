#!/bin/bash
# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause
#
# Planted bugs for test_dll_rc.py's fault tests (README.md, Faults). Each one
# leaves a fault out on one wire, or for dup sends a new TLP instead;
# replay-timer narrows the EP's replay window to 1-1.5 times Table 3-4. Its
# test must fail and name the rule and the model that should have reacted:
# in an assertion, or in a checker's list ([openCologne-EP] DL.REPLAY: ...).
# One line per bug, logs in ../work/cocotb_mutants/. Exits 1 if one is missed.
#
# Usage: bash run-mutants.sh [make variables, e.g. OC_RTL=...]
#        SELFTEST_BUG=name[,name] runs those only

set -u
cd "$(dirname "$0")"
OUT=../work/cocotb_mutants
mkdir -p $OUT

# bug              test                     rule          the model to react
BUGS="
bad-lcrc.rc2ep     test_fault_bad_lcrc      DL.BAD-TLP    openCologne-PCIE
bad-lcrc.ep2rc     test_fault_bad_lcrc      DL.BAD-TLP    cocotbext-openpcie
drop.rc2ep         test_fault_dropped_tlp   DL.REPLAY     cocotbext-openpcie
drop.ep2rc         test_fault_dropped_tlp   DL.REPLAY     openCologne-PCIE
drop-gap.rc2ep     test_fault_dropped_tlp   DL.BAD-TLP    openCologne-PCIE
drop-gap.ep2rc     test_fault_dropped_tlp   DL.BAD-TLP    cocotbext-openpcie
dup.rc2ep          test_fault_duplicate     DL.DUPLICATE  openCologne-PCIE
dup.ep2rc          test_fault_duplicate     DL.DUPLICATE  cocotbext-openpcie
held-ack.rc2ep     test_fault_held_acks     DL.REPLAY     openCologne-PCIE
held-ack.ep2rc     test_fault_held_acks     DL.REPLAY     cocotbext-openpcie
replay-timer.ep2rc test_fault_held_acks     DL.REPLAY     openCologne-PCIE
bad-dllp-fc.rc2ep  test_fault_bad_dllp_crc  DL.BAD-DLLP   openCologne-PCIE
bad-dllp-fc.ep2rc  test_fault_bad_dllp_crc  DL.BAD-DLLP   cocotbext-openpcie
bad-dllp-ack.rc2ep test_fault_bad_dllp_crc  DL.BAD-DLLP   openCologne-PCIE
bad-dllp-ack.ep2rc test_fault_bad_dllp_crc  DL.BAD-DLLP   cocotbext-openpcie
"

only=",${SELFTEST_BUG:-},"
missed=0
while read -r bug test rule who; do
    [ -n "$bug" ] || continue
    [ "$only" = ",," ] || [[ "$only" == *",$bug,"* ]] || continue
    t0=$SECONDS
    COCOTB_BUG=$bug make --no-print-directory sim "$@" DUT_WRAPPER="$PWD/cocotb_dll_tl_trn_wrap.sv" \
        COCOTB_TEST_MODULES=test_dll_rc COCOTB_TEST_FILTER="$test\$" SIM_BUILD=../work/cocotb_dll \
        COCOTB_RESULTS_FILE=$OUT/$bug.xml > $OUT/$bug.log 2>&1
    re="(AssertionError: |\\[${who%%-*}[^]]*\\] )${rule//./\\.}: "
    if grep -a -q -E "AssertionError: ${rule//./\\.}: ${who}|\\[${who%%-*}[^]]*\\] ${rule//./\\.}: " $OUT/$bug.log; then
        r="caught: $(grep -a -m1 -o -E "${re}.*" $OUT/$bug.log | sed -E 's/^AssertionError: //')"
    else
        missed=$((missed + 1))
        r="MISSED: no $rule failure from $who, see $OUT/$bug.log"
    fi
    printf '%-18s %3d s  %s\n' "$bug" $((SECONDS - t0)) "$r"
done <<< "$BUGS"

echo "cocotb mutants missed: $missed"
[ $missed = 0 ]
