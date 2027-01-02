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
# Then test_pipe_ltssm.py's: each breaks one LTSSM rule in the RC's or the
# EP's model (README.md, LTSSM); the PIPE checker must name it.
# Last test_pipe_ep.py's: our endpoints at the PIPE (README.md, Endpoints at
# the PIPE), each with a wrong Lane number, a wrong rate after a speed change,
# no EIEOS at 5.0 GT/s, or a TLP the RC drops at its PIPE (replayed: not
# lossless). With them test_pipe_ep_link.py's (step 4c): a line fault left
# out or changed (pipe_line.py), no Hot Reset echo, 8 TS1 with Disable Link,
# a retrain for a Hot Reset, a Completion wrong at the responder, or an
# UpdateFC forged higher on the line.
# Then test_pipe_rc.py's: our RC model at the PIPE (README.md, Root Complexes
# at the PIPE), each a bug in what the RC sends that only the endpoint sees,
# or in the endpoint's LTSSM on a line with faults (step 4b).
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

# bug              test                 rule          the model to react
PIPE_BUGS="
poll-ts1.ep        test_train           PL.TS-COUNT   cocotbext-openpcie-EP
ts2-count.rc       test_train           PL.TS-COUNT   cocotbext-openpcie-RC
idle-count.ep      test_packets         PL.TS-COUNT   cocotbext-openpcie-EP
rx8.ep             test_retrain         PL.TS-RX8     cocotbext-openpcie-EP
link-num.ep        test_train           PL.TS-FIELDS  cocotbext-openpcie-EP
sc-polling.rc      test_train           PL.TS-FIELDS  cocotbext-openpcie-RC
no-skp.rc          test_train           PL.SKP        cocotbext-openpcie-RC
ts-cut.rc          test_retrain         PL.OS-ONLY    cocotbext-openpcie-RC
skip-detect.ep     test_train           PL.DETECT     cocotbext-openpcie-EP
pkt-recovery.ep    test_packets         PL.L0-ONLY    cocotbext-openpcie-EP
speed32.rc         test_speed_change    PL.EIOS       cocotbext-openpcie-RC
eios-gen2.rc       test_speed_change    PL.EIOS       cocotbext-openpcie-RC
speed-idle.ep      test_speed_change    PL.EIOS       cocotbext-openpcie-EP
no-eieos.ep        test_speed_change    PL.EIEOS      cocotbext-openpcie-EP
speed-nobit.ep     test_retrain         PL.SPEED      cocotbext-openpcie-EP
no-fallback.rc     test_gen2_fallback   PL.SPEED      cocotbext-openpcie-RC
no-timeout.rc      test_link_down       PL.TIMEOUT    cocotbext-openpcie-RC
lock-cfg.rc        test_link_down       PL.TIMEOUT    cocotbext-openpcie-RC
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

# The PIPE suite: our RTL only. A checker names its MAC exactly
while read -r bug test rule who; do
    [ -n "$bug" ] || continue
    [ "$only" = ",," ] || [[ "$only" == *",$bug,"* ]] || continue
    t0=$SECONDS
    COCOTB_BUG=$bug make --no-print-directory sim DUT_FILELIST="$PWD/cocotb_pipe_link.f" \
        DUT_WRAPPER="$PWD/cocotb_pipe_link.sv" TOPLEVEL=cocotb_pipe_link COCOTB_TEST_MODULES=test_pipe_ltssm \
        COCOTB_TEST_FILTER="$test\$" SIM_BUILD=../work/cocotb_pipe COCOTB_RESULTS_FILE=$OUT/$bug.xml > $OUT/$bug.log 2>&1
    re="(AssertionError: ${rule//./\\.}: ${who}|\\[${who}\\] ${rule//./\\.}: )"
    if grep -a -q -E "$re" $OUT/$bug.log; then
        r="caught: $(grep -a -m1 -o -E "${re}.*" $OUT/$bug.log | sed -E 's/^AssertionError: //')"
    else
        missed=$((missed + 1))
        r="MISSED: no $rule failure from $who, see $OUT/$bug.log"
    fi
    printf '%-18s %3d s  %s\n' "$bug" $((SECONDS - t0)) "$r"
done <<< "$PIPE_BUGS"

# Our endpoints at the PIPE (test_pipe_ep.py, x1): a bug planted between the
# endpoint's MAC and its PHY (cocotb_pipe_fault.sv, the BFM wrapper), or in
# the RC's PIPE. bfm needs no openCologne-PCIE, ocp its OC_RTL
# ep   bug           test               rule          the model to react
EP_BUGS="
bfm    lane-num.ep   test_train_rw      PL.TS-FIELDS  pcieVHost-EP
bfm    rate.ep       test_speed_change  PL.SPEED      pcieVHost-EP
bfm    no-eieos.ep   test_speed_change  PL.EIEOS      pcieVHost-EP
bfm    drop.rc       test_train_rw      PL.LOSSLESS   cocotbext-openpcie-RC
ocp    lane-num.ep   test_train_rw      PL.TS-FIELDS  openCologne-EP
ocp    drop.rc       test_train_rw      PL.LOSSLESS   cocotbext-openpcie-RC
ocp    flip.rc2ep    test_line_bit_flips    DL.BAD-TLP     openCologne-EP
ocp    flip-dllp.ep2rc test_line_bit_flips  DL.BAD-DLLP    cocotbext-openpcie-RC
ocp    code.rc2ep    test_line_code_errors  PL.RX-ERR      openCologne-EP
ocp    code-tlp.rc2ep test_line_code_errors DL.RX-ERR-NAK  openCologne-EP
ocp    code-cpl.ep2rc test_line_code_errors DL.RX-ERR-NAK  cocotbext-openpcie-RC
ocp    code-extra.rc2ep test_line_code_errors LINK.CNT     openCologne-EP
ocp    skp-bad.rc2ep test_line_skp          PL.SKP-RX      openCologne-EP
ocp    rollover.ep2rc test_line_rollover    DL.ROLLOVER    openCologne-EP
ocp    hot-reset-echo.ep test_hot_reset     PL.HOT-RESET   openCologne-EP
ocp    no-reset.rc   test_hot_reset         CFG.RESET      openCologne-EP
ocp    disable-ts1.rc test_link_disable     PL.DISABLE     cocotbext-openpcie-RC
ocp    cpl-bc.ep     test_random_traffic    TL.CPL-FIELDS  openCologne-EP
ocp    cpl-data.ep   test_random_traffic    TL.CPL-DATA    openCologne-EP
ocp    cpl-tag.ep    test_random_traffic    TL.CPL-TAG     openCologne-EP
ocp    cpl-order.ep  test_random_traffic    TL.CPL-ORDER   openCologne-EP
ocp    fc-forge.rc2ep test_random_traffic   FC.OVERFLOW    openCologne-EP
"

while read -r ep bug test rule who; do
    [ -n "$ep" ] || continue
    [ "$only" = ",," ] || [[ "$only" == *",$ep.$bug,"* ]] || continue
    t0=$SECONDS
    tgt=pipe-$ep
    [ $ep = bfm ] && a=(BFM_LANES=1) || a=()
    COCOTB_BUG=$bug make --no-print-directory $tgt "$@" "${a[@]}" EP_TESTS="${test#test_}" \
        > $OUT/$ep.$bug.log 2>&1
    re="(AssertionError: ${rule//./\\.}: ${who}|\\[${who}\\] ${rule//./\\.}: )"
    if grep -a -q -E "$re" $OUT/$ep.$bug.log; then
        r="caught: $(grep -a -m1 -o -E "${re}.*" $OUT/$ep.$bug.log | sed -E 's/^AssertionError: //')"
    else
        missed=$((missed + 1))
        r="MISSED: no $rule failure from $who, see $OUT/$ep.$bug.log"
    fi
    printf '%-18s %3d s  %s\n' "$ep.$bug" $((SECONDS - t0)) "$r"
done <<< "$EP_BUGS"

# Our RC model at the PIPE (test_pipe_rc.py): no EIEOS from its MAC
# (cocotb_pipe_fault.sv), or a TLP it sent changed at the endpoint's input.
# Step 4b: the endpoint's LTSSM wrong on a line with faults. Step 4c: the
# endpoint's Acks late at x2, for the RC model's checker (its "**** CHECK"
# lines, who a7rc-checker)
# bug          test          rule           the model to react
RC_BUGS="
no-eieos.rc   firmware      PL.EIEOS       Artix-7-RC-model
cmd-bme.rc    firmware      CFG.COMMAND    cocotbext-openpcie-EP
cpl-la.rc     dma           TL.CPL-FIELDS  cocotbext-openpcie-EP
cpl-data.rc   dma           TL.CPL-DATA    cocotbext-openpcie-EP
polarity.ep   polarity      PL.POLARITY    cocotbext-openpcie-EP
reverse.ep    reversal      PL.STRIPE      cocotbext-openpcie-EP
narrow.ep     downtrain-x2  PL.WIDTH       cocotbext-openpcie-EP
gen1-ts.ep    gen1-ep       PL.TS-FIELDS   cocotbext-openpcie-EP
ack-late.ep   downtrain-x2  DL.ACK-LAT     a7rc-checker
"

while read -r bug test rule who; do
    [ -n "$bug" ] || continue
    [ "$only" = ",," ] || [[ "$only" == *",$bug,"* ]] || continue
    t0=$SECONDS
    COCOTB_BUG=$bug make --no-print-directory pipe-rc RC_TESTS=$test > $OUT/$bug.log 2>&1
    re="\\[${who}\\] ${rule//./\\.}: "
    [ "$who" = a7rc-checker ] && re="\\*\\*\\*\\* CHECK ${rule//./\\.} "
    if grep -a -q -E "$re" $OUT/$bug.log; then
        r="caught: $(grep -a -m1 -o -E "${re}.*" $OUT/$bug.log)"
    else
        missed=$((missed + 1))
        r="MISSED: no $rule failure from $who, see $OUT/$bug.log"
    fi
    printf '%-18s %3d s  %s\n' "$bug" $((SECONDS - t0)) "$r"
done <<< "$RC_BUGS"

echo "cocotb mutants missed: $missed"
[ $missed = 0 ]
