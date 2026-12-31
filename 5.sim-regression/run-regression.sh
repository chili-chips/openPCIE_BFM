#!/bin/bash
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# Regression, before a push (README.md, Self-test): every simulator in every
# configuration (SIMS x CONFIGS). Then on Verilator: 10 seeds, the
# single-purpose runs below and the mutants. Last, cocotb. Each run must end
# RC MODEL RESULT: PASS. At WRAP=x1 every simulator must print the same
# ===> lines.
# KNOWN: runs that fail on an open simulator issue. Such a run fails as known
# (its log shows the signature) without failing the list. A PASS is fine too
# ("known ... not hit").
# Prints one line per run, logs in work/logs/regression/. Exits 1 if a run
# fails otherwise.
# To add a simulator: SIM=<name> in the Makefile, the name in SIMS.
#
# Usage: bash run-regression.sh [make variables, e.g. SEED=2]

set -u
# A relative DUT_FILELIST or DUT_WRAPPER is taken from the caller's folder
for v in DUT_FILELIST DUT_WRAPPER; do
    p=${!v:-}
    [ -n "$p" ] && [ "${p#/}" = "$p" ] && export "$v=$PWD/$p"
done
cd "$(dirname "$0")"
LOG=work/logs/regression
mkdir -p $LOG
fails=0

SIMS=${SIMS:-"verilator icarus xsim"}   # JanusHDL on request (SIMS="... janushdl"): too slow for every regression
declare -A CONFIGS=(          # name: make variables
    [default]=""
    [x1]="WRAP=x1"
    [x1-a7rc]="WRAP=x1 A7RC=1"
    [x4]="LANES=4"
    [phy]="PHY=core"
    [x4-phy]="LANES=4 PHY=core"
    [a7rc]="A7RC=1"
    [gen1]="GEN=1"
)
ORDER="default x1 x1-a7rc x4 phy x4-phy a7rc gen1"

# sim:config: "issue|signature in the log (grep -E)". The signature is the
# message, not its line number, which moves with any edit of the file
SIG_X4="pcieVHostPipexN.sv:[0-9]+: error: A reference to a net or variable \(.l.\) is not allowed in a constant expression"
ICARUS_X4="iverilog#521, loop index on the outer dimension of a packed array|$SIG_X4"
# PHY=core runs on Icarus: pipe_mac_adapter.sv has its rules as immediate
# assertions there (`ifndef __ICARUS__). Icarus has no concurrent ones
# (iverilog#120)
declare -A KNOWN=(
    [icarus:x4]=$ICARUS_X4
    [icarus:x4-phy]=$ICARUS_X4
)

report() {  # name, seconds, pass (0/1), what, result, [known: "issue|signature"]
    local k=${6:-} st
    if [ $3 = 1 ]; then st=PASS; [ -z "$k" ] || st="PASS (known ${k%%|*} not hit)"
    elif [ -n "$k" ] && grep -a -q -E "${k#*|}" $LOG/$1.log; then st="known: ${k%%|*}"
    else st=FAIL; fails=$((fails + 1)); fi
    printf '%-20s %4d s  %-38s %s  (%s)\n' "$1" "$2" "$4" "$st" "$5"
}

run() {  # sim, config
    local n=$1-$2 t0=$SECONDS r ok=0
    make --no-print-directory run SIM=$1 ${CONFIGS[$2]} "${EXTRA[@]}" > $LOG/$n.log 2>&1
    r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/$n.log)
    case "$r" in *"RESULT: PASS"*) ok=1;; esac
    report $n $((SECONDS - t0)) $ok "SIM=$1 ${CONFIGS[$2]}" "${r:-no result}" "${KNOWN[$1:$2]:-}"
}

EXTRA=("$@")
for s in $SIMS; do for c in $ORDER; do run $s $c; done; done

# WRAP=x1 on every simulator: the same ===> lines (faults, rule counts,
# result). JanusHDL's end line may land inside a ===> line, so it is taken out
marks() { sed -z 's/simulation of tb ended at [^\n]*\n//' $1 | grep -a '===>'; }
d=""
for s in $SIMS; do
    diff -q <(marks $LOG/verilator-x1.log) <(marks $LOG/$s-x1.log) > /dev/null || d="$d $s"
done
if [ -z "$d" ]; then report sim-match 0 1 "WRAP=x1, every simulator" "the same ===> lines"
else report sim-match 0 0 "WRAP=x1, every simulator" "differ from Verilator:$d"; fi

t0=$SECONDS
make --no-print-directory regress SIM=verilator SEEDS=10 REGRESS_JOBS=4 "$@" > $LOG/regress.log 2>&1
r=$(grep -a 'seeds failed$' $LOG/regress.log)
case "$r" in "0 of "*) ok=1;; *) ok=0;; esac
report regress $((SECONDS - t0)) $ok "regress SIM=verilator SEEDS=10" "$r; $(grep -a 'checked in no seed' $LOG/regress.log)"

# Sustained load (make MIX=N, BURST=N): 1000 mix requests and 2400 posted writes on the serial line at +300 ppm
t0=$SECONDS
make --no-print-directory run SIM=verilator IFACE=serial PPM=300 MIX=1000 BURST=2400 "$@" > $LOG/load.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/load.log)
case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
report load $((SECONDS - t0)) $ok "IFACE=serial PPM=300 MIX=1000 BURST=2400" "${r:-no result}"

# Read soak (make SOAK=N): 2000 reads with Recoveries; seed 1 caught issue 85 (an Ack lost past sequence 2047)
t0=$SECONDS
make --no-print-directory run SIM=verilator "$@" SOAK=2000 SEED=1 > $LOG/soak.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/soak.log)
case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
report soak $((SECONDS - t0)) $ok "SOAK=2000 SEED=1" "${r:-no result}"

# Config reads among memory reads (make CFG_RACE=N): the silent-endpoint trigger, its stage alone
t0=$SECONDS
make --no-print-directory run SIM=verilator "$@" CASE=cfg-race CFG_RACE=4000 > $LOG/cfg-race.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/cfg-race.log)
case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
report cfg-race $((SECONDS - t0)) $ok "CASE=cfg-race CFG_RACE=4000" "${r:-no result}"
# Config reads during the endpoint's DMA (make CFG_DMA=N): its own writes and reads, steady, then in bursts
t0=$SECONDS
make --no-print-directory run SIM=verilator "$@" CASE=cfg-dma CFG_DMA=2000 > $LOG/cfg-dma.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/cfg-dma.log)
case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
report cfg-dma $((SECONDS - t0)) $ok "CASE=cfg-dma CFG_DMA=2000" "${r:-no result}"
# ... while the endpoint streams posted writes only, without pause: no Completion waits for later writes (TL.CPL-WAIT)
t0=$SECONDS
make --no-print-directory run SIM=verilator "$@" CASE=cfg-dma CFG_DMA=2000 CFG_DMA_C2H=1 > $LOG/cfg-c2h.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/cfg-c2h.log)
case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
report cfg-c2h $((SECONDS - t0)) $ok "CASE=cfg-dma CFG_DMA=2000 CFG_DMA_C2H=1" "${r:-no result}"
# ... the host ever slower (make rate-sweep): each Completion within 50 us at every pace (TL.CPL-WAIT)
t0=$SECONDS
make --no-print-directory rate-sweep RATE_SWEEP_OUT=$LOG/rate-sweep "$@" > $LOG/rate-sweep.log 2>&1 && ok=1 || ok=0
report rate-sweep $((SECONDS - t0)) $ok "rate-sweep (FC_RATE 4 to 70, GEN=1)" "$(tail -1 $LOG/rate-sweep.log)"
# Producer and consumer (make ORDER_PC=N): blocks, flags and counts; seeds 1-4, Gen2 then Gen1 (TL.ORDER-PC)
t0=$SECONDS
r=""; ok=1
for s in 1 2 3 4; do
    g=$([ $s -le 2 ] && echo 2 || echo 1)
    make --no-print-directory run SIM=verilator GEN=$g "$@" CASE=order-pc ORDER_PC=1000 SEED=$s > $LOG/order-pc-$s.log 2>&1
    grep -a -q 'RC MODEL RESULT: PASS' $LOG/order-pc-$s.log || ok=0
    r="$r$(grep -a -m1 -o 'order pc: [0-9]* reads.*checked, [0-9]* ahead' $LOG/order-pc-$s.log | sed 's/order pc: \([0-9]*\) reads.*, \([0-9]*\) blocks.*, \([0-9]*\) ahead/\1 reads, \2 blocks, \3 ahead/'); "
done
cat $LOG/order-pc-[1-4].log > $LOG/order-pc.log
report order-pc $((SECONDS - t0)) $ok "CASE=order-pc ORDER_PC=1000 SEED=1-4" "${r%; }"
# Host writes into BAR0 during the endpoint's reads (make BAR_DMA=N): H2C alone, with the writes, with D2a kept
t0=$SECONDS
make --no-print-directory run SIM=verilator "$@" CASE=bar-dma > $LOG/bar-dma.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/bar-dma.log)
case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
h2c=$(grep -a -o 'bar dma: [^:]*: H2C [0-9.]*' $LOG/bar-dma.log | sed 's/.* H2C //' | paste -sd/ -)
report bar-dma $((SECONDS - t0)) $ok "CASE=bar-dma" "${r:-no result}; H2C ${h2c:-?} MB/s: alone/passing/D2a"
# ... behind each host profile (RC_HOST): its read latency, Completion size
# and link; the model's own splits on the RCB (its self-check). cm5_rpi with
# the lab RC's Acks: the pcieVHost endpoint fails its 1000 (issue 70)
for p in max_perf cm5_rpi linux_pc; do
    t0=$SECONDS
    a=(); [ $p = cm5_rpi ] && a=(ACK=92)
    make --no-print-directory run SIM=verilator "$@" RC_HOST=$p "${a[@]}" CASE=bar-dma > $LOG/host-$p.log 2>&1
    r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/host-$p.log)
    case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
    h2c=$(grep -a -o 'bar dma: [^:]*: H2C [0-9.]*' $LOG/host-$p.log | sed 's/.* H2C //' | paste -sd/ -)
    report host-$p $((SECONDS - t0)) $ok "RC_HOST=$p ${a[*]} CASE=bar-dma" "${r:-no result}; H2C ${h2c:-?} MB/s: alone/passing/D2a"
done
# Non-posted credits held during the endpoint's DMA: its writes and Completions
# pass the read that waits (TL.NP-PASS); then Bus Master Enable 0 and D3hot
# with a read waiting: the write's Completion, no request (TL.CPL-WAIT,
# TL.REQ-BME, TL.REQ-D3). Then Transactions Pending: 1 with reads out, 0 once
# none are (CFG.TXN-PENDING). Seed 1: finite non-posted credits.
for c in np-pass bme-dma d3-dma txn-pend; do
    t0=$SECONDS
    make --no-print-directory run SIM=verilator "$@" CASE=$c SEED=1 > $LOG/$c.log 2>&1
    r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/$c.log)
    case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
    s=$(grep -a -m1 -o '\(np pass\|bme dma\|d3 dma\|txn pend\): [^;]*' $LOG/$c.log)
    report $c $((SECONDS - t0)) $ok "CASE=$c SEED=1" "${r:-no result}; ${s:-no stage line}"
done

# AER (CASE=aer, host_aer.h): 9 errors, each its status bit and Message
# (CFG.AER). The tenth, Malformed, needs Max_Payload_Size Supported below
# 512 bytes: the endpoint model has 512. Without AER (EP_AER=0) the stage
# skips. The camera (CASE=cam, cam_ov5647, filled to 200 MB/s): every word
# in place; its FIFO set below one TLP (128 bytes at MPS 256) must lose data
# (the planted bug). Firmware's pace, a posted credit every 30 us: a slow
# consumer, noted, not failed (FC.RETURN-10US). The CM5 soak, squeezed:
# every stall within the FIFO (SRC.OVERFLOW)
for v in "aer:CASE=aer SEED=1:AER: 9 errors caused, 0 not" "aer-off:CASE=aer SEED=1 EP_AER=0:AER: not tried" \
         "cam:CASE=cam SEED=1 MPS=256 CAM_MBS=200:Camera: cam_ov5647: .* 0 wrong" \
         "cam-fifo:CASE=cam SEED=1 MPS=256 CAM_FIFO=128:bytes lost to a full FIFO" \
         "bar-dma-slow:CASE=bar-dma BAR_DMA=16 EP_FC_NS=30000:Note: FC.RETURN-10US: slow consumer" \
         "cm5-soak:CASE=cm5-soak GEN=1:cm5 soak: .* stall"; do
    n=${v%%:*}; a=${v#*:}; want=${a#*:}; a=${a%%:*}
    t0=$SECONDS
    # shellcheck disable=SC2086
    make --no-print-directory run SIM=verilator "$@" $a > $LOG/$n.log 2>&1
    r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/$n.log)
    case "$n:$r" in
        cam-fifo:*"RESULT: FAIL"*) ok=1;;       # the planted bug, caught
        cam-fifo:*) ok=0;;
        *"RESULT: PASS"*) ok=1;;
        *) ok=0;;
    esac
    grep -a -q -E "$want" $LOG/$n.log || ok=0
    s=$(grep -a -m1 -o "$want[^;]*" $LOG/$n.log)
    report $n $((SECONDS - t0)) $ok "$a" "${r:-no result}; ${s:-no stage line}"
done

# Recovery.Idle without Idle data (make IDLE_TO=1): the endpoint times out to Recovery.RcvrLock (PL.IDLE-TO)
t0=$SECONDS
make --no-print-directory run SIM=verilator "$@" IDLE_TO=1 > $LOG/idle-to.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/idle-to.log)
case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
report idle-to $((SECONDS - t0)) $ok "IDLE_TO=1" "${r:-no result}"

# A disturbed link (make LOCK_TO=1 GEN=1): the endpoint's Recovery.RcvrLock times out to Configuration, LinkUp held
t0=$SECONDS
make --no-print-directory run SIM=verilator GEN=1 "$@" LOCK_TO=1 > $LOG/lock-to.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/lock-to.log)
case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
report lock-to $((SECONDS - t0)) $ok "GEN=1 LOCK_TO=1" "${r:-no result}"

# The lite profile (make PROFILE=lite): judges only what a Linux host uses. All other runs are full
t0=$SECONDS
make --no-print-directory run SIM=verilator "$@" PROFILE=lite > $LOG/lite.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/lite.log)
case "$r" in *"RESULT: PASS"*) grep -a -q 'Checker: profile lite:' $LOG/lite.log && ok=1 || ok=0;; *) ok=0;; esac
report lite $((SECONDS - t0)) $ok "PROFILE=lite" "${r:-no result}"

# Random header fields (CASE=headers, Headers()): Requester IDs off bus 0,
# Tags 0-255, any Byte Enables. Each Completion's Requester ID and Tag, the
# bytes as written, no Completion for a write
t0=$SECONDS
make --no-print-directory run SIM=verilator "$@" CASE=headers SEED=1 > $LOG/headers.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/headers.log)
case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
s=$(grep -a -m1 -o 'headers: [0-9]* writes[^;]*' $LOG/headers.log)
case "$s" in *" 0 wrong") ;; *) ok=0;; esac
report headers $((SECONDS - t0)) $ok "CASE=headers SEED=1" "${r:-no result}; ${s:-no stage line}"

# The testcases (make CASE=..., 3.sw/a7rc/README.md, Testcases), one run of
# these stages only. Each rule they need is checked at least once, none violated
t0=$SECONDS
make --no-print-directory run SIM=verilator "$@" CASE=ur,msi-be,msi-off,cpl-unexp,dllp-rsvd,mps-over,malformed,credits > $LOG/cases.log 2>&1
r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/cases.log)
ok=0
case "$r" in *"RESULT: PASS"*) ok=1
    for k in CFG.UR-DETECTED DL.RSVD-RX TL.MPS-SUPPORTED TL.MALFORMED TL.MSI; do
        grep -a -q -E "${k//./\\.} +[0-9.]+ +[1-9][0-9]* +0 " $LOG/cases.log || ok=0
    done;;
esac
report cases $((SECONDS - t0)) $ok "CASE=ur,msi-be,...,credits" "${r:-no result}"

# The checker's self-test: legal corners, no rule may fail. CASE=legal: the
# endpoint's UpdateFCs held 30 us, then two SKP Ordered Sets back to back at
# L0 entry (both "EP legal" lines). Then past false positives, each at its seed:
# a UR before a Function reset (pm-l1), DLLPs as a directed Loopback starts
# right after a speed change (loopback), DLLPs on the link at PERST# (perst), a
# count read as a round ends (order-pc)
for c in legal:1 pm-l1:2 loopback:3 perst:1 order-pc:2; do
    n=${c%%:*}; s=${c#*:}
    t0=$SECONDS
    make --no-print-directory run SIM=verilator "$@" CASE=$n SEED=$s > $LOG/legal-$n.log 2>&1
    r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/legal-$n.log)
    case "$r" in *"RESULT: PASS"*) ok=1;; *) ok=0;; esac
    if [ $n = legal ] && [ "$(grep -a -c '^===> EP legal' $LOG/legal-$n.log)" != 2 ]; then ok=0; fi
    report legal-$n $((SECONDS - t0)) $ok "CASE=$n SEED=$s" "${r:-no result}"
done

# Line noise (make NOISE=20): random symbols towards the endpoint, then the
# RC, with reads outstanding. The endpoint recovers through Recovery, LinkUp
# held (PL.NOISE). At the PIPE, then on the serial line (any 10-bit code:
# symbol lock lost)
for c in "noise:" "noise-serial:IFACE=serial"; do
    n=${c%%:*}; v=${c#*:}
    t0=$SECONDS
    make --no-print-directory run SIM=verilator $v "$@" NOISE=20 > $LOG/$n.log 2>&1
    r=$(grep -a -m1 'RC MODEL RESULT\|time limit' $LOG/$n.log)
    case "$r" in *"RESULT: PASS"*) grep -a -q -E 'PL\.NOISE +[0-9.]+ +[1-9][0-9]* +0 ' $LOG/$n.log && ok=1 || ok=0;; *) ok=0;; esac
    report $n $((SECONDS - t0)) $ok "$v NOISE=20" "${r:-no result}"
done

# The checker against broken endpoints (../4.build/mutants.py)
t0=$SECONDS
make --no-print-directory mutants SIM=verilator MUTANT_JOBS=6 > $LOG/mutants.log 2>&1 && ok=1 || ok=0
report mutants $((SECONDS - t0)) $ok "mutants" "$(grep -a 'mutants missed' $LOG/mutants.log)"


# Cocotb + cocotbext-pcie on openCologne-PCIE's RTL, or on DUT_FILELIST's.
# The RTL: OC_RTL, else the checkout this BFM is a submodule of
# (5.sim/vip/openPCIE_BFM), else ~/openCologne-PCIE. Skipped without
# cocotb-config or any of them. An OC_RTL given but missing fails
if [ -n "${DUT_FILELIST:-}" ]; then
    if command -v cocotb-config >/dev/null 2>&1; then
        t0=$SECONDS
        make --no-print-directory cocotb DUT_FILELIST="$DUT_FILELIST" ${DUT_WRAPPER+DUT_WRAPPER="$DUT_WRAPPER"} ${TOPLEVEL+TOPLEVEL="$TOPLEVEL"} > $LOG/cocotb.log 2>&1 && ok=1 || ok=0
        r=$(grep -aoE 'TESTS=[0-9]+ PASS=[0-9]+ FAIL=[0-9]+ SKIP=[0-9]+' $LOG/cocotb.log | paste -sd ';' - | sed 's/;/; /g')
        report cocotb $((SECONDS - t0)) $ok "cocotb (DUT_FILELIST)" "${r:-no TESTS= line, see cocotb.log}"
    else
        : > $LOG/cocotb.log
        report cocotb 0 0 "cocotb (DUT_FILELIST)" "no cocotb-config"
    fi
else
    oc_given=${OC_RTL:+1}
    OC_RTL=${OC_RTL:-$(cd ../../../.. && pwd)}
    [ -n "$oc_given" ] || [ -f "$OC_RTL/2.rtl/pcie_top.filelist" ] || OC_RTL=$HOME/openCologne-PCIE
    if [ -n "$oc_given" ] && [ ! -d "$OC_RTL" ]; then
        : > $LOG/cocotb.log
        report cocotb 0 0 "cocotb (OC_RTL)" "no $OC_RTL"
    elif command -v cocotb-config >/dev/null 2>&1 && [ -d "$OC_RTL" ]; then
        t0=$SECONDS
        make --no-print-directory cocotb OC_RTL="$OC_RTL" > $LOG/cocotb.log 2>&1 && ok=1 || ok=0
        r=$(grep -aoE 'TESTS=[0-9]+ PASS=[0-9]+ FAIL=[0-9]+ SKIP=[0-9]+' $LOG/cocotb.log | paste -sd ';' - | sed 's/;/; /g')
        report cocotb $((SECONDS - t0)) $ok "cocotb (OC_RTL)" "${r:-no TESTS= line, see cocotb.log}"
        # Its fault tests against planted bugs
        t0=$SECONDS
        make --no-print-directory cocotb-mutants OC_RTL="$OC_RTL" > $LOG/cocotb-mutants.log 2>&1 && ok=1 || ok=0
        report cocotb-mutants $((SECONDS - t0)) $ok "cocotb-mutants" "$(grep -a 'mutants missed' $LOG/cocotb-mutants.log)"
    elif [ "${COCOTB:-0}" = "1" ]; then
        : > $LOG/cocotb.log
        report cocotb 0 0 "cocotb (COCOTB=1)" "no cocotb-config or openCologne-PCIE (set OC_RTL)"
    else
        echo "cocotb: SKIPPED (no cocotb-config, or no openCologne-PCIE: set OC_RTL)"
    fi
fi

echo "regression: $fails failed"
[ $fails = 0 ]
