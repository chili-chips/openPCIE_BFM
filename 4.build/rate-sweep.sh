#!/bin/bash
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# make rate-sweep: config reads while the endpoint streams posted writes
# (CfgDma(), CFG_DMA_C2H=1), the host taking them ever slower. One run per
# FC_RATE, the RC freeing a credit every N symbol times: N=4 takes them at
# the link's rate, N=50 at about 80 MB/s at 2.5 GT/s. Shared by
# openPCIE_BFM (5.sim-regression) and the endpoint projects.
#
# A Completion waits only for the posted writes queued before its request
# (2.4.1, D2a). With a TX queue of Q bytes ahead of it, drained at R MB/s,
# it waits about T_BASE + Q / R us. So below R_LIM = Q / (CTO - T_BASE) a
# full queue outlasts the shortest Completion Timeout, CTO = 50 us (2.8): a
# physical limit of D2a, not a bug.
# Each run, judged on its own:
#   - RC MODEL RESULT: PASS and the command's exit 0 (make run's verdict:
#     no Fatal:/Error: line either). The runs take CFG_DMA_LIMIT_US=LIMIT_US, so a
#     wait past CTO fails here, not there; every other rule judges as always
#   - no "stream stopped": a Completion that waited 2.18 ms is unbounded
#   - the longest wait under CTO (TL.CPL-WAIT). Over it only below R_LIM,
#     and within the bound: an expected over-limit, "over limit"
#   - with --bound: the longest wait at most (T_BASE + Q / R) x (1 + TOL)
# Q, T_BASE and TOL are the endpoint's: other endpoints differ. Without
# --bound only the CTO counts, unless --limit-mbps names R_LIM.
# Prints a table, writes it as OUT/rate-sweep.csv, logs in OUT/fc<N>.log.
#
# Usage: rate-sweep.sh [options] -- command ...
#   The command runs one simulation in the current folder; the script adds
#   FC_RATE=N CFG_DMA_LIMIT_US=LIMIT_US to it, and puts N for each %R in it.
#   --rates "4 20 ..."  FC_RATE values (default "4 20 24 30 36 42 48 56 64 70")
#   --bound             check the bound (default: the CTO only)
#   --q BYTES           the endpoint's TX queue (default 4096)
#   --tbase US          the wait with an empty queue (default 3.4)
#   --tol PCT           over the bound allowed (default 30)
#   --limit-mbps M      R_LIM without --bound (default: none, CTO always)
#   --cto US            the Completion Timeout (default 50)
#   --limit-us US       the runs' CFG_DMA_LIMIT_US (default 2000)
#   --jobs N            runs side by side after the first, which builds (default 1;
#                       only where runs share no files)
#   --out DIR           logs and CSV (default work/logs/rate-sweep)
# Exits 1 if a run fails.

set -u
RATES="4 20 24 30 36 42 48 56 64 70"
BOUND=0 Q=4096 TBASE=3.4 TOL=30 LIM_MBPS= CTO=50 LIMIT_US=2000 JOBS=1 OUT=work/logs/rate-sweep
while [ $# -gt 0 ]; do
    case $1 in
        --rates) RATES=$2; shift 2;;
        --bound) BOUND=1; shift;;
        --q) Q=$2; shift 2;;
        --tbase) TBASE=$2; shift 2;;
        --tol) TOL=$2; shift 2;;
        --limit-mbps) LIM_MBPS=$2; shift 2;;
        --cto) CTO=$2; shift 2;;
        --limit-us) LIMIT_US=$2; shift 2;;
        --jobs) JOBS=$2; shift 2;;
        --out) OUT=$2; shift 2;;
        --) shift; break;;
        *) echo "rate-sweep: unknown option $1" >&2; exit 2;;
    esac
done
[ $# -gt 0 ] || { echo "rate-sweep: no command (-- command ...)" >&2; exit 2; }
mkdir -p "$OUT"

one() {  # FC_RATE: the run, its log
    local r=$1 a=() x
    for x in "${CMD[@]}"; do a+=("${x//%R/$r}"); done
    "${a[@]}" FC_RATE=$r CFG_DMA_LIMIT_US=$LIMIT_US > "$OUT/fc$r.log" 2>&1
    echo $? > "$OUT/fc$r.rc"
}
CMD=("$@")
set -- $RATES
one $1
shift
n=0
for r in "$@"; do
    one $r &
    n=$((n + 1))
    [ $n -lt $JOBS ] || { wait -n; n=$((n - 1)); }
done
wait

# R_LIM: from the bound, or as given
if [ $BOUND = 1 ]; then RLIM=$(awk -v q=$Q -v t=$TBASE -v c=$CTO 'BEGIN { printf "%.1f", q / (c - t) }')
else RLIM=${LIM_MBPS:-0}; fi
fails=0
CSV=$OUT/rate-sweep.csv
echo "fc_rate,mb_s,wait_min_us,wait_mean_us,wait_max_us,bound_us,verdict" > $CSV
printf '%-8s %8s %9s %9s %9s %9s  %s\n' FC_RATE MB/s min_us mean_us max_us bound_us verdict
for r in $RATES; do
    log=$OUT/fc$r.log
    lat=$(grep -a -m1 'cfg dma: .* Completions in' $log | sed -n 's/.*Completions in \([0-9]*\) to \([0-9]*\) ns (mean \([0-9]*\)).*/\1 \2 \3/p')
    mbs=$(grep -a -m1 'MB/s C2H' $log | sed -n 's/.*: \([0-9.]*\) MB\/s C2H.*/\1/p')
    res=$(grep -a -m1 'RC MODEL RESULT\|time limit' $log)
    v=$(awk -v lat="$lat" -v r="${mbs:-0}" -v q=$Q -v t=$TBASE -v tol=$TOL -v cto=$CTO -v b=$BOUND -v rlim=$RLIM \
            -v pass="$(case "$res:$(cat $OUT/fc$r.rc 2>/dev/null)" in *"RESULT: PASS"*:0) echo 1;; *) echo 0;; esac)" \
            -v stop="$(grep -a -c 'the stream stopped' $log)" 'BEGIN {
        split(lat, l, " ")
        mn = l[1] / 1000; mx = l[2] / 1000; me = l[3] / 1000
        bd = (r > 0) ? t + q / r : 0
        if (stop > 0)                 v = "FAIL: unbounded (the stream stopped)"
        else if (lat == "" || r <= 0) v = "FAIL: no result"
        else if (!pass)               v = "FAIL: the run failed"
        else if (b && mx > bd * (1 + tol / 100)) v = "FAIL: over the bound"
        else if (mx <= cto)           v = "pass"
        else if (r < rlim)            v = "over limit (expected: R < " rlim " MB/s)"
        else                          v = "FAIL: over " cto " us"
        printf "%.1f %.2f %.2f %.2f %s %s", r, mn, me, mx, b ? sprintf("%.1f", bd) : "-", v
    }')
    set -- $v
    printf '%-8s %8s %9s %9s %9s %9s  %s\n' $r $1 $2 $3 $4 $5 "${v#* * * * * }"
    echo "$r,$1,$2,$3,$4,$5,${v#* * * * * }" >> $CSV
    case "$v" in *FAIL*) fails=$((fails + 1));; esac
done
[ $BOUND = 1 ] && echo "bound: $TBASE us + $Q bytes / R, +$TOL%; R_LIM $RLIM MB/s at $CTO us"
echo "rate sweep: $fails failed"
[ $fails = 0 ]
