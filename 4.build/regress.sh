#!/bin/bash
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# make regress: the RC model's tester over seeds 1 to SEEDS, JOBS at a time.
# Each seed runs in its own directory, DIR/<seed>/. It gets copies of the
# files the simulator reads from its working directory (FILES), and the
# packet display is off when QUIET is 1.
# Retries: a seed whose log has no result (the wall-clock limit, LIMIT
# seconds, or a crash) runs again, up to TRIES times. The test bench's own
# time limit does not: it would hang again.
# Output: one line per seed, then the checker's rules no seed checked. Exits
# 1 if any seed failed; each failed seed gets a file DIR/<seed>/failed.
# REGRESS_NA (environment): rules that cannot apply to this endpoint. Listed
# apart, not counted as unchecked (e.g. the Gen2 rules for a Gen1 endpoint).
#
# Usage: regress.sh SEEDS JOBS LIMIT TRIES QUIET DIR "FILES" -- simulator command...

set -u
seeds=$1 jobs=$2 limit=$3 tries=$4 quiet=$5 dir=$6 files=$7
shift 8
here=$PWD

rm -rf "$dir"
mkdir -p "$dir"

one() {
    local s=$1 d=$dir/$1 t
    shift
    mkdir -p "$d/hex"
    for f in $files; do
        if [ -e "$here/$f" ]; then
            cp -r "$here/$f" "$d/"
        fi
    done
    if [ "$quiet" = 1 ]; then
        printf '    000 000000000000\n    002 009999999999\n' > "$d/hex/ContDisps.hex"
    else
        cp "$here/hex/ContDisps.hex" "$d/hex/"
    fi
    for t in $(seq 1 "$tries"); do
        (cd "$d" && A7RC_SEED=$s timeout -k 30 "$limit" "$@" > regress.log 2>&1)
        echo $? > "$d/status"
        echo "$t" > "$d/tries"
        grep -a -q -E 'RC MODEL RESULT|time limit of' "$d/regress.log" && break
    done
}
export -f one
export dir files here quiet tries limit

seq 1 "$seeds" | xargs -P "$jobs" -I{} bash -c 'one "$@"' _ {} "$@"

fails=0
for s in $(seq 1 "$seeds"); do
    r=$(grep -a -m1 'RC MODEL RESULT' "$dir/$s/regress.log" 2>/dev/null)
    # A PASS with a Fatal: or Error: line beside it, or with the simulator's
    # exit status not 0, is a failure: the same verdict as make run
    bad=$(grep -a -c -E '^(Fatal|Error):' "$dir/$s/regress.log" 2>/dev/null)
    st=$(cat "$dir/$s/status" 2>/dev/null)
    t=$(cat "$dir/$s/tries" 2>/dev/null)
    echo "seed $s: ${r:-no result}$([ "${bad:-0}" != 0 ] && echo ", $bad Fatal/Error line(s)")$([ "${st:-1}" != 0 ] && echo ", exit ${st:-?}")$([ "${t:-1}" != 1 ] && echo ", try $t") ($dir/$s/regress.log)"
    { echo "$r" | grep -q PASS && [ "${bad:-0}" = 0 ] && [ "${st:-1}" = 0 ]; } || { fails=$((fails + 1)); touch "$dir/$s/failed"; }
done
# Rule coverage: the checks column of each seed's rule table, summed
awk -v na="${REGRESS_NA:-}" '
     BEGIN { split(na, a, " "); for (i in a) skip[a[i]] = 1 }
     $1 == "===>" && $2 ~ /^[A-Z]+\.[A-Z0-9-]+$/ && $4 ~ /^[0-9]+$/ { c[$2] += $4 }
     END { n = 0; m = 0; for (r in c) { if (r in skip) { x = x " " r; continue } m++; if (c[r] == 0) { z = z " " r; n++ } }
           if (length(c)) printf "%d of %d rules checked in no seed:%s%s\n", n, m, n ? z : " none",
                                 x != "" ? "; not applicable here:" x : "" }' \
    "$dir"/*/regress.log
echo "$fails of $seeds seeds failed"
[ $fails = 0 ]
