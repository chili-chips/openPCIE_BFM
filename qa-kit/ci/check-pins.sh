#!/bin/bash
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# qa-kit: a repo's CI against the kit's pins (pins.env).
#   - every pin variable a workflow sets (env: KEY: value) has the kit's value;
#     the old names (XPACK_GCC, RISCV_GCC_VERSION) count as XPACK_VERSION,
#     RISCV_GCC_SHA256 as XPACK_SHA256
#   - a workflow that runs Verilator (run-lint.sh, run-lintcrux.sh, a Verilator
#     sim) builds the pinned one (VERILATOR_REV), not the OSS CAD Suite's
#   - a workflow that installs the JanusHDL/xPack/Arm/LintCrux download checks
#     its SHA-256
#
# usage:  bash check-pins.sh [repo]      default: the repo this kit sits in
# Exit status: the number of findings.
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "${1:-$HERE/../..}" && pwd)
. "$HERE/pins.env"
# only the keys of pins.env are pins: a workflow env key that is also set in
# the environment (CI passes the top-level env: to every step) is none
PIN_KEYS=" $(sed -n 's/^\([A-Z][A-Z0-9_]*\)=.*/\1/p' "$HERE/pins.env" | tr '\n' ' ')"
n=0
finding() { echo "$1"; n=$((n + 1)); }
shopt -s nullglob
for wf in "$REPO"/.github/workflows/*.yml "$REPO"/.github/workflows/*.yaml; do
  rel=${wf#"$REPO"/}
  while IFS= read -r line; do
    key=${line%%:*}; key=${key// /}
    val=${line#*:}; val=${val%%#*}; val=$(echo "$val" | tr -d "\"' ")
    case $key in
      XPACK_GCC|RISCV_GCC_VERSION) want_key=XPACK_VERSION ;;
      RISCV_GCC_SHA256) want_key=XPACK_SHA256 ;;
      *) want_key=$key ;;
    esac
    case $PIN_KEYS in *" $want_key "*) ;; *) continue ;; esac
    want=${!want_key:-}
    [ -n "$want" ] || continue
    [ "$val" = "$want" ] || finding "$rel: $key is $val, the kit pins $want_key=$want"
  done < <(grep -E '^  [A-Z][A-Z0-9_]*: ' "$wf")
  # Verilator runs: run-lintcrux.sh, a verilator command, or run-lint.sh with
  # no phase list (all phases) or one that names verilator. Read from the
  # steps with comments left out and continued lines joined, and only in a
  # workflow that installs a Verilator (the OSS CAD Suite, apt): a name in a
  # comment or a path is no run
  steps=$(sed -e 's/^[[:space:]]*#.*//' -e 's/[[:space:]]#.*//' "$wf" | sed -e ':a' -e '/\\$/{N;s/\\\n//;ba}')
  uses=0
  grep -q -E 'run-lintcrux\.sh|(^|[[:space:];&|(])verilator([[:space:]]|$)' <<< "$steps" && uses=1
  grep -q -E 'run-lint\.sh *("|$)|run-lint\.sh[^|;&]*[[:space:]]verilator([[:space:]]|"|$)' <<< "$steps" && uses=1
  grep -q -E 'setup-oss-cad-suite|oss-cad-suite-linux|apt(-get)? +install[^|;&]*[[:space:]]verilator' <<< "$steps" ||
    uses=0
  if [ $uses -eq 1 ] && ! grep -q -E '^  VERILATOR_REV:' "$wf"; then
    finding "$rel: runs Verilator without building the pinned one (VERILATOR_REV=$VERILATOR_REV): the OSS CAD Suite's is another revision"
  fi
  for t in JANUSHDL:janushdl XPACK:riscv-none-elf-gcc ARMGCC:arm-none-eabi-gcc LINTCRUX:lintcrux; do
    v=${t%%:*}; pat=${t#*:}
    if grep -q -E "releases/download.*$pat|$pat-.*\.tar" "$wf" && ! grep -q -E "sha256sum -c|${v}_SHA256" "$wf"; then
      finding "$rel: downloads $pat without a SHA-256 check"
    fi
  done
done
echo "check-pins: $n finding(s) in $REPO/.github/workflows"
exit $n
