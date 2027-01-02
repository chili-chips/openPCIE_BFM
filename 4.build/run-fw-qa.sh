#!/bin/bash
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# Static checks of our C++ user code (3.sw/a7rc, 5.sim-regression/usercode),
# qa-kit's lite level (qa-kit/fw/fw-qa-lib.sh): cppcheck, clang-tidy
# (.clang-tidy), clang-format (report only: no .clang-format), reuse. No
# target build: the C++ builds with the benches. pcievhost, VProc and the
# patched ltssm.c are upstream's and stay out; their headers give the types.
#
# usage:  bash 4.build/run-fw-qa.sh [lite | step ...]    default: lite
# Tools: qa-kit/ci/pins.env. Output: OUT (default build/qa).
# Exit code: number of failed steps.

set -u
REPO=$(cd "$(dirname "$0")/.." && pwd)
. "${QA_KIT:-$REPO/qa-kit}/fw/fw-qa-lib.sh"

FW_SRCS="3.sw/a7rc/VUserMain2.cpp 3.sw/a7rc/a7rc_check.cpp 5.sim-regression/usercode/VUserMain1.cpp"
FW_CFLAGS="-I3.sw/a7rc -I3.sw/ltssm -isystem 1.upstream/vip/pcievhost/src -isystem 1.upstream/vip/vproc/code"
FW_TIDY_TARGET=x86_64-linux-gnu
FW_TIDY_ARGS="-std=c++17"
FW_SYSROOT_GCC=none   # a host build: clang's own headers
FW_CPPCHECK_ARGS="--std=c++17 --suppress=*:1.upstream/*"
fw_main "$@"
