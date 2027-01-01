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

# the headers the benches compile against: the VIP with our patches
# (build-vip.sh, cached; it prints its directory), not 1.upstream's
VIP_DIR=${VIP_DIR:-$(bash "$REPO/4.build/build-vip.sh")} ||
  { echo "run-fw-qa.sh: build-vip.sh failed" >&2; exit 2; }
FW_SRCS="3.sw/a7rc/VUserMain2.cpp 3.sw/a7rc/a7rc_check.cpp 5.sim-regression/usercode/VUserMain1.cpp"
# the flags of 5.sim-regression/Makefile (DEFS, INCLPATHS, CPPSTD) for its
# default bench: Verilator (VPROC_SV: DPI-C, no vpi_user.h), LANES=1, GEN=2
FW_CFLAGS="-DVPROC -DVPROC_SV -DEXCLUDE_LTSSM -DEP_GEN=2 -DRC_GEN=2 -DA7RC_LITERAL=0 \
  -DLANE_REV_EP=1 -DLANE_REV_RC=0 -I5.sim-regression/usercode -I3.sw/a7rc -isystem $VIP_DIR/include"
FW_TIDY_TARGET=x86_64-linux-gnu
FW_TIDY_ARGS="-std=c++20"
FW_SYSROOT_GCC=none   # a host build: clang's own headers
FW_CPPCHECK_CXXSTD=c++20
# hook macros only some benches define (#include A7RC_EP_EXPECT, the
# cocotb pipe-rc cases): no default build has them, so cppcheck leaves
# those configurations out. The VIP and 1.upstream are upstream's
FW_CPPCHECK_ARGS="-UA7RC_EP_EXPECT -UA7RC_EP_CASES -UEP_CASE_LIST -UEP_CASE_RUN \
  --suppress=*:1.upstream/* --suppress=*:$VIP_DIR/*"
fw_main "$@"
