#!/bin/bash
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# Builds the co-simulation VIP from the upstream copies in 1.upstream/vip/:
# VProc, the pcieVHost PCIE model and mem_model (github.com/wyvernSemi;
# versions in 1.upstream/vip/README.md). It builds the DPI-C (Verilator,
# XSIM, JanusHDL) and VPI (Icarus) libraries and collects the headers and
# HDL. Then it prints the directory, for the make file:
#
#   VIP_DIR=$(bash 4.build/build-vip.sh)
#
#   $VIP_DIR/lib        libcosimlnx.a (VProc), libpcielnx.a (pcieVHost and
#                       mem_model.c, MemModelRead/MemModelWrite for
#                       f_mem_model.sv)
#   $VIP_DIR/include    their C/C++ headers; ltssm.h is 3.sw/ltssm/ltssm.h,
#                       the one ltssm.c and the user code compile with
#   $VIP_DIR/hdl        f_VProc.sv, f_mem_model.sv, pcieVHost*.sv, clkmux.sv,
#                       Serialiser.sv: no include files, no macros, no
#                       `timescale. They import 2.rtl/openPCIE_BFM_pkg.sv,
#                       compiled first
#   $VIP_DIR/vip.filelist  the HDL a bench compiles, after 2.rtl/bfm.filelist
#                       (paths relative to it; not f_mem_model.sv)
#
# Our changes: in 1.upstream/vip/ (4.build/vip-import.sh) and in patches in
# 1.upstream/patches/. pcievhost-speed.patch and vproc-coroutine.patch come
# in as VIP_PATCH and VPROC_PATCH (below); f_VProc.patch and
# f_mem_model.patch are always applied. This script changes nothing itself.
#
# VIP_PATCH: a patch on the pcieVHost C sources, core, PIPE wrapper,
# serialiser and clock mux (-p1, a/src/..., a/verilog/...), applied to a copy
# before the build. Default: pcievhost-speed.patch, for the Artix-7 RC model.
# VPROC_PATCH: a patch on VProc's C sources (default none). The make file
# passes both. ltssm.c is not in the libraries: the make file compiles
# 3.sw/ltssm/ltssm.c with the user code.
#
# The cache: VIP_BUILD (default ~/.cache/openPCIE_BFM/vip) names it. Builds go
# to VIP_BUILD.d, out of reach of an old build-vip.sh, which deletes VIP_BUILD
# itself. VIP_BUILD.d holds one directory per build, <stamp>. The stamp is the
# first 12 hex digits of a hash of 1.upstream/vip/, this script, the patches,
# the machine, the gcc version and the Icarus VPI header (if installed).
# So checkouts at different versions use different directories, and a built
# directory never changes.
# Building: into a temporary directory, renamed into place when complete.
# Checkouts building the same stamp at once wait for one build (flock on
# <stamp>.lock).
# Pruning: every use touches <stamp>/.used. A run removes other builds unused
# for VIP_KEEP_DAYS days (default 14) and the temporary directories of dead
# builds. Only in a directory this script created (marker .openpcie-bfm-vip).
# VIP_BUILD must be on a local disk, or on NFS with working locks: a share
# mounted without locking (nolock) locks only within one machine.
# The old single build, VIP_BUILD itself, is left. Once no checkout runs an
# old build-vip.sh, remove it by hand, e.g. rm -rf ~/.cache/openPCIE_BFM/vip
#
# Needs gcc, ar, flock and patch.
set -euo pipefail
die() { echo "build-vip.sh: $*" >&2; exit 1; }
for t in gcc ar flock patch; do
    command -v $t > /dev/null || die "needs $t"
done
HERE=$(cd "$(dirname "$0")" && pwd)
SRC=$(cd "$HERE/../1.upstream/vip" && pwd)
ROOT=$(realpath -m -- "${VIP_BUILD:-$HOME/.cache/openPCIE_BFM/vip}")   # absolute: callers cd
[ "$ROOT" != / ] || die "VIP_BUILD=/ is not a cache"
ROOT=$ROOT.d
KEEP_DAYS=${VIP_KEEP_DAYS:-14}
if ! [[ $KEEP_DAYS =~ ^[1-9][0-9]*$ ]]; then
    echo "build-vip.sh: VIP_KEEP_DAYS=$KEEP_DAYS is not a whole number of days >= 1, using 14" >&2
    KEEP_DAYS=14
fi
VIP_PATCH=${VIP_PATCH:-$HERE/../1.upstream/patches/pcievhost-speed.patch}   # the HDL needs it: openPCIE_BFM_pkg
VPROC_PATCH=${VPROC_PATCH:-}
# always applied: VProc's and mem_model's HDL without includes, macros or delays
VPROC_HDL_PATCH=$HERE/../1.upstream/patches/f_VProc.patch
MEM_HDL_PATCH=$HERE/../1.upstream/patches/f_mem_model.patch
LTSSM_H=$HERE/../3.sw/ltssm/ltssm.h   # the LTSSM helper's API: one header for all
ICA_INC=$(dirname "$(command -v iverilog 2>/dev/null || echo /usr/bin/iverilog)")/../include/iverilog
STAMP=$({ [ -n "$VIP_PATCH" ] && cat "$VIP_PATCH"; [ -n "$VPROC_PATCH" ] && cat "$VPROC_PATCH"
           cat "$0" "$VPROC_HDL_PATCH" "$MEM_HDL_PATCH" "$LTSSM_H"
           uname -m; gcc -dumpfullversion
           [ -f "$ICA_INC/vpi_user.h" ] && cat "$ICA_INC/vpi_user.h"
           (cd "$SRC" && find . -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum); } | sha256sum)
KEY=${STAMP:0:12}
OUT=$ROOT/$KEY
M64=; [ "$(uname -m)" = x86_64 ] && M64=-m64

# ---- the cache: lock, use, prune ----------------------------------------------
# ROOT/.lock: shared while a run checks and marks its build, exclusive while
# pruning. So a build is never removed between its check and its use.
# ROOT/<stamp>.lock: held while building that stamp. Free: no build running.
[ -d "$ROOT" ] || mkdir -p "$ROOT"
[ -n "$(ls -A "$ROOT")" ] || : > "$ROOT/.openpcie-bfm-vip"   # ours: may prune
exec 8<>"$ROOT/.lock"
# claim: OUT is complete; mark it used
claim() {
    local ok=1
    flock -s 8 || die "cannot lock $ROOT/.lock"
    if [ -f "$OUT/.built" ] && [ "$(cat "$OUT/.built")" = "$STAMP" ]; then
        touch "$OUT/.used"
        ok=0
    fi
    flock -u 8 || die "cannot unlock $ROOT/.lock"
    return $ok
}
# locked K CMD...: runs CMD only when no build of stamp K runs. It holds that
# lock meanwhile (fresh descriptor, -n), so no build can start on a lock file
# being removed. No lock file: no build either
locked() {
    local f=$ROOT/$1.lock; shift
    if [ -e "$f" ]; then ( exec 7<>"$f" && flock -n 7 && "$@" ) 2>/dev/null; else "$@"; fi
}
# prune: removes other builds unused for KEEP_DAYS days, and the temporary
# directories and locks of builds no longer running. Skipped while another
# run holds the cache
prune() {
    [ -f "$ROOT/.openpcie-bfm-vip" ] || return 0
    flock -n -x 8 || return 0
    local d n k
    local hex='^[0-9a-f]{12}$'
    for d in "$ROOT"/*; do
        n=${d##*/}
        if [ -d "$d" ] && [[ $n =~ $hex ]]; then
            [ "$n" != "$KEY" ] && [ -f "$d/.built" ] && [ "$(head -c 12 "$d/.built")" = "$n" ] &&
                [ -n "$(find "$d/.used" -maxdepth 0 -mmin +$((KEEP_DAYS * 1440)) 2>/dev/null)" ] &&
                rm -rf "$d"
        elif [ -d "$d" ] && [[ ${n%%.tmp.*} =~ $hex ]] && [ "${n%%.tmp.*}" != "$n" ]; then
            locked "${n%%.tmp.*}" rm -rf "$d" || :   # held: a build runs
        elif [ -f "$d" ] && [[ ${n%.lock} =~ $hex ]] && [ "${n%.lock}" != "$n" ]; then
            k=${n%.lock}
            [ ! -d "$ROOT/$k" ] && ! compgen -G "$ROOT/$k.tmp.*" > /dev/null && locked "$k" rm -f "$d" || :
        fi
    done
    flock -u 8 || die "cannot unlock $ROOT/.lock"
}
done_() { exec 9>&-; prune; echo "$OUT"; exit 0; }

claim && done_
while :; do                  # one build per stamp; the others wait, then use it
    exec 9<>"$OUT.lock"
    flock -x 9 || die "cannot lock $OUT.lock"
    # a prune may have removed the lock file meanwhile: hold the one on disk
    [ "$(stat -c %d:%i "$OUT.lock" 2>/dev/null)" = "$(stat -L -c %d:%i /dev/fd/9)" ] && break
done
claim && done_

B=$OUT.tmp.${HOSTNAME:-$(uname -n)}.$$   # built here, then renamed to OUT
trap 'rm -rf "$B"' EXIT
rm -rf "$B"
mkdir -p "$B"/{lib,include,hdl,obj}
CC=(gcc -c -O2 -g -fPIC $M64 "-fdebug-prefix-map=$B=$OUT")   # debug info names OUT
V=$SRC/vproc
P=$SRC/pcievhost
lf() { cat "$1"; }  # the copies are LF already

# PS: the pcieVHost C sources, patched with VIP_PATCH when given
PS=$P/src
PL=$P/verilog/lib
PV=$P/verilog/pcieVHost
if [ -n "$VIP_PATCH" ]; then
    mkdir -p "$B/pcievhost/verilog"
    cp -r "$P/src" "$B/pcievhost/"
    cp -r "$P/verilog/lib" "$P/verilog/pcieVHost" "$B/pcievhost/verilog/"
    patch -s -p1 -d "$B/pcievhost" < "$VIP_PATCH" >&2
    lf "$LTSSM_H" > "$B/pcievhost/src/ltssm.h"   # the one ltssm.c has
    PS=$B/pcievhost/src
    PL=$B/pcievhost/verilog/lib
    PV=$B/pcievhost/verilog/pcieVHost
fi
# VC: the VProc C sources, patched with VPROC_PATCH when given (vproc-coroutine:
# the user code as a coroutine on the simulator's thread)
VC=$V/code
if [ -n "$VPROC_PATCH" ]; then
    mkdir -p "$B/vproc"
    cp -r "$VC" "$B/vproc/"
    patch -s -p1 -d "$B/vproc" < "$VPROC_PATCH" >&2
    VC=$B/vproc/code
fi
# ---- VProc: libcosimlnx.a (DPI-C), headers, HDL --------------------------------
for f in VSched VUser; do
    "${CC[@]}" -I"$VC" -DVPROC_SV "$VC/$f.c" -o "$B/obj/$f.o"
done
ar cr "$B/lib/libcosimlnx.a" "$B"/obj/VSched.o "$B"/obj/VUser.o
for f in VProc.h VProcClass.h VProcIrqClass.h VSched_pli.h VUser.h; do
    lf "$VC/$f" > "$B/include/$f"
done
# f_VProc.sv with f_VProc.patch: openPCIE_BFM_pkg, no include, macro,
# `timescale or #0. VInit runs on an edge; Update is a plain non-blocking
# assignment
lf "$V/f_VProc.sv" > "$B/hdl/f_VProc.sv"
patch -s --no-backup-if-mismatch -p1 -d "$B/hdl" < "$VPROC_HDL_PATCH" >&2

# ---- mem_model: HDL (its C model, mem_model.c, is in pcieVHost: below) --------
# f_mem_model.sv with f_mem_model.patch: openPCIE_BFM_pkg
lf "$SRC/mem_model/f_mem_model.sv" > "$B/hdl/f_mem_model.sv"
patch -s --no-backup-if-mismatch -p1 -d "$B/hdl" < "$MEM_HDL_PATCH" >&2

# ---- pcieVHost: libpcielnx.a, headers, HDL, LTSSM helper ----------------------
# mem_model.c: the DPI-C MemModelRead, MemModelWrite that f_mem_model.sv calls
for f in codec mem mem_model pcie pcie_utils pcicrc32 displink; do
    "${CC[@]}" -I"$VC" -DVPROC_SV "$PS/$f.c" -o "$B/obj/$f.o"
done
ar cr "$B/lib/libpcielnx.a" "$B"/obj/{codec,mem,mem_model,pcie,pcie_utils,pcicrc32,displink}.o
for f in codec.h mem.h pci_express.h pcie.h pcieModelClass.h pcie_utils.h pcie_vhost_map.h; do
    lf "$PS/$f" > "$B/include/$f"
done
lf "$LTSSM_H" > "$B/include/ltssm.h"

# The HDL as VIP_PATCH leaves it: openPCIE_BFM_pkg, no include, macro or
# `timescale. No delay on registers (upstream's `RegDel) or inputs
# (`PcieVHostSampleDel), no clkmux self-test
for f in pcieVHost.sv pcieVHostPipex1.sv; do lf "$PV/$f" > "$B/hdl/$f"; done
for f in clkmux.sv Serialiser.sv; do lf "$PL/$f" > "$B/hdl/$f"; done

# vip.filelist: see the header. Not f_mem_model.sv: no bench instantiates
# it, and one that does names it itself (list format: 4.build/filelist.sh)
{ echo '// the VIP HDL (openPCIE_BFM 4.build/build-vip.sh), after 2.rtl/bfm.filelist'
  for f in f_VProc.sv clkmux.sv Serialiser.sv pcieVHost.sv pcieVHostPipex1.sv; do echo "hdl/$f"; done
} > "$B/vip.filelist"

# ---- Icarus: the same C models, over VPI instead of DPI-C ------------------------
#   libcosimica.a  VProc, its VPI table supplied by pcieVHost's veriuser.c
#   libpcieica.a   pcieVHost with veriuser.c and mem_model.c ($memread, $memwrite)
if [ -f "$ICA_INC/vpi_user.h" ]; then
    ICA="-DICARUS -DVPROC_PLI_VPI -DEXTERN_VPI_TABLE -D_REENTRANT -I$ICA_INC"
    for f in VSched VUser; do
        "${CC[@]}" -I"$VC" $ICA -Wno-int-to-pointer-cast "$VC/$f.c" -o "$B/obj/ica_$f.o"
    done
    ar cr "$B/lib/libcosimica.a" "$B"/obj/ica_VSched.o "$B"/obj/ica_VUser.o
    for f in codec mem mem_model pcie pcie_utils pcicrc32 displink veriuser; do
        "${CC[@]}" -Wno-incompatible-pointer-types -Wno-format -I"$VC" -I"$ICA_INC" \
            -DICARUS -DENABLE_MEM_PLI "$PS/$f.c" -o "$B/obj/ica_$f.o"   # ENABLE_MEM_PLI: $memread, $memwrite
    done
    ar cr "$B/lib/libpcieica.a" "$B"/obj/ica_{codec,mem,mem_model,pcie,pcie_utils,pcicrc32,displink,veriuser}.o
else
    echo "note: no Icarus VPI headers at $ICA_INC, Icarus libraries not built" >&2
fi

rm -rf "$B/obj"
cp "$SRC/README.md" "$B/VERSIONS.md"
echo "$STAMP" > "$B/.built"
# Into place in one step. A complete directory already there (a 12-digit
# clash) is kept and checked
[ -d "$OUT" ] && [ ! -f "$OUT/.built" ] && rm -rf "$OUT"   # no .built: never handed out
mv -T "$B" "$OUT" 2>/dev/null || rm -rf "$B"
claim || { echo "build-vip.sh: $OUT is not this build ($STAMP)" >&2; exit 1; }
done_

# -----------------------------------------------------------------------------
# Project:     openPCIE_BFM
# Description: PCIE simulation model on pcieVHost
# Version:     1.0
# Date:        2026
# -----------------------------------------------------------------------------
