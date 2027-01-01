# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# qa-kit firmware QA engine: the C/C++ checks of every repo with firmware, in
# two levels. The repo's run-fw-qa.sh sets the configuration below, may define
# steps of its own (do_<name>, also to replace a kit step), sources this file
# and calls fw_main "$@".
#
#   lite   every push and PR, minutes: format cppcheck tidy build size reuse
#   heavy  "emulation on the PC": the firmware's logic built for the host and
#          run there, hardware stubbed or modelled; before a release, nightly,
#          or when firmware logic changes: host host-san olevels interop
#          (valgrind on request)
#
# usage:  bash run-fw-qa.sh                the lite steps (or FW_STEPS)
#         bash run-fw-qa.sh heavy          the heavy steps
#         bash run-fw-qa.sh lite heavy     both
#         bash run-fw-qa.sh tidy olevels   some steps
# Exit status: the number of failed steps (of FW_GATE_STEPS, when set).
#
# Lite steps
#   format    clang-format: FW_FORMAT=gate (default) checks FW_FORMAT_FILES
#             whole, FW_FORMAT=report reports the lines changed since BASE. A
#             repo with no .clang-format is reported against clang-format's
#             default style, never failed
#   cppcheck  cppcheck on FW_SRCS (or FW_COMPDB), our code only
#   tidy      clang-tidy on FW_SRCS (or FW_COMPDB), the repo's .clang-tidy
#             (qa-kit/fw/clang-tidy.base is the common set); any warning fails
#   build     FW_BUILD at each level of FW_LITE_OLEVELS (default Os O1 O2;
#             Os, FW_OLEVEL_REF, is the shipped one), FW_WARN in the C
#             flags: warnings, time and size per level. A level that
#             overflows the target memory "does not fit": reported, a
#             failure only for a level in FW_OLEVEL_REQUIRED
#   size      FW_SIZE_CHECKS: "<elf> <max text> <max data+bss>" per line,
#             bytes; "-" as a max reports only
#   reuse     reuse lint, when the repo has REUSE.toml
# Heavy steps
#   host      every host suite (FW_HOST_SUITES), plain build, at FW_HOST_OPT
#   host-san  the same suites with FW_SANITIZE (ASan + UBSan, every report
#             fatal). Suppressions: FW_ASAN_SUPP, FW_UBSAN_SUPP, FW_LSAN_SUPP,
#             a comment line with the reason right above every entry
#   olevels   each level of FW_OLEVELS (default O0 O1 O2 Os) against
#             FW_OLEVEL_REF (Os, as shipped): the host suites built at
#             that level, FW_BUILD at that level and FW_OLEVEL_RUN on it
#             (a short simulation or ISS run).
#             Every output, normalised by FW_OLEVEL_SED, must equal the
#             reference level's; a difference fails, with a diff. Size per
#             level (FW_OLEVEL_ELF). A target build that overflows its memory
#             "does not fit": a failure only for a level in FW_OLEVEL_REQUIRED
#   interop   FW_INTEROP: shell commands against a reference (e.g. a Python
#             model of a protocol), one per line; each must exit 0
#   valgrind  on request only: FW_VALGRIND, commands (a host test binary, a
#             Verilator model) one per line, under valgrind, at most
#             FW_VALGRIND_TIMEOUT seconds each (default 1800)
#
# Configuration
#   REPO                the repository; commands run there
#   FW_SRCS, FW_DIR     our sources, relative to FW_DIR (default REPO)
#   FW_CFLAGS           compile flags for the analysers: -D, -I, -isystem
#   FW_COMPDB           a compile_commands.json instead of FW_SRCS/FW_CFLAGS
#   FW_TIDY_TARGET      clang target (default riscv32-unknown-elf), and
#   FW_TIDY_ARGS        its extra arguments (-march=... -mabi=...)
#   FW_SYSROOT_GCC      cross gcc whose include dirs clang-tidy gets (default
#                       riscv-none-elf-gcc); FW_SYSROOT_GCC_ARGS its -march
#                       flags (the multilib); FW_SYSINC_DROP dirs left out,
#                       a regex (default gcc's own include, include-fixed)
#   FW_CPPCHECK_STD     cppcheck --std of C files (default c99),
#                       FW_CPPCHECK_CXXSTD of C++ files (default c++17);
#                       FW_CPPCHECK_ARGS more (--platform, -D,
#                       --suppress=*:<vendor dir>/*). cppcheck also checks
#                       every #ifdef configuration: a hook macro another
#                       project defines (#include HOOK) is a syntaxError
#                       there; -UHOOK leaves that configuration out
#   FW_FORMAT           gate (default) or report; FW_FORMAT_FILES (FW_SRCS)
#   FW_BUILD            a command (eval'd in REPO, repo functions allowed)
#                       that builds the target into $FW_BLD at $FW_OPT
#                       (-Os, -O1, ...), adding $FW_WARN to the C flags, e.g.
#                       make -C fw BLD="$FW_BLD" OPT="$FW_OPT" XCFLAGS="$FW_WARN"
#   FW_NOFIT_RE         grep -E regex of the build's own "does not fit" line,
#                       next to the linker's region messages (a linker
#                       ASSERT, a size check of the repo's)
#   FW_WERROR           1: FW_WARN has -Werror (default -Wall -Wextra only)
#   FW_SIZE             size tool (default riscv-none-elf-size)
#   FW_HOST_SUITES      the host suites (below)
#   FW_HOST_CC          default cc; FW_HOST_STD (default gnu11, empty: none);
#                       FW_HOST_CFLAGS every suite's flags; FW_HOST_OPT
#                       (default -O1); FW_HOST_TIMEOUT seconds (default 300)
#   FW_SANITIZE         default -fsanitize=address,undefined
#                       -fno-sanitize-recover=all
#   FW_LITE_OLEVELS     the build step's levels (default "Os O1 O2"; keep
#                       only Os when the others add over a minute in CI)
#   FW_OLEVELS          default "O0 O1 O2 Os"; FW_OLEVEL_REF default Os
#   FW_OLEVEL_RUN       command run on each level's build ($FW_BLD, $FW_OPT)
#   FW_OLEVEL_SED       sed -E script: strips what may differ per level
#                       (timestamps, addresses, clock counts)
#   FW_OLEVEL_ELF       the image in $FW_BLD whose size is reported
#   FW_OLEVEL_REQUIRED  levels that must fit (default FW_OLEVEL_REF)
#   FW_STEPS            the default steps (default: lite); FW_LITE_STEPS and
#                       FW_HEAVY_STEPS what lite and heavy stand for
#   FW_GATE_STEPS       the steps whose failures count (lite and heavy allowed;
#                       default all, "none": report only); the others
#                       print REPORT, not FAIL, and keep the exit status 0
#   OUT                 outputs (default REPO/build/qa)
#
# A host suite is a name in FW_HOST_SUITES. The kit builds it from
#   HOST_SRCS_<name>    its sources: the test, the code under test, the stubs
#                       or models of the hardware (REPO-relative)
#   HOST_CFLAGS_<name>  its -I/-D flags (after FW_HOST_CFLAGS)
#   HOST_ARGS_<name>    arguments of the test binary
# with <name> spelt with _ for every character but A-Z a-z 0-9 _. A name with
# no HOST_SRCS_<name> is a REPO-relative directory with a Makefile: make
# clean, then make SANITIZE="<flags>" OPT="<level>" test, with OUT unset and
# FW_SUITE_OUT its own output folder (one per suite, step and level). The
# test's exit status is the verdict; olevels also compares its standard
# output.
# Tool pins: qa-kit/ci/pins.env.

KIT_FW=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

# the pins (qa-kit/ci/pins.env), unless the caller set them
while IFS='=' read -r _k _v; do
  [ -n "${!_k:-}" ] || printf -v "$_k" '%s' "$_v"
done < <(grep -E '^[A-Z][A-Z0-9_]*=' "$KIT_FW/../ci/pins.env" 2>/dev/null)
unset _k _v

fw_fails=""; fw_nfail=0; fw_reports=""; fw_step=""; fw_gate=""
# a failure of a step outside FW_GATE_STEPS is reported, not counted
fail() {
  if [ -z "$fw_gate" ] || [ -z "$fw_step" ] || [[ " $fw_gate " == *" $fw_step "* ]]; then
    fw_fails="$fw_fails${fw_fails:+;} $1"; fw_nfail=$((fw_nfail + 1)); echo "FAIL: $1"
  else
    fw_reports="$fw_reports${fw_reports:+;} $1"; echo "REPORT: $1 (not in FW_GATE_STEPS)"
  fi
}
na() { echo "$1: not applicable ($2)"; }

# the version a tool must have (pins.env), or a FAIL: another version reports
# other findings
fw_pin() {  # $1 tool, $2 its --version line pattern
  local v
  v=$("$1" --version 2>&1 | head -3)
  printf '%s\n' "$v" | grep -q -- "$2" || { fail "$1: need $2, found: $(printf '%s' "$v" | head -1)"; return 1; }
  printf '%s\n' "$v" | grep -m1 -- "$2"
}

fw_sysinc() {  # the cross compiler's include directories, as -isystem args
  local gcc=${FW_SYSROOT_GCC:-riscv-none-elf-gcc}
  command -v "$gcc" >/dev/null || return 0
  # shellcheck disable=SC2086
  echo | "$gcc" ${FW_SYSROOT_GCC_ARGS:-} -E -Wp,-v - 2>&1 |
    sed -n 's/^ \(\/.*include[^ ]*\)$/\1/p' | grep -v -E "${FW_SYSINC_DROP:-/lib/gcc/[^/]+/[^/]+/include(-fixed)?$}" | sed 's/^/-isystem /' | tr '\n' ' '
}

fw_tag() { local t=${1#-}; echo "${t//[^A-Za-z0-9_]/_}"; }
fw_var() { local v="$1_${2//[^A-Za-z0-9_]/_}"; printf '%s' "${!v:-}"; }
fw_abs() { case $1 in /*) echo "$1" ;; *) echo "$REPO/$1" ;; esac; }

# ---- lite ---------------------------------------------------------------------

# one cppcheck run, FAIL as $1 (a repo with several builds calls it per build
# with its FW_SRCS/FW_CFLAGS: do_cppcheck() { for c in A B; do FW_CFLAGS=... fw_cppcheck "cppcheck $c"; done; })
fw_cppcheck() {
  local label=${1:-cppcheck} tag src
  tag=${label// /-}
  if [ -n "${FW_COMPDB:-}" ]; then src="--project=$FW_COMPDB"; else src="${FW_CFLAGS:-} ${FW_SRCS:-}"; fi
  [ -n "${src// /}" ] || { fail "$label: no FW_SRCS or FW_COMPDB"; return; }
  # a fresh build dir: cppcheck 2.19 keeps a cached result when only a -U changes
  rm -rf "${OUT:?}/$tag"; mkdir -p "$OUT/$tag"
  # off everywhere: variableScope (declarations at the top of a block, house
  # style) and the const hints (vendor calls take non-const handles)
  # shellcheck disable=SC2086
  # the language comes from the file extension; each has its standard
  (cd "${FW_DIR:-$REPO}" && cppcheck -q -j"$(nproc)" --std="${FW_CPPCHECK_STD:-c99}" \
    --std="${FW_CPPCHECK_CXXSTD:-c++17}" --inline-suppr --error-exitcode=1 \
    --enable=warning,style,performance,portability \
    --suppress=missingIncludeSystem --suppress=variableScope --suppress=constParameterPointer \
    --suppress=constVariablePointer --suppress=constVariable \
    --cppcheck-build-dir="$OUT/$tag" ${FW_CPPCHECK_ARGS:-} \
    --template='{file}:{line}: {severity}: {message} [{id}]' $src) 2>&1 | tee "$OUT/$tag.txt"
  [ "${PIPESTATUS[0]}" -eq 0 ] || fail "$label"
}

do_cppcheck() {
  fw_pin cppcheck "Cppcheck $CPPCHECK_VERSION" || return
  fw_cppcheck cppcheck
}

# one clang-tidy run, FAIL as $1 (per build, as fw_cppcheck)
fw_tidy() {
  local label=${1:-tidy} tag rc
  tag=${label// /-}
  if [ -n "${FW_COMPDB:-}" ]; then
    # shellcheck disable=SC2046
    (cd "${FW_DIR:-$REPO}" && clang-tidy -quiet -p "$(dirname "$FW_COMPDB")" \
      --extra-arg-before=--target="${FW_TIDY_TARGET:-riscv32-unknown-elf}" \
      $(for a in $(fw_sysinc); do [ "$a" = -isystem ] && continue; echo "--extra-arg=-isystem$a"; done) \
      ${FW_SRCS:-$(python3 -c 'import json,sys; print(" ".join(e["file"] for e in json.load(open(sys.argv[1]))))' "$FW_COMPDB")}) \
      > "$OUT/$tag.txt" 2>&1
    rc=$?
  else
    [ -n "${FW_SRCS:-}" ] || { fail "$label: no FW_SRCS"; return; }
    # shellcheck disable=SC2046,SC2086
    (cd "${FW_DIR:-$REPO}" && clang-tidy -quiet $FW_SRCS -- --target="${FW_TIDY_TARGET:-riscv32-unknown-elf}" \
      ${FW_TIDY_ARGS:-} ${FW_CFLAGS:-} $(fw_sysinc)) > "$OUT/$tag.txt" 2>&1
    rc=$?
  fi
  grep -v ' warnings\? generated\.$' "$OUT/$tag.txt"
  [ $rc -eq 0 ] && ! grep -q -E ': (warning|error):' "$OUT/$tag.txt" || fail "$label"
}

do_tidy() {
  fw_pin clang-tidy "version $CLANG_TIDY_VERSION" >/dev/null || return
  fw_tidy tidy
}

# a .clang-format (or _clang-format) anywhere in the repo
fw_has_style() { git -C "$REPO" ls-files 2>/dev/null | grep -q -E '(^|/)[._]clang-format$'; }

do_format() {
  fw_pin clang-format "version $CLANG_FORMAT_VERSION" || return
  local f n=0 m=0
  # shellcheck disable=SC2086
  if ! fw_has_style; then
    for f in ${FW_FORMAT_FILES:-${FW_SRCS:-}}; do
      m=$((m + 1))
      (cd "${FW_DIR:-$REPO}" && clang-format "$f" | cmp -s "$f" -) || n=$((n + 1))
    done
    echo "format: no .clang-format in the repo: $n of $m file(s) differ from clang-format's default style (report only; add a .clang-format to gate)"
    return
  fi
  if [ "${FW_FORMAT:-gate}" = report ]; then
    # shellcheck disable=SC2086
    (cd "${FW_DIR:-$REPO}" && git clang-format --binary "$(command -v clang-format)" --diff "${BASE:-HEAD}" -- \
      ${FW_FORMAT_FILES:-$FW_SRCS}) > "$OUT/format.diff" 2>/dev/null
    n=$(grep -c '^-[^-]' "$OUT/format.diff")
    echo "format: $n changed lines differ from .clang-format since ${BASE:-HEAD} (report only, $OUT/format.diff)"
    return
  fi
  : > "$OUT/format.diff"
  for f in ${FW_FORMAT_FILES:-$FW_SRCS}; do
    (cd "${FW_DIR:-$REPO}" && clang-format "$f" | diff -u "$f" -) >> "$OUT/format.diff"
  done
  if [ -s "$OUT/format.diff" ]; then
    n=$(grep -c '^+++ ' "$OUT/format.diff")
    cat "$OUT/format.diff"; fail "format ($n file(s) differ from .clang-format)"
  else echo "ok   the files match .clang-format"; fi
}

# FW_BUILD at one level into $2; the log is $2.log.
# 0 built, 3 does not fit the target memory, 1 failed
fw_build_at() {  # $1 FW_OPT, $2 FW_BLD
  local warn="-Wall -Wextra"
  [ "${FW_WERROR:-0}" = 1 ] && warn="$warn -Werror"
  rm -rf "$2"; mkdir -p "$2"
  ( cd "$REPO" && export FW_OPT="$1" FW_BLD="$2" FW_WARN="$warn" && eval "$FW_BUILD" ) > "$2.log" 2>&1 && return 0
  grep -q -E "will not fit in region|region [^ ]+ overflowed|section .* is not within region${FW_NOFIT_RE:+|$FW_NOFIT_RE}" \
    "$2.log" && return 3
  return 1
}

# "-Os", "Os" -> "-Os"; the levels of a list, the reference level first
fw_level() { case $1 in -*) echo "$1" ;; *) echo "-$1" ;; esac; }
fw_levels() {  # $1 the list
  local ref lv
  ref=$(fw_level "${FW_OLEVEL_REF:--Os}")
  echo "$ref"
  for lv in $1; do lv=$(fw_level "$lv"); [ "$lv" = "$ref" ] || echo "$lv"; done
}
fw_required() {  # $1 level: it must fit the target memory
  local lv
  for lv in ${FW_OLEVEL_REQUIRED:-${FW_OLEVEL_REF:--Os}}; do [ "$(fw_level "$lv")" = "$1" ] && return 0; done
  return 1
}

# the target at each level of FW_LITE_OLEVELS: warnings, time and size per
# level; a level that overflows the target memory is reported, not failed
# (unless FW_OLEVEL_REQUIRED names it)
do_build() {
  [ -n "${FW_BUILD:-}" ] || { na build "no FW_BUILD"; return; }
  local lv rc w t0 dt b sz sum="" bad=""
  for lv in $(fw_levels "${FW_LITE_OLEVELS:-Os O1 O2}"); do
    b=$OUT/build$lv
    t0=$SECONDS
    fw_build_at "$lv" "$b"; rc=$?
    dt=$((SECONDS - t0))
    w=$(grep -c 'warning:' "$b.log")
    grep -E 'warning:|error:' "$b.log" | head -30 | sed "s|^|$lv: |"
    case $rc in
      0) if [ -n "${FW_OLEVEL_ELF:-}" ] && read -r t0 sz < <(fw_size_of "$b/$FW_OLEVEL_ELF"); then
           sz="text $t0  data+bss $sz"
         else sz="built"; fi ;;
      3) sz="does not fit"; fw_required "$lv" && bad="$bad $lv(does-not-fit)" ;;
      *) sz="FAILED, $b.log"; tail -20 "$b.log"; bad="$bad $lv" ;;
    esac
    sum+=$(printf '  %-5s %4d s  %3d warning(s)  %s' "$lv" "$dt" "$w" "$sz")$'\n'
  done
  printf 'build (level, time, warnings, size):\n%s' "$sum"
  [ -z "$bad" ] || fail "build:$bad"
}

fw_size_of() {  # $1 elf: "text <t>  data+bss <d>", or nothing
  local t d b
  read -r t d b _ < <("${FW_SIZE:-riscv-none-elf-size}" "$1" 2>/dev/null | tail -1) || return 1
  [[ $t =~ ^[0-9]+$ ]] || return 1
  echo "$t $((d + b))"
}

do_size() {
  [ -n "${FW_SIZE_CHECKS:-}" ] || { na size "no FW_SIZE_CHECKS"; return; }
  local elf text data t d
  while read -r elf text data; do
    [ -n "$elf" ] || continue
    elf=$(fw_abs "$elf")
    [ -f "$elf" ] || { fail "size: no $elf (build first)"; continue; }
    read -r t d < <(fw_size_of "$elf") || { fail "size: $elf"; continue; }
    printf '%-40s text %7d (max %s)  data+bss %7d (max %s)\n' "${elf##*/}" "$t" "$text" "$d" "$data"
    { [ "$text" = - ] || [ "$t" -le "$text" ]; } && { [ "$data" = - ] || [ "$d" -le "$data" ]; } ||
      fail "size: ${elf##*/} over budget"
  done <<< "$FW_SIZE_CHECKS"
}

do_reuse() {
  if [ ! -f "$REPO/REUSE.toml" ]; then na reuse "no REUSE.toml"; return; fi
  (cd "$REPO" && reuse lint -q) || { (cd "$REPO" && reuse lint | tail -20); fail reuse; }
}

# ---- heavy --------------------------------------------------------------------

# build and run one host suite: stdout to $4.out, stderr to $4.err, the build
# log to $4.build. Returns the test's exit status; 125: it does not build
fw_host_run() {  # $1 suite, $2 sanitizer flags, $3 -O level, $4 output base
  local s=$1 srcs cflags args std
  srcs=$(fw_var HOST_SRCS "$s")
  mkdir -p "$(dirname "$4")"
  : > "$4.out"; : > "$4.err"; : > "$4.build"
  if [ -n "$srcs" ]; then
    cflags=$(fw_var HOST_CFLAGS "$s"); args=$(fw_var HOST_ARGS "$s")
    std=${FW_HOST_STD-gnu11}
    # shellcheck disable=SC2086
    (cd "$REPO" && ${FW_HOST_CC:-cc} ${std:+-std=$std} $3 -g -Wall -Wextra ${FW_HOST_CFLAGS:-} $cflags $2 \
      $srcs -o "$4.bin") > "$4.build" 2>&1 || return 125
    # shellcheck disable=SC2086
    (cd "$REPO" && timeout "${FW_HOST_TIMEOUT:-300}" "$4.bin" $args) > "$4.out" 2> "$4.err"
  else
    [ -f "$REPO/$s/Makefile" ] || { echo "no HOST_SRCS_$(fw_tag "$s") and no $s/Makefile" > "$4.build"; return 125; }
    # the kit's OUT stays out of make (an OUT ?= would take it); the suite's
    # own folder is FW_SUITE_OUT
    mkdir -p "$4.d"
    env -u OUT FW_SUITE_OUT="$4.d" make -s --no-print-directory -C "$REPO/$s" clean > "$4.build" 2>&1
    env -u OUT FW_SUITE_OUT="$4.d" timeout "${FW_HOST_TIMEOUT:-300}" \
      make -s --no-print-directory -C "$REPO/$s" SANITIZE="$2" OPT="$3" test > "$4.out" 2> "$4.err"
  fi
}

fw_host_all() {  # $1 label, $2 sanitizer flags, $3 output dir
  local s rc base bad=""
  for s in $FW_HOST_SUITES; do
    base=$OUT/$3/$(fw_tag "$s")
    fw_host_run "$s" "$2" "${FW_HOST_OPT:--O1}" "$base"; rc=$?
    if [ $rc -eq 0 ]; then echo "ok   $s"; continue; fi
    if [ $rc -eq 125 ]; then echo "FAIL $s: does not build"; tail -20 "$base.build"
    else echo "FAIL $s: exit $rc"; tail -10 "$base.out"; tail -30 "$base.err"; fi
    bad="$bad $s"
  done
  [ -z "$bad" ] || fail "$1:$bad"
}

do_host() {
  [ -n "${FW_HOST_SUITES:-}" ] || { na host "no FW_HOST_SUITES"; return; }
  fw_host_all host "" host
}

# a suppression file: every entry has a comment line with its reason right
# above it
fw_supp_check() {  # $1 variable name; sets FW_SUPP to the file
  local f bad
  f=$(fw_abs "${!1}")
  [ -f "$f" ] || { fail "host-san: $1=$f not found"; return 1; }
  bad=$(awk '/^[ \t]*$/ { prev = ""; next }
             /^[ \t]*#/ { prev = ($0 ~ /#[ \t]*[^ \t]/) ? "reason" : ""; next }
             { if (prev != "reason") print FILENAME ":" FNR ": " $0; prev = "" }' "$f")
  [ -z "$bad" ] || { printf '%s\n' "$bad"; fail "host-san: $1 entry without a reason line above it"; return 1; }
  FW_SUPP=$f
}

do_host_san() {
  [ -n "${FW_HOST_SUITES:-}" ] || { na host-san "no FW_HOST_SUITES"; return; }
  local san=${FW_SANITIZE:--fsanitize=address,undefined -fno-sanitize-recover=all} f
  local a="detect_leaks=1:detect_stack_use_after_return=1" u="print_stacktrace=1:halt_on_error=1" l=""
  if [ -n "${FW_ASAN_SUPP:-}" ]; then fw_supp_check FW_ASAN_SUPP || return; a="$a:suppressions=$FW_SUPP"; fi
  if [ -n "${FW_LSAN_SUPP:-}" ]; then fw_supp_check FW_LSAN_SUPP || return; l="suppressions=$FW_SUPP"; fi
  if [ -n "${FW_UBSAN_SUPP:-}" ]; then
    fw_supp_check FW_UBSAN_SUPP || return; u="$u:suppressions=$FW_SUPP"
    # UBSan reads suppressions only for recoverable checks; halt_on_error
    # keeps every other report fatal
    san="$san -fsanitize-recover=undefined"
  fi
  ASAN_OPTIONS="${ASAN_OPTIONS:+$ASAN_OPTIONS:}$a" UBSAN_OPTIONS="${UBSAN_OPTIONS:+$UBSAN_OPTIONS:}$u" \
    LSAN_OPTIONS="${LSAN_OPTIONS:+$LSAN_OPTIONS:}$l" fw_host_all host-san "$san" host-san
}

fw_norm() { if [ -n "${FW_OLEVEL_SED:-}" ]; then sed -E "$FW_OLEVEL_SED"; else cat; fi; }

do_olevels() {
  [ -n "${FW_HOST_SUITES:-}${FW_BUILD:-}" ] || { na olevels "no FW_HOST_SUITES and no FW_BUILD"; return; }
  local ref lv t s rc base order sz f b D=$OUT/olevels bad=""
  ref=$(fw_level "${FW_OLEVEL_REF:--Os}")
  order=$(fw_levels "${FW_OLEVELS:-O0 O1 O2 Os}")
  rm -rf "$D"; mkdir -p "$D"
  echo "olevels (level, host suites run, target):"
  for lv in $order; do
    t=$D/$(fw_tag "$lv"); mkdir -p "$t"
    for s in ${FW_HOST_SUITES:-}; do
      base=$t/host-$(fw_tag "$s")
      fw_host_run "$s" "" "$lv" "$base"; rc=$?
      if [ $rc -eq 125 ]; then
        rm -f "$base.out"; tail -10 "$base.build"; bad="$bad $lv:$s(build)"; continue
      fi
      echo "exit $rc" >> "$base.out"
    done
    sz=""
    if [ -n "${FW_BUILD:-}" ]; then
      fw_build_at "$lv" "$t/build"; rc=$?
      case $rc in
        0) if [ -n "${FW_OLEVEL_ELF:-}" ] && read -r b f < <(fw_size_of "$t/build/$FW_OLEVEL_ELF"); then
             sz="text $b  data+bss $f"
           else sz="built"; fi
           if [ -n "${FW_OLEVEL_RUN:-}" ]; then
             ( cd "$REPO" && export FW_OPT="$lv" FW_BLD="$t/build" && eval "$FW_OLEVEL_RUN" ) \
               > "$t/target-run.out" 2> "$t/target-run.err"
             echo "exit $?" >> "$t/target-run.out"
           fi ;;
        3) sz="does not fit"; fw_required "$lv" && bad="$bad $lv(does-not-fit)" ;;
        *) sz="build failed, $t/build.log"; tail -10 "$t/build.log"; bad="$bad $lv(build)" ;;
      esac
    fi
    # shellcheck disable=SC2086
    printf '  %-5s %3d   %s\n' "$lv" "$(set -- ${FW_HOST_SUITES:-}; echo $#)" "${sz:-no FW_BUILD}"
  done
  # every output of a level against the reference level's
  for lv in $order; do
    [ "$lv" = "$ref" ] && continue
    t=$D/$(fw_tag "$lv")
    for f in "$D/$(fw_tag "$ref")"/*.out; do
      [ -f "$f" ] || continue
      b=${f##*/}
      [ -f "$t/$b" ] || continue
      if ! diff -u --label "$ref/$b" --label "$lv/$b" <(fw_norm < "$f") <(fw_norm < "$t/$b") > "$t/$b.diff"; then
        echo "-- $lv: ${b%.out} differs from $ref"; head -40 "$t/$b.diff"
        bad="$bad $lv:${b%.out}"
      fi
    done
  done
  [ -z "$bad" ] || { fail "olevels:$bad"; return; }
  echo "olevels: every level matches $ref (outputs in $D)"
}

do_interop() {
  [ -n "${FW_INTEROP:-}" ] || { na interop "no FW_INTEROP"; return; }
  local c
  while IFS= read -r c; do
    [ -n "${c// /}" ] || continue
    echo "-- $c"
    (cd "$REPO" && timeout "${FW_INTEROP_TIMEOUT:-600}" bash -c "$c") || fail "interop: $c"
  done <<< "$FW_INTEROP"
}

do_valgrind() {
  [ -n "${FW_VALGRIND:-}" ] || { na valgrind "no FW_VALGRIND"; return; }
  command -v valgrind >/dev/null || { fail "valgrind: not installed (apt package valgrind)"; return; }
  local c rc
  while IFS= read -r c; do
    [ -n "${c// /}" ] || continue
    echo "-- valgrind $c"
    # shellcheck disable=SC2086
    (cd "$REPO" && timeout "${FW_VALGRIND_TIMEOUT:-1800}" valgrind -q --error-exitcode=99 \
      --leak-check=full --errors-for-leak-kinds=definite $c); rc=$?
    case $rc in
      0) ;;
      124) fail "valgrind: $c: over ${FW_VALGRIND_TIMEOUT:-1800} s" ;;
      99) fail "valgrind: $c: memory errors" ;;
      *) fail "valgrind: $c: exit $rc" ;;
    esac
  done <<< "$FW_VALGRIND"
}

fw_main() {
  set -u
  : "${OUT:=$REPO/build/qa}"
  mkdir -p "$OUT"
  local lite=${FW_LITE_STEPS:-format cppcheck tidy build size reuse}
  local heavy=${FW_HEAVY_STEPS:-host host-san olevels interop}
  local steps="" s
  local want=${*:-${FW_STEPS:-lite}}
  for s in $want; do
    case $s in lite) steps="$steps $lite" ;; heavy) steps="$steps $heavy" ;; *) steps="$steps $s" ;; esac
  done
  # FW_GATE_STEPS: unset or "all", every step gates; "none", none does
  case ${FW_GATE_STEPS:-all} in
    all) fw_gate="" ;;
    *) for s in $FW_GATE_STEPS; do
         case $s in lite) fw_gate="$fw_gate $lite" ;; heavy) fw_gate="$fw_gate $heavy" ;; *) fw_gate="$fw_gate $s" ;; esac
       done ;;
  esac
  for s in $steps; do
    fw_step=""
    declare -F "do_${s//-/_}" >/dev/null || { fail "unknown step $s"; continue; }
    fw_step=$s
    printf '\n== %s\n' "$s"
    "do_${s//-/_}"
  done
  fw_step=""
  echo
  [ -z "$fw_reports" ] || echo "FW QA report only (not in FW_GATE_STEPS):$fw_reports"
  if [ -n "$fw_fails" ]; then echo "FW QA failed:$fw_fails"; else echo "FW QA passed"; fi
  exit "$fw_nfail"
}

# -----------------------------------------------------------------------------
# qa-kit: shared QA scripts of the Chili.CHIPS repos (see qa-kit/VERSION).
# Edit it in github.com/chili-chips/chili-qa-kit, never in a vendored copy;
# its sync/qa-kit-sync.sh deploys it.
# -----------------------------------------------------------------------------
