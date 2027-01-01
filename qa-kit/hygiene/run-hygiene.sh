#!/bin/bash
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# qa-kit repo hygiene: checks on the tracked files of a repo, no build.
#   reuse     reuse lint (REUSE.toml); HYGIENE_REUSE=required (default) fails
#             a repo without REUSE.toml, optional skips it
#   eol       no CR line endings in a tracked text file (git ls-files --eol);
#             a file git keeps as is (-text, binary in .gitattributes) and
#             HYGIENE_EOL_OK (a regex of files, e.g. vendor documents) may
#             have them
#   paths     no local path: a drive letter with Users, a home or /mnt/<drive>
#             (HYGIENE_PATH_RE replaces the default, HYGIENE_PATH_RE_EXTRA adds
#             a machine's own, e.g. its share names); HYGIENE_PATH_OK: files
#             allowed to have them (e.g. a tool's test fixture)
#   credits   no AI attribution line (a co-author trailer naming an AI, a
#             "generated with" line)
#   deny      no word of HYGIENE_DENY_RE (set it outside the repo, e.g. from
#             qa-kit-sync.sh --deny: names that must not reach a public repo)
#
# usage:  bash run-hygiene.sh [repo] [check ...]    default: this kit's repo, all
# Every hit is printed, lines cut at 160 characters.
# Exit status: the number of failed checks.
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "${1:-$HERE/../..}" && pwd); shift $(( $# > 0 ? 1 : 0 ))
PATH_RE=${HYGIENE_PATH_RE:-'[A-Za-z]:[/\\]+Users[/\\]|/h[o]me/[a-z][a-z0-9_-]*/|/mnt/[a-z]/'}
PATH_RE=$PATH_RE${HYGIENE_PATH_RE_EXTRA:+|$HYGIENE_PATH_RE_EXTRA}
PATH_OK=${HYGIENE_PATH_OK:-'^qa-kit/'}
EOL_OK=${HYGIENE_EOL_OK:-'^$'}
# the trailer and the generator lines AI tools add (spelt as classes, so this
# file is no hit itself)
CREDIT_RE='C[o]-Authored-By: *(Claude|Copilot|ChatGPT|Gemini|Cursor)|G[e]nerated with \[?(Claude|Copilot|ChatGPT)|noreply@anthrop[i]c\.com'
cd "$REPO" || exit 2
fails=""; nfail=0
fail() { fails="$fails${fails:+;} $1"; nfail=$((nfail + 1)); echo "FAIL: $1"; }
# tracked text files (git's own view: -I skips binaries)
text_files() { git grep -I -l -e '' 2>/dev/null; }

do_reuse() {
  if [ ! -f REUSE.toml ] && [ ! -d .reuse ]; then
    [ "${HYGIENE_REUSE:-required}" = optional ] && { echo "reuse: no REUSE.toml (optional here)"; return; }
    fail "reuse: no REUSE.toml"; return
  fi
  command -v reuse >/dev/null || { fail "reuse: reuse not found (pinned 6.2.0)"; return; }
  reuse lint -q || { reuse lint | tail -15; fail reuse; }
}

do_eol() {
  local crlf
  # a file git keeps as is (-text, binary) may have CR; so may HYGIENE_EOL_OK
  crlf=$(git ls-files --eol | awk -F '\t' '$1 ~ /^i\/(crlf|mixed)/ && $1 !~ /attr\/-text/ { print $2 }' |
    grep -v -E "$EOL_OK")
  [ -z "$crlf" ] || { printf '%s\n' "$crlf"; fail "eol: $(printf '%s\n' "$crlf" | wc -l) file(s) with CR line endings"; }
}

do_paths() {
  local hits
  hits=$(text_files | grep -v -E "$PATH_OK" | tr '\n' '\0' | xargs -0 -r grep -n -I -E "$PATH_RE" 2>/dev/null)
  [ -z "$hits" ] || { printf '%s\n' "$hits" | cut -c1-160; fail "paths: $(printf '%s\n' "$hits" | wc -l) line(s) with a local path"; }
}

do_credits() {
  local hits
  hits=$(git grep -n -I -i -E "$CREDIT_RE" -- . ":!qa-kit/" 2>/dev/null)
  [ -z "$hits" ] || { printf '%s\n' "$hits" | cut -c1-160; fail "credits: $(printf '%s\n' "$hits" | wc -l) AI attribution line(s)"; }
}

do_deny() {
  [ -n "${HYGIENE_DENY_RE:-}" ] || { echo "deny: HYGIENE_DENY_RE not set (nothing to check)"; return; }
  local hits
  hits=$(git grep -n -I -i -E "$HYGIENE_DENY_RE" 2>/dev/null)
  [ -z "$hits" ] || { printf '%s\n' "$hits" | cut -c1-160; fail "deny: $(printf '%s\n' "$hits" | wc -l) line(s)"; }
}

checks=${*:-reuse eol paths credits deny}
for s in $checks; do
  declare -F "do_$s" >/dev/null || { fail "unknown check $s"; continue; }
  printf '== %s\n' "$s"
  "do_$s"
done
if [ -n "$fails" ]; then echo "hygiene failed:$fails"; else echo "hygiene passed"; fi
exit "$nfail"

# -----------------------------------------------------------------------------
# qa-kit: shared QA scripts of the Chili.CHIPS repos (see qa-kit/VERSION).
# Edit it in github.com/chili-chips/chili-qa-kit, never in a vendored copy;
# its sync/qa-kit-sync.sh deploys it.
# -----------------------------------------------------------------------------
