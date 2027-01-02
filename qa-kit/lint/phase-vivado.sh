# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# qa-kit lint module "vivado" (LINT_MODULES="vivado"): phases cdc,
# check-timing and methodology from one Vivado synthesis of the chip view.
#   cdc           report_cdc: Critical and Warning rows
#   check-timing  check_timing -verbose: HIGH and MEDIUM items
#   methodology   report_methodology: Critical Warning and Warning rules, and
#                 the critical warnings on the XDC files
# The repo's run-lint.sh defines vivado_synth: it prints the Tcl that reads
# the sources and constraints and runs synth_design (cwd: the work directory).
# VIVADO (default vivado), PART. No Vivado: the phases are skipped (and a
# skipped phase fails the run), so CI names the phases it runs.

lint_module_phases_vivado() { echo "cdc check-timing methodology"; }

VIVADO_RC=""
vivado_run() {
  [ -n "$VIVADO_RC" ] && return $VIVADO_RC
  declare -F vivado_synth >/dev/null || { VIVADO_RC=2; echo "no vivado_synth in run-lint.sh" > vivado.err; return 2; }
  { vivado_synth || { VIVADO_RC=2; echo "vivado_synth failed" > vivado.err; return 2; }
    printf '%s\n' "report_cdc -details -file cdc.rpt" \
      "report_clock_interaction -file clock_interaction.rpt" \
      "check_timing -verbose -file check_timing.rpt" \
      "report_methodology -file methodology.rpt"
  } > vivado.tcl || return $VIVADO_RC
  rm -f cdc.rpt check_timing.rpt methodology.rpt
  "${VIVADO:-vivado}" -mode batch -nojournal -log vivado.log -source vivado.tcl >/dev/null 2>&1
  VIVADO_RC=$?
  echo "exit $VIVADO_RC" > vivado.err
  [ $VIVADO_RC -eq 0 ] && [ -s cdc.rpt ] && [ -s check_timing.rpt ] && [ -s methodology.rpt ] ||
    { [ $VIVADO_RC -eq 0 ] && VIVADO_RC=3; echo "exit $VIVADO_RC, a report is missing" > vivado.err; }
  return $VIVADO_RC
}

vivado_phase() {  # $1 phase: not applicable in a simulation view, skipped without Vivado
  chip_view || { na "$1" "chip view only"; return 1; }
  have "${VIVADO:-vivado}" || { skip "$1" "${VIVADO:-vivado} not found"; return 1; }
  vivado_run || { failed "$1" "Vivado: $(cat vivado.err)" "$W/vivado.log"; return 1; }
}

run_cdc() {
  vivado_phase cdc || return
  # detail rows: <row> CDC-<n> <severity> <description> ... <from> <to>
  found cdc < <(grep -E '^ +[0-9]+ +CDC-[0-9]+ +(Critical|Warning) ' cdc.rpt)
}

run_check_timing() {
  vivado_phase check-timing || return
  found check-timing < <(awk '/^[0-9]+\. checking / { chk = $3 }
      /\((HIGH|MEDIUM)\) *$/ { l = $0; sub(/^ +/, "", l); print chk ": " l }' check_timing.rpt)
}

run_methodology() {
  vivado_phase methodology || return
  found methodology < <(awk '/^[A-Z]+-[0-9]+#[0-9]+ (Critical Warning|Warning) *$/ {
      r = $1; sub(/#.*/, "", r); s = $0; sub(/^[^ ]+ /, "", s); sub(/ +$/, "", s)
      getline; getline m; sub(/ +$/, "", m); print r " " s ": " m }' methodology.rpt
    sed -n -E 's#^CRITICAL WARNING: (.*) \[([^]]*/)?([^]/]+\.xdc):([0-9]+)\]$#XDC \3:\4: \1#p' vivado.log)
}
