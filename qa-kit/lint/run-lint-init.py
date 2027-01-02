# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# The init phase of run-lint.sh. Our rule: a signal gets its start value from
# its reset, never from an initial value. Flagged: an initializer on an output
# port (output logic q = 0) or on a variable (logic [3:0] cnt = '0), and an
# initial block that sets a signal. Gowin drops an initial value on an output
# port (EX2478), so simulation and the chip disagree.
#
# usage:  python3 run-lint-init.py <netlist.json>
#   the netlist: Yosys write_json after read_slang; hierarchy; proc
#
# Yosys keeps such a value as an init attribute on the wire. Allowed, as they
# are not wires: memory and ROM contents ($readmemh, an array initializer; a
# $meminit cell), parameters, constants, automatic variables of functions and
# processes. Simulation-only code is not in the chip view (SYNTHESIS).
# read_slang inlines the submodules, so an output port is told by its
# declaration: "output" before the name on its source line.
#
# Output: one line per signal, "<file>:<line>: '<signal>' ...".

import json, re, sys

lines = {}
def is_output(f, n, col):
    """the declaration at file f, line n, column col is an output port"""
    try:
        if f not in lines:
            lines[f] = open(f, errors='replace').read().split('\n')
        head = lines[f][n - 1][:col - 1]
    except (OSError, IndexError):
        return False
    return re.search(r'\boutput\b[^;,()]*$', head) is not None

out = {}
for mname, mod in json.load(open(sys.argv[1]))['modules'].items():
    if mod.get('attributes', {}).get('blackbox'):
        continue                                    # vendor stubs
    ports = mod.get('ports', {})
    for name, net in mod['netnames'].items():
        attr = net.get('attributes', {})
        if 'init' not in attr:
            continue
        src = attr.get('src', '?').split('|')[0]
        m = re.match(r'(.*?):(\d+)(?:\.(\d+))?', src)
        loc = f'{m.group(1)}:{m.group(2)}' if m else src
        sig = attr.get('hdlname', name).split(' ')[-1].split('.')[-1]  # its declared name
        if name in ports:
            what = f"{ports[name]['direction']} port"
        elif m and m.group(3) and is_output(m.group(1), int(m.group(2)), int(m.group(3))):
            what = 'output port'
        else:
            what = 'signal'
        out.setdefault((loc, sig), f"{loc}: '{sig}' {what} has an initial value "
                                   f"(initializer or initial block): give it a reset")
for k in sorted(out):
    print(out[k])

# -----------------------------------------------------------------------------
# qa-kit: shared QA scripts of the Chili.CHIPS repos (see qa-kit/VERSION).
# Edit it in github.com/chili-chips/chili-qa-kit, never in a vendored copy;
# its sync/qa-kit-sync.sh deploys it.
# -----------------------------------------------------------------------------
