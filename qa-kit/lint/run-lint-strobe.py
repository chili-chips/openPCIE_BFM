#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# The strobe phase of run-lint.sh. Our rule: a tick, strobe or clock enable
# must be flopped, never logic; tick_1us is the model. A compare in its
# place (tick = cnt == N-1) puts the compare and its fan-out in one path;
# one of our UART ticks did that and became the worst path. A flop is also
# glitch-free and safe to cross.
#
# usage:  python3 run-lint-strobe.py <netlist.json>
#   the netlist: Yosys write_json after proc; flatten; opt_expr; opt_clean;
#   opt_dff (the reset phase's)
#
# Which signals: by name, the last part of the hierarchical name, split at
# '_'. One part is tick, strobe(s), stb, pulse(s), ce, cen, clken, or two are
# clk en: tick, tick_1us, btn_tick, strobe_54, dmem_strobe, clear_pulse,
# mul_ce, clk_en. Counters and counts of ticks are not ticks: a name with
# cnt, count, counter or ticks in it is skipped (tick_cnt, last_ticks).
# Pass: each bit of the net is the Q of a flop, a constant, a top input, or
# a vendor primitive's output (a black box: its pins are its own). Wires,
# ports and hierarchy are no logic: flatten merges them. Fail: any logic cell
# drives a bit. The finding is at the source line of that cell.
# At the point of use, logic is fine: "if (tick & run)" makes an unnamed
# enable. A named product (assign tick_run = tick & run) is a tick, and
# must be a flop. No structural match: a shared enable from logic is also
# a pipeline stall or a handshake (valid & ready), which are logic by
# design; the name says what is meant as a tick.
#
# Output: one line per signal and driver, the signal by its declared name
# (no instance path: the same block in several tops is one finding),
#   "<file>:<line>: '<signal>' <what>: driven by <cell type>, not a flop"

import json
import os
import re
import sys

# the union of every repo's set; STROBE_TOKENS (space-separated) replaces it
TOKENS = set(os.environ.get('STROBE_TOKENS', '').split()) or \
    {'tick', 'strobe', 'strobes', 'stb', 'pulse', 'pulses', 'ce', 'cen', 'clken'}
COUNTS = {'cnt', 'count', 'counter', 'ticks'}
WIRE = {'$pos', '$buf'}                    # no logic: looked through


def is_strobe_name(n):
  p = n.split('.')[-1].lower().split('_')
  if COUNTS & set(p):
    return False
  return bool(TOKENS & set(p)) or any(a == 'clk' and b == 'en' for a, b in zip(p, p[1:]))


def loc(c):
  src = c.get('attributes', {}).get('src', '?').split('|')[0]
  m = re.match(r'(.*?):(\d+)', src)
  return f'{m.group(1)}:{m.group(2)}' if m else src


def main(path):
  mod = next(m for m in json.load(open(path))['modules'].values()
             if m.get('attributes', {}).get('top'))
  driver = {}                              # bit -> (cell, its output bit index)
  for c in mod['cells'].values():
    for p, d in c.get('port_directions', {}).items():
      if d == 'output':
        for i, b in enumerate(c['connections'].get(p, [])):
          if isinstance(b, int):
            driver[b] = (c, i)

  def first_logic(b):
    """the logic cell that drives bit b, or None for a flop, constant,
    input or black box; through $pos and $buf, bit by bit"""
    seen = set()
    while isinstance(b, int) and b in driver and b not in seen:
      seen.add(b)
      c, i = driver[b]
      t = c['type']
      if not t.startswith('$') or 'dff' in t:
        return None
      if t in WIRE:
        a = c['connections'].get('A', [])
        b = a[i] if i < len(a) else None
        continue
      return c
    return None

  def srcfile(o):
    return o.get('attributes', {}).get('src', '').split(':')[0]

  hits = {}                                # driver cell -> (cell, its strobe names)
  for nm, net in mod['netnames'].items():
    if net.get('hide_name') or not is_strobe_name(nm):
      continue
    for b in net['bits']:
      c = first_logic(b)
      if c is not None:
        hits.setdefault(id(c), (c, {}))[1][nm] = srcfile(net)
  out = set()
  for c, names in hits.values():
    # the name declared in the driver's own file, then the shortest
    nm = min(names, key=lambda n: (names[n] != srcfile(c), n.count('.'), len(n)))
    leaf = nm.split('.')[-1]
    ce = re.search(r'(^|_)(ce|cen|clken|clk_en)($|_)', leaf.lower())
    what = 'clock enable' if ce else 'tick or strobe'
    out.add(f"{loc(c)}: '{leaf}' {what}: driven by {c['type']}, not a flop")
  for line in sorted(out):
    print(line)
  return 0


if __name__ == '__main__':
  sys.exit(main(sys.argv[1]))

# -----------------------------------------------------------------------------
# qa-kit: shared QA scripts of the Chili.CHIPS repos (see qa-kit/VERSION).
# Edit it in github.com/chili-chips/chili-qa-kit, never in a vendored copy;
# its sync/qa-kit-sync.sh deploys it.
# -----------------------------------------------------------------------------
