#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# The iob phase of run-lint.sh. Our rule: every top-level data pin can have
# its flop in the I/O tile (7-series ILOGIC/OLOGIC, Vivado IOB = TRUE; the
# GateMate I/O cell's input and output registers; the Gowin IOLOGIC, Gowin
# PnR -ireg_in_iob/-oreg_in_iob/-ioreg_in_iob), so its timing is the
# pin's, not the place and route's:
#   input   the pin drives the D of a flop directly, no logic between;
#   output  a flop's Q drives the pin directly, and nothing else.
# A pin on a pad buffer (IBUF, OBUF, TBUF, IOBUF, OBUFT, their LVDS forms,
# the GateMate CC_*BUF) is checked on the buffer's core side, each net on
# its own:
#   data out  (I, A)     a flop's Q, driving nothing else (or a constant)
#   enable    (OEN, T)   the same: the tri-state flop of the I/O tile
#   data in   (O, Y)     the D of a flop directly
# A net from or to another I/O, clock or transceiver primitive (ODDR, IDDR,
# a serializer, a clock buffer) is in the I/O tile already, or not data, and
# is skipped, as are pins on those primitives themselves (STARTUPE2,
# IBUFDS_GTE2, GTPE2_CHANNEL, CC_SERDES, CC_PLL, ...). A slow pin that needs
# no IOB flop (an LED, a reset) is waived by name in run-lint-waivers.txt.
# Efinix: a pin whose register Interface Designer puts in the GPIO cell
# (--peri fpga.peri.xml: is_register, register_option) has it there already;
# the RTL sees a plain wire, so it is skipped.
#
# usage:  python3 run-lint-iob.py [--peri <fpga.peri.xml>] <netlist.json>
#   the netlist: Yosys write_json after proc; flatten; opt_expr; opt_clean;
#   opt_dff (the reset phase's), with the vendor primitives as black boxes
#
# Output: one line per pin bit that cannot be an IOB flop,
#   "<file>:<line>: '<port>[<bit>]' <direction>: <reason>"
# with the source line of the cell that is in the way (or of top).

import json
import sys
import xml.etree.ElementTree as ET

FF = {'$dff', '$dffe', '$adff', '$adffe', '$sdff', '$sdffe', '$sdffce',
      '$aldff', '$aldffe', '$dffsr', '$dffsre'}
# I/O, transceiver and configuration primitives: a pin on one is not a fabric flop
IO_PRIM = {'ODDR', 'IDDR', 'IDDR_2CLK', 'IBUFDS', 'IBUFGDS', 'OBUFDS', 'OBUFTDS', 'IOBUF',
           'IOBUFDS', 'IBUF', 'IBUFG', 'OBUF', 'OBUFT', 'STARTUPE2', 'ISERDESE2', 'OSERDESE2',
           'IDELAYE2', 'ODELAYE2', 'IBUFDS_GTE2', 'GTPE2_CHANNEL', 'GTPE2_COMMON',
           'GTXE2_CHANNEL', 'GTXE2_COMMON', 'PCIE_2_1',
           # GateMate (Yosys gatemate/cells_bb.v)
           'CC_IBUF', 'CC_OBUF', 'CC_TOBUF', 'CC_IOBUF', 'CC_LVDS_IBUF', 'CC_LVDS_OBUF',
           'CC_LVDS_TOBUF', 'CC_LVDS_IOBUF', 'CC_IDDR', 'CC_ODDR', 'CC_SERDES', 'CC_USR_RSTN',
           'CC_CFG_CTRL',
           # Gowin (Yosys gowin/cells_sim.v, cells_xtra_*.v)
           'IBUF', 'TBUF', 'TLVDS_IBUF', 'TLVDS_OBUF', 'TLVDS_TBUF', 'TLVDS_IOBUF',
           'ELVDS_IBUF', 'ELVDS_OBUF', 'ELVDS_TBUF', 'ELVDS_IOBUF', 'IDDRC', 'ODDRC',
           'IDES4', 'IDES8', 'IDES10', 'IDES16', 'OSER4', 'OSER8', 'OSER10',
           'OSER16', 'IVIDEO', 'OVIDEO', 'IODELAY'}
CLK_PRIM = {'BUFG', 'BUFGCE', 'BUFGMUX', 'BUFGMUX_CTRL', 'BUFGCTRL', 'BUFH', 'BUFHCE', 'BUFIO', 'BUFR', 'BUFMR',
            'PLLE2_BASE', 'PLLE2_ADV', 'MMCME2_BASE', 'MMCME2_ADV',
            'CC_BUFG', 'CC_PLL', 'CC_PLL_ADV',
            'rPLL', 'PLLVR', 'PLL', 'CLKDIV', 'CLKDIV2', 'DHCEN', 'DCS', 'DQCE', 'OSC'}
# pad buffers: the pin's side is the top port's bits; the core side by port name
PAD_BUF = {'IBUF', 'OBUF', 'TBUF', 'IOBUF', 'OBUFT', 'IBUFDS', 'OBUFDS', 'OBUFTDS', 'IOBUFDS',
           'TLVDS_IBUF', 'TLVDS_OBUF', 'TLVDS_TBUF', 'TLVDS_IOBUF', 'ELVDS_IBUF', 'ELVDS_OBUF',
           'ELVDS_TBUF', 'ELVDS_IOBUF',
           'CC_IBUF', 'CC_OBUF', 'CC_TOBUF', 'CC_IOBUF', 'CC_LVDS_IBUF', 'CC_LVDS_OBUF',
           'CC_LVDS_TOBUF', 'CC_LVDS_IOBUF'}
ROLE = {'I': 'data out', 'A': 'data out', 'OEN': 'enable', 'T': 'enable', 'O': 'data in',
        'Y': 'data in'}


def src(attrs):
  s = attrs.get('src', '')
  s = s.split('|')[0]
  if ':' in s:
    f, pos = s.rsplit(':', 1)
    return f + ':' + pos.split('.')[0]
  return s


def peri_registered(path):
  """The pin bits whose input, output or OE register is in the GPIO cell"""
  regs = set()
  for e in ET.parse(path).iter():
    tag, a = e.tag.rsplit('}', 1)[-1], e.attrib
    if tag in ('input_config', 'output_enable_config'):
      on = a.get('is_register') == 'true'
    elif tag == 'output_config':
      on = a.get('register_option', 'none') != 'none'
    else:
      continue
    if on:
      regs.update(n for n in (a.get('name'), a.get('name_ddio_lo')) if n)
  return regs


def main(path, peri=None):
  regs = peri_registered(peri) if peri else set()
  nl = json.load(open(path))
  tops = [m for m, d in nl['modules'].items() if d.get('attributes', {}).get('top')]
  if len(tops) != 1:
    print('error: need one top module, found %d' % len(tops), file=sys.stderr)
    return 2
  top = nl['modules'][tops[0]]
  top_src = src(top.get('attributes', {}))
  # bit -> [(cell, port)] it drives / is driven by
  sinks, driver = {}, {}
  for cname, c in top['cells'].items():
    dirs = c.get('port_directions', {})
    for p, bits in c['connections'].items():
      d = dirs.get(p, 'input')
      for b in bits:
        if isinstance(b, str):
          continue
        if d == 'output':
          driver[b] = (cname, p)
        else:
          sinks.setdefault(b, []).append((cname, p))
  out = []
  for pname, port in top['ports'].items():
    for i, b in enumerate(port['bits']):
      if isinstance(b, str):
        continue  # a constant
      name = "'%s[%d]'" % (pname, i) if len(port['bits']) > 1 else "'%s'" % pname
      if pname in regs or '%s[%d]' % (pname, i) in regs:
        continue  # registered in the GPIO cell
      if port['direction'] == 'input':
        ss = sinks.get(b, [])
        if not ss:
          continue
        cells = [(top['cells'][c], c, p) for c, p in ss]
        if any(cl['type'] in IO_PRIM or cl['type'] in CLK_PRIM for cl, _, _ in cells):
          continue
        if any(cl['type'] in FF and p in ('CLK', 'C') for cl, _, p in cells):
          continue
        if any(cl['type'] in FF and p == 'D' for cl, _, p in cells):
          continue  # a flop takes it directly: IOB-able
        cl, c, p = cells[0]
        out.append("%s: %s input: no flop takes it directly; first cell %s (%s.%s)"
                   % (src(cl.get('attributes', {})) or top_src, name, cl['type'], c, p))
      elif port['direction'] == 'output':
        if b not in driver:
          continue  # driven by another port or undriven (other checks catch that)
        c, p = driver[b]
        cl = top['cells'][c]
        loc = src(cl.get('attributes', {})) or top_src
        if cl['type'] in IO_PRIM or cl['type'] in CLK_PRIM:
          continue
        if cl['type'] not in FF:
          out.append("%s: %s output: driven by logic (%s %s), not a flop" % (loc, name, cl['type'], c))
          continue
        others = [s for s in sinks.get(b, [])]
        if others:
          out.append("%s: %s output: its flop %s also drives %d cell(s) inside; an IOB flop drives "
                     "the pin only" % (loc, name, c, len(others)))
      else:  # inout: tri-state belongs in an IOBUF; an unconnected one is unused
        cl = [top['cells'][c] for c, _ in sinks.get(b, [])]
        if b in driver:
          cl.append(top['cells'][driver[b][0]])
        if cl and not any(x['type'] in IO_PRIM for x in cl):
          out.append("%s: %s inout: not on an IOBUF" % (top_src, name))
  # the pad buffers' core side
  pad_name = {}
  for pname, port in top['ports'].items():
    for i, b in enumerate(port['bits']):
      if not isinstance(b, str):
        pad_name[b] = ("'%s[%d]' %s" % (pname, i, port['direction']) if len(port['bits']) > 1
                       else "'%s' %s" % (pname, port['direction']))
  for cname, c in top['cells'].items():
    if c['type'] not in PAD_BUF:
      continue
    conns = c['connections']
    pads = [pad_name[b] for bits in conns.values() for b in bits if b in pad_name]
    if not pads:
      continue  # not at a top pin (a buffer inside, or a pin through another buffer)
    pin = pads[0]
    for p, bits in conns.items():
      role = ROLE.get(p)
      if role is None or len(bits) != 1 or bits[0] in pad_name:
        continue  # the pad itself, or another port
      b = bits[0]
      if isinstance(b, str):
        continue  # a constant: an open-drain pin's 0, an input buffer's enable
      if role == 'data in':
        ss = [(top['cells'][x], x, q) for x, q in sinks.get(b, []) if x != cname]
        if not ss:
          continue
        if any(cl['type'] in IO_PRIM or cl['type'] in CLK_PRIM for cl, _, _ in ss):
          continue
        if any(cl['type'] in FF and q in ('CLK', 'C', 'D') for cl, _, q in ss):
          continue  # a clock, or a flop takes it directly: IOB-able
        cl, x, q = ss[0]
        out.append("%s: %s, %s (%s.%s): no flop takes it directly; first cell %s (%s.%s)"
                   % (src(cl.get('attributes', {})) or top_src, pin, role, cname, p, cl['type'],
                      x, q))
        continue
      if b not in driver:
        continue  # undriven (other checks catch that)
      x, q = driver[b]
      cl = top['cells'][x]
      loc = src(cl.get('attributes', {})) or src(c.get('attributes', {})) or top_src
      if cl['type'] in IO_PRIM or cl['type'] in CLK_PRIM:
        continue
      if cl['type'] not in FF:
        out.append("%s: %s, %s (%s.%s): driven by logic (%s %s), not a flop"
                   % (loc, pin, role, cname, p, cl['type'], x))
        continue
      others = [s for s in sinks.get(b, []) if s != (cname, p)]
      if others:
        out.append("%s: %s, %s (%s.%s): its flop %s also drives %d cell(s) inside; an IOB flop "
                   "drives the pin only" % (loc, pin, role, cname, p, x, len(others)))
  for line in sorted(set(out)):
    print(line)
  return 0


if __name__ == '__main__':
  args = sys.argv[1:]
  peri = None
  if args[:1] == ['--peri']:
    peri, args = args[1], args[2:]
  if len(args) != 1:
    print('usage: run-lint-iob.py [--peri <fpga.peri.xml>] <netlist.json>', file=sys.stderr)
    sys.exit(2)
  sys.exit(main(args[0], peri))

# -----------------------------------------------------------------------------
# qa-kit: shared QA scripts of the Chili.CHIPS repos (see qa-kit/VERSION).
# Edit it in github.com/chili-chips/chili-qa-kit, never in a vendored copy;
# its sync/qa-kit-sync.sh deploys it.
# -----------------------------------------------------------------------------
