#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# run-format.sh step 2d.
# A signal declared next to the assign that drives it, after
# verible-verilog-format: in a block of adjacent logic declarations and assign
# statements the names share a column, and so do the '=' of the assigns.
# Verible aligns declarations among themselves and assigns among themselves,
# and starts over where the two meet:
#     logic s_sent;                      ->    logic  s_sent;
#     logic tx_done;                           logic  tx_done;
#     assign tx_done = s_sent | i_done;        assign tx_done  = s_sent | i_done;
#     logic tx2_done;                          logic  tx2_done;
#     assign tx2_done = s_sent2 | i_done2;     assign tx2_done = s_sent2 | i_done2;
# A block: lines of one indentation, each a whole one-line statement; a blank
# line or any other code ends it, a comment line does not. Blocks of only
# declarations or only assigns stay as Verible made them, and so does a block
# that would pass the column limit.
#
# run-format.sh step 2e.
# One alignment for a module's whole port list: the direction, type, dimension,
# name and comment columns are the same in every group of ports. Verible
# aligns each group (ports between blank or comment lines) on its own:
#     input logic i_clk,       // clock       ->    input  logic      i_clk,       // clock
#     input logic i_link_up,   // link up           input  logic      i_link_up,   // link up
#
#     output logic      o_en,  // enable            output logic      o_en,        // enable
#     output dl_state_e o_st   // state             output dl_state_e o_st         // state
# An interface port has no direction: its type starts in the direction column,
# and its name is in the name column of the others:
#     input  logic  clk,     // PCLK
#     dll_if.tl     dll,
#     trn_tx_if.dst trn_tx,  // TLPs from trn_bridge
# A list with a default value, or one that would pass the column limit, stays
# as Verible made it.
#
# run-format.sh step 2f.
# Conditional assigns. In a block of adjacent one-line `assign x = c ? a : b;`
# (one indentation, the '=' already aligned by Verible) the '?' share a column,
# and so do the ':'. Verible does not align them:
#     assign grant_addr = cpu_ack ? cpu.addr : uart.addr;
#     assign grant_we   = cpu_ack ? cpu.we   : uart.we;
# An assign that would pass the column limit takes three lines, '?' and ':'
# under the '=':
#     assign rdy = dmem_sel & uart_busy
#                ? dmem.rdy
#                : csr.rdy;
# Only a ternary at the top of the right-hand side, not nested in another
# (a part-select [7:0] is not its ':'); anything else stays as it is.
#
# run-format.sh step 2g.
# A function or task header that does not fit on one line: one argument per
# line, 4 spaces in, with the direction, type, dimension and name columns
# aligned, and the ');' on its own line under the keyword. Verible packs the
# arguments under the '(':
#     function automatic lcrc_t lcrc_flat(input lcrc_t crc, input lcrc_data_t data,
#                                         input lcrc_crows_t crows, input lcrc_drows_t drows);
#   ->
#     function automatic lcrc_t lcrc_flat(
#         input lcrc_t       crc,
#         input lcrc_data_t  data,
#         input lcrc_crows_t crows,
#         input lcrc_drows_t drows
#     );
# A header with a comment or a default value stays as Verible made it.
#   usage: run-format-align.py [--check] file...   (--check: print the files it would change)
import re, sys

LIMIT = 100
PORT = re.compile(r'^(\s*)(input|output|inout)\b\s*((?:[\w:$.]+\s+)*?)((?:\[[^\]]*\]\s*)*)'
                  r'([A-Za-z_]\w*(?:\s*\[[^\]]*\])*\s*,?)$')
IFPORT = re.compile(r'^(\s*)([A-Za-z_][\w:$.]*)\s+([A-Za-z_]\w*(?:\s*\[[^\]]*\])*\s*,?)$')
NOT_A_TYPE = {'module', 'import', 'parameter', 'localparam', 'input', 'output', 'inout'}
MODULE = re.compile(r'^\s*module\b')
HEADER_END = re.compile(r'^\s*\)\s*;')
DECL = re.compile(r'^(\s*)((?:logic|wire)(?:\s+(?:signed|unsigned))?)\b\s*((?:\[[^\]]*\]\s*)*)([A-Za-z_].*;)$')
ASSIGN = re.compile(r'^(\s*)assign\s+(\S.*?)\s+=\s+(.*;)$')
COMMENT = re.compile(r'^\s*//')


def split(line):
    """the statement and its trailing comment (with the spaces before it)"""
    i = line.find('//')
    if i < 0:
        return line.rstrip(), ''
    code = line[:i].rstrip()
    return code, line[len(code):]


def parse(line):
    code, cmt = split(line)
    m = DECL.match(code)
    if m:
        return ('decl', m.group(1), m.group(2), ' '.join(m.group(3).split()), m.group(4), cmt)
    m = ASSIGN.match(code)
    if m:
        return ('assign', m.group(1), m.group(2), m.group(3), cmt)
    return None


def align(items):
    """items: parsed lines of one block -> their new text"""
    decls = [p for p in items if p[0] == 'decl']
    head = max(len(p[2]) for p in decls)
    dims = max(len(p[3]) for p in decls)
    pre = max(len('assign'), head + (1 + dims if dims else 0))
    lhs = max(len(p[2]) for p in items if p[0] == 'assign')
    out = []
    for p in items:
        if p[0] == 'decl':
            t = p[2].ljust(head) + (' ' + p[3].ljust(dims) if dims else '')
            out.append(p[1] + t.ljust(pre) + ' ' + p[4] + p[5])
        else:
            out.append(p[1] + 'assign'.ljust(pre) + ' ' + p[2].ljust(lhs) + ' = ' + p[3] + p[4])
    return out


def carry(src, k, old, new):
    """line k's comment moved from column old to new: the comment lines that
    continue it (the next lines, a comment alone in that column) follow"""
    n = k + 1
    while old >= 0 and new >= 0 and n < len(src) and src[n].find('//') == old and not src[n][:old].strip():
        src[n] = ' ' * new + src[n][old:]
        n += 1


def process(text):
    src = text.split('\n')
    i = 0
    while i < len(src):
        first = parse(src[i])
        if not first:
            i += 1
            continue
        idx, items, j = [i], [first], i + 1
        while j < len(src):
            p = parse(src[j])
            if p and p[1] == first[1]:
                idx.append(j)
                items.append(p)
            elif not COMMENT.match(src[j]):
                break
            j += 1
        if {p[0] for p in items} == {'decl', 'assign'}:
            new = align(items)
            if all(len(l) <= LIMIT or l == src[k] for k, l in zip(idx, new)):
                for k, l in reversed(list(zip(idx, new))):
                    old = src[k].find('//')
                    src[k] = l
                    carry(src, k, old, l.find('//'))
        i = idx[-1] + 1
    return '\n'.join(args(ternaries(ports(src))))


def top_ternary(rhs):
    """'c ? a : b;' -> (c, a, b) when its only ternary is at the top, else None"""
    depth, q, c = 0, -1, -1
    for k, ch in enumerate(rhs):
        if ch in '([{':
            depth += 1
        elif ch in ')]}':
            depth -= 1
        elif depth == 0 and ch == '?':
            if q >= 0:
                return None  # nested or chained: leave it
            q = k
        elif depth == 0 and ch == ':' and q >= 0 and rhs[k - 1:k + 1] != '::' and rhs[k:k + 2] != '::':
            if c >= 0:
                return None
            c = k
    if q < 0 or c < 0 or not rhs.endswith(';'):
        return None
    return rhs[:q].strip(), rhs[q + 1:c].strip(), rhs[c + 1:-1].strip()


ONE = re.compile(r'^(\s*assign\s+\S.*?\s+=\s+)(.*;)$')


def joined(src, i):
    """an assign that Verible split over lines (no comment in it): the lines
    from i through its ';', as one line, and the index of the last; else None"""
    if not re.match(r'^\s*assign\b', src[i]) or split(src[i])[0].endswith(';'):
        return None
    j = i + 1
    while j < len(src) and j < i + 8 and not split(src[j])[0].endswith(';'):
        j += 1
    if j >= len(src) or j == i + 8 or any('//' in l or '/*' in l for l in src[i:j + 1]):
        return None
    one = src[i].rstrip() + ' ' + ' '.join(l.strip() for l in src[i + 1:j + 1])
    one = re.sub(r'([(\[{])\s+', r'\1', one)
    one = re.sub(r'\s+([)\]}])', r'\1', one)
    return one, j


def ternaries(src):
    """step 2f: '?' and ':' aligned in a block, a long one stacked"""
    i = 0
    while i < len(src):
        code, cmt = split(src[i])
        m = ONE.match(code)
        if not m:
            # a split ternary assign: one line again, to fit or to stack below
            jn = joined(src, i)
            mj = ONE.match(jn[0]) if jn else None
            tj = top_ternary(mj.group(2)) if mj else None
            ind = ' ' * (len(mj.group(1)) - 2) if mj else ''
            if tj and (len(jn[0]) > LIMIT and  # neither on one line nor stacked: leave it
                       max(len(mj.group(1) + tj[0]), len(ind + '? ' + tj[1]),
                           len(ind + ': ' + tj[2] + ';')) > LIMIT):
                tj = None
            if tj:
                src[i:jn[1] + 1] = [jn[0]]
                code, cmt = jn[0], ''
                m = mj
        t = top_ternary(m.group(2)) if m else None
        if not t:
            i += 1
            continue
        block = [(i, m.group(1), t, cmt)]
        j = i + 1
        while j < len(src):
            code, cmt = split(src[j])
            m = ONE.match(code)
            t = top_ternary(m.group(2)) if m else None
            if not t or len(m.group(1)) != len(block[0][1]):
                break
            block.append((j, m.group(1), t, cmt))
            j += 1
        # A line that does not fit even unpadded is stacked; the '?' and ':'
        # columns come from the others only, so the result is stable
        def fits(pre, c, a, b, cmt):
            return len(pre + c + ' ? ' + a + ' : ' + b + ';' + cmt.rstrip()) <= LIMIT
        flat = [x for x in block if fits(x[1], *x[2], x[3])]
        wc = max((len(x[2][0]) for x in flat), default=0)
        wa = max((len(x[2][1]) for x in flat), default=0)
        added = 0
        for k, pre, (c, a, b), cmt in reversed(block):  # bottom up: inserts shift what follows
            one = pre + c.ljust(wc) + ' ? ' + a.ljust(wa) + ' : ' + b + ';'
            if len(flat) == 1:
                one = pre + c + ' ? ' + a + ' : ' + b + ';'
            if fits(pre, c, a, b, cmt) and len(one + cmt.rstrip()) <= LIMIT:
                src[k] = one + cmt
            else:  # stacked: '?' and ':' under the '='
                ind = ' ' * (len(pre) - 2)
                src[k] = pre + c + cmt
                src[k + 1:k + 1] = [ind + '? ' + a, ind + ': ' + b + ';']
                added += 2
        i = j + added
    return src


def ports(src):
    """step 2e: every module header's port list, as one alignment"""
    i = 0
    while i < len(src):
        if not MODULE.match(src[i]):
            i += 1
            continue
        j = i
        while j < len(src) and not HEADER_END.match(src[j]) and not (j > i and MODULE.match(src[j])):
            j += 1
        rows = []  # (line, indent, direction, type, dimensions, name, comment)
        for k in range(i, j):
            code, cmt = split(src[k])
            m = PORT.match(code)
            n = IFPORT.match(code)
            if m:
                rows.append((k, m.group(1), m.group(2), ' '.join(m.group(3).split()), m.group(4).rstrip(),
                             m.group(5), cmt.strip()))
            elif n and n.group(2) not in NOT_A_TYPE:  # an interface port: no direction
                rows.append((k, None, '', n.group(2), '', n.group(3), cmt.strip()))
            elif re.match(r'^\s*(input|output|inout)\b', code):
                rows = []  # a port this does not parse (a default value): leave the list alone
                break
        ind = {r[1] for r in rows if r[1] is not None}
        if len(ind) == 1:
            rows = [(r[0], ind.copy().pop()) + r[2:] for r in rows]
            dirs = [r for r in rows if r[2]]
            wt = max(len(r[3]) for r in dirs)
            wd = max(len(r[4]) for r in dirs)
            pre = []  # all before the name: direction, type and dimensions, or the interface type
            for r in rows:
                if not r[2]:
                    pre.append(r[3])
                    continue
                l = r[2].ljust(6)
                if wt:
                    l += ' ' + r[3].ljust(wt)
                if wd:
                    l += ' ' + r[4].ljust(wd)
                pre.append(l.rstrip())
            wp = max(len(l) for l in pre)
            new = [r[1] + l.ljust(wp) + ' ' + r[5] for l, r in zip(pre, rows)]
            wc = max(len(l) for l in new) + 2
            new = [l.ljust(wc) + r[6] if r[6] else l for l, r in zip(new, rows)]
            if all(len(l) <= LIMIT or l == src[r[0]] for l, r in zip(new, rows)):
                for l, r in reversed(list(zip(new, rows))):
                    old = src[r[0]].find('//')
                    src[r[0]] = l
                    carry(src, r[0], old, l.find('//'))
        i = j + 1
    return src


SUB = re.compile(r'^(\s*)((?:function|task)\b.*)$')
ARG = re.compile(r'^(?:(input|output|inout|ref)\s+)?(.*?)\s*((?:\[[^\]]*\]\s*)*)'
                 r'([A-Za-z_]\w*(?:\s*\[[^\]]*\])*)$')


def arg_open(code):
    """index of the '(' that opens the argument list (not in a [dimension])"""
    d = 0
    for k, ch in enumerate(code):
        if ch == '[':
            d += 1
        elif ch == ']':
            d -= 1
        elif ch == '(' and d == 0:
            return k
    return -1


def top_commas(s):
    """s split at its depth-0 commas"""
    out, d, last = [], 0, 0
    for k, ch in enumerate(s):
        if ch in '([{':
            d += 1
        elif ch in ')]}':
            d -= 1
        elif ch == ',' and d == 0:
            out.append(s[last:k].strip())
            last = k + 1
    out.append(s[last:].strip())
    return out


def args(src):
    """step 2g: a header over one line, one argument per line"""
    i = 0
    while i < len(src):
        m = SUB.match(src[i])
        o = arg_open(m.group(2)) if m else -1
        if o < 0:
            i += 1
            continue
        j = i
        while j < len(src) and not split(src[j])[0].endswith(');'):
            j += 1
        lines = src[i:j + 1]
        if j == len(src) or any('//' in l or '/*' in l for l in lines) or \
           (j == i and len(src[i]) <= LIMIT):
            i = j + 1
            continue
        ind, head = m.group(1), m.group(2)[:o + 1]
        body = ' '.join(l.strip() for l in lines)
        body = body[body.index('(', len(head.strip()) - 1) + 1:body.rindex(')')].strip()
        rows = []
        for a in top_commas(body):
            r = ARG.match(' '.join(a.split()))
            if not a or '=' in a or not r:
                rows = []
                break
            rows.append((r.group(1) or '', r.group(2), r.group(3).strip(), r.group(4)))
        if not rows:
            i = j + 1
            continue
        wd = max(len(r[0]) for r in rows)
        wt = max(len(r[1]) for r in rows)
        wm = max(len(r[2]) for r in rows)
        pre = []
        for r in rows:
            l = ''
            for w, f in ((wd, r[0]), (wt, r[1]), (wm, r[2])):
                if w:
                    l += f.ljust(w) + ' '
            pre.append(l.rstrip())
        wp = max(len(l) for l in pre)
        new = [ind + head]
        for k, (l, r) in enumerate(zip(pre, rows)):
            new.append(ind + '    ' + (l.ljust(wp) + ' ' if wp else '') + r[3] +
                       (',' if k < len(rows) - 1 else ''))
        new.append(ind + ');')
        if all(len(l) <= LIMIT for l in new):
            src[i:j + 1] = new
            j = i + len(new) - 1
        i = j + 1
    return src


check = sys.argv[1:2] == ['--check']
for f in sys.argv[1 + check:]:
    t = open(f).read()
    n = process(t)
    if n != t:
        if check:
            print(f)
        else:
            open(f, 'w').write(n)

# -----------------------------------------------------------------------------
# qa-kit: shared QA scripts of the Chili.CHIPS repos (see qa-kit/VERSION).
# Edit it in github.com/chili-chips/chili-qa-kit, never in a vendored copy;
# its sync/qa-kit-sync.sh deploys it.
# -----------------------------------------------------------------------------
