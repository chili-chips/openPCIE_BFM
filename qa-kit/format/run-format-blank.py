#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# run-format.sh step 2h.
# A blank line between typedefs: a typedef, with the comment lines above it,
# stands apart from the typedef before it.
#     } funct3_brnch_t;               } funct3_brnch_t;
#     // LOAD funct3          ->
#     typedef enum ...                // LOAD funct3
#                                     typedef enum ...
# The same in a parameter list #( ... ): a parameter with comment lines above
# it stands apart from the parameter before it, and no blank line comes
# between those comments and their parameter.
#     parameter bit A = 1'b0,         parameter bit A = 1'b0,
#     // 1: ...                ->
#                                     // 1: ...
#     parameter bit B = 1'b0          parameter bit B = 1'b0
#   usage: run-format-blank.py [--check] file...   (--check: print the files it would change)
import re, sys

TYPEDEF = re.compile(r'^\s*typedef\b')
COMMENT = re.compile(r'^\s*//')
PARAM   = re.compile(r'^\s*parameter\b')
OPEN    = re.compile(r'#\s*\(')


def code(line):
    i = line.find('//')
    return line if i < 0 else line[:i]


def typedef_ends(src):
    """The (first, last) line of each typedef, in order."""
    spans, i = [], 0
    while i < len(src):
        if not TYPEDEF.match(src[i]):
            i += 1
            continue
        depth, j = 0, i
        while j < len(src):                       # to the ';' outside any brace
            c = code(src[j])
            depth += c.count('{') - c.count('}')
            if depth == 0 and ';' in c:
                break
            j += 1
        spans.append((i, j))
        i = j + 1
    return spans


def param_lists(src):
    """The line numbers inside each parameter list #( ... ), its '#(' line excluded."""
    inside, i = set(), 0
    while i < len(src):
        m = OPEN.search(code(src[i]))
        if not m:
            i += 1
            continue
        c = code(src[i])[m.end():]
        depth, j = 1 + c.count('(') - c.count(')'), i
        while depth > 0 and j + 1 < len(src):
            j += 1
            if depth > 0:
                inside.add(j)
            c = code(src[j])
            depth += c.count('(') - c.count(')')
        i = j + 1
    return inside


def params(src):
    """Parameter lists: no blank between a comment and its parameter, and a
    blank between a commented parameter and the parameter line before it."""
    inside = param_lists(src)
    out = []
    for k, line in enumerate(src):
        if k in inside and PARAM.match(line):
            while out and out[-1].strip() == '' and len(out) > 1 and COMMENT.match(out[-2]):
                out.pop()                         # the comment goes with its parameter
            head = len(out)
            while head > 0 and COMMENT.match(out[head - 1]):
                head -= 1
            if head < len(out) and head > 0 and out[head - 1].strip() != '' \
                    and not OPEN.search(code(out[head - 1])):
                out.insert(head, '')
        out.append(line)
    return out


def process(text):
    src = params(text.split('\n'))
    ends = {last for _, last in typedef_ends(src)}
    out = []
    for k, line in enumerate(src):
        if TYPEDEF.match(line):
            head = len(out)                       # the comment lines above it go with it
            while head > 0 and COMMENT.match(out[head - 1]):
                head -= 1
            first = k - (len(out) - head)         # that comment's line in src
            if head > 0 and first - 1 in ends:
                out.insert(head, '')
        out.append(line)
    return '\n'.join(out)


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
