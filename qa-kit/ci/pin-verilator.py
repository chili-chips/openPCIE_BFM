#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# qa-kit: make a workflow that runs Verilator from the OSS CAD Suite build the
# pinned one (pins.env VERILATOR_REV), as the lint workflows do: the env pins,
# a cached build from the hash right after the suite's install step, and that
# build first on PATH. A workflow with VERILATOR_REV already is left alone.
#
# usage:  python3 pin-verilator.py <workflow.yml> ...
# Exit status 1 when a file has no OSS CAD Suite install step to follow.

import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PINS = dict(l.strip().split('=', 1) for l in open(os.path.join(HERE, 'pins.env'))
            if '=' in l and not l.startswith('#'))

STEPS = """
      - name: Cache Verilator
        id: verilator-cache
        uses: actions/cache@v6
        with:
          path: ~/verilator
          key: verilator-${{{{ runner.os }}}}-${{{{ env.VERILATOR_REV }}}}

      - name: Build Verilator ${{{{ env.VERILATOR_REV }}}}
        if: steps.verilator-cache.outputs.cache-hit != 'true'
        run: |
          sudo apt-get update -q
          sudo apt-get install -y -q autoconf flex bison help2man libfl-dev zlib1g-dev
          git clone -q --filter=blob:none https://github.com/verilator/verilator.git "$RUNNER_TEMP/verilator-src"
          cd "$RUNNER_TEMP/verilator-src"
          git checkout -q "$VERILATOR_SHA"
          autoconf
          ./configure --prefix="$HOME/verilator"
          make -j"$(nproc)"
          make install

      - name: The pinned Verilator first on PATH (not the suite's)
        run: |
          echo "$HOME/verilator/bin" >> "$GITHUB_PATH"
          "$HOME/verilator/bin/verilator" --version | grep -q -- "$VERILATOR_REV"
"""


def fix(path):
    text = open(path).read()
    if re.search(r'^  VERILATOR_REV:', text, re.M):
        return True
    lines = text.split('\n')
    # the env pins, after the suite's version
    for i, l in enumerate(lines):
        if re.match(r'^  OSS_CAD_SUITE_VERSION:', l):
            lines[i + 1:i + 1] = ['  VERILATOR_REV: %s   # qa-kit pins.env' % PINS['VERILATOR_REV'],
                                  '  VERILATOR_SHA: %s' % PINS['VERILATOR_SHA']]
            break
    else:
        return False
    # the build, after the suite's install step (its last line before the next step)
    for i, l in enumerate(lines):
        if 'YosysHQ/setup-oss-cad-suite@' in l:
            j = i + 1
            while j < len(lines) and not re.match(r'^      - ', lines[j]) and \
                    not (lines[j].strip() == '' and j + 1 < len(lines) and re.match(r'^      - ', lines[j + 1])):
                j += 1
            lines[j:j] = STEPS.format().rstrip('\n').split('\n')
            break
    else:
        return False
    open(path, 'w').write('\n'.join(lines))
    return True


bad = [p for p in sys.argv[1:] if not fix(p)]
for p in bad:
    print('pin-verilator.py: %s: no OSS CAD Suite env pin or install step' % p, file=sys.stderr)
sys.exit(1 if bad else 0)

# -----------------------------------------------------------------------------
# qa-kit: shared QA scripts of the Chili.CHIPS repos (see qa-kit/VERSION).
# Edit it in github.com/chili-chips/chili-qa-kit, never in a vendored copy;
# its sync/qa-kit-sync.sh deploys it.
# -----------------------------------------------------------------------------
