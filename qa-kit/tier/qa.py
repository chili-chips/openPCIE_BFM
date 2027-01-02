#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
"""qa-kit tier runner: a repo's checks in tiers, run in order, one verdict.

  python3 qa-kit/tier/qa.py fast              the fast tier (make qa)
  python3 qa-kit/tier/qa.py full              fast, then the long checks
  python3 qa-kit/tier/qa.py report <folder> [check]   judge a saved run again
  python3 qa-kit/tier/qa.py doctor            tools and versions against pins.env
  python3 qa-kit/tier/qa.py list              the checks of each tier, and
                                              what is wrong with the list
options: --checks FILE   the repo's check list (default <repo>/qa-checks.py)
         --root DIR      the repo (default: the folder that holds qa-kit/)
         --out DIR       result folder, new or empty (default qa-output/<tier>-<UTC>)
         --only A,B      only these checks of the tier (a partial run)
         --extra NAME:TOOL:CMD   one more check (TOOL may be "-")

The repo's qa-checks.py defines checks(tier, out): the Check list of a tier,
in run order (out: the result folder). It may set TIERS (default fast, full)
and DOCTOR (tools of its own, see envcheck.py).

Every check ends PASS, FAIL, SKIP or MISSING:
  PASS     exit 0 and every verdict line of the check is in its output
  FAIL     exit non-zero, killed by a signal, timed out, or a FAIL line
  SKIP     a tool or probe is missing (required: the run fails)
  MISSING  exit 0 but no verdict line, a declared result file is absent, or
           a prerequisite did not pass
The run exits 0 only when every required check is PASS and the tier has at
least one check; an optional check may SKIP, never FAIL. The folder holds
<check>.log per check and provenance.txt, written again after every check:
revision, dirty fingerprint, status and log checksum per check. `report`
says PASS, FAIL, INCOMPLETE, STALE or UNKNOWN for a saved folder on this
checkout (exit 0, 1, 3). Heavy checks run under one flock (QA_LOCK).
Stdlib only, Python 3.10 or later.
"""

import argparse
import hashlib
import importlib.util
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path

KIT = Path(__file__).resolve().parent.parent
LOCK = os.environ.get("QA_LOCK", os.path.join(tempfile.gettempdir(), "qa-kit-heavy.lock"))
PASS, FAIL, SKIP, MISSING = "PASS", "FAIL", "SKIP", "MISSING"
TIERS = ("fast", "full")
OUTPUT = "qa-output"            # the default result folders, left out of the dirty state
# a FAIL or ERROR line with exit 0, for a tool with no FAIL line of its own
FAIL_LINE = (r"^\s*(\*\*\*\s*)?(FAIL|FAILED|ERROR|Error)\b", r"\bFAILED\b")
NO_GIT = ("UNKNOWN (no git)", "no git: dirty state unknown", "UNKNOWN")


class Check:
    """One check. cmd: a bash command, run in the repo root.
    tools: commands it needs (missing: SKIP); probe: a bash test (false: SKIP)
    verdict: regexes that must all be in the output; fail: any one fails it
    prereq: checks that must PASS first; result: a file (repo-relative) it must write
    own(text, rc) -> (word, why): a judge of its own after the rules above
      (PASS, FAIL, or UNKNOWN for MISSING)
    judge(text, rc) -> (status, why): replaces every rule, for a check whose
      non-zero exit can be right (e.g. a size report that is never PASS)
    heavy: run under the flock QA_LOCK; required=False: may SKIP, never FAIL"""

    def __init__(self, name, cmd, tools=(), verdict=(), fail=(), prereq=(), heavy=False,
                 probe=None, probe_reason="", timeout=1800, required=True, result=None,
                 own=None, judge=None):
        self.name, self.cmd, self.tools = name, cmd, tuple(tools)
        self.verdict, self.fail, self.prereq = tuple(verdict), tuple(fail), tuple(prereq)
        self.heavy, self.probe, self.probe_reason = heavy, probe, probe_reason
        self.timeout, self.required, self.result = timeout, required, result
        self.own, self.judge = own, judge


# ---- kit judges: the kit's own scripts --------------------------------------
HYGIENE = {"verdict": (r"^hygiene passed$",), "fail": (r"^hygiene failed",)}
FORMAT = {"verdict": (r"^format passed$",), "fail": (r"^format failed$", r"^not formatted: ", r"^failed: ")}
PINS = {"verdict": (r"^check-pins: 0 finding\(s\)",), "fail": (r"^check-pins: [1-9]\d* finding",)}
FW_LITE = ("format", "cppcheck", "tidy", "build", "size", "reuse")
FW_HEAVY = ("host", "host-san", "olevels", "interop")


def lint(*phases):
    """run-lint.sh: its summary. Every phase named (default: every one in the
    summary) ran with 0 findings or is not applicable; a skipped one is MISSING."""
    def own(text, rc):
        part = text.split("\n== summary", 1)
        if len(part) < 2:
            return "UNKNOWN", "no lint summary"
        rows = dict(re.findall(r"^  ([\w-]+) +(.+)$", part[1], re.MULTILINE))
        bad = [f"{p} {s}" for p, s in rows.items() if not re.match(r"(0 finding|not applicable|skipped)", s)]
        if bad:
            return "FAIL", "; ".join(bad)[:200]
        skipped = [p for p, s in rows.items() if s.startswith("skipped")]
        if skipped or re.search(r"^  PARTIAL:", part[1], re.MULTILINE):
            return "UNKNOWN", "partial lint, skipped: " + (", ".join(skipped) or "see log")
        absent = [p for p in phases if p not in rows]
        if absent or not rows:
            return "UNKNOWN", "not every phase ran: missing " + (", ".join(absent) or "all")
        return "PASS", f"{len(rows)} phases, 0 findings"
    return own


def fw(*steps):
    """run-fw-qa.sh: FW QA passed, every step named ran ("lite", "heavy": the
    kit's default steps), olevels with its compare line; REPORT lines listed."""
    want = [s for x in steps for s in {"lite": FW_LITE, "heavy": FW_HEAVY}.get(x, (x,))]

    def own(text, rc):
        m = re.search(r"^FW QA failed:.*$", text, re.MULTILINE)
        if m:
            return "FAIL", m.group(0)
        ran = re.findall(r"^== ([\w-]+)$", text, re.MULTILINE)
        absent = [s for s in want if s not in ran]
        if absent:
            return "UNKNOWN", "steps that did not run: " + ", ".join(absent)
        if "olevels" in ran and not re.search(r"^olevels: (every level matches|not applicable)", text, re.MULTILINE):
            return "UNKNOWN", "olevels: no compare line"
        if not re.search(r"^FW QA passed$", text, re.MULTILINE):
            return "UNKNOWN", "no FW QA passed line"
        rep = re.search(r"^FW QA report only \(not in FW_GATE_STEPS\):(.*)$", text, re.MULTILINE)
        return "PASS", f"{len(ran)} steps passed" + (f", report only:{rep.group(1)}"[:200] if rep else "")
    return own


def report_only(end):
    """A check that reports only: PASS once it ran to its end line, the line in the reason."""
    def own(text, rc):
        lines = [m.group(0) for m in re.finditer(end, text, re.MULTILINE)]
        if not lines:
            return "UNKNOWN", "no end line: it did not run to its end"
        return "PASS", "report only: " + lines[-1]
    return own


# ---- the repo's check list -----------------------------------------------------
def load(path):
    """The repo's qa-checks.py as a module."""
    spec = importlib.util.spec_from_file_location("qa_checks", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    if not callable(getattr(mod, "checks", None)):
        raise ValueError(f"{path}: no checks(tier, out)")
    return mod


def tiers_of(mod):
    return tuple(getattr(mod, "TIERS", TIERS))


def list_problems(mod, out=Path("/tmp/a b/$x'y")):
    """What is wrong with a check list: empty tiers, names that repeat or would
    not be a file name, a check that no output can fail, a tier that does not
    start with the one before it, a command that is not bash or has the folder
    unquoted (out: a path that needs quoting)."""
    bad, prev = [], []
    for tier in tiers_of(mod):
        cs = mod.checks(tier, out)
        names = [c.name for c in cs]
        if not cs:
            bad.append(f"{tier}: no checks")
        for n in sorted({n for n in names if names.count(n) > 1}):
            bad.append(f"{tier}: {n} twice")
        for c in cs:
            if not re.fullmatch(r"[\w-]+", c.name):
                bad.append(f"{tier}: name {c.name!r}: letters, digits, _ and - only")
            if not (c.fail or c.verdict or c.own or c.judge or c.result):
                bad.append(f"{tier}: {c.name}: no verdict, FAIL line or judge: only its exit code can fail it")
            if subprocess.run(["bash", "-n", "-c", c.cmd], capture_output=True).returncode:
                bad.append(f"{tier}: {c.name}: not a bash command")
            if str(out) in c.cmd.replace(shlex.quote(str(out)), ""):
                bad.append(f"{tier}: {c.name}: the result folder unquoted (shlex.quote it)")
            for p in c.prereq:
                if p not in names[:names.index(c.name)]:
                    bad.append(f"{tier}: {c.name}: prerequisite {p} does not run before it")
        if names[:len(prev)] != prev:
            bad.append(f"{tier}: does not start with the tier before it")
        prev = names
    return bad


# ---- git state -------------------------------------------------------------------
def git(root, *args):
    """git, read-only. A worktree made by Git for Windows names its git folder
    with a drive letter: a Linux git needs the WSL path of it."""
    where = []
    link = Path(root, ".git")
    if os.name != "nt" and link.is_file():
        m = re.match(r"gitdir: ([A-Za-z]:[/\\].*)", link.read_text(encoding="utf-8", errors="replace"))
        if m and shutil.which("wslpath"):
            p = subprocess.run(["wslpath", "-a", "-u", m.group(1).strip()], capture_output=True, text=True)
            if p.returncode == 0:
                where = [f"--git-dir={p.stdout.strip()}", f"--work-tree={root}"]
    try:
        p = subprocess.run(["git", *where, *args], cwd=root, capture_output=True, timeout=300)
    except (OSError, subprocess.TimeoutExpired):
        return 1, b""
    return p.returncode, p.stdout


def git_state(root, out=None):
    """(revision, "clean" or "dirty (N changed paths)", fingerprint) of the
    checkout: every change to tracked files and the content of untracked ones,
    not ignored ones, not qa-output/ and not the result folder."""
    skip = [f":(exclude){OUTPUT}"]
    if out is not None:
        try:
            skip.append(f":(exclude){Path(out).resolve().relative_to(Path(root).resolve()).as_posix()}")
        except ValueError:
            pass
    rc, head = git(root, "rev-parse", "HEAD")
    rc2, status = git(root, "status", "--porcelain", "-z", "--untracked-files=all", "--", ".", *skip)
    rc3, diff = git(root, "diff", "HEAD", "--binary", "--", ".", *skip)
    if rc or rc2 or rc3:
        return NO_GIT
    head = head.decode().strip()
    entries = [e for e in status.decode("utf-8", errors="replace").split("\0") if e]
    # -z: "XY path", a rename adds its old path as the next entry
    paths, it = [], iter(entries)
    for e in it:
        paths.append(e)
        if e[:1] in "RC":
            next(it, None)
    if not paths:
        return head, "clean", "clean"
    h = hashlib.sha256(diff)
    for e in sorted(p for p in paths if p.startswith("?? ")):
        h.update(e[3:].encode() + sha(Path(root, e[3:])).encode())
    return head, f"dirty ({len(paths)} changed paths)", h.hexdigest()[:16]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()[:16] if path.is_file() else "none"


def read_text(path):
    try:
        return Path(path).read_text(encoding="utf-8", errors="replace")
    except OSError:
        return ""


# ---- one check, one tier -------------------------------------------------------------
def run_check(c, out, root, results):
    """Run one check; return (status, rc, seconds, reason). results: earlier statuses by name."""
    log = out / f"{c.name}.log"
    start = time.monotonic()

    def not_run(status, reason):          # no log of an earlier run may stay in the folder
        log.write_text(f"$ {c.cmd}\nnot run: {status}, {reason}\n", encoding="utf-8")
        return status, status, 0.0, reason

    for p in c.prereq:
        if results.get(p) != PASS:
            return not_run(MISSING, f"prerequisite {p} did not pass ({results.get(p, 'not run')})")
    for tool in c.tools + (("flock",) if c.heavy else ()):
        if shutil.which(tool) is None:
            return not_run(SKIP, f"tool missing: {tool}")
    if c.probe and subprocess.run(["bash", "-c", c.probe], cwd=root, capture_output=True).returncode != 0:
        return not_run(SKIP, c.probe_reason or "probe failed")
    cmd = c.cmd
    if c.heavy:
        cmd = f"flock {shlex.quote(LOCK)} bash -c {shlex.quote(cmd)}"
    if c.result:                          # only this run's files are evidence
        Path(root, c.result).unlink(missing_ok=True)
    with open(log, "w", encoding="utf-8") as f:
        f.write(f"$ {c.cmd}\n")
        f.flush()
        proc = subprocess.Popen(["bash", "-c", cmd], cwd=root, stdout=f, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, start_new_session=True)
        try:
            raw = proc.wait(timeout=c.timeout)
        except subprocess.TimeoutExpired:
            stop(proc)
            f.write(f"\nTIMEOUT after {c.timeout}s\n")
            return FAIL, 124, round(time.monotonic() - start, 1), f"timeout after {c.timeout}s"
        except BaseException:             # Ctrl-C: the check is in its own session and would run on
            stop(proc)
            f.write("\nINTERRUPTED\n")
            raise
    status, rc, reason = judge(c, out, root, raw)
    return status, rc, round(time.monotonic() - start, 1), reason


def stop(proc):
    try:
        os.killpg(proc.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    proc.wait()


def judge(c, out, root, raw):
    """(status, rc, reason) of a check that ran, from its exit code, its log and
    its result file. Used for a run and again for a saved folder: one set of rules."""
    if raw < 0:
        return FAIL, 128 - raw, f"killed by signal {-raw}"
    text = read_text(out / f"{c.name}.log")
    if c.judge:
        status, why = c.judge(text, raw)
        return status, raw, why
    if raw != 0:
        return FAIL, raw, f"exit {raw}"
    if c.result and not Path(root, c.result).is_file():
        return MISSING, 0, f"result file missing: {c.result}"
    for pat in c.fail:
        if re.search(pat, text, re.MULTILINE):
            return FAIL, 0, f"FAIL line: {pat}"
    for pat in c.verdict:
        if not re.search(pat, text, re.MULTILINE):
            return MISSING, 0, f"exit 0 but no verdict line: {pat}"
    if c.own:
        word, why = c.own(text, raw)
        return {"PASS": PASS, "UNKNOWN": MISSING, "MISSING": MISSING}.get(word, FAIL), 0, why
    if c.verdict or c.result:
        return PASS, 0, "verdict line present"
    return PASS, 0, "exit 0, no FAIL line (this check has no verdict line)"


def run_tier(checks, out, root, save=lambda rows: None):
    """save(rows) after every check: what is on disk is never more than what has run."""
    out.mkdir(parents=True, exist_ok=True)
    results, rows = {}, []
    save(rows)
    for c in checks:
        status, rc, secs, reason = run_check(c, out, root, results)
        results[c.name] = status
        rows.append((c, status, rc, secs, reason))
        save(rows)
        print(f"{status:8} {c.name:20} {secs:8.1f}s  {reason}", flush=True)
    return rows


def overall(rows):
    if not rows:
        return False, "tier has zero checks: nothing was verified"
    # a required check must PASS; an optional one may SKIP or be MISSING, never FAIL
    bad = [(c.name, s) for c, s, *_ in rows
           if (c.required and s != PASS) or (not c.required and s == FAIL)]
    if bad:
        return False, "required not PASS: " + ", ".join(f"{n} {s}" for n, s in bad)
    return True, "all required checks PASS"


# ---- provenance ----------------------------------------------------------------------
def write_provenance(out, tier, checks, rows, state, started, result="INCOMPLETE"):
    """checks: all that this run was to do. A name there without a line below:
    the run stopped before it. rc is 0 only for PASS; exit is the command's."""
    rev, tree, changes = state
    lines = [f"tier={tier}", f"revision={rev}", f"tree={tree}", f"changes={changes}",
             f"kit={read_text(KIT / 'VERSION').strip()}",
             f"started={started.strftime('%Y-%m-%dT%H:%M:%SZ')}",
             f"written={datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')}",
             "checks=" + ",".join(c.name for c in checks), f"result={result}"]
    for c, status, rc, secs, reason in rows:
        shown = 0 if status == PASS else rc if status == FAIL and rc != 0 else status
        lines.append(f"{c.name} rc={shown} wall_s={secs} status={status} exit={rc} log={sha(out / f'{c.name}.log')}")
    tmp = out / "provenance.tmp"
    tmp.write_text("\n".join(lines) + "\n", encoding="utf-8")
    tmp.replace(out / "provenance.txt")


STEP = re.compile(r"^([\w-]+) rc=\S+ wall_s=([\d.]+) status=(\w+) exit=(\S+) log=(\w+)$", re.MULTILINE)


def saved_report(folder, root, mod, state=None):
    """(word, why, rows) of a saved folder; rows: (name, status, seconds, reason).
    A recorded PASS counts only if the log is the one of that run and judge()
    still says PASS on it. The word is PASS, FAIL, INCOMPLETE (stopped, a part
    of the tier, or a required check without a result), STALE (all passed, on
    another state of the code) or UNKNOWN (all passed, the state not known)."""
    folder = Path(folder).resolve()
    text = read_text(folder / "provenance.txt")
    info = dict(ln.split("=", 1) for ln in text.splitlines() if re.match(r"^\w+=", ln))
    if "tier" not in info or "checks" not in info:
        return "UNKNOWN", f"no provenance.txt of a tier run in {folder}", []
    lines = {m.group(1): m.groups()[1:] for m in STEP.finditer(text)}
    tier = info["tier"].split()[0]
    known = {c.name: c for c in mod.checks(tier, folder)} if tier in tiers_of(mod) else {}
    planned = [n for n in info["checks"].split(",") if n]
    rows = []
    for name in planned:
        c = known.get(name) or Check(name, "", fail=FAIL_LINE)      # an --extra check
        log = folder / f"{name}.log"
        if name not in lines:
            rows.append((c, MISSING, 0, 0.0, "no result: the run stopped before its end"))
            continue
        secs, status, code, digest = lines[name]
        why = "as recorded"
        if not log.is_file():
            status, why = (MISSING if status == PASS else status), "log missing"
        elif sha(log) != digest:
            status, why = (MISSING if status == PASS else status), "the log is not the one of this run (changed since)"
        elif status == PASS:
            status, _, why = judge(c, folder, root, int(code) if code.lstrip("-").isdigit() else 1)
        elif re.fullmatch(r"-?\d+", code) and c.judge is None:
            why = f"exit {code}"
        else:
            why = next((ln for ln in reversed(read_text(log).splitlines()) if ln.startswith("not run")), why)
        rows.append((c, status, code, float(secs), why))
    ok, why = overall(rows)
    absent = [n for n in known if n not in planned]
    if any(s == FAIL for _, s, *_ in rows):
        word = "FAIL"
    elif not ok:
        word = "INCOMPLETE"
    elif info.get("result", "").startswith("NOT PASS"):
        word, why = "FAIL", "the run itself ended " + info["result"]
    elif info.get("result") == "INCOMPLETE":
        word, why = "INCOMPLETE", "the run has no end record"
    elif not known or absent:
        word, why = "INCOMPLETE", f"{len(planned)} checks passed, not a full tier: without " + ", ".join(absent)
    else:
        word, why = freshness(info, state or git_state(root), why)
    return word, why, [(c.name, s, secs, y) for c, s, _, secs, y in rows]


def freshness(info, now, why):
    """(word, why) for a result that passed; info: its provenance, now: git_state() of this checkout."""
    was = (info.get("revision", NO_GIT[0]), info.get("changes"))
    if was[0] == NO_GIT[0] or now[0] == NO_GIT[0]:
        return "UNKNOWN", why + ", but the revision is not known: this checkout may have other code"
    if was != (now[0], now[2]):
        return "STALE", (f"passed on {was[0][:10]} ({info.get('tree')}), this checkout is {now[0][:10]} ({now[1]})"
                         + (", with other changes" if was[0] == now[0] else ""))
    return "PASS", why


def cmd_report(folder, root, mod, only=None, state=None):
    """Print the verdict of a saved folder (or of one check of it); exit 0 PASS, 1 FAIL, 3 else."""
    folder = Path(folder)
    if folder.is_file():                  # a log: that check of its folder
        only, folder = only or folder.stem, folder.parent
    word, why, rows = saved_report(folder, root, mod, state)
    info = dict(ln.split("=", 1) for ln in read_text(Path(folder, "provenance.txt")).splitlines()
                if re.match(r"^\w+=", ln))
    print(f"QA {Path(folder).resolve().name}  tier={info.get('tier')}  kit={info.get('kit', '?')}\n"
          f"  revision: {info.get('revision', '?')[:12]}  {info.get('tree', '')}")
    rows = [r for r in rows if only in (None, r[0])]
    if not rows:
        print(f"UNKNOWN  {only or why}: not a check of this run" if only else f"UNKNOWN  {why}")
        return 3
    for name, status, secs, reason in rows:
        print(f"  {status:8} {name:20} {secs:8.1f}s{'' if status == PASS else '  ' + reason}")
    if only is not None:
        word = rows[0][1]
        if word == PASS:
            word, why = freshness(info, state or git_state(root), "")
            if word != PASS:
                print(f"{word}  {why}")
    else:
        print(f"{word}  {why}\n  logs: {Path(folder).resolve()}")
    return {"PASS": 0, "FAIL": 1}.get(word, 3)


# ---- main -----------------------------------------------------------------------------
def repo_of(args):
    root = Path(args.root).resolve() if args.root else KIT.parent
    checks = Path(args.checks).resolve() if args.checks else root / "qa-checks.py"
    return root, checks


def run_main(args, ap, mod, root):
    if args.tier not in tiers_of(mod):
        ap.error(f"tier must be one of {', '.join(tiers_of(mod))}: {args.tier}")
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    out = Path(args.out).resolve() if args.out else root / OUTPUT / f"{args.tier}-{stamp}"
    n = 1
    while not args.out and out.exists():          # two runs in one second
        n += 1
        out = root / OUTPUT / f"{args.tier}-{stamp}-{n}"
    if out.exists() and (not out.is_dir() or any(out.iterdir())):
        ap.error(f"--out must be a new or an empty folder, old results would mix with this run's: {out}")
    out.mkdir(parents=True, exist_ok=True)
    if "/" in os.environ.get("CHECKRTL", ""):      # relative to the caller; the checks run in the repo root
        os.environ["CHECKRTL"] = os.path.abspath(os.environ["CHECKRTL"])
    started = datetime.now(timezone.utc)
    checks = list(mod.checks(args.tier, out))
    for spec in args.extra:
        name, tool, cmd = (spec.split(":", 2) + ["", ""])[:3]
        if not re.fullmatch(r"[\w-]+", name) or name in [c.name for c in checks] or not cmd:
            ap.error(f"--extra NAME:TOOL:CMD, NAME new, of letters, digits, _ and -: {spec!r}")
        checks.append(Check(name, cmd, () if tool == "-" else (tool,), (), FAIL_LINE))
    n_tier = len(checks)
    if args.only:
        keep = set(args.only.split(","))
        unknown = keep - {c.name for c in checks}
        if unknown:
            ap.error("--only: not a check of the tier: " + ", ".join(sorted(unknown)))
        checks = [c for c in checks if c.name in keep]
        print(f"--only: {len(checks)} of the tier's checks selected (not a full tier run)")
    state = git_state(root, out)
    print(f"qa {args.tier}: {len(checks)} checks, folder {out}")
    part = f" PARTIAL ({len(checks)} of {n_tier} checks)" if args.only else ""

    def save(rows, result="INCOMPLETE"):
        write_provenance(out, args.tier + part, checks, rows, state, started, result)
    try:
        rows = run_tier(checks, out, root, save)
    except KeyboardInterrupt:
        print(f"\nqa {args.tier}: INTERRUPTED, the results so far are in {out}")
        return 130
    ok, why = overall(rows)
    end = git_state(root, out)
    if ok and end != state:
        ok, why = False, f"the code changed during the run: {state[1]} at the start, {end[1]} at the end"
    save(rows, "PASS" if ok else "NOT PASS")
    # what report says of the folder just written, read back from the disk
    word, _, saved = saved_report(out, root, mod, end)
    differ = [f"{c.name}: {s}, read back as {r}" for (c, s, *_), (_, r, *_) in zip(rows, saved) if s != r]
    if differ:
        ok, why = False, "the saved results do not give the same verdict: " + "; ".join(differ)
        save(rows, "NOT PASS")
        word = "FAIL"
    counts = {s: sum(1 for _, st, *_ in rows if st == s) for s in (PASS, FAIL, SKIP, MISSING)}
    print(f"\nqa {args.tier}{part}: {'PASS' if ok else 'NOT PASS'}  {why}")
    print("counts: " + " ".join(f"{k}={v}" for k, v in counts.items()) + f"  revision={state[0][:10]} {state[1]}")
    print(f"report: {word}")
    print(f"logs: {out}")
    return 0 if ok else 1


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    ap = argparse.ArgumentParser(prog="qa.py", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tier", help="a tier (fast, full), report, doctor or list")
    ap.add_argument("target", nargs="*", help="report: <folder or log> [check]")
    ap.add_argument("--checks", default=os.environ.get("QA_CHECKS"))
    ap.add_argument("--root", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--extra", action="append", default=[], metavar="NAME:TOOL:CMD")
    ap.add_argument("--only", default="", metavar="NAME,NAME", help="run only these checks of the tier")
    ap.add_argument("--pins", default=None, help="doctor: a pins.env (default qa-kit/ci/pins.env)")
    args = ap.parse_args(argv)
    root, path = repo_of(args)
    try:
        mod = load(path) if path.is_file() else None
    except Exception as e:                    # the repo's file: show its error, not a trace of ours
        ap.exit(2, f"qa.py: cannot load {path}: {type(e).__name__}: {e}\n")
    if args.tier == "doctor":
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        import envcheck
        return envcheck.doctor(mod, Path(args.pins) if args.pins else KIT / "ci" / "pins.env")
    if mod is None:
        ap.exit(2, f"qa.py: no check list {path} (--checks FILE)\n")
    if args.tier == "report":
        if not args.target:
            ap.error("report <folder or log> [check]")
        return cmd_report(args.target[0], root, mod, args.target[1] if len(args.target) > 1 else None)
    if args.tier == "list":
        for tier in tiers_of(mod):
            cs = mod.checks(tier, root / OUTPUT / tier)
            print(f"{tier}: " + " ".join(c.name + ("" if c.required else "?") for c in cs))
        bad = list_problems(mod)
        for b in bad:
            print(f"problem: {b}")
        print(f"list: {len(bad)} problem(s)  (name? = optional)")
        return int(bool(bad))
    if args.target:
        ap.error(f"unexpected arguments: {' '.join(args.target)}")
    return run_main(args, ap, mod, root)


if __name__ == "__main__":
    sys.modules.setdefault("qa", sys.modules["__main__"])     # qa-checks.py imports qa: this one
    sys.exit(main())

# -----------------------------------------------------------------------------
# qa-kit: shared QA scripts of the Chili.CHIPS repos (see qa-kit/VERSION).
# Edit it in github.com/chili-chips/chili-qa-kit, never in a vendored copy;
# its sync/qa-kit-sync.sh deploys it.
# -----------------------------------------------------------------------------
