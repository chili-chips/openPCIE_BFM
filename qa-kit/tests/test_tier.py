# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# Self-test of the tier runner (qa-kit/tier/qa.py): fake checks and synthetic
# logs, nothing heavy runs. run-tests.sh runs it:
#   python3 -B -m unittest -v test_tier     (in qa-kit/tests)

import contextlib
import io
import os
import re
import shlex
import subprocess
import sys
import tempfile
import types
import unittest
from datetime import datetime, timezone
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "tier"))
import qa  # noqa: E402

EXAMPLE = HERE.parent.parent / "examples" / "tier" / "qa-checks.py"
STATE = ("a" * 40, "clean", "clean")


def quiet(fn, *args, **kw):
    """fn's result and everything it printed."""
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf), contextlib.redirect_stderr(buf):
        try:
            rc = fn(*args, **kw)
        except SystemExit as e:
            rc = e.code
    return rc, buf.getvalue()


def module(checks, tiers=("fast", "full")):
    """A check list as qa-checks.py gives it; checks: a list, or a function of (tier, out)."""
    return types.SimpleNamespace(checks=checks if callable(checks) else lambda tier, out: checks, TIERS=tiers)


def git_repo(root):
    def git(*args):
        subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@t", *args], cwd=root, check=True,
                       capture_output=True)
    git("init", "-q")
    (root / "a").write_text("1\n")
    git("add", ".")
    git("commit", "-q", "-m", "x")
    return git


class Checks(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.out = self.root / "out"
        self.out.mkdir()

    def run_one(self, check, results=None):
        return qa.run_check(check, self.out, self.root, results or {})

    def status(self, check, results=None):
        return self.run_one(check, results)[0]

    def test_pass_with_verdict(self):
        self.assertEqual(self.status(qa.Check("p", "echo OK", verdict=(r"^OK$",), fail=(r"^FAIL",))), qa.PASS)

    def test_pass_without_verdict_line_needs_exit_zero(self):
        st, _, _, why = self.run_one(qa.Check("p", "true", fail=qa.FAIL_LINE))
        self.assertEqual(st, qa.PASS)
        self.assertIn("no verdict line", why)

    def test_nonzero_exit_is_fail(self):
        st, rc, _, why = self.run_one(qa.Check("f", "echo OK; exit 3", verdict=(r"^OK$",)))
        self.assertEqual((st, rc), (qa.FAIL, 3))
        self.assertIn("exit 3", why)

    def test_fail_line_with_exit_zero_is_fail(self):
        self.assertEqual(self.status(qa.Check("f", "echo OK; echo FAILED", verdict=(r"^OK$",), fail=(r"^FAILED",))),
                         qa.FAIL)

    def test_zero_exit_without_verdict_line_is_missing(self):
        self.assertEqual(self.status(qa.Check("nv", "echo hello", verdict=(r"^OK$",))), qa.MISSING)

    def test_verdict_line_in_the_echoed_command_does_not_count(self):
        # the log starts with the command: an anchored verdict is not found in it
        self.assertEqual(self.status(qa.Check("e", "true 'OK'", verdict=(r"^OK$",))), qa.MISSING)

    def test_tool_missing_is_skip(self):
        st, _, _, why = self.run_one(qa.Check("t", "true", tools=("no_such_tool_for_qa_test",)))
        self.assertEqual(st, qa.SKIP)
        self.assertIn("no_such_tool_for_qa_test", why)

    def test_probe_failure_is_skip(self):
        st, _, _, why = self.run_one(qa.Check("pr", "true", probe="false", probe_reason="plugin absent"))
        self.assertEqual((st, why), (qa.SKIP, "plugin absent"))

    def test_crash_by_signal_is_fail(self):
        st, _, _, why = self.run_one(qa.Check("k", "kill -9 $$"))
        self.assertEqual(st, qa.FAIL)
        self.assertIn("signal", why)

    def test_timeout_is_fail(self):
        st, rc, _, why = self.run_one(qa.Check("to", "sleep 5", timeout=1))
        self.assertEqual((st, rc), (qa.FAIL, 124))
        self.assertIn("timeout", why)

    def test_declared_result_file_missing_is_missing(self):
        self.assertEqual(self.status(qa.Check("lg", "true", result="no_such_result.txt")), qa.MISSING)
        self.assertEqual(self.status(qa.Check("lg", "touch r.txt", result="r.txt")), qa.PASS)

    def test_old_result_file_is_no_evidence(self):
        (self.root / "r.txt").write_text("old")
        self.assertEqual(self.status(qa.Check("lg", "true", result="r.txt")), qa.MISSING)

    def test_prerequisite_not_passed_is_missing(self):
        c = qa.Check("dep", "true", prereq=("gen",))
        self.assertEqual(self.status(c, {"gen": qa.FAIL}), qa.MISSING)
        self.assertEqual(self.status(c, {"gen": qa.PASS}), qa.PASS)

    def test_a_check_that_did_not_run_leaves_no_old_log(self):
        (self.out / "x.log").write_text("OK")
        self.assertEqual(self.status(qa.Check("x", "true", tools=("no_such_tool_xyz",))), qa.SKIP)
        text = (self.out / "x.log").read_text()
        self.assertNotIn("OK", text)
        self.assertIn("not run", text)

    def test_fail_line_patterns(self):
        for line in ("FAIL: broke", "*** FAILED", "ERROR: broke", "sim_x FAILED (seed 1)"):
            self.assertEqual(self.status(qa.Check("x", f"echo '{line}'", fail=qa.FAIL_LINE)), qa.FAIL, line)
        self.assertEqual(self.status(qa.Check("y", "echo '0 failed, 3 passed'", fail=qa.FAIL_LINE)), qa.PASS)

    def test_own_judge_after_the_rules(self):
        own = qa.report_only(r"^done .*$")
        self.assertEqual(self.status(qa.Check("o", "echo 'done 3 findings'", own=own)), qa.PASS)
        self.assertEqual(self.status(qa.Check("o", "echo nothing", own=own)), qa.MISSING)
        self.assertEqual(self.status(qa.Check("o", "echo 'done'; exit 1", own=own)), qa.FAIL)

    def test_custom_judge_replaces_the_rules(self):
        # a size report: exit 2 is right when the image does not fit; never PASS
        def size(text, rc):
            m = re.search(r"^image (\d+) B, limit (\d+) B$", text, re.MULTILINE)
            if not m or (rc != 0) != (int(m[1]) > int(m[2])):
                return qa.FAIL, f"exit {rc} not explained by the size"
            return qa.SKIP, f"size report only: {m[0]}"
        for cmd, want in (("echo 'image 9 B, limit 8 B'; exit 2", qa.SKIP), ("echo 'image 7 B, limit 8 B'", qa.SKIP),
                          ("echo 'image 9 B, limit 8 B'", qa.FAIL), ("exit 2", qa.FAIL)):
            self.assertEqual(self.status(qa.Check("size", cmd, judge=size, required=False)), want, cmd)

    def test_every_check_runs_after_a_failure(self):
        checks = [qa.Check("a", "exit 1"), qa.Check("b", "true"), qa.Check("c", "kill -9 $$")]
        rows = quiet(qa.run_tier, checks, self.out, self.root)[0]
        self.assertEqual([s for _, s, *_ in rows], [qa.FAIL, qa.PASS, qa.FAIL])
        self.assertFalse(qa.overall(rows)[0])

    def test_heavy_check_runs_under_the_lock(self):
        lock = self.root / "lock"
        with mock.patch.object(qa, "LOCK", str(lock)):
            st = self.status(qa.Check("h", "flock -n 9 9>>" + shlex.quote(str(lock)) + " && echo FREE || echo HELD",
                                      verdict=(r"^HELD$",), heavy=True))
        self.assertEqual(st, qa.PASS)


class Overall(unittest.TestCase):
    def rows(self, *statuses, required=True):
        return [(qa.Check(f"c{i}", "true", required=required), s, 0, 0, "") for i, s in enumerate(statuses)]

    def test_zero_checks_is_not_pass(self):
        self.assertFalse(qa.overall([])[0])

    def test_all_pass(self):
        self.assertTrue(qa.overall(self.rows(qa.PASS, qa.PASS))[0])

    def test_required_skip_or_missing_fails(self):
        self.assertFalse(qa.overall(self.rows(qa.PASS, qa.SKIP))[0])
        self.assertFalse(qa.overall(self.rows(qa.MISSING))[0])

    def test_optional_skip_does_not_fail_optional_fail_does(self):
        self.assertTrue(qa.overall(self.rows(qa.PASS, qa.SKIP, qa.MISSING, required=False))[0])
        self.assertFalse(qa.overall(self.rows(qa.PASS, qa.FAIL, required=False))[0])


class KitJudges(unittest.TestCase):
    """The kit's judges on output as the kit's scripts print it."""

    def judge(self, text, **kw):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            (out / "text").write_text(text + "\n")
            return qa.run_check(qa.Check("x", f"cat {shlex.quote(tmp)}/text", **kw), out, out, {})[0]

    def summary(self, **rows):
        return "== tags\n-- tags: 0 finding(s)\n\n== summary  (chip view)\n" + "\n".join(
            f"  {p:14} {s}" for p, s in rows.items())

    def test_lint_needs_every_phase_clean(self):
        clean = "0 finding(s), 0 waived (0 inline)"
        lint = qa.lint("tags", "yosys")
        self.assertEqual(self.judge(self.summary(tags=clean, yosys=clean), own=lint), qa.PASS)
        self.assertEqual(self.judge(self.summary(tags=clean, yosys="not applicable (sim view)"), own=lint), qa.PASS)
        for bad, want in (("2 finding(s), 0 waived (0 inline), see x", qa.FAIL), ("FAILED (exit 1), see x", qa.FAIL),
                          ("FAILED (no result)", qa.FAIL), ("skipped (yosys not found)", qa.MISSING)):
            self.assertEqual(self.judge(self.summary(tags=clean, yosys=bad), own=lint), want, bad)
        self.assertEqual(self.judge(self.summary(tags=clean), own=lint), qa.MISSING)          # yosys did not run
        self.assertEqual(self.judge("== tags\n-- tags: 0 finding(s)", own=lint), qa.MISSING)    # no summary
        self.assertEqual(self.judge(self.summary(tags=clean) + "\n  PARTIAL: skipped phase(s) accepted",
                                    own=qa.lint()), qa.MISSING)
        self.assertEqual(self.judge(self.summary(tags=clean), own=qa.lint()), qa.PASS)

    def test_fw_needs_its_passed_line_and_every_step(self):
        steps = "".join(f"\n== {s}\nok\n" for s in qa.FW_LITE)
        self.assertEqual(self.judge(steps + "\nFW QA passed", own=qa.fw("lite")), qa.PASS)
        self.assertEqual(self.judge(steps + "\nFW QA failed: tidy", own=qa.fw("lite")), qa.FAIL)
        self.assertEqual(self.judge(steps, own=qa.fw("lite")), qa.MISSING)
        self.assertEqual(self.judge("== format\nFW QA passed", own=qa.fw("lite")), qa.MISSING)
        heavy = "== host\n== olevels\nolevels: every level matches Os (outputs in x)\nFW QA passed"
        self.assertEqual(self.judge(heavy, own=qa.fw("host", "olevels")), qa.PASS)
        self.assertEqual(self.judge(heavy.replace("every level matches", "x"), own=qa.fw("host", "olevels")), qa.MISSING)

    def test_fw_report_only_steps_pass_and_are_named(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            (out / "t").write_text("== tidy\nREPORT: tidy: 3 (not in FW_GATE_STEPS)\n"
                                   "FW QA report only (not in FW_GATE_STEPS): tidy: 3\nFW QA passed\n")
            st, _, _, why = qa.run_check(qa.Check("x", f"cat {shlex.quote(tmp)}/t", own=qa.fw("tidy")), out, out, {})
        self.assertEqual(st, qa.PASS)
        self.assertIn("report only", why)

    def test_hygiene_format_pins(self):
        for kw, good, bad in ((qa.HYGIENE, "hygiene passed", "hygiene failed: eol"),
                              (qa.FORMAT, "format passed", "not formatted: a.sv\nformat failed"),
                              (qa.PINS, "check-pins: 0 finding(s) in x", "check-pins: 2 finding(s) in x")):
            self.assertEqual(self.judge(good, **kw), qa.PASS, good)
            self.assertEqual(self.judge(bad, **kw), qa.FAIL, bad)
            self.assertEqual(self.judge("== eol", **kw), qa.MISSING, kw)       # stopped before its end

    def test_format_engine_prints_its_verdict(self):
        text = (HERE.parent / "format" / "format-lib.sh").read_text()
        self.assertIn('echo "format passed"', text)
        self.assertIn('echo "format failed"', text)


class CheckLists(unittest.TestCase):
    # examples/ is in the kit repo only, not in a vendored qa-kit/
    @unittest.skipUnless(EXAMPLE.exists(), "no examples/ (vendored copy)")
    def test_the_example_list_has_no_problem(self):
        self.assertEqual(qa.list_problems(qa.load(EXAMPLE)), [])

    @unittest.skipUnless(EXAMPLE.exists(), "no examples/ (vendored copy)")
    def test_the_example_can_fail_by_output_in_every_check(self):
        for tier in ("fast", "full"):
            for c in qa.load(EXAMPLE).checks(tier, Path("/x")):
                self.assertTrue(c.fail or c.verdict or c.own or c.judge, c.name)

    def test_problems_are_found(self):
        def checks(tier, out):
            q = shlex.quote(str(out))
            fast = [qa.Check("a", "true", fail=qa.FAIL_LINE), qa.Check("a", "true", fail=qa.FAIL_LINE),
                    qa.Check("b c", "true", fail=qa.FAIL_LINE), qa.Check("bare", "true"),
                    qa.Check("unquoted", f"OUT={out}/x true", fail=qa.FAIL_LINE),
                    qa.Check("quoted", f"OUT={q}/x true", fail=qa.FAIL_LINE),
                    qa.Check("syntax", "if then", fail=qa.FAIL_LINE),
                    qa.Check("early", "true", fail=qa.FAIL_LINE, prereq=("late",)),
                    qa.Check("late", "true", fail=qa.FAIL_LINE)]
            return fast if tier == "fast" else [qa.Check("other", "true", fail=qa.FAIL_LINE)] + fast
        text = "\n".join(qa.list_problems(module(checks)))
        for want in ("fast: a twice", "name 'b c'", "bare: no verdict", "unquoted: the result folder unquoted",
                     "syntax: not a bash command", "early: prerequisite late", "full: does not start with"):
            self.assertIn(want, text)
        self.assertNotIn("quoted: the result", text.replace("unquoted: the result", ""))
        self.assertIn("fast: no checks", "\n".join(qa.list_problems(module([]))))


class Saved(unittest.TestCase):
    """A saved folder, as `qa.py report` reads it: the same status for each check as in the run."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.out = self.root / "with space"
        self.now = STATE               # the checkout at the time of the report
        self.checks = [qa.Check("one", "echo OK", verdict=(r"^OK$",)), qa.Check("two", "echo hi", fail=qa.FAIL_LINE),
                       qa.Check("info", "true", tools=("no_such_tool_xyz",), required=False)]

    def run_tier(self, checks=None, stop_after=None, state=STATE, result=None):
        checks = checks or self.checks
        rows = []

        def save(got, word="INCOMPLETE"):
            rows[:] = got
            qa.write_provenance(self.out, "fast", checks, got, state, datetime(2026, 1, 2, tzinfo=timezone.utc), word)
            if stop_after is not None and len(got) == stop_after:
                raise KeyboardInterrupt
        with contextlib.redirect_stdout(io.StringIO()):
            try:
                qa.run_tier(checks, self.out, self.root, save)
            except KeyboardInterrupt:
                return rows
        save(rows[:], result or ("PASS" if qa.overall(rows)[0] else "NOT PASS"))
        return rows

    def report(self, target=None):
        """(exit status, verdict word, {check: status}) of the report command"""
        rc, text = quiet(qa.cmd_report, str(target or self.out), self.root, module(self.checks), state=self.now)
        word = re.search(r"^(PASS|FAIL|INCOMPLETE|STALE|UNKNOWN)\b", text, re.MULTILINE)
        rows = dict((n, s) for s, n in re.findall(r"^  ([A-Z]+) +([\w-]+) +[\d.]+s", text, re.MULTILINE))
        return rc, word and word.group(1), rows

    def test_pass_and_optional_skip(self):
        self.run_tier()
        self.assertEqual(self.report(), (0, "PASS", {"one": "PASS", "two": "PASS", "info": "SKIP"}))
        self.assertEqual(self.report(self.out / "one.log")[0], 0)
        self.assertEqual(self.report(self.out / "info.log")[0], 3)

    def test_every_status_is_the_one_of_the_run(self):
        self.checks = [qa.Check("ok", "echo OK", verdict=(r"^OK$",)), qa.Check("bad", "echo OK; exit 3"),
                       qa.Check("line", "echo FAILED", fail=qa.FAIL_LINE), qa.Check("silent", "true", verdict=(r"^OK$",)),
                       qa.Check("late", "sleep 9", timeout=1), qa.Check("dead", "kill -9 $$"),
                       qa.Check("tool", "true", tools=("no_such_tool_xyz",)), qa.Check("after", "true", prereq=("bad",))]
        rows = self.run_tier()
        rc, word, got = self.report()
        self.assertEqual((rc, word), (1, "FAIL"))
        self.assertEqual(got, {c.name: s for c, s, *_ in rows})
        self.assertEqual(list(got.values()), ["PASS", "FAIL", "FAIL", "MISSING", "FAIL", "FAIL", "SKIP", "MISSING"])

    def test_required_skip_or_missing_is_incomplete(self):
        for bad in (qa.Check("two", "true", tools=("no_such_tool_xyz",)), qa.Check("two", "true", verdict=(r"^OK$",))):
            self.checks[1] = bad
            self.run_tier()
            self.assertEqual(self.report()[:2], (3, "INCOMPLETE"))

    def test_interrupted_run(self):
        self.run_tier(stop_after=1)
        self.assertEqual(self.report(), (3, "INCOMPLETE", {"one": "PASS", "two": "MISSING", "info": "MISSING"}))
        self.run_tier(result="INCOMPLETE")          # stopped after the last check, before the end record
        self.assertEqual(self.report()[:2], (3, "INCOMPLETE"))

    def test_logs_gone_cut_or_changed(self):
        self.run_tier()
        log = self.out / "one.log"
        text = log.read_text()
        for content in (None, "", text[:-3], text + "more\n"):
            log.unlink(missing_ok=True)
            if content is not None:
                log.write_text(content)
            rc, word, got = self.report()
            self.assertEqual((rc, word, got["one"]), (3, "INCOMPLETE", "MISSING"), content)

    def test_a_recorded_pass_is_judged_again(self):
        self.run_tier()
        saved = self.out / "provenance.txt"         # a PASS line for a log that proves none
        (self.out / "one.log").write_text("nothing\n")
        saved.write_text(re.sub(r"(?m)^(one .*log=)\w+", r"\g<1>" + qa.sha(self.out / "one.log"), saved.read_text()))
        self.assertEqual(self.report()[2]["one"], "MISSING")

    def test_stale_and_unknown(self):
        self.run_tier()
        for now in (("b" * 40, "clean", "clean"), ("a" * 40, "dirty (1 changed paths)", "1234")):
            self.now = now
            self.assertEqual(self.report()[:2], (3, "STALE"))
            self.assertEqual(self.report(self.out / "one.log")[:2], (3, "STALE"))       # one check of it too
        self.now = qa.NO_GIT
        self.assertEqual(self.report()[:2], (3, "UNKNOWN"))

    def test_part_of_a_tier_and_a_failed_run(self):
        self.run_tier(self.checks[:1])
        self.assertEqual(self.report()[:2], (3, "INCOMPLETE"))
        self.run_tier(result="NOT PASS")            # for instance: the code changed during the run
        self.assertEqual(self.report()[:2], (1, "FAIL"))

    def test_a_folder_of_no_run_is_unknown(self):
        self.out.mkdir()
        self.assertEqual(self.report()[:2], (3, "UNKNOWN"))

    def test_provenance_lines(self):
        self.run_tier([qa.Check("ok", "true"), qa.Check("no", "true", verdict=(r"^never$",))])
        text = (self.out / "provenance.txt").read_text()
        self.assertIn(f"revision={'a' * 40}\n", text)
        self.assertIn("result=NOT PASS\n", text)
        self.assertRegex(text, r"(?m)^kit=\d+\.\d+\.\d+$")
        self.assertRegex(text, r"(?m)^ok rc=0 wall_s=[\d.]+ status=PASS exit=0 log=\w{16}$")
        self.assertRegex(text, r"(?m)^no rc=MISSING wall_s=[\d.]+ status=MISSING exit=0 log=\w{16}$")


class GitState(unittest.TestCase):
    def test_every_change_of_the_code_shows(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            git = git_repo(root)
            (root / ".gitignore").write_text("*.ign\n")
            git("add", ".")
            git("commit", "-q", "-m", "ignore")
            seen = []

            def state():
                seen.append(qa.git_state(root, root / "out here"))
                return seen[-1]
            self.assertEqual(state()[1:], ("clean", "clean"))
            (root / "x.ign").write_text("x")                     # ignored: no change
            (root / qa.OUTPUT / "fast-1").mkdir(parents=True)    # results: no change
            (root / qa.OUTPUT / "fast-1" / "a.log").write_text("x")
            (root / "out here").mkdir()
            (root / "out here" / "b.log").write_text("x")
            self.assertEqual(qa.git_state(root, root / "out here"), seen[0])
            (root / "a").write_text("2\n")
            self.assertIn("dirty (1 ", state()[1])
            (root / "a").write_text("3\n")
            state()
            (root / "new file").write_text("1\n")
            state()
            (root / "new file").write_text("2\n")
            state()
            (root / "q\"uote\n").write_text("1\n")           # a name git quotes
            state()
            git("add", ".")
            git("commit", "-q", "-m", "y")
            self.assertEqual(qa.git_state(root, root / "out here")[1], "clean")
            self.assertEqual(len(set(seen)), 6)

    def test_no_git_is_unknown(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(qa.git_state(Path(tmp)), qa.NO_GIT)


class Main(unittest.TestCase):
    """qa.py itself, on a git repo with a qa-checks.py."""

    LIST = """
import shlex
import qa
from qa import Check

def checks(tier, out):
    q = shlex.quote(str(out))
    fast = [Check("gen", "echo OK > " + q + "/gen.txt && echo OK", verdict=(r"^OK$",)),
            Check("use", "grep -q OK " + q + "/gen.txt && echo used", verdict=(r"^used$",), prereq=("gen",)),
            Check("opt", "true", tools=("no_such_tool_xyz",), required=False, fail=qa.FAIL_LINE)]
    return fast if tier == "fast" else fast + [Check("long", "echo done", verdict=(r"^done$",))]
"""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix="qa test ")
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name) / "repo"
        self.root.mkdir()
        (self.root / "qa-checks.py").write_text(self.LIST)
        self.git = git_repo(self.root)          # commits the list too

    def main(self, *args):
        return quiet(qa.main, [*args, "--root", str(self.root)])

    def test_a_tier_passes_and_its_report_too(self):
        rc, text = self.main("fast")
        self.assertEqual(rc, 0, text)
        self.assertIn("report: PASS", text)
        out = next((self.root / qa.OUTPUT).iterdir())
        self.assertEqual(self.main("report", str(out))[0], 0)
        self.assertEqual(self.main("report", str(out), "use")[0], 0)
        self.assertEqual(self.main("report", str(out), "nosuch")[0], 3)

    def test_stale_after_an_edit_and_a_commit(self):
        out = Path(self.tmp.name) / "r"
        self.assertEqual(self.main("fast", "--out", str(out))[0], 0)
        (self.root / "a").write_text("edited\n")
        rc, text = self.main("report", str(out))
        self.assertEqual(rc, 3)
        self.assertIn("STALE", text)
        self.assertIn("with other changes", text)
        self.git("commit", "-q", "-am", "edit")
        rc, text = self.main("report", str(out))
        self.assertEqual(rc, 3)
        self.assertRegex(text, r"(?m)^STALE +passed on \w{10} \(clean\), this checkout is \w{10} \(clean\)$")

    def test_partial_run_is_incomplete(self):
        out = Path(self.tmp.name) / "p"
        rc, text = self.main("fast", "--out", str(out), "--only", "gen")
        self.assertEqual(rc, 0, text)
        self.assertIn("PARTIAL (1 of 3 checks)", text)
        self.assertIn("report: INCOMPLETE", text)
        self.assertEqual(self.main("report", str(out))[0], 3)

    def test_interrupted_run_is_incomplete(self):
        out = Path(self.tmp.name) / "i"
        real = qa.run_check

        def run_check(c, *args):
            if c.name == "use":
                raise KeyboardInterrupt
            return real(c, *args)
        with mock.patch.object(qa, "run_check", run_check):
            self.assertEqual(self.main("fast", "--out", str(out))[0], 130)
        rc, text = self.main("report", str(out))
        self.assertEqual(rc, 3)
        self.assertRegex(text, r"(?m)^  MISSING +use .*stopped before its end")

    def test_prerequisite_failure_fails_the_tier(self):
        (self.root / "qa-checks.py").write_text(self.LIST.replace("echo OK > ", "exit 1; echo OK > "))
        rc, text = self.main("fast", "--out", str(Path(self.tmp.name) / "f"))
        self.assertEqual(rc, 1)
        self.assertIn("gen FAIL, use MISSING", text)

    def test_out_with_old_results_is_refused(self):
        old = Path(self.tmp.name) / "old"
        old.mkdir()
        (old / "x.log").write_text("OK")
        rc, text = self.main("fast", "--out", str(old))
        self.assertEqual(rc, 2)
        self.assertIn("new or an empty folder", text)
        self.assertEqual([p.name for p in old.iterdir()], ["x.log"])

    def test_out_with_spaces_and_quotes(self):
        out = Path(self.tmp.name) / "a b" / "$x'y"
        rc, text = self.main("fast", "--out", str(out))
        self.assertEqual(rc, 0, text)
        self.assertIn("use rc=0 ", (out / "provenance.txt").read_text())

    def test_bad_names_and_tiers_are_refused(self):
        for args in (("--extra", "a.b:-:true"), ("--extra", "a b:-:true"), ("--extra", "../x:-:true"),
                     ("--extra", "gen:-:true"), ("--extra", "x:-:"), ("--only", "nosuch")):
            self.assertEqual(self.main("fast", "--out", str(Path(self.tmp.name) / "n"), *args)[0], 2, args)
        self.assertEqual(self.main("slow")[0], 2)

    def test_extra_check_counts(self):
        rc, text = self.main("fast", "--out", str(Path(self.tmp.name) / "e"), "--extra", "more:-:echo FAILED")
        self.assertEqual(rc, 1)
        self.assertIn("more FAIL", text)

    def test_the_run_is_compared_with_its_saved_folder(self):
        with mock.patch.object(qa, "sha", side_effect=lambda p, n=iter(range(999)): str(next(n))):
            rc, text = self.main("fast", "--out", str(Path(self.tmp.name) / "t"))
        self.assertEqual(rc, 1)
        self.assertIn("do not give the same verdict", text)

    def test_code_changed_during_the_run(self):
        states = iter([("a", "clean", "clean"), ("a", "dirty (1 changed paths)", "1")])
        with mock.patch.object(qa, "git_state", lambda root, out=None: next(states)):
            rc, text = self.main("fast", "--out", str(Path(self.tmp.name) / "u"))
        self.assertEqual(rc, 1)
        self.assertIn("the code changed during the run", text)

    def test_results_in_the_repo_do_not_make_it_dirty(self):
        self.assertEqual(self.main("fast")[0], 0)
        rc, text = self.main("fast")                    # the first run's folder is untracked, not a change
        self.assertEqual(rc, 0, text)
        first = sorted((self.root / qa.OUTPUT).iterdir())[0]
        self.assertEqual(self.main("report", str(first))[0], 0)

    def test_list(self):
        rc, text = self.main("list")
        self.assertEqual(rc, 0, text)
        self.assertIn("fast: gen use opt?", text)

    def test_no_check_list(self):
        (self.root / "qa-checks.py").unlink()
        self.assertEqual(self.main("fast")[0], 2)

    def test_relative_checkrtl_is_the_callers(self):
        with mock.patch.dict(os.environ, {"CHECKRTL": "my dir/checkrtl.so"}):
            self.main("fast", "--out", str(Path(self.tmp.name) / "c"), "--only", "gen")
            self.assertEqual(os.environ["CHECKRTL"], os.path.abspath("my dir/checkrtl.so"))


if __name__ == "__main__":
    unittest.main()
