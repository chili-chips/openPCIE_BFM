# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
#
# Self-test of the doctor (qa-kit/tier/envcheck.py): fake tools, a fake
# pins.env and a fake HOME. run-tests.sh runs it:
#   python3 -B -m unittest -v test_envcheck     (in qa-kit/tests)

import contextlib
import io
import os
import shutil
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "tier"))
import envcheck as e  # noqa: E402
import qa  # noqa: E402


def tool(path, text, rc=0):
    """A fake command that prints text (its version) and exits rc."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(f"#!/bin/sh\ncat <<'EOF'\n{text}\nEOF\nexit {rc}\n")
    path.chmod(0o755)
    return path


class Doctor(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.bin = self.dir / "bin"
        self.bin.mkdir()
        self.pins = self.dir / "pins.env"
        self.pins.write_text("# fake pins\nVERIBLE_VERSION=v0.0-1-gabc\nCPPCHECK_VERSION=2.19.0\n"
                             "OSS_CAD_SUITE_VERSION=2026-12-17\nIVERILOG_REV=02654c759\n")
        # PATH: the fakes, then only what the fakes and the basics need (no real tool of the kit)
        self.sys = self.dir / "sys"
        self.sys.mkdir()
        for name in ("sh", "cat", "bash", "git", "python3"):
            os.symlink(shutil.which(name), self.sys / name)
        self.path = f"{self.bin}:{self.sys}"
        env = mock.patch.dict(os.environ, {"HOME": str(self.dir / "home"), "PATH": self.path})
        env.start()
        self.addCleanup(env.stop)
        drives = mock.patch.object(e, "win_drives", lambda: [str(self.dir / "win" / "c")])
        drives.start()
        self.addCleanup(drives.stop)

    def mod(self, tools=(), optional=(), doctor=()):
        cs = [qa.Check("a", "true", tools=tools, fail=qa.FAIL_LINE),
              qa.Check("b", "true", tools=optional, fail=qa.FAIL_LINE, required=False)]
        return types.SimpleNamespace(checks=lambda tier, out: cs, TIERS=("fast",), DOCTOR=list(doctor))

    def doctor(self, mod):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = e.doctor(mod, self.pins)
        return rc, buf.getvalue()

    def status(self, spec):
        spec = {"name": spec, **e.TOOLS.get(spec, {})} if isinstance(spec, str) else spec
        return e.locate(spec, e.read_pins(self.pins))[1]

    def test_the_pin_comes_from_pins_env(self):
        tool(self.bin / "verible-verilog-lint", "Version v0.0-1-gabc\nCommit-Timestamp: x")
        rc, text = self.doctor(self.mod(("verible-verilog-lint",)))
        self.assertEqual(rc, 0, text)
        self.assertRegex(text, r"(?m)^verible-verilog-lint +ok +v0.0-1-gabc$")
        self.pins.write_text("VERIBLE_VERSION=v0.0-2-gdef\n")
        rc, text = self.doctor(self.mod(("verible-verilog-lint",)))
        self.assertEqual(rc, 1)
        self.assertRegex(text, r"(?m)^verible-verilog-lint +version mismatch +v0.0-2-gdef$")
        self.assertIn("1 problem(s)", text)

    def test_a_longer_version_is_no_match(self):
        tool(self.bin / "cppcheck", "Cppcheck 2.19.01")
        self.assertEqual(self.status("cppcheck"), "version mismatch")
        tool(self.bin / "cppcheck", "Cppcheck 2.19.0")
        self.assertEqual(self.status("cppcheck"), e.OK)

    def test_missing_and_no_pin_in_pins_env(self):
        self.assertEqual(self.status("verible-verilog-lint"), e.MISSING)
        tool(self.bin / "svlint", "svlint v0.9.5")
        self.assertTrue(self.status("svlint").startswith("no pin"))
        rc, text = self.doctor(self.mod(("svlint", "no-such-tool")))
        self.assertEqual(rc, 1)
        self.assertRegex(text, r"(?m)^no-such-tool +missing")

    def test_a_tool_of_optional_checks_is_not_counted(self):
        rc, text = self.doctor(self.mod((), ("no-such-tool",)))
        self.assertEqual(rc, 0, text)
        self.assertRegex(text, r"(?m)^no-such-tool +missing +\(no pin\)  \(optional\)$")
        self.assertIn("1 in optional tools", text)

    def test_the_right_copy_outside_path_is_found_inactive(self):
        tool(self.bin / "cppcheck", "Cppcheck 2.13.0")
        right = tool(self.dir / "home" / "opt" / "cppcheck-2.19.0" / "bin" / "cppcheck", "Cppcheck 2.19.0")
        path, status, _, in_use = e.locate({"name": "cppcheck", **e.TOOLS["cppcheck"]}, e.read_pins(self.pins))
        self.assertEqual((path, status), (right, e.INACTIVE))
        self.assertIn("2.13.0", in_use)
        rc, text = self.doctor(self.mod(("cppcheck",)))
        self.assertEqual(rc, 1)
        self.assertIn(f'export PATH="{right.parent}:$PATH"', text)

    def test_a_copy_hidden_later_on_path(self):
        tool(self.bin / "cppcheck", "Cppcheck 2.13.0")
        later = tool(self.dir / "later" / "cppcheck", "Cppcheck 2.19.0")
        with mock.patch.dict(os.environ, {"PATH": f"{self.bin}:{later.parent}:{self.sys}"}):
            path, status, _, in_use = e.locate({"name": "cppcheck", **e.TOOLS["cppcheck"]}, e.read_pins(self.pins))
        self.assertEqual((path, status), (later, e.INACTIVE))
        self.assertIn(str(self.bin / "cppcheck"), in_use)

    def test_override_variable_wins(self):
        tool(self.bin / "wave", "wave 1.0")
        other = tool(self.dir / "other" / "wave", "wave 2.0")
        spec = {"name": "wave", "env": "WAVE_TOOL", "want": "2.0"}
        self.assertEqual(self.status(spec), "version mismatch")
        with mock.patch.dict(os.environ, {"WAVE_TOOL": str(other)}):
            self.assertEqual(self.status(spec), e.OK)
        with mock.patch.dict(os.environ, {"WAVE_TOOL": str(self.dir / "none")}):
            self.assertEqual(self.status(spec), e.MISSING)

    def test_windows_install_from_wsl_by_path_and_probe(self):
        exe = tool(self.dir / "win" / "c" / "Vendor" / "Tool_V2.1.3_x64" / "bin" / "vendor_sh.exe", "QA_OK")
        spec = {"name": "vendor_sh", "commands": ("vendor_sh.exe",), "search": ("{win}/Vendor/Tool_V*/bin",),
                "kind": "path", "path_re": r"Tool_V([\d.]+)_x64", "want": "2.1.3",
                "probe": {"stdin": "puts QA_OK\n", "expect": r"^QA_OK$"}}
        path, status, ver, _ = e.locate(spec, {})
        self.assertEqual((path, status, ver), (exe, e.INACTIVE, "2.1.3"))
        self.assertEqual(e.locate({**spec, "want": "2.1.4"}, {})[1], "version mismatch")
        self.assertEqual(e.locate({**spec, "probe": {"expect": "^NEVER$"}}, {})[1], "probe failed")

    def test_suite_version_from_its_marker(self):
        suite = self.dir / "home" / "opt" / "oss-cad-suite-20261217"
        (suite / "share" / "yosys").mkdir(parents=True)
        tool(suite / "bin" / "yosys", "Yosys 0.72+25")
        tool(suite / "bin" / "yosys-config", str(suite / "share" / "yosys"))
        (suite / "VERSION").write_text("20261217\n")
        path, status, ver, _ = e.locate({"name": "yosys", **e.TOOLS["yosys"]}, e.read_pins(self.pins))
        self.assertEqual(status, e.INACTIVE)
        self.assertIn("suite 20261217", ver)
        (suite / "VERSION").write_text("20261209\n")
        self.assertEqual(e.locate({"name": "yosys", **e.TOOLS["yosys"]}, e.read_pins(self.pins))[1],
                         "version mismatch")

    def test_templates_minimum_and_xpack(self):
        tool(self.bin / "iverilog", "Icarus Verilog version 14.0 (devel) (s20250103-512-g02654c759)")
        self.assertEqual(self.status({"name": "iverilog", **e.TOOLS["iverilog"]}), e.OK)
        tool(self.bin / "py", "Python 3.9.18")
        self.assertEqual(self.status({"name": "py", "min": "3.10"}), "version mismatch")
        tool(self.bin / "py", "Python 3.14.0")
        self.assertEqual(self.status({"name": "py", "min": "3.10"}), e.OK)
        tool(self.bin / "rv-gcc", "rv-gcc (xPack GNU RISC-V Embedded GCC x86_64) 15.2.0")
        spec = {"name": "rv-gcc", "kind": "xpack", "pin": "XPACK_VERSION"}
        self.assertEqual(e.locate(spec, {"XPACK_VERSION": "15.2.0-1"})[1], e.OK)
        self.assertEqual(e.locate(spec, {"XPACK_VERSION": "14.2.0-1"})[1], "version mismatch")
        tool(self.bin / "rv-gcc", "rv-gcc (GCC) 15.2.0")
        self.assertEqual(e.locate(spec, {"XPACK_VERSION": "15.2.0-1"})[1], "version mismatch")

    def test_no_version_is_unknown(self):
        tool(self.bin / "cppcheck", "", rc=1)
        self.assertEqual(self.status({"name": "cppcheck", **e.TOOLS["cppcheck"]}), "unknown version")

    def test_tools_come_from_the_checks_and_doctor(self):
        mod = self.mod(("make",), ("gcc",), [{"name": "extra", "want": "1.0", "optional": True},
                                             {"name": "make", "want": "GNU Make"}])
        specs = {s["name"]: (s, n) for s, n in e.tool_list(mod)}
        self.assertEqual(list(specs)[:3], ["bash", "git", "python3"])
        self.assertTrue(specs["make"][1])
        self.assertEqual(specs["make"][0]["want"], "GNU Make")
        self.assertFalse(specs["gcc"][1])
        self.assertFalse(specs["extra"][1])
        self.assertEqual(set(e.tool_list(None)[i][0]["name"] for i in range(len(e.TOOLS) + 2)),
                         set(e.TOOLS) | set(e.BASICS))

    def test_the_kit_pins_file_reads(self):
        pins = e.read_pins(HERE.parent / "ci" / "pins.env")
        for spec in e.TOOLS.values():
            if spec.get("pin"):
                self.assertIn(spec["pin"], pins)

    def test_doctor_entry_of_qa(self):
        tool(self.bin / "verible-verilog-lint", "Version v0.0-1-gabc")
        checks = self.dir / "qa-checks.py"
        checks.write_text("from qa import Check\n"
                          "def checks(tier, out):\n"
                          "    return [Check('v', 'true', tools=('verible-verilog-lint',), fail=('x',))]\n")
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = qa.main(["doctor", "--checks", str(checks), "--pins", str(self.pins)])
        self.assertEqual(rc, 0, buf.getvalue())
        self.assertIn("doctor: 4 tool(s) checked, 0 problem(s)", buf.getvalue())


if __name__ == "__main__":
    unittest.main()
