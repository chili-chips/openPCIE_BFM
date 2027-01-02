#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
"""qa-kit doctor: finds each tool a repo's checks need and compares its
version with qa-kit/ci/pins.env, before a run, not in CI.

  python3 qa-kit/tier/qa.py doctor [--checks FILE] [--pins FILE]

The tools: every one a check of qa-checks.py names (a tool only optional
checks need is listed, not counted), plus bash, git, python3, plus the
repo's DOCTOR list. Without a qa-checks.py: every tool of the kit.
Where: the PATH (an override variable first; a copy later on PATH is
hidden), then the install folders: install/install-tools.sh's, or the
repo's search list.
Found outside PATH at the right version: "found, inactive", with the PATH line
that activates it. Exit status 1 when a counted tool is not ok.

A repo's own tools, in qa-checks.py (a name of the kit's list extends it):
  DOCTOR = [
      {"name": "vendor_sh", "commands": ("vendor_sh", "vendor_sh.exe"),
       "search": ("{win}/Vendor/Tool_V*/bin",),     # {win}: each Windows drive in WSL
       "kind": "path", "path_re": r"Tool_V([\\d.]+)", "want": "2.1.3",
       "probe": {"stdin": "puts QA_OK\\nexit\\n", "expect": r"^QA_OK$"}, "optional": True},
  ]
(examples/tier/qa-checks.py has two such tools.)
Keys: name, commands (alternates; not the name: found but inactive), env (a
variable naming the executable, it wins), pin (a pins.env key) or want (a
version, literal), min (a lowest version, e.g. "3.10"), args (default
--version), kind: version (default), path (path_re on the install path),
exe (a Windows .exe from WSL: its file version), suite (OSS CAD Suite: its
VERSION file), xpack (an xPack build of the pin's version); search (glob
folders), probe ({"args": [...], "stdin": text, "expect": regex}), optional.
"""

import glob
import os
import re
import shutil
import subprocess
from pathlib import Path

SUITE = ("~/opt/oss-cad-suite*/bin", "~/oss-cad-suite/bin", "/opt/oss-cad-suite/bin")
LINTCRUX = ("~/opt/lintcrux-tools/bin",)
VERIBLE = ("~/opt/verible-*/bin", "/opt/verible/bin")
XPACK_RV = ("~/opt/xpack-riscv-none-elf-gcc-*/bin", "~/.local/xPacks/riscv-none-elf-gcc/*/bin")
XPACK_ARM = ("~/opt/xpack-arm-none-eabi-gcc-*/bin",)
# the kit's tools, by command: their pin in pins.env and where they live
TOOLS = {
    "verilator": {"pin": "VERILATOR_REV"},
    "yosys": {"pin": "OSS_CAD_SUITE_VERSION", "kind": "suite", "search": SUITE},
    "yosys-config": {"search": SUITE, "args": ("--datdir",)},
    "slang": {"search": SUITE},
    "verible-verilog-lint": {"pin": "VERIBLE_VERSION", "search": VERIBLE},
    "verible-verilog-format": {"pin": "VERIBLE_VERSION", "search": VERIBLE},
    "svlint": {"pin": "SVLINT_VERSION", "search": LINTCRUX},
    "lintcrux": {"pin": "LINTCRUX_VERSION", "search": LINTCRUX},
    "jhdl": {"pin": "JANUSHDL_VERSION", "search": ("~/opt/janushdl*/bin",)},
    "iverilog": {"pin": "IVERILOG_REV", "args": ("-V",), "want": "g{:.7}", "prefix": True,
                 "search": ("~/opt/iverilog-*/bin",)},
    "sv2v": {"pin": "SV2V_VERSION", "search": ("~/opt/sv2v-*",)},
    "peakrdl": {"pin": "PEAKRDL_VERSION"},
    "riscv-none-elf-gcc": {"pin": "XPACK_VERSION", "kind": "xpack", "search": XPACK_RV},
    "riscv-none-elf-g++": {"pin": "XPACK_VERSION", "kind": "xpack", "search": XPACK_RV},
    "arm-none-eabi-gcc": {"pin": "ARMGCC_VERSION", "kind": "xpack", "search": XPACK_ARM},
    "cppcheck": {"pin": "CPPCHECK_VERSION", "want": "Cppcheck {}", "search": ("~/opt/cppcheck-*/bin",)},
    "clang-format": {"pin": "CLANG_FORMAT_VERSION", "want": "version {}"},
    "clang-tidy": {"pin": "CLANG_TIDY_VERSION", "want": "version {}"},
    "reuse": {"pin": "REUSE_VERSION", "want": "version {}"},
    "python3": {"min": "3.10"},
}
BASICS = ("bash", "git", "python3")
OK, INACTIVE, MISSING = "ok", "found, inactive", "missing"


def read_pins(path):
    """KEY=value lines of pins.env, comments on their own lines."""
    pins = {}
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        m = re.match(r"^([A-Z][A-Z0-9_]*)=(.*)$", line.strip())
        if m:
            pins[m.group(1)] = m.group(2).strip().strip("'\"")
    return pins


def output(*args, stdin=None):
    try:
        p = subprocess.run([str(a) for a in args], input=stdin, stdin=None if stdin else subprocess.DEVNULL,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace", timeout=15)
        return p.stdout.strip() if p.returncode == 0 or p.stdout.strip() else ""
    except (OSError, subprocess.TimeoutExpired):
        return ""


def win_drives():
    """The Windows drives as WSL mounts them (none outside WSL)."""
    base = "/" + "mnt"
    return sorted(glob.glob(base + "/[a-z]")) if os.path.isdir(base) else []


def search_dirs(patterns):
    for pattern in patterns:
        tops = [pattern.replace("{win}", d) for d in win_drives()] if "{win}" in pattern else [pattern]
        for top in tops:
            yield from sorted(glob.glob(os.path.expanduser(top)), reverse=True)     # the newest first


def candidates(spec):
    """(path, active) for every copy: the override, the PATH, alternates, the install folders."""
    names = (spec["name"], *[c for c in spec.get("commands", ()) if c != spec["name"]])
    env = spec.get("env")
    if env and os.environ.get(env):
        found = shutil.which(os.environ[env])
        yield (Path(found), True) if found else (None, True)
        return
    seen = set()
    for i, name in enumerate(names):
        found = shutil.which(name)
        if found and found not in seen:
            seen.add(found)
            yield Path(found), i == 0
    # a copy later on PATH, hidden by the first one; then the install folders
    later = [d for d in os.environ.get("PATH", "").split(os.pathsep) if d]
    for d in [*later, *search_dirs(spec.get("search", ()))]:
        for name in names:
            found = shutil.which(name, path=d)
            if found and found not in seen and os.path.realpath(found) not in map(os.path.realpath, seen):
                seen.add(found)
                yield Path(found), False


def version_of(spec, path):
    kind = spec.get("kind", "version")
    if kind == "path":
        m = re.search(spec.get("path_re", r"(\d+(?:\.\d+)+)"), str(path))
        return m.group(1) if m else ""
    if kind == "exe" and path.suffix.lower() == ".exe" and str(path).startswith("/" + "mnt/"):
        drive, _, rest = str(path)[5:].partition("/")
        windows = (drive.upper() + ":\\" + rest.replace("/", "\\")).replace("'", "''")
        ps = shutil.which("powershell.exe") or "/".join(("", "mnt", "c", "Windows", "System32",
                                                         "WindowsPowerShell", "v1.0", "powershell.exe"))
        return output(ps, "-NoProfile", "-Command", f"(Get-Item -LiteralPath '{windows}').VersionInfo.ProductVersion")
    text = output(path, *spec.get("args", ("--version",)))
    if kind == "suite":
        config = path.with_name("yosys-config")
        datdir = output(config if config.exists() else "yosys-config", "--datdir")
        marker = Path(datdir, "..", "..", "VERSION") if datdir else None
        suite = marker.read_text(encoding="utf-8").strip() if marker and marker.is_file() else "unknown"
        return f"suite {suite}; {text.splitlines()[0] if text else ''}".strip("; ")
    return text


def first_line(text):
    return next((ln for ln in text.splitlines() if re.search(r"\d", ln)), text.splitlines()[0] if text else "")[:80]


def wanted(spec, pins):
    """The version wanted, as shown; None: no pin."""
    if spec.get("min"):
        return spec["min"] + " or newer"
    if spec.get("pin"):
        return pins.get(spec["pin"], f"<{spec['pin']} not in pins.env>")
    return spec.get("want")


def matches(spec, text, want):
    kind = spec.get("kind", "version")
    if spec.get("min"):
        m = re.search(r"(\d+)\.(\d+)", text)
        return bool(m) and (int(m[1]), int(m[2])) >= tuple(int(x) for x in spec["min"].split(".")[:2])
    if kind == "suite":
        return f"suite {want.replace('-', '')};" in text + ";"
    if kind == "xpack":
        return "xPack" in text and bool(re.search(rf"(?<![\w.]){re.escape(want.split('-')[0])}(?![\w.])", text))
    # a pinned tool's "want" is a template of its pin ("version {}"); a leading v may be absent
    form = spec.get("want", "{}") if spec.get("pin") else "{}"
    end = "" if spec.get("prefix") else r"(?![\w.-])"
    return any(re.search(rf"(?<![\w.]){re.escape(form.format(w))}{end}", text)
               for w in {want, want[1:] if want.startswith("v") else want})


def check(spec, path, pins):
    """(status, version) of one copy."""
    if path is None:
        return MISSING, ""
    text = version_of(spec, path)
    want = wanted(spec, pins)
    if want is not None:
        if not text:
            return "unknown version", ""
        if want.startswith("<"):
            return "no pin " + want, first_line(text)
        if not matches(spec, text, want if not spec.get("min") else spec["min"]):
            return "version mismatch", first_line(text)
    probe = spec.get("probe")
    if probe:
        got = output(path, *probe.get("args", ()), stdin=probe.get("stdin"))
        if not re.search(probe["expect"], got, re.MULTILINE):
            return "probe failed", first_line(text) or first_line(got)
    return OK, first_line(text) or "(no version to check)"


def locate(spec, pins):
    """(path, status, version, in_use): the copy to report; in_use: the PATH one when another copy is right."""
    first = None
    for path, active in candidates(spec):
        status, ver = check(spec, path, pins)
        if first is None:
            first = (path, status, ver, active)
        if status == OK:
            if active:
                return path, OK, ver, ""
            in_use = f"{first[0]}: {first[2] or first[1]}" if first[3] and first[0] != path else ""
            return path, INACTIVE, ver, in_use
    if first is None:
        return None, MISSING, "", ""
    return first[0], first[1], first[2], ""


def tool_list(mod):
    """[(spec, counted)]: the tools to check; counted: a required check (or the runner) needs it."""
    need = {t: True for t in BASICS}
    if mod is None:
        need.update({t: True for t in TOOLS})
    else:
        tiers = getattr(mod, "TIERS", ("fast", "full"))
        for tier in tiers:
            for c in mod.checks(tier, Path("qa-output") / tier):
                for t in c.tools + (("flock",) if c.heavy else ()):
                    need[t] = need.get(t, False) or c.required
    extra = {d["name"]: d for d in (getattr(mod, "DOCTOR", ()) if mod else ())}
    specs = []
    for name in list(need) + [n for n in extra if n not in need]:
        spec = {"name": name, **TOOLS.get(name, {}), **extra.get(name, {})}
        counted = need.get(name, not spec.get("optional", False)) and not spec.get("optional", False)
        specs.append((spec, counted))
    return specs


def doctor(mod, pins_file):
    pins = read_pins(pins_file)
    kit = (Path(pins_file).parent.parent / "VERSION")
    print(f"pins: {pins_file}" + (f" (qa-kit {kit.read_text().strip()})" if kit.is_file() else ""))
    problems = optional = 0
    specs = tool_list(mod)
    for spec, counted in specs:
        path, status, ver, in_use = locate(spec, pins)
        want = wanted(spec, pins)
        print(f"{spec['name']:24} {status:18} {want or '(no pin)'}{'' if counted else '  (optional)'}")
        if path:
            print(f"  {path}: {ver or 'version unavailable'}")
        if in_use:
            print(f"  in use now: {in_use}")
        if status == INACTIVE and path:
            d = str(path.parent)
            print(f'  bash: export PATH="{d}:$PATH"   tcsh: setenv PATH "{d}:$PATH"')
        if status != OK:
            if counted:
                problems += 1
            else:
                optional += 1
    print(f"doctor: {len(specs)} tool(s) checked, {problems} problem(s)"
          + (f", {optional} in optional tools" if optional else ""))
    return int(problems != 0)

# -----------------------------------------------------------------------------
# qa-kit: shared QA scripts of the Chili.CHIPS repos (see qa-kit/VERSION).
# Edit it in github.com/chili-chips/chili-qa-kit, never in a vendored copy;
# its sync/qa-kit-sync.sh deploys it.
# -----------------------------------------------------------------------------
