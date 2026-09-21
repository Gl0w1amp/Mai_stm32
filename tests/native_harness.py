"""Shared helpers for host-native firmware tests; no target hardware or flashing.

Fixtures in tests/native/*.c contain a /* FIRMWARE_MODULE */ marker that is
replaced with real firmware C, then compiled and run with fake peripherals.
FW_TEST_REV can select a Git revision to verify that a behavioral regression
test fails before the fix.
"""
import ctypes
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = ROOT / "tests" / "native"
MODULE_MARKER = "/* FIRMWARE_MODULE */"


def source(path):
    rev = os.environ.get("FW_TEST_REV")
    if rev:
        return subprocess.check_output(["git", "show", f"{rev}:{path}"], cwd=ROOT).decode()
    return (ROOT / path).read_text(encoding="utf-8")


def source_files(directory, suffix=".c"):
    """Repo-relative paths of the files in `directory`, from the same place
    source() reads (FW_TEST_REV or the working tree)."""
    rev = os.environ.get("FW_TEST_REV")
    if rev:
        names = subprocess.check_output(["git", "ls-tree", "--name-only", rev, directory + "/"],
                                        cwd=ROOT).decode().splitlines()
    else:
        names = [f"{directory}/{path.name}" for path in (ROOT / directory).iterdir()]
    return sorted(name for name in names if name.endswith(suffix))


def no_includes(text):
    return re.sub(r'^#include .*$', '', text, flags=re.MULTILINE)


def function(text, signature):
    start = text.index(signature)
    opening = text.index("{", start)
    depth = 0
    for index in range(opening, len(text)):
        depth += (text[index] == "{") - (text[index] == "}")
        if depth == 0:
            return text[start:index + 1]
    raise ValueError(signature)


class NativeBuilder:
    """Compiles fixtures lazily so one module that does not build cannot fail
    the tests of another module."""

    def __init__(self, prefix="mai-native-"):
        self.tmp = tempfile.TemporaryDirectory(prefix=prefix)
        self.out = Path(self.tmp.name)
        cc = os.environ.get("HOST_CC") or shutil.which("gcc") or shutil.which("cc")
        if not cc and Path(r"C:\msys64\mingw64\bin\gcc.exe").is_file():
            cc = r"C:\msys64\mingw64\bin\gcc.exe"
        if not cc:
            raise RuntimeError("A native C compiler is required (set HOST_CC)")
        self.cc = cc
        self.env = os.environ.copy()
        self.env["PATH"] = str(Path(cc).parent) + os.pathsep + self.env["PATH"]
        if os.name == "nt":
            ctypes.windll.kernel32.SetErrorMode(0x8003)
        self.exes = {}

    def cleanup(self):
        self.tmp.cleanup()

    def build(self, key, fixture, module, defines=()):
        """Build tests/native/<fixture> with `module` spliced in; cached by key."""
        if key in self.exes:
            return self.exes[key]
        template = (FIXTURES / fixture).read_text(encoding="utf-8")
        if MODULE_MARKER not in template:
            raise RuntimeError(f"{fixture} has no {MODULE_MARKER} marker")
        path = self.out / (key + ".c")
        exe = self.out / (key + (".exe" if os.name == "nt" else ""))
        path.write_text(template.replace(MODULE_MARKER, module), encoding="utf-8")
        proc = subprocess.run([self.cc, "-std=c11", "-O2", *[f"-D{d}" for d in defines],
                               str(path), "-o", str(exe)], env=self.env,
                              capture_output=True, text=True, timeout=30)
        if proc.returncode:
            raise RuntimeError(proc.stderr)
        self.exes[key] = exe
        return exe

    def run(self, exe, case):
        return subprocess.run([str(exe), str(case)], env=self.env,
                              capture_output=True, text=True, timeout=5)
