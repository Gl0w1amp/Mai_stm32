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

    def build(self, key, fixture, module, defines=(), cflags=()):
        """Build tests/native/<fixture> with `module` spliced in; cached by key.
        `cflags` go after -O2, so they can refine it (the touch replay adds
        -ffp-contract=off so the host compiler cannot fuse what the firmware
        does not)."""
        if key in self.exes:
            return self.exes[key]
        template = (FIXTURES / fixture).read_text(encoding="utf-8")
        if MODULE_MARKER not in template:
            raise RuntimeError(f"{fixture} has no {MODULE_MARKER} marker")
        path = self.out / (key + ".c")
        exe = self.out / (key + (".exe" if os.name == "nt" else ""))
        path.write_text(template.replace(MODULE_MARKER, module), encoding="utf-8")
        proc = subprocess.run([self.cc, "-std=c11", "-O2", *cflags, *[f"-D{d}" for d in defines],
                               str(path), "-o", str(exe)], env=self.env,
                              capture_output=True, text=True, timeout=30)
        if proc.returncode:
            raise RuntimeError(proc.stderr)
        self.exes[key] = exe
        return exe

    def build_tree(self, key, fixture, sources, headers, include_dirs, defines=()):
        """Build tests/native/<fixture> with complete firmware files as their own
        translation units, for code that cannot be spliced into one file (the
        AL94 USB stack repeats static names across files and includes headers by
        relative path). `sources` and `headers` are repo-relative and are copied,
        through source() so FW_TEST_REV applies, into a mirror of the repo tree;
        `include_dirs` are repo-relative directories of that mirror. For
        tests/native/<name>_test.c the directory tests/native/<name>/ is searched
        first; it holds the host stand-ins for target-only headers such as
        main.h. Cached by key."""
        if key in self.exes:
            return self.exes[key]
        # Not self.out / key: without the .exe suffix of Windows the executable
        # below would be that same path, and ld cannot write over a directory.
        tree = self.out / (key + ".tree")
        for path in (*sources, *headers):
            target = tree / path
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(source(path), encoding="utf-8")
        exe = self.out / (key + (".exe" if os.name == "nt" else ""))
        host_headers = FIXTURES / Path(fixture).stem.removesuffix("_test")
        includes = [host_headers, *(tree / d for d in include_dirs)]
        proc = subprocess.run([self.cc, "-std=c11", "-O2", *[f"-D{d}" for d in defines],
                               *[f"-I{d}" for d in includes], str(FIXTURES / fixture),
                               *[str(tree / s) for s in sources], "-o", str(exe)],
                              env=self.env, capture_output=True, text=True, timeout=60)
        if proc.returncode:
            raise RuntimeError(proc.stderr)
        self.exes[key] = exe
        return exe

    def run(self, exe, case):
        return subprocess.run([str(exe), str(case)], env=self.env,
                              capture_output=True, text=True, timeout=5)

    def run_stream(self, exe, data, args=(), timeout=None):
        """Feed `data` (bytes) to the fixture's stdin and return its stdout as
        bytes. For fixtures that consume a binary op stream: a whole song is
        several hundred KB each way, so this has no 5 s limit unless given one,
        and no text-mode newline translation. communicate() drains stdout while
        it writes stdin, so a large stream cannot deadlock on a full pipe."""
        proc = subprocess.run([str(exe), *map(str, args)], input=data, env=self.env,
                              capture_output=True, timeout=timeout)
        if proc.returncode:
            raise RuntimeError(f"{Path(exe).name} exited with {proc.returncode}: "
                               + proc.stderr.decode(errors="replace"))
        return proc.stdout
