"""Bit-exact native replay of the firmware touch decision.

The real Core/Src/capsense_core.c is spliced into tests/native/capsense_replay.c
(tests/native_harness.py) and driven by a binary op stream, so the replay runs
the firmware's own C, not a port:
- every numeric constant is passed as a -D define by its exact name: the 24
  the trace records in CFG_CONST take the recorded value (a build with a tuned
  header replays with what it was built with), the rest come from
  Core/Inc/capsense_internal.h. A what-if may override a constant the module
  actually reads, by that name and nothing else (DefineError);
- the one float expression, the B/C/E baseline update, is rewritten to an
  exact emulation of what the target computes. The Cortex-M4 build emits
  vmul (raw * 0.2f, rounded), then vfma adding baseline * 0.8f with one final
  rounding, then vcvt.u32 (truncation). "fused-baseline" reproduces that with a
  double sum, which is exact: the product has at most 40 significant bits and
  the sum at most 43, so the only rounding is the cast to float. "fused-raw"
  is the operand-swapped alternative; validation tries it only to tell a
  toolchain mismatch from an algorithm divergence;
- the source is chosen from the trace's CFG_ID (FW_GIT_HASH when its
  capsense_core.c is the FW_ALGO_HASH blob, else FW_ALGO_HASH, then
  FW_GIT_HASH) unless --algo-file/--algo-rev say otherwise.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import hashlib
import re
import struct
import subprocess
import sys
from pathlib import Path

from . import trace_io as tio
from . import zones

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / "tests") not in sys.path:
    sys.path.insert(0, str(ROOT / "tests"))
from native_harness import NativeBuilder, no_includes  # noqa: E402

CORE_PATH = "Core/Src/capsense_core.c"
HEADER_PATH = "Core/Inc/capsense_internal.h"
FIXTURE = "capsense_replay.c"
CFLAGS = ("-ffp-contract=off",)

FMA_EXPR = "(capsense_baseline[channel] * 0.8f) + (raw * 0.2f)"
FMA_MODES = {
    "fused-baseline": "(float)((double)capsense_baseline[channel] * (double)0.8f"
                      " + (double)(float)(raw * 0.2f))",
    "fused-raw": "(float)((double)raw * (double)0.2f"
                 " + (double)(float)(capsense_baseline[channel] * 0.8f))",
    # Two roundings, as a compiler that does not contract would produce. Only
    # the tests use it, to show the fused emulation is what the target needs.
    "unfused": FMA_EXPR,
}
DEFAULT_FMA = "fused-baseline"

STATE_SIZE = tio.CKPT_SIZE
BITS_SIZE = 5


class AlgoSourceError(RuntimeError):
    pass


class DefineError(ValueError):
    pass


# --------------------------------------------------------------------------
# Source selection


def _git(*args, text=True):
    return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=text, check=True).stdout


def _git_ok(*args):
    proc = subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True)
    return proc.stdout.strip() if proc.returncode == 0 else None


@dataclass
class AlgoSource:
    core: str
    header: str
    label: str
    rev: str | None = None
    reliable: bool = False
    notes: list = field(default_factory=list)


def working_tree_source(notes=()):
    return AlgoSource(core=(ROOT / CORE_PATH).read_text(encoding="utf-8"),
                      header=(ROOT / HEADER_PATH).read_text(encoding="utf-8"),
                      label="working tree", notes=list(notes))


def rev_source(rev, label=None):
    try:
        core = _git("show", f"{rev}:{CORE_PATH}")
        header = _git("show", f"{rev}:{HEADER_PATH}")
    except subprocess.CalledProcessError as exc:
        raise AlgoSourceError(f"cannot read {CORE_PATH} at {rev}: {exc.stderr.strip()}") from None
    return AlgoSource(core=core, header=header, label=label or f"rev {rev}", rev=rev)


def file_source(path, header=None):
    header_text = (Path(header).read_text(encoding="utf-8") if header
                   else (ROOT / HEADER_PATH).read_text(encoding="utf-8"))
    return AlgoSource(core=Path(path).read_text(encoding="utf-8"), header=header_text,
                      label=f"file {path}")


def _blob_hits(prefix):
    """(commit, blob) pairs whose capsense_core.c blob id starts with prefix."""
    hits = []
    try:
        log = _git("log", "--all", "--format=commit %H", "--raw", "--no-abbrev", "--no-renames",
                   "--", CORE_PATH)
    except subprocess.CalledProcessError:
        return hits
    commit = None
    for line in log.splitlines():
        if line.startswith("commit "):
            commit = line.split()[1]
        elif line.startswith(":") and commit:
            parts = line.split()
            if len(parts) >= 4 and parts[3].startswith(prefix):
                hits.append((commit, parts[3]))
    return hits


def resolve_algo(identity=None, algo_file=None, algo_rev=None, header_file=None):
    """Pick the capsense_core.c the trace was recorded with. Explicit flags win;
    otherwise CFG_ID's FW_ALGO_HASH (a blob-id prefix of capsense_core.c, which
    also covers dirty and unscripted builds), then FW_GIT_HASH. `reliable` is
    False when the identity cannot vouch for the source; replay self-validation
    then decides.

    When FW_GIT_HASH names a commit whose capsense_core.c is the FW_ALGO_HASH
    blob, that commit wins over the working tree and over the commit that
    introduced the blob: header-only commits exist (c578038), so only the
    build's own revision has the header that goes with the core. The recorded
    CFG_CONST values still override the header's (Engine)."""
    if algo_file:
        return file_source(algo_file, header_file)
    if algo_rev:
        src = rev_source(algo_rev)
        src.reliable = True
        return src
    if identity is None:
        return working_tree_source(["no CFG_ID in the trace; using the working tree"])
    notes = []
    flags = identity.get("id_flags", 0)
    dirty = bool(flags & tio.ID_FLAG_DIRTY)
    dirty_known = bool(flags & tio.ID_FLAG_DIRTY_KNOWN)
    if identity.get("crc32", 0) == 0:
        notes.append("fw_header.crc32 is 0 (unscripted build)")
    git_hash = identity.get("git_hash", "").strip()
    commit = None
    if git_hash and re.fullmatch(r"[0-9a-fA-F]{7,40}", git_hash):
        commit = _git_ok("rev-parse", "--verify", "--quiet", f"{git_hash}^{{commit}}")
    if flags & tio.ID_FLAG_ALGO_HASH:
        prefix = f"{identity['algo_hash']:08x}"
        commit_blob = _git_ok("rev-parse", "--verify", "--quiet", f"{commit}:{CORE_PATH}") if commit else None
        if commit_blob and commit_blob.startswith(prefix):
            src = rev_source(commit, label=f"FW_GIT_HASH {git_hash} (capsense_core.c = FW_ALGO_HASH {prefix})")
            src.reliable, src.notes = not notes, notes
            return src
        tree_blob = _git_ok("hash-object", CORE_PATH)
        if tree_blob and tree_blob.startswith(prefix):
            src = working_tree_source(notes)
            src.label, src.reliable = f"working tree (FW_ALGO_HASH {prefix})", not notes
            return src
        hits = _blob_hits(prefix)
        if hits:
            commit, blob = hits[0]
            src = rev_source(commit, label=f"FW_ALGO_HASH {prefix} = {commit[:10]}")
            src.core = _git("cat-file", "-p", blob)
            src.reliable, src.notes = not notes, notes
            return src
        notes.append(f"FW_ALGO_HASH {prefix} matches no capsense_core.c revision")
    elif dirty:
        notes.append("dirty build without FW_ALGO_HASH")
    if git_hash and re.fullmatch(r"[0-9a-fA-F]{7,40}", git_hash) and not dirty:
        if commit and not dirty_known:
            notes.append("FW_DIRTY not recorded: the build may carry local changes")
        if commit:
            src = rev_source(commit, label=f"FW_GIT_HASH {git_hash}")
            src.notes = notes
            src.reliable = not notes
            return src
        notes.append(f"FW_GIT_HASH {git_hash} is not in this repository")
    notes.append("falling back to the working tree")
    return working_tree_source(notes)


# --------------------------------------------------------------------------
# Constants and defines


_DEFINE_RE = re.compile(r"^[ \t]*#[ \t]*define[ \t]+(CAPSENSE_\w+)[ \t]+(0[xX][0-9a-fA-F]+|\d+)[uUlL]*[ \t]*$",
                        re.MULTILINE)


def parse_constants(header_text):
    """Every CAPSENSE_* integer macro of the header, by exact name."""
    return {m.group(1): int(m.group(2), 0) for m in _DEFINE_RE.finditer(header_text)}


def parse_define(text, known, force=False):
    """'NAME=VALUE' -> (NAME, int). `known` is Engine.referenced: the constants
    the spliced capsense_core.c actually reads. A misspelt name, or a header
    macro the decision never reads (CAPSENSE_DEBUG_*, CAPSENSE_UART_*), would
    build, change nothing and look like a finding."""
    if "=" not in text:
        raise DefineError(f"--define {text!r}: expected NAME=VALUE")
    name, value = (part.strip() for part in text.split("=", 1))
    if name not in known and not force:
        near = [k for k in known if k.lower() == name.lower() or name.lower() in k.lower()]
        hint = f" (did you mean {', '.join(near[:3])}?)" if near else ""
        raise DefineError(f"--define {name}: not a constant that {CORE_PATH} reads{hint}")
    try:
        number = int(value.rstrip("uU"), 0)
    except ValueError:
        raise DefineError(f"--define {name}={value}: value must be an integer") from None
    return name, number


def check_consts(constants, cfg_consts):
    """Where the parsed header differs from the CFG_CONST record, by exact
    macro name. Informational: the replay builds with the recorded values
    (Engine), so a difference means the build's header was not this one (a
    local tuning edit, a header-only commit, an older release)."""
    problems = []
    for name, value in cfg_consts.items():
        if name not in constants:
            problems.append(f"{name}: in CFG_CONST but not in {HEADER_PATH}")
        elif constants[name] != value:
            problems.append(f"{name}: firmware {value}, header {constants[name]}")
    return problems


# --------------------------------------------------------------------------
# Module preparation and the native engine


def _strip_comments(text):
    return re.sub(r"/\*.*?\*/|//[^\n]*", " ", text, flags=re.DOTALL)


def prepare_module(core_text, fma=DEFAULT_FMA):
    """capsense_core.c without includes, with the guarded FMA rewrite. Refuses
    a module whose float arithmetic is not exactly the one known expression:
    anything else would silently replay with host rounding."""
    if fma not in FMA_MODES:
        raise AlgoSourceError(f"unknown FMA mode {fma}")
    module = no_includes(core_text)
    count = module.count(FMA_EXPR)
    if count != 1:
        raise AlgoSourceError(
            f"{CORE_PATH}: the baseline update `{FMA_EXPR}` appears {count} times, not once; "
            "check the target listing and update replay.FMA_EXPR/FMA_MODES")
    code = _strip_comments(module)
    literals = re.findall(r"(?<![\w.])(?:\d+\.\d*|\.\d+)(?:[eE][-+]?\d+)?[fF]?(?![\w.])", code)
    if sorted(literals) != ["0.2f", "0.8f"] or len(re.findall(r"\bdouble\b", code)) \
            or len(re.findall(r"\bfloat\b", code)) != 1:
        raise AlgoSourceError(
            f"{CORE_PATH} has float arithmetic besides the baseline update "
            f"(literals {literals}); the replay would not be exact")
    return module.replace(FMA_EXPR, FMA_MODES[fma])


_BUILDER = None


def builder():
    global _BUILDER
    if _BUILDER is None:
        _BUILDER = NativeBuilder(prefix="mai-touch-replay-")
    return _BUILDER


STALE_MS = "CAPSENSE_LINK_STALE_RELEASE_MS"


class Engine:
    """One compiled replay: a source, the recorded constants, a what-if define
    set and an FMA mode.

    - header_constants: every CAPSENSE_* integer macro of the source's header;
    - recorded: the trace's CFG_CONST values, by exact name (empty without a
      trace). They override the header's: FW_ALGO_HASH covers capsense_core.c
      only, so a build with a tuned capsense_internal.h still finds its core
      and would otherwise replay with the wrong constants;
    - constants: what the recorded firmware was built with (header, then
      recorded); effective_constants adds the what-if overrides."""

    def __init__(self, algo, defines=None, fma=DEFAULT_FMA, native=None, recorded=None):
        self.algo = algo
        self.fma = fma
        self.header_constants = parse_constants(algo.header)
        self.recorded = dict(recorded or {})
        self.constants = {**self.header_constants, **self.recorded}
        if STALE_MS not in self.constants:
            raise AlgoSourceError(f"{HEADER_PATH} at {algo.label} has no {STALE_MS}")
        self.overrides = dict(defines or {})
        self.module = prepare_module(algo.core, fma)
        code = _strip_comments(self.module)
        self.referenced = sorted(name for name in self.constants
                                 if re.search(rf"\b{name}\b", code))
        self.fw_export = re.search(r"^\s*void\s+capsense_trace_export_state\s*\(", self.module,
                                   re.MULTILINE) is not None
        self.native = native or builder()
        self._exe = None

    def derive(self, defines=None, fma=None):
        """The same source and recorded constants with other what-if defines
        or another FMA mode."""
        return Engine(self.algo, defines=defines, fma=fma or self.fma, native=self.native,
                      recorded=self.recorded)

    @property
    def effective_constants(self):
        values = dict(self.constants)
        values.update(self.overrides)
        return values

    def header_differences(self):
        return check_consts(self.header_constants, self.recorded)

    def unrecorded_referenced(self):
        """Constants the module reads that CFG_CONST does not carry: they come
        from the header at the chosen revision, so a dirty build may differ."""
        return [name for name in self.referenced if name not in self.recorded]

    def defines(self):
        out = [f"{name}={value}" for name, value in sorted(self.effective_constants.items())]
        out.append("TOUCH_TRACE_ENABLE=1")
        if self.fw_export:
            out.append("REPLAY_HAVE_FW_EXPORT=1")
        return out

    def exe(self):
        if self._exe is None:
            key = hashlib.sha1("\0".join([self.module, *self.defines()]).encode()).hexdigest()[:16]
            self._exe = self.native.build(f"replay-{key}", FIXTURE, self.module,
                                          defines=self.defines(), cflags=CFLAGS)
        return self._exe

    def run(self, ops):
        return self.native.run_stream(self.exe(), bytes(ops))


def op_config(thresholds, sheet):
    if len(thresholds) != 34 or len(sheet) != 34:
        raise ValueError("a config has 34 thresholds and 34 sheet entries")
    return b"C" + struct.pack("<34H", *thresholds) + bytes(sheet)


def op_ckpt(payload):
    if len(payload) != STATE_SIZE:
        raise ValueError("a checkpoint is 288 bytes")
    return b"K" + bytes(payload)


def op_frame(raw):
    return b"F" + struct.pack("<34H", *raw)


OP_RESET, OP_STALE, OP_DUMP, OP_DUMP_LOCAL = b"R", b"S", b"D", b"L"


def state_fields(offset):
    """Name of the checkpoint field at a byte offset."""
    if offset < tio.CKPT_FREEZE:
        return f"baseline[{offset // 2}]"
    if offset < tio.CKPT_HOLDS:
        return f"freeze[{(offset - tio.CKPT_FREEZE) // 2}]"
    if offset < tio.CKPT_BITS:
        hold, byte = divmod(offset - tio.CKPT_HOLDS, 9)
        name = tio.CKPT_HOLD_FIELDS[byte if byte < 5 else (5 if byte < 7 else 6)]
        zone = zones.NAMES[hold if hold < 8 else hold + 10]
        return f"hold[{hold}]({zone}).{name}"
    if offset < tio.CKPT_EPOCHS:
        return f"touch_status({zones.name((offset - tio.CKPT_BITS) * 8)}..)"
    return ("reset_epoch", "stale_epoch", "config_epoch")[offset - tio.CKPT_EPOCHS]


def diff_state(expected, got, limit=tio.CKPT_COMPARED):
    names = []
    for offset in range(limit):
        if expected[offset] != got[offset]:
            name = state_fields(offset)
            if name not in names:
                names.append(name)
    return names


def unpack_state(payload):
    """288-byte state -> dict of lists (for analysis)."""
    base = struct.unpack_from("<34H", payload, tio.CKPT_BASELINE)
    freeze = struct.unpack_from("<34H", payload, tio.CKPT_FREEZE)
    holds = []
    for h in range(16):
        p = tio.CKPT_HOLDS + 9 * h
        holds.append(dict(zip(tio.CKPT_HOLD_FIELDS, (*payload[p:p + 5], *struct.unpack_from("<HH", payload, p + 5)))))
    return {"baseline": base, "freeze": freeze, "holds": holds,
            "bits": int.from_bytes(payload[tio.CKPT_BITS:tio.CKPT_BITS + 5], "little"),
            "epochs": tuple(payload[tio.CKPT_EPOCHS:tio.CKPT_EPOCHS + 3])}


class _Output:
    def __init__(self, data):
        self.data, self.pos = data, 0

    def take(self, size):
        chunk = self.data[self.pos:self.pos + size]
        if len(chunk) != size:
            raise RuntimeError("replay output ended early")
        self.pos += size
        return chunk


# --------------------------------------------------------------------------
# The walk


@dataclass
class Divergence:
    frame_seq: int
    what: str                  # "bits" | "checkpoint" | "restart"
    detail: list               # zones or state fields
    expected: object = None
    got: object = None

    def describe(self):
        return f"frame {self.frame_seq}: {self.what} differ at {', '.join(self.detail[:6])}"


@dataclass
class SegmentReplay:
    segment: object
    spans: list = field(default_factory=list)             # [first, last] frame_seq
    frames_checked: int = 0
    frames_matched: int = 0
    ckpts_checked: int = 0
    ckpts_matched: int = 0
    restarts_checked: int = 0
    restarts_matched: int = 0
    unsynced_frames: int = 0
    ops: dict = field(default_factory=lambda: {"R": 0, "S": 0, "C": 0})
    divergences: list = field(default_factory=list)
    bits: dict = field(default_factory=dict)              # frame_seq -> replayed bits
    states: dict = field(default_factory=dict)            # frame_seq -> 288 B (detail)

    @property
    def exact(self):
        return (self.frames_checked == self.frames_matched and self.ckpts_checked == self.ckpts_matched
                and self.restarts_checked == self.restarts_matched)

    @property
    def replayable(self):
        return self.frames_checked > 0


def _restart_point(seg, fs, ck):
    if ck is None or not ck.complete:
        return None
    return seg.config_for(fs, ck.epochs[2])


def walk(seg, engine, detail=False):
    """Replay a boot segment from its checkpoints and compare every frame's bits
    and every later checkpoint (bytes 0..284; epochs are compared through the
    FRAME records). A checkpoint is loaded again after it is compared, so a
    divergence is contained to one checkpoint interval and each interval is an
    independent test. A missing frame (frame_seq gap, incomplete FRAME pair or
    RECORDS_LOST) leaves the span unsynced until the next usable checkpoint."""
    result = SegmentReplay(segment=seg)
    frames, ckpts = seg.frames, seg.ckpts
    ops = bytearray()
    expect = []
    synced, prev_fs, prev_ep = False, None, None
    for fs in sorted(set(frames) | set(ckpts)):
        fr, ck = frames.get(fs), ckpts.get(fs)
        if ck is not None and not ck.complete:
            ck = None
        if synced and (fr is None or fs != prev_fs + 1 or fr.flags & tio.FLAG_RECORDS_LOST):
            synced = False
            result.spans[-1][1] = prev_fs
        if synced:
            r, s, c = fr.epochs
            if r != prev_ep[0]:
                ops += OP_RESET
                result.ops["R"] += 1
            elif s != prev_ep[1]:
                ops += OP_STALE
                result.ops["S"] += 1
            if c != prev_ep[2]:
                cfg = seg.config_for(fs, c)
                if cfg is None:
                    synced = False
                    result.spans[-1][1] = prev_fs
                else:
                    ops += op_config(cfg.thresholds, cfg.sheet)
                    result.ops["C"] += 1
        if synced:
            ops += op_frame(fr.raw)
            expect.append(("bits", fs))
            if detail or ck is not None:
                ops += OP_DUMP
                expect.append(("state", fs))
            if ck is not None:
                ops += op_ckpt(ck.payload)
            prev_fs, prev_ep = fs, fr.epochs
            continue
        cfg = _restart_point(seg, fs, ck)
        if cfg is not None:
            ops += op_config(cfg.thresholds, cfg.sheet) + op_ckpt(ck.payload)
            synced, prev_fs, prev_ep = True, fs, ck.epochs
            result.spans.append([fs, fs])
            if fr is not None:
                result.restarts_checked += 1
                if fr.bits == ck.bits and fr.epochs == ck.epochs:
                    result.restarts_matched += 1
                else:
                    result.divergences.append(Divergence(
                        fs, "restart", sorted(zones.mask_names(fr.bits ^ ck.bits).split())
                        or ["epochs"], (fr.bits, fr.epochs), (ck.bits, ck.epochs)))
            result.bits[fs] = ck.bits
            if detail:
                result.states[fs] = ck.payload
            continue
        if fr is not None:
            result.unsynced_frames += 1
    if synced and result.spans:
        result.spans[-1][1] = prev_fs
    if not expect:
        return result
    out = _Output(engine.run(ops))
    for what, fs in expect:
        if what == "bits":
            got = int.from_bytes(out.take(BITS_SIZE), "little")
            want = frames[fs].bits
            result.bits[fs] = got
            result.frames_checked += 1
            if got == want:
                result.frames_matched += 1
            else:
                result.divergences.append(Divergence(fs, "bits", zones.mask_names(got ^ want).split(),
                                                     want, got))
        else:
            state = out.take(STATE_SIZE)
            if detail:
                result.states[fs] = state
            ck = ckpts.get(fs)
            if ck is not None and ck.complete:
                result.ckpts_checked += 1
                want = ck.payload
                if state[:tio.CKPT_COMPARED] == want[:tio.CKPT_COMPARED]:
                    result.ckpts_matched += 1
                else:
                    result.divergences.append(Divergence(fs, "checkpoint", diff_state(want, state),
                                                         want, state))
    return result


# --------------------------------------------------------------------------
# Variants


@dataclass
class Variant:
    defines: dict = field(default_factory=dict)       # exact macro name -> value
    thresholds: dict = field(default_factory=dict)    # logical -> value
    sheet: tuple | None = None

    @property
    def empty(self):
        return not (self.defines or self.thresholds or self.sheet)

    def describe(self):
        parts = [f"{k}={v}" for k, v in sorted(self.defines.items())]
        parts += [f"thr {zones.name(k)}={v}" for k, v in sorted(self.thresholds.items())]
        if self.sheet:
            parts.append("sheet " + ",".join(map(str, self.sheet)))
        return "; ".join(parts) or "firmware as recorded"

    def apply(self, cfg):
        thr = list(cfg.thresholds)
        for logical, value in self.thresholds.items():
            thr[logical] = value
        return thr, tuple(self.sheet) if self.sheet else cfg.sheet


@dataclass
class VariantRun:
    segment: object
    variant: Variant
    rows: list = field(default_factory=list)   # (frame_seq, firmware bits, variant bits, approximate)
    start: int | None = None
    ops: dict = field(default_factory=lambda: {"R": 0, "S": 0, "C": 0})


# Touch_Task polls the stale handler once per 1 ms tick (TOUCH_REPORT_PERIOD_MS)
# and takes a frame at the first poll after the ISR accepted it, so a gap this
# close to the timeout may or may not have released.
STALE_POLL_MARGIN_MS = 3.0


def link_stalled(prev, cur, fw_timeout_ms, variant_timeout_ms):
    """(stalled, uncertain): whether the link went stale between two recorded
    frames under the variant's CAPSENSE_LINK_STALE_RELEASE_MS.

    The recorded firmware's stall shows as a stale publish: pub_epoch steps
    without a reset (the stale branch publishes once per stall, whether or not
    it released anything; stale_epoch only moves when it did). That is the
    evidence for the recorded timeout: a variant that still holds a touch the
    firmware had already let go of gets its stale release too. For another
    timeout the gap between the two frames' rx stamps decides; that needs the
    two frames to be consecutive."""
    stale_publish = cur.epochs[1] != prev.epochs[1] or (cur.b["pub_epoch"] - prev.b["pub_epoch"]) % 256 != 0
    if variant_timeout_ms == fw_timeout_ms or cur.frame_seq != prev.frame_seq + 1:
        return stale_publish, False
    gap_ms = (cur.rx_us - prev.rx_us) / 1000.0
    return gap_ms >= variant_timeout_ms, abs(gap_ms - variant_timeout_ms) < STALE_POLL_MARGIN_MS


def run_variant(seg, engine, variant):
    """From the segment's first usable checkpoint, run free: no reload at later
    checkpoints (they hold the recorded firmware's state, not the variant's).
    Frames after a recording gap are still fed but marked approximate, since
    the frames the variant missed would have changed its state. Stale releases
    come from link_stalled(), not from the recorded stale_epoch, which only
    moves where the recorded firmware had something to release."""
    run = VariantRun(segment=seg, variant=variant)
    fw_timeout = engine.constants[STALE_MS]
    variant_timeout = engine.effective_constants[STALE_MS]
    ops = bytearray()
    order = []
    prev_fs = prev_ep = prev = None
    approximate = False
    for fs in sorted(set(seg.frames) | set(seg.ckpts)):
        fr, ck = seg.frames.get(fs), seg.ckpts.get(fs)
        if run.start is None:
            cfg = _restart_point(seg, fs, ck)
            if cfg is None:
                continue
            thr, sheet = variant.apply(cfg)
            ops += op_config(thr, sheet) + op_ckpt(ck.payload)
            run.start, prev_fs, prev_ep, prev = fs, fs, ck.epochs, fr
            continue
        if fr is None:
            continue
        if fs != prev_fs + 1 or fr.flags & tio.FLAG_RECORDS_LOST:
            approximate = True
        r, s, c = fr.epochs
        if r != prev_ep[0]:
            ops += OP_RESET
            run.ops["R"] += 1
        elif prev is not None:
            stalled, uncertain = link_stalled(prev, fr, fw_timeout, variant_timeout)
            approximate = approximate or uncertain
            if stalled:
                ops += OP_STALE
                run.ops["S"] += 1
        elif s != prev_ep[1]:
            # the start checkpoint had no FRAME record to read pub_epoch from
            ops += OP_STALE
            run.ops["S"] += 1
            approximate = approximate or variant_timeout != fw_timeout
        if c != prev_ep[2]:
            cfg = seg.config_for(fs, c)
            if cfg is not None:
                ops += op_config(*variant.apply(cfg))
                run.ops["C"] += 1
            else:
                approximate = True
        ops += op_frame(fr.raw)
        order.append((fs, fr.bits, approximate))
        prev_fs, prev_ep, prev = fs, fr.epochs, fr
    if order:
        out = _Output(engine.run(ops))
        for fs, fw_bits, approx in order:
            run.rows.append((fs, fw_bits, int.from_bytes(out.take(BITS_SIZE), "little"), approx))
    return run
