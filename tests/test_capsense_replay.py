"""Native replay of the real touch decision (Core/Src/capsense_core.c).

tools/touch_trace/replay.py splices the firmware module into
tests/native/capsense_replay.c; these tests pin the pieces the offline tool's
bit-exactness rests on:
- golden A/D (hold machine) and B/C/E (stateless) sequences worked out by
  hand from the algorithm and the current constants;
- the float baseline update against an exact rational reference, and why its
  evaluation order cannot change a result (the truncation absorbs it);
- the 288-byte checkpoint: loading it reproduces the state exactly, including
  a sheet change that moves an active hold onto another channel's freeze;
- the exact-name guard for what-if defines and the guarded FMA rewrite.
FW_TEST_REV selects the firmware revision like the other native tests.
"""
from fractions import Fraction
import os
import random
import re
import struct
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from native_harness import NativeBuilder, source  # noqa: E402
from touch_trace import replay, zones  # noqa: E402
from touch_trace import trace_io as tio  # noqa: E402

IDENTITY_SHEET = tuple(range(34))
THR = (2000,) * 34
GOLDEN_CONSTANTS = {
    "CAPSENSE_BASELINE_VARIANCE_B": 600, "CAPSENSE_TOUCH_ENTER_CONFIRM_SAMPLES": 1,
    "CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLES": 2, "CAPSENSE_LONG_HOLD_RELEASE_CONFIRM_SAMPLES": 7,
    "CAPSENSE_LONG_HOLD_PROTECT_DURATION": 40, "CAPSENSE_POST_RELEASE_INHIBIT_FRAMES": 2,
    "CAPSENSE_SHORT_RELEASE_NUMERATOR": 1, "CAPSENSE_SHORT_RELEASE_DENOMINATOR": 2,
    "CAPSENSE_DYNAMIC_FOLLOW_CAP_NUMERATOR": 7, "CAPSENSE_DYNAMIC_FOLLOW_CAP_DENOMINATOR": 8,
    "CAPSENSE_DYNAMIC_FOLLOW_FALL_NUMERATOR": 1, "CAPSENSE_DYNAMIC_FOLLOW_FALL_DENOMINATOR": 4,
    "CAPSENSE_BASELINE_COOLDOWN_FRAMES": 8,
}

# Constants the decision reads that CFG_CONST does not carry (see
# test_recorded_constants_override_the_header).
UNRECORDED_CONSTANTS = ["CAPSENSE_BASELINE_RECOVER_STEP", "CAPSENSE_REARM_TAIL", "CAPSENSE_TAIL_RISE_DENOMINATOR",
                        "CAPSENSE_TAIL_RISE_NUMERATOR"]


def algo_source():
    """The firmware under test: FW_TEST_REV or the working tree."""
    return replay.AlgoSource(core=source(replay.CORE_PATH), header=source(replay.HEADER_PATH),
                             label=os.environ.get("FW_TEST_REV") or "working tree")


def f32(value):
    """Exact float32 value of a Python number, as a Fraction (round to nearest even)."""
    fr = Fraction(value)
    if fr == 0:
        return fr
    sign, a = (-1, -fr) if fr < 0 else (1, fr)
    e = a.numerator.bit_length() - a.denominator.bit_length()
    if a < Fraction(2) ** e:
        e -= 1
    if a >= Fraction(2) ** (e + 1):
        e += 1
    scale = Fraction(2) ** (23 - e)
    m = a * scale
    n = m.numerator // m.denominator
    rest = m - n
    if rest > Fraction(1, 2) or (rest == Fraction(1, 2) and n % 2):
        n += 1
    return sign * n / scale


F08, F02 = f32(0.8), f32(0.2)


def fused_reference(b, raw):
    """What the target computes: vmul raw*0.2f (rounded), vfma + b*0.8f with
    one rounding, vcvt.u32 (truncation)."""
    value = f32(Fraction(b) * F08 + f32(Fraction(raw) * F02))
    return value.numerator // value.denominator


def unfused_float(b, raw):
    return f32(f32(Fraction(b) * F08) + f32(Fraction(raw) * F02))


def make_state(baseline=(0,) * 34, freeze=(0,) * 34, holds=(), bits=0, epochs=(0, 0, 0)):
    p = bytearray(tio.CKPT_SIZE)
    struct.pack_into("<34H", p, tio.CKPT_BASELINE, *baseline)
    struct.pack_into("<34H", p, tio.CKPT_FREEZE, *freeze)
    for h, (state, enter, release, rearm, cooldown, duration, peak) in enumerate(holds):
        off = tio.CKPT_HOLDS + 9 * h
        p[off:off + 5] = bytes([state, enter, release, rearm, cooldown])
        struct.pack_into("<HH", p, off + 5, duration, peak)
    p[tio.CKPT_BITS:tio.CKPT_BITS + 5] = tio.bits_bytes(bits)
    p[tio.CKPT_EPOCHS:tio.CKPT_EPOCHS + 3] = bytes(epochs)
    return bytes(p)


class ReplayCase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.native = NativeBuilder(prefix="mai-capsense-replay-")
        cls.addClassCleanup(cls.native.cleanup)
        cls.algo = algo_source()
        cls.engine = replay.Engine(cls.algo, native=cls.native)

    def run_frames(self, frames, engine=None, start=b"", dump=False):
        """Reset, identity sheet, default thresholds, then frames: list of raw
        lists. Returns bits per frame (and states when dump)."""
        ops = bytearray(replay.op_config(THR, IDENTITY_SHEET) + replay.OP_RESET + start)
        for raw in frames:
            ops += replay.op_frame(raw) + (replay.OP_DUMP if dump else b"")
        out = (engine or self.engine).run(ops)
        step = 5 + (288 if dump else 0)
        bits = [int.from_bytes(out[i * step:i * step + 5], "little") for i in range(len(frames))]
        states = [out[i * step + 5:(i + 1) * step] for i in range(len(frames))] if dump else None
        return (bits, states) if dump else bits


class GoldenTests(ReplayCase):
    def setUp(self):
        wrong = {k: (v, self.engine.constants.get(k)) for k, v in GOLDEN_CONSTANTS.items()
                 if self.engine.constants.get(k) != v}
        if wrong:
            self.fail(f"golden sequences assume other constants: {wrong}; re-derive them")

    @staticmethod
    def frame(**raw_by_logical):
        raw = [40000] * 34
        for name, value in raw_by_logical.items():
            raw[zones.INDEX[name]] = value
        return raw

    def test_standard_block_b_zone(self):
        """B2 (stateless): the baseline follows only when raw < baseline + 600,
        and touch = raw - new baseline > threshold."""
        frames = [self.frame(), self.frame(B2=42001), self.frame(B2=42000), self.frame(B2=40500),
                  self.frame(B2=42101), self.frame(B2=40000)]
        bits, states = self.run_frames(frames, dump=True)
        b2 = [bool(b >> zones.INDEX["B2"] & 1) for b in bits]
        self.assertEqual(b2, [False, True, False, False, True, False])
        baselines = [tio.u16(s, tio.CKPT_BASELINE + 2 * 9) for s in states]
        self.assertEqual(baselines, [40000, 40000, 40000, 40100, 40100, 40080])
        self.assertEqual({b & ~(1 << zones.INDEX["B2"]) for b in bits}, {0})

    def test_hold_block_a_zone(self):
        """A1 (hold machine): enter on one sample, two release frames, a
        two-frame rearm inhibit, then a hold longer than 40 frames needs seven
        release frames."""
        frames = [self.frame(), self.frame(A1=43000), self.frame(A1=43000), self.frame(A1=42000),
                  self.frame(A1=42000), self.frame(A1=45000), self.frame(A1=45000),
                  self.frame(A1=45000)]
        frames += [self.frame(A1=45000)] * 45 + [self.frame(A1=40000)] * 8
        bits, states = self.run_frames(frames, dump=True)
        a1 = [b & 1 for b in bits]
        self.assertEqual(a1[:8], [0, 1, 1, 1, 0, 0, 0, 1])
        self.assertEqual(a1[8:53], [1] * 45)
        self.assertEqual(a1[53:], [1, 1, 1, 1, 1, 1, 0, 0])
        hold = lambda s: replay.unpack_state(s)["holds"][0]
        self.assertEqual(hold(states[1])["peak_envelope"], 2625)     # 7/8 of 3000
        self.assertEqual(hold(states[3])["peak_envelope"], 2406)     # falls by ceil(875/4)
        # low bits: the inhibit frames; bit 7 (CAPSENSE_REARM_TAIL) is the release
        # tail, see ReleaseTailTests
        self.assertEqual(hold(states[4])["rearm_confirm"] & 0x7F, 2)
        self.assertEqual(hold(states[5])["baseline_cooldown"], 7)
        self.assertEqual(replay.unpack_state(states[7])["freeze"][0], 40000)

    def test_hold_block_d_zone_uses_second_bank(self):
        frames = [self.frame(), self.frame(D3=43000), self.frame(D3=43000)]
        bits, states = self.run_frames(frames, dump=True)
        self.assertEqual([b >> zones.INDEX["D3"] & 1 for b in bits], [0, 1, 1])
        self.assertEqual(replay.unpack_state(states[2])["holds"][10]["state"], 1)


class HighIdleTests(ReplayCase):
    def test_a_channel_idling_above_60000_never_touches(self):
        """Fails on v1.7.1: the A/D idle baseline was capped at 60000, so a
        channel resting at 65000 read as a 5000-count touch from its second
        frame on and never released."""
        bits, states = self.run_frames([[65000] * 34] * 20, dump=True)
        self.assertEqual(set(bits), {0})
        self.assertEqual(set(replay.unpack_state(states[-1])["baseline"]), {65000})


class ReleaseTailTests(ReplayCase):
    """A/D release tail (CAPSENSE_REARM_TAIL): after a release the zone may
    not re-enter while its delta is still decaying above the threshold; a
    rise of more than threshold/4 over the lowest delta since the release
    (a new press) re-enters after the usual inhibit frames, and a delta at or
    under the threshold ends the tail. A1, threshold 2000, baseline 40000."""
    TAIL_CONSTANTS = {"CAPSENSE_REARM_TAIL": 0x80, "CAPSENSE_TAIL_RISE_NUMERATOR": 1,
                      "CAPSENSE_TAIL_RISE_DENOMINATOR": 4, "CAPSENSE_POST_RELEASE_INHIBIT_FRAMES": 2,
                      "CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLES": 2, "CAPSENSE_DYNAMIC_FOLLOW_CAP_NUMERATOR": 7,
                      "CAPSENSE_DYNAMIC_FOLLOW_CAP_DENOMINATOR": 8}
    # idle, a 10000 press, then a drop the dynamic release ends on its
    # second frame (index 4) with the delta still 2.5x the threshold
    PRESS = [40000, 50000, 50000, 47000, 45000]

    def setUp(self):
        wrong = {k: (v, self.engine.constants.get(k)) for k, v in self.TAIL_CONSTANTS.items()
                 if self.engine.constants.get(k) != v}
        if wrong:
            self.fail(f"the tail sequences assume other constants: {wrong}; re-derive them")

    def a1(self, values):
        bits, states = self.run_frames([[v] + [40000] * 33 for v in values], dump=True)
        return [b & 1 for b in bits], [replay.unpack_state(s)["holds"][0] for s in states]

    def test_a_decaying_tail_never_re_enters(self):
        """The recorded v1.7.1-beta.1 firmware re-entered at index 7 (3000 >
        2000 once the two inhibit frames were over): 294 such re-triggers in
        three field songs. The tail stays released until the delta is back
        under the threshold; a press after that enters as usual."""
        tail = [44000, 43500, 43000, 42800, 42600, 42400, 42200]
        bits, holds = self.a1(self.PRESS + tail + [41500, 43000, 43000])
        self.assertEqual(bits, [0, 1, 1, 1, 0] + [0] * 7 + [0, 1, 1])
        self.assertEqual(holds[4]["rearm_confirm"], 0x82)
        self.assertEqual([h["rearm_confirm"] for h in holds[5:12]], [0x81, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80])
        # the envelope holds the running minimum of the tail's delta
        self.assertEqual([h["peak_envelope"] for h in holds[5:12]], [4000, 3500, 3000, 2800, 2600, 2400, 2200])
        self.assertEqual(holds[12]["rearm_confirm"], 0)

    def test_a_new_press_rises_out_of_the_tail_after_the_inhibit(self):
        """A rise of 5000 over the minimum re-enters, but not before the two
        inhibit frames are over (index 7, as the old firmware)."""
        bits, holds = self.a1(self.PRESS + [44000, 49000, 49000, 49000])
        self.assertEqual(bits, [0, 1, 1, 1, 0, 0, 0, 1, 1])
        self.assertEqual(holds[7]["state"], 1)
        self.assertEqual(holds[7]["rearm_confirm"], 0)

    def test_the_rise_counts_from_the_lowest_delta_not_the_last_frame(self):
        """3800 -> 4200 is +400 (not over 500 = threshold/4): no entry; 4600 is
        +800 over the minimum 3800 although only +400 over the frame before:
        entry. The test does not depend on how finely the PSoC samples a rise."""
        tail = [44000, 43800, 43800, 44200]
        bits, holds = self.a1(self.PRESS + tail + [44600])
        self.assertEqual(bits, [0, 1, 1, 1, 0, 0, 0, 0, 0, 1])
        self.assertEqual(holds[8]["peak_envelope"], 3800)

    def test_a_reset_clears_the_tail(self):
        values = self.PRESS + [44000]
        ops = bytearray(replay.op_config(THR, IDENTITY_SHEET) + replay.OP_RESET)
        for v in values:
            ops += replay.op_frame([v] + [40000] * 33)
        ops += replay.OP_RESET + replay.op_frame([40000] * 34) + replay.OP_DUMP
        out = self.engine.run(ops)
        state = replay.unpack_state(out[5 * len(values) + 5:])
        self.assertEqual(state["holds"][0]["rearm_confirm"], 0)


class BaselineRatchetTests(ReplayCase):
    """Hold-block (A/D) idle baseline. Up to v1.7.2-beta.1 it fell by a fifth
    of any dip, without limit, but rose only while the raw stayed within
    RISE_MARGIN (128) of it. So a few one-frame negative spikes (a hand moving
    in) left the raw more than 128 above the baseline for good, and the
    zone's delta read high for the rest of the session ("the outer ring's
    values go up after a while"), and once that offset passed the margin the
    baseline no longer followed an upward drift of the raw either. Now, above
    the margin and under min(variance limit, threshold/2), it climbs
    RECOVER_STEP per frame while no channel is touched. The fall is
    unchanged. A1, baseline 40000, threshold 2000."""
    CONSTANTS = {"CAPSENSE_BASELINE_RISE_MARGIN": 128, "CAPSENSE_BASELINE_VARIANCE_A": 1000,
                 "CAPSENSE_BASELINE_RISE_DENOMINATOR": 50, "CAPSENSE_BASELINE_FALL_DENOMINATOR": 5,
                 "CAPSENSE_BASELINE_RECOVER_STEP": 1}
    DIPS = [40000, 39624, 40000, 39624, 40000, 39624]   # three -376 one-frame spikes

    def setUp(self):
        wrong = {k: (v, self.engine.constants.get(k)) for k, v in self.CONSTANTS.items()
                 if self.engine.constants.get(k) != v}
        if wrong:
            self.fail(f"the baseline sequences assume other constants: {wrong}; re-derive them")

    def run_a1(self, frames, thr=THR):
        """frames: (A1 raw, {logical name: raw}) pairs, the rest at 40000.
        Returns (bits, A1 baseline) per frame."""
        ops = bytearray(replay.op_config(thr, IDENTITY_SHEET) + replay.OP_RESET)
        for a1, others in frames:
            raw = [40000] * 34
            raw[0] = a1
            for name, value in others.items():
                raw[zones.INDEX[name]] = value
            ops += replay.op_frame(raw) + replay.OP_DUMP
        out = self.engine.run(ops)
        step = 5 + 288
        bits = [int.from_bytes(out[i * step:i * step + 5], "little") for i in range(len(frames))]
        base = [replay.unpack_state(out[i * step + 5:(i + 1) * step])["baseline"][0] for i in range(len(frames))]
        return bits, base

    def a1(self, values, thr=THR):
        return self.run_a1([(v, {}) for v in values], thr)

    def test_the_fall_is_unchanged(self):
        """The fall decides how soon a zone is ready again after a real drop (a
        baseline seeded with a hand on the zone at a reseed), so it is left as
        on v1.7.2-beta.1: a fifth of the gap per frame. 5000 over the idle
        level, a threshold+50 press registers after 21 idle frames, not 20."""
        _, base = self.a1([40000, 39624])
        self.assertEqual(base, [40000, 39924])
        idle = [45000] + [40000] * 21
        bits, base = self.a1(idle + [42050])
        self.assertEqual(base[:4], [45000, 44000, 43200, 42560])
        self.assertEqual([b & 1 for b in bits[:-1]], [0] * 22)
        self.assertEqual(bits[-1] & 1, 1)
        bits, _ = self.a1(idle[:-1] + [42050])
        self.assertEqual(bits[-1] & 1, 0)

    def test_spikes_between_touches_stay_bounded_and_recover(self):
        """A dense worst case: every 0.54 s a hand hovers (+300), drives a
        one-frame -376 spike and touches another zone. On v1.7.2-beta.1 the
        baseline sinks to the spikes' floor and stays there. Now each spike's
        fall (a fifth of the gap) is paid back by the recovery between
        touches, so it settles about 240 under the idle level (the field
        traces never come near this) and is back within the slow follow's
        dead band once the spikes stop."""
        cycle = ([(40300, {})] * 4 + [(39624, {})] + [(40300, {})] * 4
                 + [(40000, {"B2": 45000})] * 10 + [(40000, {})] * 20)
        bits, base = self.run_a1(cycle * 100 + [(40000, {})] * 400)
        self.assertEqual({b & 1 for b in bits}, {0})
        self.assertGreater(min(base), 40000 - 300)
        self.assertGreaterEqual(base[-1], 40000 - 49)

    def test_an_offset_over_the_recovery_band_is_not_recovered(self):
        """The limit of the recovery: with threshold 2755 the band ends at the
        variance limit (1000), so an offset of 2300 (what one field unit showed
        on A3 after play, on v1.7.2-beta.1) stays until a reseed. The recovery
        is what keeps such an offset from building up in the first place."""
        thr = (2755,) + THR[1:]
        bits, base = self.a1([40000] + [42300] * 50, thr)
        self.assertEqual(set(base), {40000})
        self.assertEqual({b & 1 for b in bits}, {0})

    def test_spikes_leave_no_stuck_offset(self):
        """Fails on v1.7.2-beta.1: the second spike took the baseline to 39864
        and the raw, back at 40000, stayed 136 over it from then on."""
        bits, base = self.a1(self.DIPS + [40000] * 400)
        self.assertEqual(set(bits), {0})
        self.assertGreaterEqual(base[-1], 40000 - 49)    # the 1/50 rise's own dead band

    def test_an_offset_above_the_margin_recovers_one_count_per_frame(self):
        """Fails on v1.7.2-beta.1: a raw 300 over the baseline (an offset left by
        an earlier dip, or a step in the raw) never moved it."""
        _, base = self.a1([40000] + [40300] * 5)
        self.assertEqual(base, [40000, 40001, 40002, 40003, 40004, 40005])
        bits, base = self.a1([40000] + [40300] * 400)
        self.assertEqual(set(bits), {0})
        self.assertGreaterEqual(base[-1], 40300 - 49)

    def test_a_press_after_spikes_needs_the_same_raw_as_on_a_clean_baseline(self):
        """Fails on v1.7.2-beta.1: after the spikes a raw of 41900 (100 under the
        threshold over the true idle level) read as a touch. Now it does not,
        and 42050 enters on its first frame, as on a clean baseline."""
        settle = [40000] * 400
        clean, _ = self.a1([40000] * 6 + settle + [41900, 41900, 42050])
        after, _ = self.a1(self.DIPS + settle + [41900, 41900, 42050])
        self.assertEqual([b & 1 for b in clean[-3:]], [0, 0, 1])
        self.assertEqual([b & 1 for b in after[-3:]], [0, 0, 1])

    def test_within_the_margin_the_slow_follow_is_unchanged(self):
        _, base = self.a1([40000, 40100])
        self.assertEqual(base, [40000, 40002])          # 1/50 of 100

    def test_no_recovery_while_a_channel_is_touched(self):
        """B2 touched from index 1: the hold block runs before the B block, so
        A1 sees B2's bit from the frame before and takes one last step."""
        frames = [(40000, {})] + [(40300, {"B2": 45000})] * 4 + [(40300, {})] * 2
        bits, base = self.run_a1(frames)
        self.assertTrue(all(b >> zones.INDEX["B2"] & 1 for b in bits[1:5]))
        self.assertEqual(base, [40000, 40001, 40001, 40001, 40001, 40001, 40002])

    def test_no_recovery_at_or_above_half_the_threshold(self):
        """A1 threshold 1200: 590 over the baseline recovers, 600 (= 1200/2)
        does not, although both are under the variance limit of 1000. A hand
        hovering still over the zone cannot lift it past half a threshold."""
        thr = (1200,) + THR[1:]
        _, base = self.a1([40000] + [40590] * 2, thr)
        self.assertEqual(base, [40000, 40001, 40002])
        bits, base = self.a1([40000] + [40600] * 2, thr)
        self.assertEqual(base, [40000, 40000, 40000])
        self.assertEqual(set(bits), {0})


class FloatTests(ReplayCase):
    def test_baseline_update_equals_exact_reference(self):
        """Load random baselines, feed random raws within the update window,
        and compare every B/C/E channel with the exact rational evaluation of
        the target's fused multiply-add."""
        rng = random.Random(1)
        standard = [ch for ch in range(34) if not zones.is_hold(ch)]
        limit = {ch: self.engine.constants[name] for start, count, name in zones.STANDARD_BLOCKS
                 for ch in range(start, start + count)}
        ops = bytearray(replay.op_config(THR, IDENTITY_SHEET))
        cases = []
        for _ in range(300):
            base = [rng.randrange(1, 65536) for _ in range(34)]
            raw = list(base)
            for ch in standard:
                # every fifth pair lands where (4b + raw) is a multiple of 5,
                # the only place a rounding could reach an integer boundary
                raw[ch] = rng.randrange(max(0, base[ch] - 3000), min(65535, base[ch] + limit[ch] - 1) + 1)
                if rng.random() < 0.2:
                    raw[ch] -= (4 * base[ch] + raw[ch]) % 5
                    raw[ch] = max(0, raw[ch])
            ops += replay.op_ckpt(make_state(baseline=base, freeze=base)) + replay.op_frame(raw)
            ops += replay.OP_DUMP
            cases.append((base, raw))
        out = self.engine.run(ops)
        checked = 0
        for i, (base, raw) in enumerate(cases):
            state = out[i * 293 + 5:(i + 1) * 293]
            for ch in standard:
                if base[ch] + limit[ch] > raw[ch]:
                    self.assertEqual(tio.u16(state, 2 * ch), fused_reference(base[ch], raw[ch]),
                                     (base[ch], raw[ch]))
                    checked += 1
        self.assertGreater(checked, 5000)

    def test_evaluation_order_is_absorbed_by_truncation(self):
        """The spec expected fused and unfused evaluation to differ in some
        results. They differ before the truncation (witness below) but never
        after it: the exact value is (4b + raw)/5 plus less than 0.001, so the
        three orders the tool knows all truncate to (4b + raw) // 5 over the
        whole domain the firmware updates with. The toolchain-mismatch probe
        of validate.py therefore cannot fire on this expression."""
        witness = next((b, raw) for b in range(1, 400) for raw in range(0, b + 600)
                       if f32(Fraction(b) * F08 + f32(Fraction(raw) * F02)) != unfused_float(b, raw))
        b, raw = witness
        fused = f32(Fraction(b) * F08 + f32(Fraction(raw) * F02))
        self.assertNotEqual(fused, unfused_float(b, raw))
        self.assertEqual(int(fused), int(unfused_float(b, raw)))

        def macro(name, expr):
            body = re.sub(r"\braw\b", "(R_)", expr.replace("capsense_baseline[channel]", "(B_)"))
            return f"#define {name}(B_, R_) ({body})\n"
        module = "".join(macro(f"FMA_{mode.upper().replace('-', '_')}", expr)
                         for mode, expr in replay.FMA_MODES.items())
        exe = self.native.build("fma-domain", "fma_domain_test.c", module, cflags=replay.CFLAGS)
        pairs, *bad = map(int, self.native.run_stream(exe, b"", timeout=60).split())
        self.assertGreater(pairs, 400_000_000)
        self.assertEqual(bad, [0, 0, 0])


class CheckpointTests(ReplayCase):
    def test_round_trip_is_exact(self):
        rng = random.Random(5)
        frames = []
        for i in range(400):
            raw = [44000 + rng.randrange(-40, 40) for _ in range(34)]
            for ch in rng.sample(range(34), 4):
                raw[ch] += rng.randrange(0, 7000)
            frames.append(raw)
        ops = bytearray(replay.op_config(THR, IDENTITY_SHEET) + replay.OP_RESET)
        for raw in frames:
            ops += replay.op_frame(raw) + replay.OP_DUMP
        out = self.engine.run(ops)
        states = [out[i * 293 + 5:(i + 1) * 293] for i in range(len(frames))]
        reload = bytearray()
        for state in states[::7]:
            reload += replay.op_ckpt(state) + replay.OP_DUMP + replay.OP_DUMP_LOCAL
        again = self.engine.run(reload)
        for k, state in enumerate(states[::7]):
            self.assertEqual(again[k * 576:k * 576 + 288][:285], state[:285])
            self.assertEqual(again[k * 576 + 288:(k + 1) * 576][:285], state[:285])

    def test_sheet_change_moves_an_active_hold_onto_another_freeze(self):
        """A 0x08 sheet write during a hold: A1 keeps its hold state but now
        reads channel 9's raw against freeze[9], which only A2's idle machine
        kept up to date under the old sheet. The checkpoint taken just before
        the change must carry it (all 34 freezes) for a restart to reproduce
        the rest."""
        sheet0 = list(IDENTITY_SHEET)
        sheet0[1], sheet0[9] = 9, 1                          # A2 on channel 9, B2 on channel 1
        sheet1 = list(sheet0)
        sheet1[0], sheet1[1] = 9, 0                          # A1 moves to channel 9
        rng = random.Random(9)
        before = [[40000] * 34 for _ in range(3)]
        before[1][0] = before[2][0] = 44000                  # A1 held on channel 0
        after = []
        for i in range(30):
            raw = [40000 + rng.randrange(-30, 30) for _ in range(34)]
            raw[9] = 40000 + (3500 if i < 12 else 0)         # the finger now reads on channel 9
            after.append(raw)
        head = bytearray(replay.op_config(THR, sheet0) + replay.OP_RESET)
        for raw in before:
            head += replay.op_frame(raw)
        head += replay.OP_DUMP
        out = self.engine.run(head)
        ckpt = out[15:15 + 288]
        self.assertEqual(replay.unpack_state(ckpt)["holds"][0]["state"], 1)
        self.assertEqual(replay.unpack_state(ckpt)["freeze"][9], 40000)
        tail = bytearray(replay.op_config(THR, sheet1))
        for raw in after:
            tail += replay.op_frame(raw)
        tail += replay.OP_DUMP
        straight = self.engine.run(head + tail)[15 + 288:]
        restarted = self.engine.run(replay.op_config(THR, sheet0) + replay.op_ckpt(ckpt) + tail)
        self.assertEqual(straight, restarted)
        a1 = [straight[5 * i] & 1 for i in range(len(after))]
        self.assertEqual(a1[:12], [1] * 12)
        self.assertEqual(a1[14:], [0] * (len(after) - 14))
        # freeze[9] matters: a checkpoint without it replays differently.
        broken = bytearray(ckpt)
        struct.pack_into("<H", broken, tio.CKPT_FREEZE + 18, 50000)
        other = self.engine.run(replay.op_config(THR, sheet0) + replay.op_ckpt(bytes(broken)) + tail)
        self.assertNotEqual(other[:5 * len(after)], straight[:5 * len(after)])

    def test_firmware_export_function_is_used_and_matches(self):
        """The firmware's capsense_trace_export_state() (bytes 0..286 of the
        checkpoint) must be the inverse of the fixture's import. Spliced here
        from the layout of the wire-format contract when the module under test
        predates it."""
        algo = algo_source()
        if "capsense_trace_export_state" not in algo.core:
            algo.core += """
#if TOUCH_TRACE_ENABLE
uint8_t capsense_reset_epoch = 0;
uint8_t capsense_stale_epoch = 0;
void capsense_trace_export_state(uint8_t *out)
{
	uint8_t *hold = &out[136];
	memcpy(&out[0], capsense_baseline, sizeof(capsense_baseline));
	memcpy(&out[68], capsense_freeze, sizeof(capsense_freeze));
	for (uint8_t i = 0u; i < 16u; i++) {
		hold[0] = capsense_hold_state[i]; hold[1] = capsense_hold_enter_confirm[i];
		hold[2] = capsense_hold_release_confirm[i]; hold[3] = capsense_hold_rearm_confirm[i];
		hold[4] = capsense_hold_baseline_cooldown[i];
		hold[5] = (uint8_t)capsense_hold_duration[i]; hold[6] = (uint8_t)(capsense_hold_duration[i] >> 8);
		hold[7] = (uint8_t)capsense_hold_peak_envelope[i]; hold[8] = (uint8_t)(capsense_hold_peak_envelope[i] >> 8);
		hold += 9;
	}
	memset(&out[280], 0, 5u);
	for (uint8_t i = 0u; i < CAPSENSE_CHANNEL_COUNT; i++)
		if (capsense_touch_status[i] != 0u) out[280u + (i >> 3)] |= (uint8_t)(1u << (i & 7u));
	out[285] = capsense_reset_epoch;
	out[286] = capsense_stale_epoch;
}
#endif
"""
        engine = replay.Engine(algo, native=self.native)
        self.assertTrue(engine.fw_export)
        rng = random.Random(2)
        ops = bytearray(replay.op_config(THR, IDENTITY_SHEET) + replay.OP_RESET)
        for _ in range(200):
            raw = [45000 + rng.randrange(-50, 50) + (rng.random() < 0.15) * rng.randrange(0, 6000)
                   for _ in range(34)]
            ops += replay.op_frame(raw) + replay.OP_DUMP + replay.OP_DUMP_LOCAL
        out = engine.run(ops)
        for i in range(200):
            chunk = out[i * 581:(i + 1) * 581]
            self.assertEqual(chunk[5:293], chunk[293:581])


class GuardTests(ReplayCase):
    def test_define_needs_the_exact_macro_name(self):
        known = self.engine.referenced
        self.assertEqual(replay.parse_define("CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLES=3", known),
                         ("CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLES", 3))
        for bad in ("CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLE=3", "capsense_touch_release_confirm_samples=3",
                    "TOUCH_RELEASE_CONFIRM_SAMPLES=3", "CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLES"):
            with self.assertRaises(replay.DefineError):
                replay.parse_define(bad, known)
        with self.assertRaises(replay.DefineError):
            replay.parse_define("CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLES=three", known)
        self.assertEqual(replay.parse_define("CAPSENSE_NOT_A_CONSTANT=1", known, force=True),
                         ("CAPSENSE_NOT_A_CONSTANT", 1))

    def test_define_refuses_header_macros_the_decision_never_reads(self):
        """They would build, change nothing and read as 'no difference'."""
        header = replay.parse_constants(source(replay.HEADER_PATH))
        known = set(self.engine.referenced)
        code = re.sub(r"/\*.*?\*/|//[^\n]*", " ", self.engine.module, flags=re.DOTALL)
        for name in header:
            self.assertEqual(name in known, re.search(rf"\b{name}\b", code) is not None, name)
        for name in tio.CFG_CONST_NAMES:
            self.assertIn(name, known)
        unread = sorted(set(header) - known)
        self.assertIn("CAPSENSE_AMBIGUOUS_CHECKSUM_LOCK_FRAMES", unread)
        for name in unread:
            with self.assertRaises(replay.DefineError):
                replay.parse_define(f"{name}=1", self.engine.referenced)

    def test_recorded_constants_override_the_header(self):
        release = "CAPSENSE_TOUCH_RELEASE_CONFIRM_SAMPLES"
        header = replay.parse_constants(source(replay.HEADER_PATH))
        recorded = {name: header[name] for name in tio.CFG_CONST_NAMES}
        recorded[release] = header[release] + 1
        engine = replay.Engine(self.algo, native=self.native, recorded=recorded)
        self.assertEqual(engine.constants[release], header[release] + 1)
        self.assertIn(f"{release}={header[release] + 1}", engine.defines())
        self.assertEqual(engine.header_differences(),
                         [f"{release}: firmware {header[release] + 1}, header {header[release]}"])
        # CFG_CONST is a fixed 24 x u16 record; the release-tail and A/D idle
        # baseline constants came later and replay from the header at the
        # revision FW_ALGO_HASH names.
        self.assertEqual(engine.unrecorded_referenced(), UNRECORDED_CONSTANTS)
        what_if = engine.derive(defines={"CAPSENSE_TOUCH_ENTER_CONFIRM_SAMPLES": 2})
        self.assertEqual(what_if.constants[release], header[release] + 1)
        self.assertEqual(what_if.effective_constants["CAPSENSE_TOUCH_ENTER_CONFIRM_SAMPLES"], 2)
        self.assertEqual(what_if.constants["CAPSENSE_TOUCH_ENTER_CONFIRM_SAMPLES"],
                         header["CAPSENSE_TOUCH_ENTER_CONFIRM_SAMPLES"])

    def test_cfg_const_names_are_header_macros(self):
        constants = replay.parse_constants(source(replay.HEADER_PATH))
        for name in tio.CFG_CONST_NAMES:
            self.assertIn(name, constants)
        values = {name: constants[name] for name in tio.CFG_CONST_NAMES}
        self.assertEqual(replay.check_consts(constants, values), [])
        values["CAPSENSE_TOUCH_ENTER_CONFIRM_SAMPLES"] += 1
        self.assertEqual(len(replay.check_consts(constants, values)), 1)

    def test_fma_rewrite_is_guarded(self):
        core = source(replay.CORE_PATH)
        module = replay.prepare_module(core)
        self.assertNotIn(replay.FMA_EXPR, module)
        self.assertIn(replay.FMA_MODES[replay.DEFAULT_FMA], module)
        for broken in (core.replace(replay.FMA_EXPR, "(capsense_baseline[channel] * 4 + raw) / 5"),
                       core.replace(replay.FMA_EXPR, replay.FMA_EXPR + " + " + replay.FMA_EXPR.replace("0.8f", "0.8f")),
                       core + "\nstatic float extra(float x) { return x * 0.5f; }\n"):
            with self.assertRaises(replay.AlgoSourceError):
                replay.prepare_module(broken)


class DefineVariantTests(ReplayCase):
    def test_define_changes_the_decision(self):
        engine = replay.Engine(self.algo, defines={"CAPSENSE_TOUCH_ENTER_CONFIRM_SAMPLES": 2},
                               native=self.native)
        frames = [[40000] * 34] + [[43000] + [40000] * 33] * 3
        self.assertEqual([b & 1 for b in self.run_frames(frames)], [0, 1, 1, 1])
        self.assertEqual([b & 1 for b in self.run_frames(frames, engine=engine)], [0, 0, 1, 1])


if __name__ == "__main__":
    unittest.main()
