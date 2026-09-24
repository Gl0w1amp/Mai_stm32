"""Synthetic traces, made the way the firmware would make them.

The touch decision is the native replay of the real capsense_core.c run from
a fresh reset; the trace producer (touch_trace.c rules of the spec) and the
UsbTx slot scheduler are modelled here, and every report is encoded with
trace_io's encoders. Used by the tests (decode, walk and clock fit must come
out exact against a known truth) and by `touch_trace synth` to try the tool
without hardware. It is not a substitute for a real capture: the producer
model follows the spec, so a firmware that deviates is caught only by real
data.

With Scenario.frame_p the producer writes a plain frame as one FRAME_P
report where compact_frame_and_sof_sync.md 1.1 allows it (the decision is
trace_io.frame_p_for, the reference encoder), else FRAME_A + FRAME_B.
Scenario.game_path_changes changes what UsbTx stamps as game_path; a lease
then gets a STATUS whenever the value differs from the last one a FRAME_B or
STATUS carried (compact contract 2). The UsbTx slots stay the unsynced ones
(slot 2 backlog >= 1, slot 3 backlog >= 3).
"""
from __future__ import annotations

from bisect import bisect_right
from collections import deque
from dataclasses import dataclass, field
import random

from . import replay
from . import trace_io as tio

DEFAULT_SHEET = (0, 16, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 1, 17,
                 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33)
SLOT_US = 5000
# sync_reason bits. The firmware never sends 0x08 "loss": it resumes after a
# loss with a checkpoint only (firmware contract 4.3).
LEASE_START, RESYNC, CONFIG_CHANGE = 0x01, 0x02, 0x04
GAME_PATH_DEFAULT = 0x04          # heartbeat active


@dataclass
class Scenario:
    seed: int = 7
    frames: int = 1200
    period_us: int = 30_000
    jitter_us: int = 150
    drift_ppm: float = 85.0
    host_offset_ns: int = 7_000_000_000_000
    boot_uptime_us: int = 2_000_000
    lease_frame: int = 10
    ckpt_period: int = 64
    cfg_period: int = 256
    thresholds: tuple = (2000,) * 34
    sheet: tuple = DEFAULT_SHEET
    presses: list | None = None          # (logical, first frame, frames, amplitude)
    reset_at: int | None = 400           # boot-button reset before this frame
    stale_at: int | None = 600           # 500 ms without frames before this frame
    config_at: int | None = 800          # thresholds change before this frame
    config_change: dict = field(default_factory=lambda: {9: 1500, 3: 2500})
    loss_at: int | None = 1000           # this frame's record is dropped
    # The first frame from here whose true counter part (µs % 1000) is below
    # 100 gets its rx_us stamped 1000 µs early, as the HAL tick race does; the
    # frame's true time is not moved.
    rx_glitch_at: int | None = None
    second_boot_frames: int = 0          # frames after an MCU reset
    quiet: bool = False                  # no noise and no drift: raw = base + presses
    mode1: bool = True
    sim: bool = False
    fma: str = replay.DEFAULT_FMA
    frame_p: bool = False                # one-report FRAME_P where contract 1.1 allows it
    base_range: tuple = (43000, 47000)   # idle raw per channel is drawn from this range
    # frame index -> game_path UsbTx stamps from that frame's time on (first boot)
    game_path_changes: dict | None = None


@dataclass
class BootTruth:
    boot_id: int
    bits: list                  # per frame index
    states: list                # per frame index, 288 B
    recorded: list              # frame indexes whose frame record was written
    raw: list
    rx_us: list                 # true µs since boot
    rx_glitch: int | None = None    # frame index stamped 1000 µs early
    # frame index -> the frame record as written (wire values: rx_us with the
    # glitch, u32 snapshot_seq, ...; trace_io.RECORD_KEYS)
    records: dict = field(default_factory=dict)
    # frame index -> trace_io.TWO_REPORT, "ABS12" or "DELTA12"
    encodings: dict = field(default_factory=dict)
    # frame index -> game_path at the submit of its FRAME_B / FRAME_P
    game_path: dict = field(default_factory=dict)


@dataclass
class SynthResult:
    scenario: Scenario
    records: list               # (host_ns, 64 B) in arrival order
    boots: list
    header: dict


def _auto_presses(sc, rng, frames):
    presses = []
    # Long A/D holds (the long-hold release rule), short taps on every group,
    # a hold spanning the stale gap so the stale handler has something to
    # release, and a hold over the reset.
    for logical in (0, 2, 5, 18, 21, 25):
        start = rng.randrange(20, max(21, frames - 80))
        presses.append((logical, start, rng.randrange(45, 70), rng.randrange(3500, 6000)))
    for _ in range(max(10, frames // 12)):
        logical = rng.randrange(34)
        presses.append((logical, rng.randrange(15, max(16, frames - 10)), rng.randrange(2, 9),
                        rng.randrange(1800, 6000)))
    for at, logical in ((sc.stale_at, 3), (sc.reset_at, 20)):
        if at is not None and 5 < at < frames:
            presses.append((logical, at - 8, 20, 5000))
    return presses


def _raw_frames(sc, rng, frames, presses):
    base = [rng.randrange(*sc.base_range) for _ in range(34)]
    noise = [rng.randrange(8, 60) for _ in range(34)]
    out = []
    for i in range(frames):
        raw = []
        for ch in range(34):
            if sc.quiet:
                raw.append(base[ch])
                continue
            drift = int(300 * ((i + 7 * ch) % 400) / 400)
            raw.append(base[ch] + drift + int(rng.gauss(0, noise[ch])))
        for logical, start, length, amp in presses:
            k = i - start
            if 0 <= k < length:
                ramp = min(1.0, (k + 1) / 2, (length - k) / 2)
                ch = sc.sheet[logical]
                raw[ch] = min(65535, raw[ch] + int(amp * ramp))
        out.append([max(0, min(65535, v)) for v in raw])
    return out


def _model(sc, engine, frames_raw, events):
    """Run the firmware decision from a reset: bits and state after each frame."""
    ops = bytearray(replay.op_config(sc.thresholds, sc.sheet) + replay.OP_RESET)
    for i, raw in enumerate(frames_raw):
        for op in events.get(i, ()):
            ops += op
        ops += replay.op_frame(raw) + replay.OP_DUMP
    out = engine.run(ops)
    step = replay.BITS_SIZE + replay.STATE_SIZE
    bits, states = [], []
    for i in range(len(frames_raw)):
        chunk = out[i * step:(i + 1) * step]
        bits.append(int.from_bytes(chunk[:5], "little"))
        states.append(chunk[5:])
    return bits, states


class _Sender:
    """UsbTx: one trace report in slot 2 of each 5 ms window, a second in
    slot 3 when at least 3 are waiting; STATUS, then checkpoint parts, then
    the ring. Also emits the mode-1 pair at elapsed 0 and 1, and stamps
    game_path: a STATUS becomes due when it differs from the last value a
    FRAME_B or STATUS carried."""

    def __init__(self, sc, rng, records):
        self.sc, self.rng, self.records = sc, rng, records
        self.status, self.ckpt, self.ring = deque(), deque(), deque()
        self.trace_seq = 0
        self.window = None
        self.last_host = 0
        self.mode1_seq = 0
        self.latest = (0, 0)       # (snapshot_seq, touch bits) for mode 1
        self.boot_offset_ns = sc.host_offset_ns
        self.new_boot()

    def new_boot(self):
        self.game_path_changes = []        # (device µs, value), in time order
        self.last_game_path = None         # last value sent in a FRAME_B or STATUS
        self.status_factory = None         # when -> STATUS builder, while leased

    def game_path_at(self, device_us):
        times = [at for at, _ in self.game_path_changes]
        i = bisect_right(times, device_us)
        return self.game_path_changes[i - 1][1] if i else GAME_PATH_DEFAULT

    def _game_path_status(self, when):
        if self.status_factory is None or self.last_game_path is None:
            return
        if self.game_path_at(when) == self.last_game_path:
            return
        if not any(ready <= when for ready, _ in self.status):
            self.queue("status", when, self.status_factory(when))

    def host_ns(self, device_us):
        """Arrival: the drifting device clock, then 20 µs .. 1 ms to the next
        IN poll plus host latency. Mode 1 and the trace share EP 0x86, so
        arrivals keep their submit order."""
        base = self.boot_offset_ns + round(device_us * 1000.0 * (1.0 + self.sc.drift_ppm * 1e-6))
        latency = int(self.rng.uniform(20_000, 1_000_000) + self.rng.expovariate(1 / 100_000))
        host = max(base + latency, self.last_host + 1_000)
        self.last_host = host
        return host

    def fn_at(self, device_us):
        host_ms = (self.boot_offset_ns + device_us * 1000.0 * (1.0 + self.sc.drift_ppm * 1e-6)) / 1e6
        lsof = 0x0800 if self.rng.random() < 0.02 else 0
        return (int(host_ms) & 0x7FF) | 0x2000 | lsof

    def backlog(self, when):
        return sum(1 for queue in (self.status, self.ckpt, self.ring)
                   for ready, _ in queue if ready <= when)

    def queue(self, which, ready_us, build):
        getattr(self, which).append((ready_us, build))

    def _send(self, when):
        for queue in (self.status, self.ckpt, self.ring):
            if queue and queue[0][0] <= when:
                _, build = queue.popleft()
                break
        else:
            return
        report = build(self.trace_seq, when)
        if report[3] in (tio.FRAME_B, tio.STATUS):
            self.last_game_path = self.game_path_at(when)
        self.trace_seq = (self.trace_seq + 1) & 0xFF
        self.records.append((self.host_ns(when), report))

    def run_until(self, device_us):
        if self.window is None:
            self.window = device_us - device_us % SLOT_US
        while self.window + SLOT_US <= device_us:
            w = self.window
            if self.sc.mode1:
                seq, bits = self.latest
                for part in (0, 1):
                    report = tio.encode_mode1(self.mode1_seq, part, [0] * 17, w // 1000, bits, seq)
                    self.records.append((self.host_ns(w + 1000 * part + 50), report))
                self.mode1_seq = (self.mode1_seq + 1) & 0xFF
            slot2 = w + 2000 + self.rng.randrange(0, 40)
            self._game_path_status(slot2)
            if self.backlog(slot2) >= 1:
                self._send(slot2)
            slot3 = w + 3000 + self.rng.randrange(0, 40)
            self._game_path_status(slot3)
            if self.backlog(slot3) >= 3:
                self._send(slot3)
            self.window += SLOT_US


def _identity_fields(sc, boot_id):
    algo = replay._git_ok("hash-object", replay.CORE_PATH) or "0" * 8
    head = replay._git_ok("rev-parse", "--short=8", "HEAD") or "00000000"
    flags = tio.ID_FLAG_ALGO_HASH | tio.ID_FLAG_DIRTY_KNOWN | (tio.ID_FLAG_SIM if sc.sim else 0)
    return dict(git_hash=head[:8], version=(1, 7, 0), id_flags=flags, crc32=0x5EED5EED,
                algo_hash=int(algo[:8], 16), boot_id=boot_id, version_string="synthetic")


def _boot(sc, rng, engine, sender, boot_id, frames, first_boot):
    presses = sc.presses if sc.presses is not None else _auto_presses(sc, rng, frames)
    raw = _raw_frames(sc, rng, frames, presses)
    thresholds = list(sc.thresholds)
    events = {}
    cfg_at = {}
    if first_boot:
        if sc.reset_at is not None and sc.reset_at < frames:
            events.setdefault(sc.reset_at, []).append(replay.OP_RESET)
        if sc.stale_at is not None and sc.stale_at < frames:
            events.setdefault(sc.stale_at, []).append(replay.OP_STALE)
        if sc.config_at is not None and sc.config_at < frames:
            changed = list(thresholds)
            for logical, value in sc.config_change.items():
                changed[logical] = value
            events.setdefault(sc.config_at, []).append(replay.op_config(changed, sc.sheet))
            cfg_at[sc.config_at] = changed
    bits, states = _model(sc, engine, raw, events)
    # CFG_CONST carries what the modelled firmware was built with, so an
    # engine with overrides records a tuned build.
    consts = engine.effective_constants
    const_values = [consts[name] for name in tio.CFG_CONST_NAMES]
    ident = _identity_fields(sc, boot_id)

    t = sc.boot_uptime_us
    rx = []
    snapshot_seq = 0
    reset_epoch = stale_epoch = config_epoch = pub_epoch = 0
    lease_epoch = 0
    leased = False
    sync = 0
    since_ckpt = since_cfg = 0
    lost_pending = False
    resume_pending = False
    counters = {"ring_drop_total": 0, "frames_suppressed_total": 0}
    next_status = None
    recorded = []
    isr = 0
    glitch = None
    irregular = {x for at in (sc.stale_at, sc.reset_at, sc.loss_at) if at is not None
                 for x in (at - 1, at, at + 1)} if first_boot else set()
    sender.new_boot()
    game_path_changes = (sc.game_path_changes or {}) if first_boot else {}
    truth = BootTruth(boot_id=boot_id, bits=bits, states=states, recorded=recorded, raw=raw, rx_us=rx)
    last_record = None          # the previous frame's record, if it was written in this lease
    latest_fs = [0]

    def status_builder(frame_seq, uptime_us):
        fields = dict(uptime_ms=uptime_us // 1000, isr_frame_counter=isr, boot_id=boot_id,
                      last_touch_seq=snapshot_seq, reset_epoch=reset_epoch,
                      stale_epoch=stale_epoch, pub_epoch=pub_epoch, config_epoch=config_epoch,
                      lease_epoch=lease_epoch, ckpt_period=sc.ckpt_period, link_flags=3,
                      **counters)
        return lambda seq, when: tio.encode_report(
            tio.STATUS, seq, frame_seq, when,
            tio.body_status(game_path=sender.game_path_at(when), **fields))

    def frame_b_builder(index, fs, fields):
        def build(seq, when):
            game_path = sender.game_path_at(when)
            truth.game_path[index] = game_path
            return tio.encode_report(tio.FRAME_B, seq, fs, when, tio.body_frame_b(
                send_fn=sender.fn_at(when), game_path=game_path, **fields))
        return build

    def frame_p_builder(index, fs, touch_bits, choice):
        def build(seq, when):
            truth.game_path[index] = sender.game_path_at(when)
            return tio.encode_frame_p(seq, fs, touch_bits, **choice)
        return build

    def publish(reason, frame_seq, when, bits_now):
        nonlocal pub_epoch, snapshot_seq
        pub_epoch += 1
        seq = snapshot_seq
        snapshot_seq += 1
        sender.latest = (seq, bits_now)
        if leased:
            body = tio.body_publish(reason, pub_epoch, seq, bits_now, when, reset_epoch, stale_epoch)
            sender.queue("ring", when, lambda s, w, fs=frame_seq, b=body:
                         tio.encode_report(tio.PUBLISH, s, fs, w, b))

    for i in range(frames):
        fs = i + 1
        if first_boot and i == sc.stale_at:
            # No frame for 500 ms: at 400 ms the stale handler releases what
            # is held (stale_epoch) and publishes the offline state once.
            stale_t = t + 400_000
            sender.run_until(stale_t)
            if bits[i - 1]:
                stale_epoch += 1
            publish(1, fs - 1, stale_t, 0)
            t += 500_000
        t += sc.period_us + rng.randrange(-sc.jitter_us, sc.jitter_us + 1)
        if first_boot and i == sc.reset_at:
            sender.run_until(t - 5000)
            reset_epoch += 1
            publish(2, fs - 1, t - 5000, 0)
        if i == sc.lease_frame:
            leased = True
            lease_epoch += 1
            sync |= LEASE_START
            next_status = t
            sender.status_factory = lambda when: status_builder(latest_fs[0], when)
        sender.run_until(t)
        if i in game_path_changes:
            sender.game_path_changes.append((t, game_path_changes[i]))
        latest_fs[0] = fs
        isr += 1 + (1 if rng.random() < 0.01 else 0)
        rx_us = t
        if (sc.rx_glitch_at is not None and glitch is None and i >= sc.rx_glitch_at
                and t % 1000 < 100 and not {i, i + 1} & irregular and i + 1 < frames):
            rx_us = t - 1000
            glitch = i
        rx.append(t)
        delay = rng.randrange(150, 900)
        pub_t = t + delay
        seq = snapshot_seq
        snapshot_seq += 1 + (1 if rng.random() < 0.3 else 0)      # button publishes interleave
        sender.latest = (seq, bits[i])
        if i in cfg_at:
            thresholds = cfg_at[i]
            if leased:            # the hash is only checked under a lease
                config_epoch += 1
                sync |= CONFIG_CHANGE
        if not leased:
            last_record = None
            continue
        if next_status is not None and pub_t >= next_status:
            sender.queue("status", pub_t, status_builder(fs, pub_t))
            next_status = pub_t + 1_000_000
        flags = (tio.FLAG_SIM if sc.sim else 0) | 1
        emit_frame = True
        if sync:
            reason = sync
            flags |= tio.FLAG_SYNC | tio.FLAG_CFG_PRECEDES | tio.FLAG_CKPT_AFTER
            if reason & LEASE_START:
                flags |= tio.FLAG_LEASE_FIRST
            if lost_pending:
                flags |= tio.FLAG_RECORDS_LOST
                lost_pending = False
            _queue_cfg(sender, pub_t, fs, ident, sc.sheet, thresholds, const_values, config_epoch,
                       lease_epoch, reason)
            _queue_ckpt(sender, pub_t, fs, states[i], reset_epoch, stale_epoch, config_epoch)
            sync, since_ckpt, since_cfg = 0, 0, 0
            resume_pending = False          # the full sync point replaces the resumption
        elif resume_pending:
            # Recording resumes after a loss with a checkpoint of this frame only:
            # no CFG set (the configuration is the recorded one) and no SYNC.
            flags |= tio.FLAG_RECORDS_LOST | tio.FLAG_CKPT_AFTER
            _queue_ckpt(sender, pub_t, fs, states[i], reset_epoch, stale_epoch, config_epoch)
            resume_pending = lost_pending = False
            since_ckpt = 0
            since_cfg += 1
        elif i == sc.loss_at and first_boot:
            counters["ring_drop_total"] += 1
            resume_pending = lost_pending = True
            emit_frame = False
        else:
            since_cfg += 1
            since_ckpt += 1
            if since_cfg >= sc.cfg_period:
                _queue_cfg(sender, pub_t, fs, ident, sc.sheet, thresholds, const_values,
                           config_epoch, lease_epoch, 0)
                flags |= tio.FLAG_CFG_PRECEDES
                since_cfg = 0
            if sc.ckpt_period and since_ckpt >= sc.ckpt_period:
                _queue_ckpt(sender, pub_t, fs, states[i], reset_epoch, stale_epoch, config_epoch)
                flags |= tio.FLAG_CKPT_AFTER
                since_ckpt = 0
        if not emit_frame:
            last_record = None
            continue
        recorded.append(i)
        record = dict(frame_seq=fs, raw=tuple(raw[i]), rx_us=rx_us % tio.U32, touch_bits=bits[i],
                      snapshot_seq=seq % tio.U32, isr_frames=isr & 0xFFFF, reset_epoch=reset_epoch,
                      stale_epoch=stale_epoch, config_epoch=config_epoch, pub_epoch=pub_epoch,
                      lease_epoch=lease_epoch, flags=flags)
        choice = tio.frame_p_for(record, last_record) if sc.frame_p else None
        last_record = truth.records[i] = record
        if choice is not None:
            truth.encodings[i] = tio.P_ENCODINGS[choice["enc"]]
            sender.queue("ring", pub_t, frame_p_builder(i, fs, bits[i], choice))
            continue
        truth.encodings[i] = tio.TWO_REPORT
        body_a = tio.body_frame_a(raw[i])
        b_fields = dict(raw=raw[i], rx_us=rx_us, touch_bits=bits[i], publish_delay_us=delay,
                        reset_epoch=reset_epoch, stale_epoch=stale_epoch,
                        config_epoch=config_epoch, flags=flags, isr_frames=isr,
                        snapshot_seq=seq, lease_epoch=lease_epoch, boot_id=boot_id,
                        pub_epoch=pub_epoch)
        sender.queue("ring", pub_t, lambda s, w, fs=fs, b=body_a:
                     tio.encode_report(tio.FRAME_A, s, fs, w, b))
        sender.queue("ring", pub_t, frame_b_builder(i, fs, b_fields))
    sender.run_until(t + 400_000)
    truth.rx_glitch = glitch
    return truth


def _queue_cfg(sender, ready, fs, ident, sheet, thresholds, consts, config_epoch, lease_epoch, reason):
    bodies = [(tio.CFG_ID, tio.body_cfg_id(**ident)),
              (tio.CFG_SHEET, tio.body_cfg_sheet(sheet, config_epoch, lease_epoch, reason)),
              (tio.CFG_THR_A, tio.body_thr_a(thresholds)),
              (tio.CFG_THR_B, tio.body_thr_b(thresholds, config_epoch)),
              (tio.CFG_CONST, tio.body_cfg_const(consts))]
    for kind, body in bodies:
        sender.queue("ring", ready, lambda s, w, k=kind, b=body: tio.encode_report(k, s, fs, w, b))


def _queue_ckpt(sender, ready, fs, state, reset_epoch, stale_epoch, config_epoch):
    payload = bytearray(state)
    payload[tio.CKPT_EPOCHS:tio.CKPT_EPOCHS + 3] = bytes([reset_epoch & 0xFF, stale_epoch & 0xFF,
                                                         config_epoch & 0xFF])
    for part in range(tio.CKPT_PARTS):
        body = tio.body_ckpt_part(payload, part)
        sender.queue("ckpt", ready, lambda s, w, k=tio.CKPT_BASE + part, b=body:
                     tio.encode_report(k, s, fs, w, b))


def generate(scenario=None, engine=None):
    sc = scenario or Scenario()
    rng = random.Random(sc.seed)
    engine = engine or replay.Engine(replay.working_tree_source(), fma=sc.fma)
    records = []
    sender = _Sender(sc, rng, records)
    boots = [_boot(sc, rng, engine, sender, boot_id=0x1234ABCD, frames=sc.frames, first_boot=True)]
    if sc.second_boot_frames:
        last_host = sender.last_host
        sender.boot_offset_ns = last_host + 1_500_000_000 - int(sc.boot_uptime_us * 1000)
        sender.window, sender.trace_seq = None, 0
        sender.status.clear(), sender.ckpt.clear(), sender.ring.clear()
        sender.new_boot()
        boots.append(_boot(sc, rng, engine, sender, boot_id=0x0BAD0001,
                           frames=sc.second_boot_frames, first_boot=False))
    records.sort(key=lambda r: r[0])
    header = {"created_utc": "2026-09-24T00:00Z", "vid": 0xAFF1, "pid": 0x52A5,
              "serial_hash": None, "board_info": None,
              "notes": [f"synthetic: seed {sc.seed}, drift {sc.drift_ppm} ppm"]}
    return SynthResult(scenario=sc, records=records, boots=boots, header=header)


def write(path, result):
    tio.write_bench_capture(path, result.header, result.records)
