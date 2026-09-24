"""Device-to-host clock alignment.

The device clock (TIM2 on HSI16, no crystal) drifts against the host, so the
map needs a slope as well as an offset. Every report but FRAME_P carries
send_us (device µs, stamped right before the IN submit; FRAME_P has no stamp
and is left out) and arrives at host time h, and
h = a + b*s + e with e >= 0 (transfer and host latency only ever add). The
fit is the lower envelope minimising the total residual, which is exactly the
edge of the lower convex hull of (s, h) that spans mean(s) (the objective is
n*(mean_h - a - b*mean_s)). Integer hull arithmetic keeps it exact.

If the envelope bends by more than 0.3 ms across 30 s windows (thermal HSI
drift), the fit is redone piecewise per 30 s window. Two independent checks:
a 0.5 %-quantile line through binned residuals, and the USB frame number
(send_fn) sampled at submit, which runs on the host controller's clock.

The device clock can also step. Its µs are the HAL ms tick * 1000 + TIM2, and
a CPU stall longer than a millisecond loses the ticks of the stall: on the
bench board every settings flash write (0x06 threshold, 0x08 sheet) set the
device clock back by about 20 ms while its rate stayed the same. A single line
then misplaces everything by up to that much, so the fit is split where the
envelope jumps by more than STEP_US (find_steps) and each piece gets its own
line.
"""
from __future__ import annotations

from dataclasses import dataclass, field

WINDOW_US = 30_000_000
CURVATURE_LIMIT_US = 300.0
NS_PER_US = 1000.0
# A jump of the envelope larger than this between neighbouring bins is a
# device clock step. Normal drift moves it by well under 1 ms per second, and
# the host's 1 ms USB frames quantise it by 1 ms.
STEP_US = 5000.0
STEP_BIN_US = 500_000
STEP_MAX_DRIFT = 0.002          # 2000 ppm, above anything HSI16 does


def quantile(values, q):
    if not values:
        return float("nan")
    ordered = sorted(values)
    pos = q * (len(ordered) - 1)
    lo = int(pos)
    hi = min(lo + 1, len(ordered) - 1)
    return ordered[lo] + (ordered[hi] - ordered[lo]) * (pos - lo)


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def lower_hull(points):
    """Andrew's monotone chain, lower part; points are integer (x, y)."""
    best = {}
    for x, y in points:
        if x not in best or y < best[x]:
            best[x] = y
    hull = []
    for p in sorted(best.items()):
        while len(hull) >= 2 and _cross(hull[-2], hull[-1], p) <= 0:
            hull.pop()
        hull.append(p)
    return hull


def envelope_line(points):
    """(a, b) of the lower-envelope line, for integer (s, h) points, or None."""
    hull = lower_hull(points)
    if len(hull) < 2:
        return None
    mean_s = sum(p[0] for p in points) / len(points)
    for (x0, y0), (x1, y1) in zip(hull, hull[1:]):
        if x0 <= mean_s <= x1:
            b = (y1 - y0) / (x1 - x0)
            return y0 - b * x0, b
    (x0, y0), (x1, y1) = hull[0], hull[1]
    b = (y1 - y0) / (x1 - x0)
    return y0 - b * x0, b


@dataclass
class ClockFit:
    n: int
    s0: int                          # device µs anchor
    h0: int                          # host ns anchor
    a: float                         # ns, relative to anchors
    b: float                         # host ns per device µs
    method: str = "hull"
    pieces: list = field(default_factory=list)   # (s_lo, s_hi, a, b), relative
    residual_us: dict = field(default_factory=dict)
    curvature_us: float = 0.0
    quantile_slope_ppm: float | None = None
    sof: dict | None = None
    steps: list = field(default_factory=list)    # (s_rel where it applies, host-device jump µs)

    @property
    def drift_ppm(self):
        return (self.b / NS_PER_US - 1.0) * 1e6

    def _line(self, s_rel):
        if self.pieces:
            for lo, hi, a, b in self.pieces:
                if s_rel < hi:
                    return a, b
            return self.pieces[-1][2], self.pieces[-1][3]
        return self.a, self.b

    def to_host_ns(self, s_us):
        s_rel = s_us - self.s0
        a, b = self._line(s_rel)
        return self.h0 + a + b * s_rel

    def to_device_us(self, h_ns):
        h_rel = h_ns - self.h0
        if self.pieces:
            for lo, hi, a, b in self.pieces:
                if (h_rel - a) / b < hi:
                    return self.s0 + (h_rel - a) / b
            a, b = self.pieces[-1][2], self.pieces[-1][3]
            return self.s0 + (h_rel - a) / b
        return self.s0 + (h_rel - self.a) / self.b

    def summary(self):
        out = {"n": self.n, "method": self.method, "drift_ppm": round(self.drift_ppm, 2),
               "residual_us": {k: round(v, 1) for k, v in self.residual_us.items()},
               "curvature_us": round(self.curvature_us, 1)}
        if self.quantile_slope_ppm is not None:
            out["quantile_slope_diff_ppm"] = round(self.quantile_slope_ppm, 2)
        if self.steps:
            out["steps"] = [{"device_s": round(at / 1e6, 3), "jump_us": round(jump)}
                            for at, jump in self.steps]
        if self.sof:
            out["sof"] = self.sof
        return out


def fit(samples, fn_samples=()):
    """samples: [(device µs unwrapped, host ns)]. fn_samples: [(device µs,
    send_fn)] from FRAME_B. Returns ClockFit or None (fewer than 2 distinct
    device times)."""
    samples = [(int(s), int(h)) for s, h in samples]
    if len({s for s, _ in samples}) < 2:
        return None
    s0 = min(s for s, _ in samples)
    h0 = min(h for _, h in samples)
    rel = [(s - s0, h - h0) for s, h in samples]
    line = envelope_line(rel)
    a, b = line
    result = ClockFit(n=len(rel), s0=s0, h0=h0, a=a, b=b)
    steps = find_steps(rel)
    if steps:
        return _fit_steps(result, rel, steps, fn_samples)
    residuals = [h - (a + b * s) for s, h in rel]
    windows = {}
    for (s, _), r in zip(rel, residuals):
        windows.setdefault(s // WINDOW_US, []).append(r)
    if len(windows) >= 3:
        floors = [quantile(v, 0.01) for v in windows.values() if len(v) >= 20]
        if floors:
            result.curvature_us = (max(floors) - min(floors)) / NS_PER_US
    if result.curvature_us > CURVATURE_LIMIT_US:
        result.method = "piecewise"
        by_window = {}
        for p in rel:
            by_window.setdefault(p[0] // WINDOW_US, []).append(p)
        for key in sorted(by_window):
            pts = by_window[key]
            piece = envelope_line(pts) if len({x for x, _ in pts}) >= 2 else None
            pa, pb = piece if piece else (a, b)
            result.pieces.append(((key) * WINDOW_US, (key + 1) * WINDOW_US, pa, pb))
        residuals = [h - (lambda ab: ab[0] + ab[1] * s)(result._line(s)) for s, h in rel]
    ordered = sorted(residuals)
    result.residual_us = {"p1": quantile(ordered, 0.01) / NS_PER_US,
                          "p50": quantile(ordered, 0.5) / NS_PER_US,
                          "p99": quantile(ordered, 0.99) / NS_PER_US,
                          "max": ordered[-1] / NS_PER_US}
    result.quantile_slope_ppm = _quantile_slope_check(rel, residuals, b)
    if fn_samples:
        result.sof = sof_check(fn_samples, b)
    return result


def find_steps(rel):
    """[(s_rel, jump_us)] where the device clock stepped against the host.

    Per STEP_BIN_US bin the floor of host µs - device µs is taken; a change
    between neighbouring bins beyond STEP_US plus what the worst drift allows
    over their distance is a step. The split goes after the last sample of the
    two bins still at the old level (a lost-tick step raises the floor, so no
    later sample can sit below the midpoint; a late read before the step
    cannot move the split)."""
    floors = {}
    for s, h in rel:
        k = s // STEP_BIN_US
        v = h / NS_PER_US - s
        if k not in floors or v < floors[k]:
            floors[k] = v
    keys = sorted(floors)
    steps = []
    for k0, k1 in zip(keys, keys[1:]):
        jump = floors[k1] - floors[k0]
        if abs(jump) <= STEP_US + STEP_MAX_DRIFT * (k1 - k0) * STEP_BIN_US:
            continue
        mid = floors[k0] + jump / 2.0
        lo, hi = k0 * STEP_BIN_US, (k1 + 1) * STEP_BIN_US
        window = sorted((s, h / NS_PER_US - s) for s, h in rel if lo <= s < hi)
        if jump > 0:
            old = [i for i, (_, v) in enumerate(window) if v < mid]
            at = window[old[-1] + 1][0] if old and old[-1] + 1 < len(window) else k1 * STEP_BIN_US
        else:
            at = next((s for s, v in window if v < mid), k1 * STEP_BIN_US)
        steps.append((at, jump))
    return steps


def _fit_steps(result, rel, steps, fn_samples):
    """One envelope line per piece between clock steps."""
    bounds = [0] + [at for at, _ in steps] + [float("inf")]
    for lo, hi in zip(bounds, bounds[1:]):
        pts = [p for p in rel if lo <= p[0] < hi]
        if not pts:
            continue
        piece = envelope_line(pts) if len({x for x, _ in pts}) >= 2 else None
        if piece is None:
            pb = result.b
            pa = min(h - pb * s for s, h in pts)
        else:
            pa, pb = piece
        result.pieces.append((lo, hi, pa, pb))
    result.method = "steps"
    result.steps = steps
    residuals = [h - (lambda ab: ab[0] + ab[1] * s)(result._line(s)) for s, h in rel]
    ordered = sorted(residuals)
    result.residual_us = {"p1": quantile(ordered, 0.01) / NS_PER_US,
                          "p50": quantile(ordered, 0.5) / NS_PER_US,
                          "p99": quantile(ordered, 0.99) / NS_PER_US,
                          "max": ordered[-1] / NS_PER_US}
    # The global slope spans the steps; the longest piece's slope is the drift.
    longest = max(result.pieces, key=lambda p: min(p[1], max(s for s, _ in rel)) - p[0])
    result.b = longest[3]
    result.quantile_slope_ppm = _quantile_slope_check(rel, residuals, result.b)
    if fn_samples:
        result.sof = sof_check(fn_samples, result.b, [result.s0 + at for at, _ in steps])
    return result


def _quantile_slope_check(rel, residuals, b, bins=20, q=0.005):
    """Slope of the 0.5 % residual quantile across the span, in ppm of b: near
    0 when the envelope line is not dragged by a few early outliers."""
    if len(rel) < bins * 10:
        return None
    order = sorted(range(len(rel)), key=lambda i: rel[i][0])
    size = len(order) // bins
    xs, ys = [], []
    for k in range(bins):
        chunk = order[k * size:(k + 1) * size]
        xs.append(sum(rel[i][0] for i in chunk) / len(chunk))
        ys.append(quantile([residuals[i] for i in chunk], q))
    mx, my = sum(xs) / bins, sum(ys) / bins
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx == 0:
        return None
    slope = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    return slope / b * 1e6


def sof_check(fn_samples, b, splits=()):
    """USB frame numbers (1 ms, 11 bits) against device µs. Only samples with
    LCK set and no missed SOF (LSOF == 0) count. The slope in device µs per
    USB ms must agree with 1e6 / b, the device µs per host ms of the fit.
    splits: absolute device µs where the device clock stepped; the slope is
    then pooled from within the pieces, since a step moves the device µs but
    not the USB frame count."""
    good = [(int(s), fn & 0x7FF) for s, fn in fn_samples if fn & 0x2000 and not fn & 0x1800]
    if len(good) < 10:
        return {"samples": len(good), "status": "too few LCK=1, LSOF=0 samples"}
    good.sort()
    unwrapped = [good[0][1]]
    for (s_prev, _), (s, fn) in zip(good, good[1:]):
        predicted = unwrapped[-1] + (s - s_prev) / 1000.0
        k = round((predicted - fn) / 2048.0)
        unwrapped.append(fn + 2048 * k)
    pieces = {}
    for (s, _), x in zip(good, unwrapped):
        pieces.setdefault(sum(1 for at in splits if s >= at), []).append((x, s))
    sxy = sxx = 0.0
    for pts in pieces.values():
        mx = sum(x for x, _ in pts) / len(pts)
        my = sum(y for _, y in pts) / len(pts)
        sxx += sum((x - mx) ** 2 for x, _ in pts)
        sxy += sum((x - mx) * (y - my) for x, y in pts)
    if sxx == 0:
        return {"samples": len(good), "status": "no span"}
    slope = sxy / sxx     # device µs per USB ms
    expected = 1e6 / b
    return {"samples": len(good), "device_us_per_usb_ms": round(slope, 4),
            "diff_ppm": round((slope / expected - 1.0) * 1e6, 1)}


def correct_rx_glitches(frames, us_base=None):
    """rx_us of consecutive frames -> (corrected dict frame_seq -> rx_us, count).

    HAL_TIM_IRQHandler clears the update flag before HAL_IncTick, so a UART
    ISR landing in between reads the new counter with the old millisecond:
    a stamp exactly 1000 µs early whose counter part is near 0. It shows as an
    isolated -1000/+1000 pair in the frame intervals and is undone here.

    The counter part is (rx + us_base) % 1000 only with the segment's us_base
    (BootSegment.us_base, from STATUS uptime): after the first 2^32 µs wrap
    (71.6 min of uptime) rx % 1000 is not the counter. Without us_base the
    isolated interval pair alone decides."""
    seqs = sorted(frames)
    rx = {fs: frames[fs] for fs in seqs}
    intervals = [rx[b] - rx[a] for a, b in zip(seqs, seqs[1:]) if b == a + 1]
    if len(intervals) < 5:
        return rx, 0
    typical = quantile(intervals, 0.5)
    fixed = 0
    for i in range(1, len(seqs) - 1):
        prev, cur, nxt = seqs[i - 1], seqs[i], seqs[i + 1]
        if prev + 1 != cur or cur + 1 != nxt:
            continue
        d1, d2 = rx[cur] - rx[prev], rx[nxt] - rx[cur]
        counter_low = us_base is None or (rx[cur] + us_base) % 1000 < 100
        if counter_low and abs(d1 - typical + 1000) < 300 and abs(d2 - typical - 1000) < 300:
            rx[cur] += 1000
            fixed += 1
    return rx, fixed


def segment_samples(seg):
    """(send_us, host_ns) of every report of a boot segment that carries
    send_us, and the FRAME_B send_fn samples. FRAME_P has neither (compact
    contract 1.2): it is left out."""
    samples = [(s, r.host_ns) for s, r in zip(seg.send_us, seg.reports) if s is not None]
    fns = [(f.send_us, f.b["send_fn"]) for f in seg.frames.values()
           if f.send_us is not None and f.b["send_fn"] is not None]
    return samples, fns


def fit_segment(seg):
    samples, fns = segment_samples(seg)
    return fit(samples, fns)
