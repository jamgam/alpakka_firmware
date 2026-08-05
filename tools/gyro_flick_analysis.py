#!/usr/bin/env python3
"""Characterize post-flick gyro jitter from a ctrl-local recording.

Reads the CSV exported by tools/ctrl-local ("Export CSV" after recording a
gyro stream session): columns t_us,speed_dps,accel_mult,out_x,out_y. All
samples in one stream packet share the packet timestamp, so per-sample times
are reconstructed here from the packet grouping.

Typical use, per docs/ and the post-flick dampening plan:

    python3 tools/gyro_flick_analysis.py flicks.csv --baseline calm.csv

where flicks.csv is a ~60 s aim-trainer session with deliberate flicks and
calm.csv is a ~30 s slow-tracking baseline (no flicks). Prints jitter stats
and suggested dampening parameters, and writes a self-contained HTML report
(SVG charts, no dependencies) next to the input file.

Stdlib only: no numpy/matplotlib required.
"""

import argparse
import csv
import html
import json
import math
import statistics
import sys
from pathlib import Path

EXPECTED_HEADER = ["t_us", "speed_dps", "accel_mult", "out_x", "out_y"]


# ---------------------------------------------------------------------------
# Parsing and timestamp reconstruction.

class Recording:
    def __init__(self, path, t_ms, speed, out_x, out_y, tick_ms, dropped):
        self.path = path
        self.t_ms = t_ms          # Reconstructed per-sample time, ms.
        self.speed = speed        # Angular speed magnitude, deg/s.
        self.out_x = out_x        # Mouse output per tick (post sens).
        self.out_y = out_y
        self.tick_ms = tick_ms
        self.rate_hz = 1000.0 / tick_ms
        self.dropped = dropped    # Estimated samples lost to packet gaps.

    @property
    def duration_s(self):
        return (self.t_ms[-1] - self.t_ms[0]) / 1000.0


def parse_recording(path):
    with open(path, newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        if [h.strip() for h in header] != EXPECTED_HEADER:
            sys.exit(f"{path}: unexpected header {header}, "
                     f"expected {EXPECTED_HEADER} (ctrl-local CSV export)")
        rows = [(int(r[0]), float(r[1]), float(r[3]), float(r[4]))
                for r in reader if r]
    if len(rows) < 100:
        sys.exit(f"{path}: only {len(rows)} samples, not enough to analyze")

    # Group into packets: consecutive rows sharing t_us (up to 7 per packet).
    packets = []  # (t_us, first_row_index, count)
    for i, row in enumerate(rows):
        if packets and row[0] == packets[-1][0]:
            packets[-1][2] += 1
        else:
            packets.append([row[0], i, 1])
    if len(packets) < 2:
        sys.exit(f"{path}: single packet, cannot reconstruct sample times")

    # Tick interval: packet-to-packet delta divided by the samples the first
    # packet carried. Median is robust against dropped packets.
    per_tick = []
    for (t0, _, n0), (t1, _, _) in zip(packets, packets[1:]):
        if t1 > t0 and n0 > 0:
            per_tick.append((t1 - t0) / n0)
    tick_us = statistics.median(per_tick)

    # Dropped samples: packet gaps much larger than the samples they carried.
    dropped = 0
    for (t0, _, n0), (t1, _, _) in zip(packets, packets[1:]):
        expected = n0 * tick_us
        if (t1 - t0) > expected * 1.8:
            dropped += max(0, round((t1 - t0) / tick_us) - n0)

    t_ms, speed, out_x, out_y = [], [], [], []
    for t_us, first, count in packets:
        for i in range(count):
            row = rows[first + i]
            t_ms.append((t_us + i * tick_us) / 1000.0)
            speed.append(row[1])
            out_x.append(row[2])
            out_y.append(row[3])
    return Recording(path, t_ms, speed, out_x, out_y, tick_us / 1000.0, dropped)


# ---------------------------------------------------------------------------
# Signal helpers.

def moving_average(values, n):
    if n <= 1:
        return list(values)
    out = []
    acc = 0.0
    half = n // 2
    window = []
    for i in range(len(values) + half):
        if i < len(values):
            window.append(values[i])
            acc += values[i]
        if len(window) > n:
            acc -= window.pop(0)
        if i >= half:
            out.append(acc / len(window))
    return out[:len(values)]


def percentile(sorted_values, p):
    if not sorted_values:
        return 0.0
    idx = (len(sorted_values) - 1) * p
    lo = math.floor(idx)
    hi = math.ceil(idx)
    if lo == hi:
        return sorted_values[lo]
    return sorted_values[lo] + (sorted_values[hi] - sorted_values[lo]) * (idx - lo)


def otsu_threshold(values):
    """Split a bimodal distribution (cruise vs flick) on log10 speed."""
    logs = [math.log10(v + 1.0) for v in values]
    lo, hi = min(logs), max(logs)
    if hi - lo < 1e-6:
        return None
    bins = 64
    hist = [0] * bins
    for v in logs:
        hist[min(bins - 1, int((v - lo) / (hi - lo) * bins))] += 1
    total = len(logs)
    sum_all = sum(i * h for i, h in enumerate(hist))
    best, best_var, w0, sum0 = None, -1.0, 0, 0.0
    for i in range(bins):
        w0 += hist[i]
        if w0 == 0:
            continue
        w1 = total - w0
        if w1 == 0:
            break
        sum0 += i * hist[i]
        m0 = sum0 / w0
        m1 = (sum_all - sum0) / w1
        var = w0 * w1 * (m0 - m1) ** 2
        if var > best_var:
            best_var, best = var, i
    if best is None:
        return None
    log_thr = lo + (best + 1) / bins * (hi - lo)
    return 10 ** log_thr - 1.0


def dft_spectrum(signal, rate_hz, f_min=2.0, f_max=30.0, f_step=0.25):
    """Naive windowed DFT power over a small frequency band."""
    n = len(signal)
    if n < 16:
        return [], []
    mean = sum(signal) / n
    hann = [0.5 - 0.5 * math.cos(2 * math.pi * i / (n - 1)) for i in range(n)]
    v = [(s - mean) * w for s, w in zip(signal, hann)]
    freqs, power = [], []
    f = f_min
    while f <= f_max + 1e-9:
        w = 2 * math.pi * f / rate_hz
        c = sum(x * math.cos(w * i) for i, x in enumerate(v))
        s = sum(x * math.sin(w * i) for i, x in enumerate(v))
        freqs.append(f)
        power.append((c * c + s * s) / n)
        f += f_step
    return freqs, power


# ---------------------------------------------------------------------------
# Flick detection and post-flick window metrics.

class Flick:
    def __init__(self):
        self.t_start = 0.0
        self.t_peak = 0.0
        self.peak = 0.0          # deg/s
        self.t_end = None        # Speed fell below exit threshold, ms.
        self.exit_thr = 0.0
        self.settle_ms = None    # From t_end until speed stays in settle band.
        self.jitter_peak = None  # Max speed rebound inside the jitter phase.
        self.reversals = 0       # Output sign flips during the jitter phase.
        self.dominant_hz = None
        self.window = None       # (rel_ms[], speed[]) for the report overlay.
        self.spectrum = None     # (freqs[], power[])


def detect_flicks(rec, smoothed, flick_thr, exit_abs, merge_ms=50.0):
    regions = []
    in_region = False
    for i, v in enumerate(smoothed):
        if v >= flick_thr:
            if not in_region:
                regions.append([i, i])
                in_region = True
            else:
                regions[-1][1] = i
        else:
            in_region = False
    merged = []
    for r in regions:
        if merged and rec.t_ms[r[0]] - rec.t_ms[merged[-1][1]] < merge_ms:
            merged[-1][1] = r[1]
        else:
            merged.append(r)

    flicks = []
    for i0, i1 in merged:
        f = Flick()
        f.t_start = rec.t_ms[i0]
        peak_i = max(range(i0, i1 + 1), key=lambda i: smoothed[i])
        f.t_peak, f.peak = rec.t_ms[peak_i], smoothed[peak_i]
        f.exit_thr = exit_abs if exit_abs else min(120.0, max(30.0, 0.2 * f.peak))
        # Walk forward from the region end to where the motion has braked.
        j = i1
        limit_ms = rec.t_ms[i1] + 600.0
        while j < len(smoothed) and rec.t_ms[j] < limit_ms:
            if smoothed[j] < f.exit_thr:
                f.t_end = rec.t_ms[j]
                f.end_index = j
                break
            j += 1
        if f.t_end is not None:
            flicks.append(f)
    return flicks


def analyze_windows(rec, smoothed, flicks, settle_band, window_ms=400.0,
                    settle_hold_ms=80.0):
    for k, f in enumerate(flicks):
        end_limit = f.t_end + window_ms
        if k + 1 < len(flicks):
            end_limit = min(end_limit, flicks[k + 1].t_start)
        i = f.end_index
        idx = []
        while i < len(smoothed) and rec.t_ms[i] <= end_limit:
            idx.append(i)
            i += 1
        if len(idx) < 8:
            continue

        rel = [rec.t_ms[i] - f.t_end for i in idx]
        spd = [smoothed[i] for i in idx]
        f.window = (rel, spd)

        # Settle: first instant after which speed stays inside the band for
        # settle_hold_ms straight.
        run_start = None
        for r, v in zip(rel, spd):
            if v < settle_band:
                if run_start is None:
                    run_start = r
                if r - run_start >= settle_hold_ms:
                    f.settle_ms = run_start
                    break
            else:
                run_start = None

        jitter_span = f.settle_ms if f.settle_ms is not None else rel[-1]
        jitter = [v for r, v in zip(rel, spd) if r <= jitter_span]
        f.jitter_peak = max(jitter) if jitter else 0.0

        # Dominant axis for signed oscillation analysis.
        ax = sum(abs(rec.out_x[i]) for i in idx)
        ay = sum(abs(rec.out_y[i]) for i in idx)
        signal = [rec.out_x[i] if ax >= ay else rec.out_y[i] for i in idx]

        peak_mag = max(abs(v) for v in signal) or 1.0
        floor = 0.2 * peak_mag
        last_sign = 0
        for r, v in zip(rel, signal):
            if r > jitter_span or abs(v) < floor:
                continue
            sign = 1 if v > 0 else -1
            if last_sign and sign != last_sign:
                f.reversals += 1
            last_sign = sign

        n_fft = min(len(signal), int(300.0 / rec.tick_ms))
        freqs, power = dft_spectrum(signal[:n_fft], rec.rate_hz)
        if power:
            f.spectrum = (freqs, power)
            f.dominant_hz = freqs[max(range(len(power)), key=power.__getitem__)]


# ---------------------------------------------------------------------------
# Recommendations.

def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def recommend(flicks, baseline_stats):
    peaks = sorted(f.peak for f in flicks)
    settles = sorted(f.settle_ms for f in flicks if f.settle_ms is not None)
    jitters = sorted(f.jitter_peak for f in flicks if f.jitter_peak)
    med_peak = percentile(peaks, 0.5)
    med_settle = percentile(settles, 0.5) if settles else None
    p75_settle = percentile(settles, 0.75) if settles else None
    med_jitter = percentile(jitters, 0.5) if jitters else None

    b90 = baseline_stats["p90"] if baseline_stats else None
    b99 = baseline_stats["p99"] if baseline_stats else None

    lower = max(100.0, 2.0 * b99) if b99 else 100.0
    arm = clamp(0.4 * med_peak, lower, 0.6 * med_peak)
    exit_thr = max(40.0, 1.5 * b90 if b90 else 0.0)
    if med_jitter and b90:
        strength = clamp(b90 / med_jitter, 0.25, 0.8)
    else:
        strength = 0.5
    if med_settle is not None:
        hold = clamp(0.5 * med_settle, 4.0, 40.0)
        ramp = clamp(p75_settle - hold, 10.0, 80.0)
    else:
        hold, ramp = 10.0, 20.0

    return {
        "arm_dps": round(arm / 10) * 10,
        "exit_dps": round(exit_thr / 5) * 5,
        "strength": round(strength * 20) / 20,
        "hold_ms": round(hold),
        "ramp_ms": round(ramp),
        "med_peak": med_peak,
        "med_settle": med_settle,
        "p75_settle": p75_settle,
        "med_jitter": med_jitter,
    }


# ---------------------------------------------------------------------------
# HTML report (self-contained, SVG charts, light/dark aware).

LIGHT_TOKENS = """
  --surface: #fcfcfb; --page: #f9f9f7; --ink: #0b0b0b; --ink-2: #52514e;
  --muted: #898781; --grid: #e1e0d9; --axis: #c3c2b7;
  --series-1: #2a78d6; --series-2: #1baf7a;
  --border: rgba(11,11,11,0.10);
"""

DARK_TOKENS = """
  --surface: #1a1a19; --page: #0d0d0d; --ink: #ffffff; --ink-2: #c3c2b7;
  --muted: #898781; --grid: #2c2c2a; --axis: #383835;
  --series-1: #3987e5; --series-2: #199e70;
  --border: rgba(255,255,255,0.10);
"""

CSS = f"""
:root {{ {LIGHT_TOKENS} }}
@media (prefers-color-scheme: dark) {{ :root {{ {DARK_TOKENS} }} }}
:root[data-theme="dark"] {{ {DARK_TOKENS} }}
:root[data-theme="light"] {{ {LIGHT_TOKENS} }}
""" + """
* { box-sizing: border-box; }
body {
  margin: 0; padding: 24px; background: var(--page); color: var(--ink);
  font: 14px/1.5 system-ui, -apple-system, "Segoe UI", sans-serif;
}
main { max-width: 960px; margin: 0 auto; }
h1 { font-size: 20px; margin: 0 0 4px; }
h2 { font-size: 15px; margin: 28px 0 8px; }
.sub { color: var(--ink-2); margin: 0 0 20px; }
.card {
  background: var(--surface); border: 1px solid var(--border);
  border-radius: 8px; padding: 16px; margin: 12px 0; overflow-x: auto;
}
.tiles { display: flex; flex-wrap: wrap; gap: 12px; }
.tile { flex: 1 1 130px; background: var(--surface); border: 1px solid var(--border);
  border-radius: 8px; padding: 12px 16px; }
.tile .v { font-size: 24px; font-weight: 600; }
.tile .l { color: var(--ink-2); font-size: 12px; }
svg { display: block; }
svg text { font: 11px system-ui, sans-serif; fill: var(--muted); }
svg text.dl { fill: var(--ink-2); font-weight: 600; }
.readout { color: var(--ink-2); font-size: 12px; min-height: 18px; }
table { border-collapse: collapse; width: 100%; font-variant-numeric: tabular-nums; }
th, td { text-align: right; padding: 4px 10px; border-bottom: 1px solid var(--grid); }
th { color: var(--ink-2); font-weight: 600; }
td:first-child, th:first-child { text-align: left; }
.legend { display: flex; gap: 16px; font-size: 12px; color: var(--ink-2); margin: 4px 0; }
.legend span::before {
  content: ""; display: inline-block; width: 10px; height: 10px;
  border-radius: 2px; margin-right: 5px; vertical-align: -1px;
  background: var(--series-1);
}
.legend span.s2::before { background: var(--series-2); }
.hist rect:hover { opacity: 0.75; }
.rec { font-variant-numeric: tabular-nums; }
"""

HOVER_JS = """
function attachCrosshair(id, xs, ys, fmt) {
  const svg = document.getElementById(id);
  const readout = document.getElementById(id + "-readout");
  const cursor = svg.querySelector(".cursor");
  const dot = svg.querySelector(".dot");
  const plot = svg.querySelector(".plot");
  const px = JSON.parse(plot.dataset.px);  // [x0, x1, y0, y1] plot box.
  const dx = JSON.parse(plot.dataset.dx);  // [xmin, xmax, ymin, ymax] data.
  svg.addEventListener("mousemove", (e) => {
    const r = svg.getBoundingClientRect();
    const mx = (e.clientX - r.left) * (svg.viewBox.baseVal.width / r.width);
    const t = (mx - px[0]) / (px[1] - px[0]);
    if (t < 0 || t > 1) return;
    const target = dx[0] + t * (dx[1] - dx[0]);
    let lo = 0, hi = xs.length - 1;
    while (hi - lo > 1) { const m = (lo + hi) >> 1; xs[m] < target ? lo = m : hi = m; }
    const i = (target - xs[lo] < xs[hi] - target) ? lo : hi;
    const cx = px[0] + (xs[i] - dx[0]) / (dx[1] - dx[0]) * (px[1] - px[0]);
    const cy = px[3] + (ys[i] - dx[2]) / (dx[3] - dx[2]) * (px[2] - px[3]);
    cursor.setAttribute("x1", cx); cursor.setAttribute("x2", cx);
    cursor.setAttribute("y1", px[2]); cursor.setAttribute("y2", px[3]);
    cursor.setAttribute("visibility", "visible");
    dot.setAttribute("cx", cx); dot.setAttribute("cy", cy);
    dot.setAttribute("visibility", "visible");
    readout.textContent = fmt(xs[i], ys[i]);
  });
  svg.addEventListener("mouseleave", () => {
    cursor.setAttribute("visibility", "hidden");
    dot.setAttribute("visibility", "hidden");
    readout.textContent = "";
  });
}
"""

PLOT_W, PLOT_H = 900, 240
MARGIN_L, MARGIN_R, MARGIN_T, MARGIN_B = 52, 16, 12, 30


def nice_ticks(lo, hi, n=5):
    if hi <= lo:
        hi = lo + 1
    raw = (hi - lo) / n
    mag = 10 ** math.floor(math.log10(raw))
    step = min((s for s in (1, 2, 5, 10) if s * mag >= raw), default=10) * mag
    t = math.ceil(lo / step) * step
    ticks = []
    while t <= hi + 1e-9:
        ticks.append(round(t, 10))
        t += step
    return ticks


class LineChart:
    """Single- or few-series line chart with grid, axes, optional crosshair."""

    def __init__(self, chart_id, x_label, y_label, x_range, y_range,
                 x_tick_labels=True):
        self.id = chart_id
        self.x_label, self.y_label = x_label, y_label
        self.x0, self.x1 = x_range
        self.y0, self.y1 = y_range
        self.x_tick_labels = x_tick_labels
        self.body = []
        self.px = (MARGIN_L, PLOT_W - MARGIN_R, PLOT_H - MARGIN_B, MARGIN_T)

    def sx(self, x):
        return self.px[0] + (x - self.x0) / (self.x1 - self.x0) * (self.px[1] - self.px[0])

    def sy(self, y):
        return self.px[2] + (y - self.y0) / (self.y1 - self.y0) * (self.px[3] - self.px[2])

    def path(self, xs, ys, color, width=2.0, opacity=1.0):
        pts = " ".join(f"{self.sx(x):.1f},{self.sy(y):.1f}" for x, y in zip(xs, ys))
        self.body.append(
            f'<polyline points="{pts}" fill="none" stroke="{color}" '
            f'stroke-width="{width}" stroke-opacity="{opacity}" '
            f'stroke-linejoin="round"/>')

    def vline(self, x, label=None, color="var(--axis)", dash="4 3"):
        sx = self.sx(x)
        self.body.append(
            f'<line x1="{sx:.1f}" y1="{self.px[3]}" x2="{sx:.1f}" '
            f'y2="{self.px[2]}" stroke="{color}" stroke-dasharray="{dash}"/>')
        if label:
            self.body.append(
                f'<text class="dl" x="{sx + 4:.1f}" y="{self.px[3] + 12}">'
                f'{html.escape(label)}</text>')

    def hline(self, y, label=None):
        sy = self.sy(y)
        self.body.append(
            f'<line x1="{self.px[0]}" y1="{sy:.1f}" x2="{self.px[1]}" '
            f'y2="{sy:.1f}" stroke="var(--axis)" stroke-dasharray="4 3"/>')
        if label:
            self.body.append(
                f'<text class="dl" x="{self.px[1] - 4}" y="{sy - 4:.1f}" '
                f'text-anchor="end">{html.escape(label)}</text>')

    def label(self, x, y, text, anchor="start"):
        self.body.append(
            f'<text class="dl" x="{self.sx(x):.1f}" y="{self.sy(y) - 6:.1f}" '
            f'text-anchor="{anchor}">{html.escape(text)}</text>')

    def render(self, hover=None):
        g = []
        for t in nice_ticks(self.y0, self.y1):
            sy = self.sy(t)
            g.append(f'<line x1="{self.px[0]}" y1="{sy:.1f}" x2="{self.px[1]}" '
                     f'y2="{sy:.1f}" stroke="var(--grid)"/>')
            g.append(f'<text x="{self.px[0] - 6}" y="{sy + 4:.1f}" '
                     f'text-anchor="end">{t:g}</text>')
        if self.x_tick_labels:
            for t in nice_ticks(self.x0, self.x1, 6):
                sx = self.sx(t)
                g.append(f'<text x="{sx:.1f}" y="{self.px[2] + 16}" '
                         f'text-anchor="middle">{t:g}</text>')
        g.append(f'<line x1="{self.px[0]}" y1="{self.px[2]}" x2="{self.px[1]}" '
                 f'y2="{self.px[2]}" stroke="var(--axis)"/>')
        g.append(f'<text x="{(self.px[0] + self.px[1]) / 2:.0f}" '
                 f'y="{PLOT_H - 4}" text-anchor="middle">{html.escape(self.x_label)}</text>')
        g.append(f'<text x="12" y="{(self.px[2] + self.px[3]) / 2:.0f}" '
                 f'text-anchor="middle" transform="rotate(-90 12 '
                 f'{(self.px[2] + self.px[3]) / 2:.0f})">{html.escape(self.y_label)}</text>')

        cursor = ('<line class="cursor" visibility="hidden" stroke="var(--axis)"/>'
                  '<circle class="dot" r="3.5" visibility="hidden" '
                  'fill="var(--series-1)" stroke="var(--surface)" stroke-width="2"/>')
        px = json.dumps([self.px[0], self.px[1], self.px[2], self.px[3]])
        dx = json.dumps([self.x0, self.x1, self.y0, self.y1])
        svg = (f'<svg id="{self.id}" viewBox="0 0 {PLOT_W} {PLOT_H}" '
               f'style="width:100%; max-width:{PLOT_W}px">'
               f'<g class="plot" data-px=\'{px}\' data-dx=\'{dx}\'>'
               + "".join(g) + "".join(self.body) + cursor + "</g></svg>")
        out = svg + f'<div class="readout" id="{self.id}-readout"></div>'
        if hover:
            xs, ys, fmt = hover
            out += (f"<script>attachCrosshair({json.dumps(self.id)}, "
                    f"{json.dumps(xs)}, {json.dumps(ys)}, {fmt});</script>")
        return out


def decimate_max(t, v, bins):
    """Per-bin maximum, preserving spikes at report resolution."""
    if len(t) <= bins:
        return list(t), list(v)
    t0, t1 = t[0], t[-1]
    out_t, out_v = [], []
    edge = t0
    step = (t1 - t0) / bins
    best = None
    for ti, vi in zip(t, v):
        if ti >= edge + step and best is not None:
            out_t.append(edge + step / 2)
            out_v.append(best)
            edge += step * max(1, int((ti - edge) / step))
            best = None
        best = vi if best is None else max(best, vi)
    if best is not None:
        out_t.append(edge + step / 2)
        out_v.append(best)
    return out_t, out_v


def round_sig(v, n=3):
    if v == 0:
        return 0.0
    return round(v, max(0, n - 1 - int(math.floor(math.log10(abs(v))))))


def build_report(rec, smoothed, flicks, settle_band, flick_thr, recs,
                 baseline_stats, out_path):
    sections = []

    settles = [f.settle_ms for f in flicks if f.settle_ms is not None]
    freqs_all = [f.dominant_hz for f in flicks if f.dominant_hz]
    tiles = [
        (f"{len(flicks)}", "flicks detected"),
        (f"{recs['med_peak']:.0f}°/s", "median flick peak"),
        (f"{statistics.median(settles):.0f} ms" if settles else "—",
         "median settle time"),
        (f"{recs['med_jitter']:.0f}°/s" if recs['med_jitter'] else "—",
         "median jitter rebound"),
        (f"{statistics.median(freqs_all):.1f} Hz" if freqs_all else "—",
         "dominant tremor freq"),
    ]
    tile_html = "".join(f'<div class="tile"><div class="v">{v}</div>'
                        f'<div class="l">{l}</div></div>' for v, l in tiles)
    sections.append(f'<div class="tiles">{tile_html}</div>')

    # 1. Session timeline (per-bin max so flick spikes survive decimation).
    dt, dv = decimate_max(rec.t_ms, smoothed, 1500)
    dts = [round(x / 1000.0, 3) for x in dt]
    dvr = [round_sig(x) for x in dv]
    y_max = max(dv) * 1.08
    c = LineChart("timeline", "session time (s)", "speed (°/s)",
                  (dts[0], dts[-1]), (0, y_max))
    c.hline(flick_thr, f"flick threshold {flick_thr:.0f}°/s")
    c.path(dts, dv, "var(--series-1)", 1.5)
    for f in flicks:
        sx = c.sx(f.t_end / 1000.0)
        c.body.append(f'<line x1="{sx:.1f}" y1="{c.px[2]}" x2="{sx:.1f}" '
                      f'y2="{c.px[2] - 8}" stroke="var(--series-2)" stroke-width="2"/>')
    sections.append(
        '<h2>Session timeline</h2><div class="card">'
        '<div class="legend"><span>speed (per-bin max)</span>'
        '<span class="s2">flick-end markers</span></div>'
        + c.render(hover=(dts, dvr,
                          '(x, y) => x.toFixed(2) + " s — " + y.toFixed(0) + " °/s"'))
        + "</div>")

    # 2. Post-flick overlay, aligned at flick end.
    windows = [f.window for f in flicks if f.window]
    if windows:
        w_max = max(max(spd) for _, spd in windows) * 1.08
        x_max = max(rel[-1] for rel, _ in windows)
        c = LineChart("overlay", "time since flick end (ms)", "speed (°/s)",
                      (0, x_max), (0, w_max))
        c.hline(settle_band, f"settle band {settle_band:.0f}°/s")
        for rel, spd in windows:
            c.path(rel, spd, "var(--series-1)", 1.0, opacity=0.18)
        # Median trace across windows on a common ms grid.
        grid = [i * 4.0 for i in range(int(x_max / 4) + 1)]
        med = []
        for g in grid:
            vals = []
            for rel, spd in windows:
                if rel[0] <= g <= rel[-1]:
                    k = min(range(len(rel)), key=lambda i: abs(rel[i] - g))
                    vals.append(spd[k])
            med.append(statistics.median(vals) if vals else 0.0)
        c.path(grid, med, "var(--series-1)", 2.5)
        peak_i = max(range(len(med)), key=med.__getitem__)
        c.label(grid[peak_i], med[peak_i], "median")
        grid_r = [round(g, 1) for g in grid]
        med_r = [round_sig(m) for m in med]
        sections.append(
            '<h2>Post-flick jitter, all flicks aligned at flick end</h2>'
            '<div class="card">'
            + c.render(hover=(grid_r, med_r,
                              '(x, y) => x.toFixed(0) + " ms — median " + y.toFixed(1) + " °/s"'))
            + "</div>")

    # 3. Speed distribution (log bins), with baseline overlay if present.
    def log_hist(values):
        edges = [10 ** (i / 8) for i in range(-8, 25)]  # ~0.1 to ~1000 dps.
        counts = [0] * (len(edges) - 1)
        for v in values:
            for b in range(len(counts)):
                if edges[b] <= v < edges[b + 1]:
                    counts[b] += 1
                    break
        total = len(values) or 1
        return edges, [c / total * 100 for c in counts]

    edges, pct = log_hist(rec.speed)
    base_pct = None
    if baseline_stats:
        _, base_pct = log_hist(baseline_stats["speed"])
    y_max = max(pct + (base_pct or [0])) * 1.15
    c = LineChart("hist", "speed (°/s, log bins)", "% of samples",
                  (math.log10(edges[0]), math.log10(edges[-1])), (0, y_max),
                  x_tick_labels=False)
    for b in range(len(pct)):
        x0 = c.sx(math.log10(edges[b])) + 1
        x1 = c.sx(math.log10(edges[b + 1])) - 1
        y = c.sy(pct[b])
        if pct[b] > 0:
            c.body.append(
                f'<rect x="{x0:.1f}" y="{y:.1f}" width="{x1 - x0:.1f}" '
                f'height="{c.px[2] - y:.1f}" rx="2" fill="var(--series-1)">'
                f'<title>{edges[b]:.1f}–{edges[b + 1]:.1f}°/s: {pct[b]:.1f}%</title></rect>')
    if base_pct:
        xs = [math.log10((edges[b] * edges[b + 1]) ** 0.5) for b in range(len(base_pct))]
        c.path(xs, base_pct, "var(--series-2)", 2.0)
    for thr, name in ((recs["exit_dps"], "exit"), (recs["arm_dps"], "arm")):
        c.vline(math.log10(max(thr, 0.1)), f"{name} {thr:g}")
    # Log-axis tick labels (default linear labels are suppressed).
    for v in (0.1, 1, 10, 100, 1000):
        c.body.append(f'<text x="{c.sx(math.log10(v)):.1f}" y="{c.px[2] + 16}" '
                      f'text-anchor="middle">{v:g}</text>')
    legend = '<div class="legend"><span>flick session</span>'
    if base_pct:
        legend += '<span class="s2">baseline (calm tracking)</span>'
    legend += "</div>"
    sections.append('<h2>Speed distribution</h2><div class="card">'
                    + legend + c.render() + "</div>")

    # 4. Average post-flick spectrum.
    spectra = [f.spectrum for f in flicks if f.spectrum]
    if spectra:
        freqs = spectra[0][0]
        avg = [statistics.mean(s[1][i] for s in spectra if i < len(s[1]))
               for i in range(len(freqs))]
        peak = max(avg) or 1.0
        norm = [v / peak for v in avg]
        c = LineChart("spectrum", "frequency (Hz)", "normalized power",
                      (freqs[0], freqs[-1]), (0, 1.1))
        c.path(freqs, [round(v, 4) for v in norm], "var(--series-1)", 2.0)
        pk = max(range(len(norm)), key=norm.__getitem__)
        c.label(freqs[pk], norm[pk], f"{freqs[pk]:.1f} Hz")
        sections.append(
            '<h2>Average post-flick spectrum (dominant output axis)</h2>'
            '<div class="card">'
            + c.render(hover=(freqs, [round(v, 3) for v in norm],
                              '(x, y) => x.toFixed(2) + " Hz — " + y.toFixed(2)'))
            + "</div>")

    # 5. Per-flick table.
    rows = []
    for i, f in enumerate(flicks):
        settle = f"{f.settle_ms:.0f}" if f.settle_ms is not None else "&gt;window"
        jitter = f"{f.jitter_peak:.0f}" if f.jitter_peak is not None else "—"
        hz = f"{f.dominant_hz:.1f}" if f.dominant_hz else "—"
        rows.append(
            f"<tr><td>{i + 1}</td><td>{f.t_end / 1000:.2f}</td>"
            f"<td>{f.peak:.0f}</td><td>{settle}</td>"
            f"<td>{jitter}</td><td>{f.reversals}</td><td>{hz}</td></tr>")
    sections.append(
        '<h2>Per-flick detail</h2><div class="card"><table>'
        '<tr><th>#</th><th>at (s)</th><th>peak °/s</th><th>settle ms</th>'
        '<th>jitter peak °/s</th><th>reversals</th><th>tremor Hz</th></tr>'
        + "".join(rows) + "</table></div>")

    # 6. Recommendations.
    rec_rows = [
        ("Flick arm threshold", f"{recs['arm_dps']} °/s",
         "speed above this arms the dampener (flick in progress)"),
        ("Exit / trigger threshold", f"{recs['exit_dps']} °/s",
         "armed + speed falling below this = flick landing, dampen starts"),
        ("Dampen strength", f"{recs['strength']:.2f}×",
         "sensitivity multiplier at the start of the window"),
        ("Hold", f"{recs['hold_ms']} ms", "full dampening"),
        ("Ramp back", f"{recs['ramp_ms']} ms", "linear return to 1.0×"),
    ]
    sections.append(
        '<h2>Suggested starting parameters</h2><div class="card rec"><table>'
        '<tr><th>parameter</th><th>value</th><th>meaning</th></tr>'
        + "".join(f"<tr><td>{n}</td><td>{v}</td><td>{d}</td></tr>"
                  for n, v, d in rec_rows)
        + "</table></div>")

    meta = (f"{Path(rec.path).name} — {len(rec.t_ms)} samples, "
            f"{rec.duration_s:.1f} s at {rec.rate_hz:.0f} Hz"
            + (f", ~{rec.dropped} dropped" if rec.dropped else ", no drops"))
    doc = ("<!doctype html><meta charset='utf-8'>"
           "<title>Gyro flick analysis</title>"
           f"<style>{CSS}</style><script>{HOVER_JS}</script>"
           f"<main><h1>Gyro flick analysis</h1><p class='sub'>{html.escape(meta)}</p>"
           + "".join(sections) + "</main>")
    Path(out_path).write_text(doc)


# ---------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("csv", help="flick-session CSV from ctrl-local Export CSV")
    ap.add_argument("--baseline", help="calm-tracking CSV (no flicks) to bound "
                                       "micro-adjustment speeds")
    ap.add_argument("--flick-threshold", type=float,
                    help="deg/s; default: auto (Otsu split of the speed distribution)")
    ap.add_argument("--exit-threshold", type=float,
                    help="deg/s; default: 20%% of each flick's peak, clamped 30-120")
    ap.add_argument("--smooth-ms", type=float, default=5.0,
                    help="speed smoothing window (default 5 ms)")
    ap.add_argument("--window-ms", type=float, default=400.0,
                    help="post-flick analysis window (default 400 ms)")
    ap.add_argument("--report", help="output HTML path (default: <csv>.report.html)")
    args = ap.parse_args()

    rec = parse_recording(args.csv)
    drop_pct = rec.dropped / (len(rec.t_ms) + rec.dropped) * 100
    print(f"{args.csv}: {len(rec.t_ms)} samples, {rec.duration_s:.1f} s "
          f"at {rec.rate_hz:.0f} Hz (tick {rec.tick_ms:.2f} ms), "
          f"~{rec.dropped} dropped ({drop_pct:.2f}%)")
    if drop_pct > 0.5:
        print("WARNING: significant sample loss; treat timing results with care")

    baseline_stats = None
    if args.baseline:
        base = parse_recording(args.baseline)
        s = sorted(base.speed)
        baseline_stats = {
            "speed": base.speed,
            "p50": percentile(s, 0.50), "p75": percentile(s, 0.75),
            "p90": percentile(s, 0.90), "p99": percentile(s, 0.99),
        }
        print(f"{args.baseline}: baseline speed p50={baseline_stats['p50']:.1f} "
              f"p75={baseline_stats['p75']:.1f} p90={baseline_stats['p90']:.1f} "
              f"p99={baseline_stats['p99']:.1f} °/s over {base.duration_s:.1f} s")
        if baseline_stats["p99"] > 150:
            print("WARNING: baseline p99 > 150 °/s — does it contain flicks?")

    n = max(1, round(args.smooth_ms / rec.tick_ms)) | 1
    smoothed = moving_average(rec.speed, n)

    flick_thr = args.flick_threshold
    if flick_thr is None:
        flick_thr = otsu_threshold(smoothed)
        flick_thr = max(80.0, flick_thr if flick_thr else 0.0)
        print(f"auto flick threshold: {flick_thr:.0f} °/s "
              f"(override with --flick-threshold)")

    flicks = detect_flicks(rec, smoothed, flick_thr, args.exit_threshold)
    if len(flicks) < 3:
        sys.exit(f"only {len(flicks)} flicks detected above {flick_thr:.0f} °/s — "
                 f"try --flick-threshold, or record with more deliberate flicks")

    settle_band = max(15.0, baseline_stats["p90"]) if baseline_stats else 15.0
    analyze_windows(rec, smoothed, flicks, settle_band,
                    window_ms=args.window_ms)

    settles = [f.settle_ms for f in flicks if f.settle_ms is not None]
    unsettled = sum(1 for f in flicks if f.settle_ms is None)
    freqs = [f.dominant_hz for f in flicks if f.dominant_hz]
    print(f"\n{len(flicks)} flicks; peaks median "
          f"{statistics.median(f.peak for f in flicks):.0f} °/s")
    if settles:
        print(f"settle time (to <{settle_band:.0f} °/s): median "
              f"{statistics.median(settles):.0f} ms, "
              f"p75 {percentile(sorted(settles), 0.75):.0f} ms, "
              f"max {max(settles):.0f} ms"
              + (f" ({unsettled} never settled in window)" if unsettled else ""))
    jp = [f.jitter_peak for f in flicks if f.jitter_peak]
    if jp:
        print(f"jitter rebound peak: median {statistics.median(jp):.0f} °/s")
    if freqs:
        print(f"dominant tremor frequency: median {statistics.median(freqs):.1f} Hz")
    print(f"direction reversals per landing: median "
          f"{statistics.median(f.reversals for f in flicks):.0f}")

    recs = recommend(flicks, baseline_stats)
    print("\nsuggested starting parameters (tune by feel from here):")
    print(f"  arm threshold   {recs['arm_dps']} °/s")
    print(f"  exit threshold  {recs['exit_dps']} °/s")
    print(f"  strength        {recs['strength']:.2f}x")
    print(f"  hold            {recs['hold_ms']} ms")
    print(f"  ramp            {recs['ramp_ms']} ms")

    out = args.report or str(Path(args.csv).with_suffix(".report.html"))
    build_report(rec, smoothed, flicks, settle_band, flick_thr, recs,
                 baseline_stats, out)
    print(f"\nreport: {out}")


if __name__ == "__main__":
    main()
