#!/usr/bin/env python3
"""
offline_analysis.py  -  Milestone 4: count reps in recorded CSV files
=====================================================================

Runs a recording from recorder.py through exactly the same code the live
app uses (processing.py), one sample at a time:

    quaternion -> angle from neutral (tare) -> 5 Hz low-pass -> RepCounter

The tare (neutral gravity direction) is read from the "# tare ..." line
the app writes at the top of each CSV, so the angle is the same one the
user saw live. Time comes from the sensor's own clock (device_ms), which
is exact (10 ms steps at 100 Hz).

Examples (type in Terminal, inside the rehab_monitor folder)
-----------------------------------------------------------
One file, a table of every rep:
    python3 offline_analysis.py recordings/curl_normal.csv

Several files + a validation summary (expected 10 reps each):
    python3 offline_analysis.py recordings/*.csv --expected 10

Also save a plot of one set (angle over time, reps marked):
    python3 offline_analysis.py recordings/curl_normal.csv --plot curl_normal_reps.png

Only use the first 10 reps of each set (an extra rep done by mistake is ignored):
    python3 offline_analysis.py recordings/*.csv --max-reps 10

Options: --sensor B, --cutoff 3, --upper/--lower/--partial/--rushed to try
other thresholds without editing processing.py.
"""

from __future__ import annotations

import argparse
import csv
import os
import sys
from typing import Dict, List, Tuple

import processing as P
from processing import Rep, RepCounter, SensorProcessor


# ------------------------------------------------------------ loading --
def read_recording(path: str, sensor: str) -> Tuple[Dict[str, str], List[dict]]:
    """Return (header info, rows of one sensor) from a recorder.py CSV."""
    header: Dict[str, str] = {}
    rows: List[dict] = []
    with open(path, newline="") as f:
        lines = []
        for line in f:
            if line.startswith("#"):
                text = line[1:].strip()
                if "=" in text:                   # e.g. "tare A gravity direction = ..."
                    key, value = text.split("=", 1)
                    header[key.strip()] = value.strip()
            else:
                lines.append(line)
    for r in csv.DictReader(lines):
        if r["sensor"] == sensor:
            rows.append(r)
    if not rows:
        sys.exit(f"{path}: no rows for sensor {sensor}")
    return header, rows


def angle_series(path: str, sensor: str, cutoff: float):
    """Times [s], raw angle and filtered angle [deg] for one sensor."""
    header, rows = read_recording(path, sensor)
    proc = SensorProcessor(fs=100.0, cutoff_hz=cutoff)

    tare_key = f"tare {sensor} gravity direction"
    if tare_key in header:                        # same neutral as the live app
        proc.tare.reference = tuple(float(v) for v in header[tare_key].split())
    else:                                         # older file: first sample = neutral
        print(f"  note: {os.path.basename(path)} has no tare line, using first sample")
        proc.request_tare()

    t0 = int(rows[0]["device_ms"])
    t, raw, filt = [], [], []
    for r in rows:
        f = lambda *k: tuple(float(r[c]) for c in k)
        out = proc.process(int(r["device_ms"]),
                           f("ax_m_s2", "ay_m_s2", "az_m_s2"),
                           f("gx_dps", "gy_dps", "gz_dps"),
                           f("qw", "qx", "qy", "qz"))
        t.append((int(r["device_ms"]) - t0) / 1000.0)
        raw.append(out.angle_raw)
        filt.append(out.angle)

    # Sample-rate check: the device clock should step 10 ms at 100 Hz
    steps = [b - a for a, b in zip(t, t[1:])]
    gaps = sum(1 for s in steps if s > 0.015)
    rate = (len(t) - 1) / (t[-1] - t[0])
    print(f"  {os.path.basename(path)} [{sensor}]: {len(t)} samples, "
          f"{t[-1]:.1f} s, {rate:.1f} Hz, {gaps} gaps")
    return t, raw, filt


def count_reps(t, angle, args) -> List[Rep]:
    counter = RepCounter(upper=args.upper, lower=args.lower,
                         min_gap_s=args.min_gap, partial_peak=args.partial,
                         rushed_dps=args.rushed)
    for ti, a in zip(t, angle):                   # sample by sample, like live
        counter.update(ti, a)
    return counter.reps


# ------------------------------------------------------------ reports --
def flags(rep: Rep) -> str:
    out = [name for name, on in (("PARTIAL", rep.partial), ("RUSHED", rep.rushed)) if on]
    return ", ".join(out) or "ok"


def print_reps(name: str, reps: List[Rep]) -> None:
    print(f"\n{name}: {len(reps)} reps")
    print(" rep  start s  top deg  ROM deg  up s  down s  total s  speed deg/s  flags")
    for r in reps:
        print(f" {r.number:3d}  {r.t_start:7.2f}  {r.peak_deg:7.1f}  {r.rom_deg:7.1f}"
              f"  {r.up_s:4.2f}  {r.down_s:6.2f}  {r.duration_s:7.2f}"
              f"  {r.speed_dps:11.0f}  {flags(r)}")
    if reps:
        mean = lambda xs: sum(xs) / len(xs)
        print(f" mean ROM {mean([r.rom_deg for r in reps]):.1f} deg, "
              f"mean rep time {mean([r.duration_s for r in reps]):.2f} s, "
              f"mean speed {mean([r.speed_dps for r in reps]):.0f} deg/s")
        # Fatigue hint: compare ROM of the first and last third of the set
        k = max(1, len(reps) // 3)
        first, last = mean([r.rom_deg for r in reps[:k]]), mean([r.rom_deg for r in reps[-k:]])
        print(f" ROM first {k} reps {first:.1f} deg -> last {k} reps {last:.1f} deg "
              f"({last - first:+.1f})")


def print_summary(results, expected: int) -> None:
    print("\nValidation summary")
    print(f" {'file':<22} {'expected':>8} {'detected':>8} {'partial':>8} {'rushed':>7}")
    for name, reps in results:
        print(f" {name:<22} {expected:>8} {len(reps):>8} "
              f"{sum(r.partial for r in reps):>8} {sum(r.rushed for r in reps):>7}")


def plot_set(path: str, t, raw, filt, reps: List[Rep], args, out_png: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    blue, grey, ink, ink2 = "#257de0", "#9c9c9c", "#191919", "#666666"
    fig, ax = plt.subplots(figsize=(10, 4.2), dpi=200)

    # Light band for each detected rep (start -> finish)
    for r in reps:
        ax.axvspan(r.t_start, r.t_end, color=blue, alpha=0.08, lw=0)
    ax.plot(t, raw, color=grey, lw=0.8, alpha=0.7, label="raw angle")
    ax.plot(t, filt, color=blue, lw=2, label=f"filtered angle ({args.cutoff:g} Hz low-pass)")
    # Thresholds (hysteresis)
    for y, txt in ((args.upper, "start rep"), (args.lower, "finish rep")):
        ax.axhline(y, color=ink2, lw=0.8, ls="--")
        ax.text(t[-1], y + 1, f"{txt} ({y:g}°)", ha="right", va="bottom",
                fontsize=8, color=ink2, zorder=6,
                bbox=dict(facecolor="white", edgecolor="none", pad=1, alpha=0.9))
    # Peak markers, numbered; partial/rushed reps get a hollow marker + tag
    for r in reps:
        bad = r.partial or r.rushed
        ax.plot(r.t_peak, r.peak_deg, "o", ms=7, mfc="white" if bad else blue,
                mec=blue, mew=2, zorder=5)
        tag = str(r.number) + ("\npartial" if r.partial else "") + ("\nrushed" if r.rushed else "")
        ax.annotate(tag, (r.t_peak, r.peak_deg), xytext=(0, 7),
                    textcoords="offset points", ha="center", va="bottom",
                    fontsize=8, color=ink)

    title = os.path.splitext(os.path.basename(path))[0]
    ax.set_title(f"{title}: {len(reps)} reps detected (sensor {args.sensor})",
                 loc="left", fontsize=11, color=ink)
    ax.set_xlabel("time [s]", color=ink2)
    ax.set_ylabel("elbow angle from neutral [°]", color=ink2)
    ax.set_ylim(min(-5, min(filt) - 5), max(filt) + 22)
    ax.set_xlim(t[0], t[-1])
    ax.grid(axis="y", color="#e5e5e5", lw=0.8)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color("#cccccc")
    ax.tick_params(colors=ink2, labelsize=8)
    ax.legend(loc="upper left", fontsize=8, frameon=False, ncol=2,
              bbox_to_anchor=(0, 1.0))
    fig.tight_layout()
    fig.savefig(out_png)
    print(f"\nplot saved: {out_png}")


# --------------------------------------------------------------- main --
def main() -> None:
    ap = argparse.ArgumentParser(description="Count reps in recorded CSV files")
    ap.add_argument("files", nargs="+", help="CSV files from the app's recordings folder")
    ap.add_argument("--sensor", default="A", help="sensor to use: A or B (default A)")
    ap.add_argument("--cutoff", type=float, default=5.0, help="low-pass cutoff in Hz (default 5)")
    ap.add_argument("--upper", type=float, default=P.REP_UPPER_DEG)
    ap.add_argument("--lower", type=float, default=P.REP_LOWER_DEG)
    ap.add_argument("--min-gap", type=float, default=P.MIN_REP_GAP_S)
    ap.add_argument("--partial", type=float, default=P.PARTIAL_PEAK_DEG)
    ap.add_argument("--rushed", type=float, default=P.RUSHED_DPS)
    ap.add_argument("--expected", type=int, default=10, help="reps per set (default 10)")
    ap.add_argument("--plot", help="save a PNG of the FIRST file, e.g. reps.png")
    ap.add_argument("--max-reps", type=int, default=None,
                    help="keep only the first N reps of each set (e.g. 10 if an "
                         "extra rep was done by mistake); the rest are listed as ignored")
    args = ap.parse_args()

    print(f"thresholds: start > {args.upper:g}°, finish < {args.lower:g}°, "
          f"partial if top < {args.partial:g}°, rushed if speed > {args.rushed:g}°/s")
    results = []
    for i, path in enumerate(args.files):
        t, raw, filt = angle_series(path, args.sensor, args.cutoff)
        reps = count_reps(t, filt, args)
        if args.max_reps is not None and len(reps) > args.max_reps:
            extra = reps[args.max_reps:]
            print(f"  {len(reps)} reps detected; keeping the first {args.max_reps}, "
                  f"ignoring rep(s) {', '.join(str(r.number) for r in extra)}")
            reps = reps[:args.max_reps]
        name = os.path.splitext(os.path.basename(path))[0]
        print_reps(name, reps)
        results.append((name, reps))
        if i == 0 and args.plot:
            plot_set(path, t, raw, filt, reps, args, args.plot)
    if len(results) > 1:
        print_summary(results, args.expected)


if __name__ == "__main__":
    main()
