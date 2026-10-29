#!/usr/bin/env python3
"""Inspect the data streams of a finished run.

  python3 inspect_run.py                         # latest run: list streams
  python3 inspect_run.py runs/<folder>           # a specific run
  python3 inspect_run.py --stream wifi.pi_to_rover --head 20
  python3 inspect_run.py --stream pi_to_fc.setpoint --plot n,e,d
  python3 inspect_run.py --stream elrs_to_fc.sticks --plot roll,pitch --t0 60 --t1 80
  python3 inspect_run.py --compare truth.vehicle:n pi_to_fc.setpoint:n fc_to_pi.telemetry:n
  python3 inspect_run.py --video                  # animated replay.gif of the latest run

Plots are saved next to the run as inspect_<...>.png (and shown if a display is available).
"""
from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def latest_run() -> Path:
    runs = sorted((ROOT / "runs").glob("*/streams"), key=lambda p: p.stat().st_mtime)
    if not runs:
        sys.exit("no runs with streams/ found - run run_sim.py first")
    return runs[-1].parent


def load(run: Path, stream: str) -> list[dict]:
    p = run / "streams" / f"{stream}.csv"
    if not p.exists():
        sys.exit(f"{p} not found. Available: {', '.join(x.stem for x in sorted((run / 'streams').glob('*.csv')))}")
    with open(p, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return {"True": 1.0, "False": 0.0}.get(v, float("nan"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", nargs="?", help="run folder (default: latest in runs/)")
    ap.add_argument("--stream", help="stream name, e.g. pi_to_fc.setpoint")
    ap.add_argument("--head", type=int, default=0, help="print the first N rows")
    ap.add_argument("--plot", help="comma-separated columns to plot vs time")
    ap.add_argument("--compare", nargs="+", metavar="STREAM:COL", help="overlay columns from several streams")
    ap.add_argument("--video", action="store_true", help="render replay.gif for this run")
    ap.add_argument("--t0", type=float)
    ap.add_argument("--t1", type=float)
    a = ap.parse_args()
    run = Path(a.run) if a.run else latest_run()
    print(f"run: {run}")

    def window(rows):
        return [r for r in rows if (a.t0 is None or num(r["t"]) >= a.t0) and (a.t1 is None or num(r["t"]) <= a.t1)]

    if a.video:
        import json
        sys.path.insert(0, str(ROOT))
        from analysis.replay import make_gif
        rp = json.loads((run / "replay.json").read_text(encoding="utf-8"))
        print("rendering ...")
        print(f"saved {make_gif(rp, run / 'replay.gif')}")
        return
    if not a.stream and not a.compare:
        summ = run / "streams_summary.csv"
        if summ.exists():
            with open(summ, newline="", encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
            print(f"\n{'stream':<22} {'from':>16} -> {'to':<10} {'msgs':>6} {'Hz':>7} {'max gap s':>9} {'dropped':>7} {'lat ms':>7}")
            for r in rows:
                print(f"{r['stream']:<22} {r['from']:>16} -> {r['to']:<10} {r['messages']:>6} {r['rate_hz']:>7} "
                      f"{r['max_gap_s'] or '':>9} {r['dropped'] or '':>7} {r['latency_ms_median'] or '':>7}")
        for p in sorted((run / "streams").glob("*.csv")):
            with open(p, encoding="utf-8") as f:
                print(f"  {p.stem:<22} columns: {f.readline().strip()}")
        print(f"\nopen {run / 'dashboard.html'} in a browser for figures + the message inspector")
        return

    import matplotlib
    import matplotlib.pyplot as plt
    if a.stream:
        rows = window(load(run, a.stream))
        print(f"{a.stream}: {len(rows)} rows" + (f" in [{a.t0}, {a.t1}]" if a.t0 or a.t1 else ""))
        if a.head:
            cols = list(rows[0].keys()) if rows else []
            print("  ".join(cols))
            for r in rows[:a.head]:
                print("  ".join(str(r[c]) for c in cols))
        if a.plot:
            fields = [c.strip() for c in a.plot.split(",")]
            fig, ax = plt.subplots(figsize=(11, 4))
            t = [num(r["t"]) for r in rows]
            for c in fields:
                ax.plot(t, [num(r.get(c)) for r in rows], ".-", ms=2, lw=0.8, label=c)
            ax.set_xlabel("time [s]"); ax.set_title(f"{run.name}: {a.stream}"); ax.legend(); ax.grid(alpha=0.3)
            out = run / f"inspect_{a.stream}_{'_'.join(fields)}.png"
            fig.tight_layout(); fig.savefig(out, dpi=110); print(f"saved {out}")
            if matplotlib.get_backend().lower() not in ("agg",):
                plt.show()
    if a.compare:
        fig, ax = plt.subplots(figsize=(11, 4))
        for spec in a.compare:
            s, _, c = spec.partition(":")
            rows = window(load(run, s))
            ax.plot([num(r["t"]) for r in rows], [num(r.get(c)) for r in rows], lw=1, label=spec)
        ax.set_xlabel("time [s]"); ax.set_title(run.name); ax.legend(); ax.grid(alpha=0.3)
        out = run / f"inspect_compare_{len(a.compare)}.png"
        fig.tight_layout(); fig.savefig(out, dpi=110); print(f"saved {out}")
        if matplotlib.get_backend().lower() not in ("agg",):
            plt.show()


if __name__ == "__main__":
    main()
