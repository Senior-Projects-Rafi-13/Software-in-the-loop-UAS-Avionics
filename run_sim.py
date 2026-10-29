#!/usr/bin/env python3
"""Run UAS avionics SIL scenarios.

Standard runs use the REAL PX4 flight software (v1.15.4, what the Pixhawk 6C runs):
a fresh PX4 SITL is started for every run and stopped afterwards. PX4 runs in
real time, so a mission takes ~3-5 min. On Windows the run is handed to WSL
(Ubuntu) automatically - one-time setup: scripts\\setup_windows.ps1.

Examples
  # standard: pick the scenario and the Pi program from lists, fly them on real PX4
  python3 run_sim.py

  # one scenario on real PX4
  python3 run_sim.py --scenario nominal

  # real PX4 with Gazebo physics instead of PX4's built-in SIH physics
  python3 run_sim.py --scenario nominal --backend px4_gz

  # run your own Raspberry Pi code (a file in components/onboard_computer/programs/)
  python3 run_sim.py --program template_square --scenario nominal
  python3 run_sim.py --list-programs

  # list the scenarios / run every scenario
  python3 run_sim.py --list
  python3 run_sim.py --all                       (~1 h: every scenario on real PX4)

  # Monte Carlo: random marker placements / sensor-noise draws (~4 min per run)
  python3 run_sim.py --scenario gps_large_error --runs 10

  # also save an animated replay.gif (every run always gets replay.html)
  python3 run_sim.py --scenario override_search --video

  # override any config key
  python3 run_sim.py --scenario nominal --set gps.sigma_h_m=0.5 --set companion.flight_alt_m=1.2
"""
from __future__ import annotations

import argparse
import asyncio
import logging
import os
import shutil
import subprocess
import sys
import textwrap
import time

import numpy as np

from core.clock import enable_fine_timers
from core.config import ROOT, load_config
from core.runner import default_out_dir, dump_json, run


def run_one(cfg, out_dir, quiet=False):
    return asyncio.run(run(cfg, out_dir, quiet=quiet))


def monte_carlo(args, base_overrides):
    cfg0 = load_config(args.scenario, base_overrides)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    out = ROOT / cfg0["sim"]["log_dir"] / f"{stamp}_MC_{cfg0['scenario']['name']}_{args.runs}runs"
    out.mkdir(parents=True, exist_ok=True)
    errs, flight_min, results = [], [], []
    seed0 = int(cfg0["sim"].get("seed", 1))
    for i in range(args.runs):
        cfg = load_config(args.scenario, base_overrides + [f"sim.seed={seed0 + i}"])
        res = run_one(cfg, out / f"run_{i:03d}" if args.keep_runs else None, quiet=True)
        results.append(res)
        rep = res.get("report")
        if rep:
            mt = np.array(res["marker_truth"])
            errs.append(float(np.hypot(rep["n"] - mt[0], rep["e"] - mt[1])))
        ft = next((c["value"] for c in res["checks"] if c["id"] == "UAS-2"), None)
        if ft:
            flight_min.append(float(str(ft).split()[0]))
        fails = [c["id"] for c in res["checks"] if c["status"] == "FAIL"]
        print(f"run {i + 1:3d}/{args.runs}: {res['mission_result']:<18} "
              f"err={errs[-1] if rep else float('nan'):.3f} m  fails={fails}")
    lim = cfg0["requirements"]["marker_accuracy_m"]
    e = np.array(errs)
    summary = {
        "scenario": cfg0["scenario"]["name"], "runs": args.runs,
        "gps_sigma_m": [cfg0["gps"]["sigma_h_m"], cfg0["gps"]["sigma_v_m"]],
        "found_and_reported": len(errs),
        "marker_err_m": {"mean": float(e.mean()) if len(e) else None,
                         "p95": float(np.percentile(e, 95)) if len(e) else None,
                         "max": float(e.max()) if len(e) else None,
                         "pass_rate_30cm": float(np.mean(e <= lim)) if len(e) else 0.0},
        "flight_time_min": {"mean": float(np.mean(flight_min)) if flight_min else None,
                            "max": float(np.max(flight_min)) if flight_min else None},
        "check_fail_counts": {},
    }
    for r in results:
        for c in r["checks"]:
            if c["status"] == "FAIL":
                summary["check_fail_counts"][c["id"]] = summary["check_fail_counts"].get(c["id"], 0) + 1
    dump_json(summary, out / "mc_summary.json")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(7, 4))
        ax.hist(e, bins=np.linspace(0, max(0.6, float(e.max()) if len(e) else 0.6), 30), color="#4682B4")
        ax.axvline(lim, color="#C0282D", ls="--", label="30 cm requirement")
        ax.set_xlabel("marker position error [m]"); ax.set_ylabel("runs"); ax.legend()
        ax.set_title(f"{summary['scenario']}: {args.runs} runs, GPS 1-sigma {summary['gps_sigma_m'][0]} m")
        fig.tight_layout(); fig.savefig(out / "mc_marker_error.png", dpi=110)
    except Exception as exc:
        print("plot failed:", exc)
    print("\n=== Monte Carlo summary ===")
    print(f"found+reported: {summary['found_and_reported']}/{args.runs}")
    me = summary["marker_err_m"]
    if me["mean"] is not None:
        print(f"marker error: mean {me['mean']:.3f} m, p95 {me['p95']:.3f} m, max {me['max']:.3f} m, "
              f"within 30 cm {100 * me['pass_rate_30cm']:.0f}%")
    if flight_min:
        print(f"flight time : mean {summary['flight_time_min']['mean']:.1f} min, max {summary['flight_time_min']['max']:.1f} min")
    print("check failures:", summary["check_fail_counts"] or "none")
    print("outputs:", out)
    return summary


STANDARD = "nominal"


def list_scenarios() -> list[tuple[str, str]]:
    """(name, one-line description) for every scenario, standard one first."""
    import yaml
    out = []
    for p in sorted((ROOT / "scenarios").glob("*.yaml")):
        try:
            desc = " ".join(str((yaml.safe_load(p.read_text(encoding="utf-8")) or {}).get("description", "")).split())
        except Exception:
            desc = ""
        out.append((p.stem, desc.split(". ")[0].rstrip(".")))
    out.sort(key=lambda x: (x[0] != STANDARD, x[0]))
    return out


def choose_scenario() -> list[str] | None:
    """Ask which scenario to run. Returns a list of names, or None to quit."""
    items = list_scenarios()
    print("\nAvailable scenarios:")
    for i, (name, desc) in enumerate(items, 1):
        tag = "  (standard)" if name == STANDARD else ""
        print(f"  {i:2d}) {name}{tag}")
        for line in textwrap.wrap(desc, 76)[:2]:
            print(f"        {line}")
    print("   A) run all scenarios")
    print("   Q) quit")
    names = [n for n, _ in items]
    while True:
        try:
            ans = input(f"\nWhich scenario? [Enter = {STANDARD}]: ").strip()
        except EOFError:
            return [STANDARD]
        if ans == "":
            return [STANDARD]
        if ans.lower() in ("q", "quit", "exit"):
            return None
        if ans.lower() in ("a", "all"):
            return names
        if ans.isdigit() and 1 <= int(ans) <= len(items):
            return [names[int(ans) - 1]]
        if ans in names:
            return [ans]
        print(f"  '{ans}' is not on the list - type a number 1-{len(items)}, a name, A or Q.")


STANDARD_PROGRAM = "marker_search"


def choose_program() -> str | None:
    """Ask which Raspberry Pi program to run. Returns its name, or None to quit."""
    from components.onboard_computer.companion import list_programs
    items = sorted(list_programs(), key=lambda x: (x[0] != STANDARD_PROGRAM, x[0]))
    if len(items) <= 1:
        return items[0][0] if items else STANDARD_PROGRAM
    print("\nRaspberry Pi programs (components/onboard_computer/programs/):")
    for i, (name, doc) in enumerate(items, 1):
        print(f"  {i:2d}) {name}{'  (standard)' if name == STANDARD_PROGRAM else ''}")
        for line in textwrap.wrap(doc, 76)[:2]:
            print(f"        {line}")
    names = [n for n, _ in items]
    while True:
        try:
            ans = input(f"\nWhich Pi program? [Enter = {STANDARD_PROGRAM}]: ").strip()
        except EOFError:
            return STANDARD_PROGRAM
        if ans == "":
            return STANDARD_PROGRAM
        if ans.lower() in ("q", "quit", "exit"):
            return None
        if ans.isdigit() and 1 <= int(ans) <= len(items):
            return names[int(ans) - 1]
        if ans in names or ans.endswith(".py"):
            return ans
        print(f"  '{ans}' is not on the list - type a number 1-{len(items)}, a name or Q.")


def run_in_wsl(args, chosen, cfg) -> int:
    """Windows: PX4 SITL only runs on Linux, so hand this run to WSL (Ubuntu).
    The SIL folder is shared, so the results land in the same runs/ folder."""
    wsl = shutil.which("wsl.exe") or shutil.which("wsl")
    if not wsl:
        print("\nThe standard runs use the real PX4 flight software, which needs WSL (Ubuntu) on Windows.\n"
              "  One-time setup (PowerShell):  powershell -ExecutionPolicy Bypass -File scripts\\setup_windows.ps1")
        return 2
    fwd = ["--all"] if (args.all or len(chosen) > 1) else ["--scenario", chosen[0]]
    if args.program:
        prog = args.program
        if prog.endswith(".py") and os.path.isabs(prog):
            r = subprocess.run([wsl, "wslpath", "-a", prog], capture_output=True, text=True)
            prog = r.stdout.strip() or prog
        fwd += ["--program", prog]
    for kv in args.set:
        fwd += ["--set", kv]
    if args.backend:
        fwd += ["--backend", args.backend]
    if args.runs > 1:
        fwd += ["--runs", str(args.runs)]
    if args.keep_runs:
        fwd.append("--keep-runs")
    if args.video:
        fwd.append("--video")
    if args.verbose:
        fwd.append("-v")
    distro = str(cfg["sim"].get("wsl_distro") or "")
    setup_msg = ("  One-time setup - in PowerShell, in this SIL folder:\n"
                 "    powershell -ExecutionPolicy Bypass -File scripts\\setup_windows.ps1\n"
                 "  (run it again after Ubuntu asks you to create a user; then it builds PX4, 20-40 min)")
    try:   # wsl -l -q prints UTF-16 on Windows
        r = subprocess.run([wsl, "-l", "-q"], capture_output=True, timeout=30)
        installed = [] if r.returncode != 0 else [
            d.strip() for d in r.stdout.decode("utf-16-le", errors="ignore").replace("\x00", "").splitlines()
            if d.strip()]
    except Exception:
        installed = None
    if installed is not None and (not installed or (distro and distro not in installed)):
        print(f"\nReal PX4 needs Ubuntu in WSL, and {'no Linux distribution' if not installed else distro} "
              f"is installed yet.\n{setup_msg}")
        return 2
    cmd = [wsl] + (["-d", distro] if distro else []) + ["--cd", str(ROOT), "--exec", "python3", "run_sim.py"] + fwd
    print(f"Real PX4 runs in WSL{' (' + distro + ')' if distro else ''}: python3 run_sim.py {' '.join(fwd)}")
    try:
        return subprocess.call(cmd)
    except KeyboardInterrupt:
        return 130


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", help="name in scenarios/ or a path to a YAML file "
                                       "(leave out to pick from a list)")
    ap.add_argument("--list", action="store_true", help="list the available scenarios and exit")
    ap.add_argument("--program", help="Raspberry Pi program: a name in components/onboard_computer/programs/ "
                                      "or a path to a .py file (leave out to pick from a list)")
    ap.add_argument("--list-programs", action="store_true", help="list the Raspberry Pi programs and exit")
    ap.add_argument("--all", action="store_true", help="run every scenario in scenarios/")
    ap.add_argument("--backend", choices=["px4_sih", "px4_gz"], help="PX4 physics: px4_sih (standard) or px4_gz (Gazebo)")
    ap.add_argument("--runs", type=int, default=1, help="Monte Carlo runs (~4 min each on real PX4)")
    ap.add_argument("--keep-runs", action="store_true", help="keep per-run outputs in Monte Carlo mode")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="override a config key")
    ap.add_argument("--video", action="store_true", help="also render an animated replay.gif (adds ~30-60 s per run)")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()
    enable_fine_timers()

    if args.list_programs:
        from components.onboard_computer.companion import list_programs
        for name, doc in list_programs():
            print(f"{name}{'  (standard)' if name == STANDARD_PROGRAM else ''}")
            for line in textwrap.wrap(doc, 76):
                print(f"    {line}")
        return 0
    if args.list:
        for name, desc in list_scenarios():
            print(f"{name}{'  (standard)' if name == STANDARD else ''}")
            for line in textwrap.wrap(desc, 76):
                print(f"    {line}")
        return 0
    chosen = None
    if args.all:
        chosen = [n for n, _ in list_scenarios()]
    elif args.scenario:
        chosen = [args.scenario]
    elif sys.stdin.isatty():
        chosen = choose_scenario()
        if chosen is None:
            print("nothing run")
            return 0
        if not args.program:
            args.program = choose_program()
            if args.program is None:
                print("nothing run")
                return 0
    else:
        chosen = [STANDARD]
        print(f"no --scenario given and no keyboard to ask - running the standard scenario '{STANDARD}'")

    logging.basicConfig(level=logging.DEBUG if args.verbose else (logging.WARNING if args.runs > 1 else logging.INFO),
                        format="%(levelname)-7s %(name)-12s %(message)s")
    overrides = list(args.set)
    if args.backend:
        overrides.append(f"sim.backend={args.backend}")
    if args.video:
        overrides.append("sim.video=true")
    if args.program:
        overrides.append(f"companion.program={args.program}")

    cfg0 = load_config(chosen[0], overrides)
    if os.name == "nt":                 # PX4 runs on Linux: hand the run to WSL
        return run_in_wsl(args, chosen, cfg0)

    if args.runs > 1:
        for name in chosen:
            args.scenario = name
            monte_carlo(args, overrides)
        return 0

    overall = []
    for name in chosen:
        cfg = load_config(name, overrides)
        print(f"\n=============== {name}  (Pi program: {cfg['companion']['program']}) ===============")
        try:
            res = run_one(cfg, default_out_dir(cfg))
        except (RuntimeError, TimeoutError) as exc:
            print(f"\nERROR: {exc}")
            return 2
        n_fail = sum(c["status"] == "FAIL" for c in res["checks"])
        overall.append((name, n_fail, res["mission_result"]))
    if len(overall) > 1:
        print("\n=============== SUMMARY ===============")
        for name, n_fail, r in overall:
            print(f"  {'PASS' if n_fail == 0 else 'FAIL':4}  {name:<24} {r}")
    return 0 if all(n == 0 for _, n, _ in overall) else 1


if __name__ == "__main__":
    sys.exit(main())
