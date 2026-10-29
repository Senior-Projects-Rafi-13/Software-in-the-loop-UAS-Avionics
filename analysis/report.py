"""Requirement checks, plots and run summary."""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

from core.interfaces import SWITCH_TO_MODE


PASS, FAIL, INFO, NA = "PASS", "FAIL", "INFO", "N/A"


def _chk(cid, req, value, limit, ok, note=""):
    status = INFO if ok is None else (PASS if ok else FAIL)
    return {"id": cid, "requirement": req, "value": value, "limit": limit, "status": status, "note": note}


def _mode_change_after(rows, t0, targets, start_window=0.0):
    """Time from t0 to the first telemetry sample in which PX4 reports one of ``targets``."""
    for r in rows:
        if r["t"] >= t0 + start_window and r["mode"] in targets:
            return r["t"] - t0, r["mode"]
    return None, None


def evaluate(cfg: dict, res: dict, rows: list[dict]) -> list[dict]:
    rq = cfg["requirements"]
    expect = cfg["scenario"].get("expect", {}) or {}
    checks = []
    if not rows:
        return [_chk("RUN", "simulation produced telemetry", "none", "-", False)]
    t = np.array([r["t"] for r in rows])
    pos = np.array([[r["n"], r["e"], r["d"]] for r in rows])
    vel = np.array([[r["vn"], r["ve"]] for r in rows])
    airborne = np.array([r["in_air"] for r in rows])

    # UAS-4 altitude / speed
    max_alt = float(np.max(-pos[:, 2]))
    checks.append(_chk("UAS-4a", "Altitude <= 2 m AGL", round(max_alt, 3), rq["max_alt_agl_m"],
                       max_alt <= rq["max_alt_agl_m"]))
    # Speed is judged on a 1 s moving average while airborne: the instantaneous
    # value is an EKF estimate whose noise (+-0.1-0.2 m/s in PX4 SIH) is not
    # vehicle motion. The instantaneous peak is reported in the note.
    spd = np.linalg.norm(vel, axis=1)
    dt_log = float(np.median(np.diff(t))) if len(t) > 2 else 0.02
    k = max(1, int(round(1.0 / max(dt_log, 1e-3))))
    spd_avg = np.convolve(spd, np.ones(k) / k, mode="same")
    air_spd = spd_avg[airborne] if airborne.any() else spd_avg
    max_spd = float(np.max(air_spd)) if len(air_spd) else 0.0
    peak = float(np.max(spd[airborne])) if airborne.any() else 0.0
    checks.append(_chk("UAS-4b", "Horizontal speed <= 0.5 m/s (1 s average, airborne)", round(max_spd, 3),
                       rq["max_speed_m_s"], max_spd <= rq["max_speed_m_s"],
                       f"instantaneous peak {peak:.2f} m/s"))

    # stay inside the 30 x 30 m field
    o = cfg["site"]["field_origin_ned"]
    sz = cfg["site"]["field_size_m"]
    inside = np.all((pos[:, 0] >= o[0]) & (pos[:, 0] <= o[0] + sz[0]) & (pos[:, 1] >= o[1]) & (pos[:, 1] <= o[1] + sz[1]))
    checks.append(_chk("SITE", "Stays inside the 30 x 30 m test field", bool(inside), "inside", bool(inside)))

    # UAS-3.3 marker accuracy
    truth = np.array(res["marker_truth"])
    rep = res.get("report")
    need_marker = expect.get("marker_reported", True)
    if rep:
        err = float(np.hypot(rep["n"] - truth[0], rep["e"] - truth[1]))
        checks.append(_chk("UAS-3.3", "Marker located within 30 cm", round(err, 3),
                           rq["marker_accuracy_m"], err <= rq["marker_accuracy_m"],
                           f"{rep.get('samples', '?')} fixes averaged, spread {rep.get('spread_m', float('nan')):.3f} m"))
    else:
        checks.append(_chk("UAS-3.3", "Marker located within 30 cm", "no report", rq["marker_accuracy_m"],
                           False if need_marker else None))

    # UAS-3.4 relay to rover
    if rep or need_marker:
        acked = res.get("report_acked_t")
        lat = (acked - res["report_sent_t"]) if acked and res.get("report_sent_t") else None
        ok = (acked is not None) if need_marker else None
        checks.append(_chk("UAS-3.4", "Marker coordinates relayed to rover (ACKed over Wi-Fi)",
                           "no ACK" if acked is None else f"ACK after {lat:.2f} s", "ACK", ok,
                           f"rover got {len(res['rover_reports'])} report(s), {res['rover_telemetry_msgs']} telemetry msgs"))

    # UAS-3.5 return to start / landed safely
    final = pos[-1]
    final_armed = rows[-1]["armed"]
    dist_home = float(np.hypot(final[0], final[1]))
    landed = (not final_armed) and (not rows[-1]["in_air"]) and bool(airborne.any())
    want_home = expect.get("returns_home", True)
    checks.append(_chk("UAS-3.5", "Returns and lands within 1 m of the start", round(dist_home, 3),
                       rq["return_tolerance_m"],
                       (landed and dist_home <= rq["return_tolerance_m"]) if want_home else None))
    checks.append(_chk("SAFE", "Ends landed and disarmed", landed, True, landed))

    # total time of flight (UAS-2: endurance >= 15 min)
    if airborne.any():
        flight_s = float(t[airborne].max() - t[airborne].min())
        checks.append(_chk("UAS-2", "Total time of flight (must fit the 15 min endurance)",
                           f"{flight_s / 60:.1f} min ({flight_s:.0f} s)",
                           f"{rq['min_endurance_min']} min", flight_s / 60 <= rq["min_endurance_min"]))

    # UAS-5 manual override
    for a in res.get("pilot_actions", []):
        if a["action"] == "stick_override":
            dt, mode = _mode_change_after(rows, a["t"], ("POSCTL",))
            ok = dt is not None and dt <= rq["override_response_s"]
            checks.append(_chk("UAS-5", f"Stick override takes control (t={a['t']:.1f} s)",
                               "no takeover" if dt is None else f"{dt * 1000:.0f} ms -> {mode}",
                               f"<= {rq['override_response_s'] * 1000:.0f} ms", ok,
                               "includes ELRS latency + FC reaction + telemetry delay"))
        elif a["action"] == "mode_switch":
            target = (SWITCH_TO_MODE[a["mode"]],)
            dt, mode = _mode_change_after(rows, a["t"], target)
            checks.append(_chk("UAS-5", f"Pilot mode switch -> {a['mode']} (t={a['t']:.1f} s)",
                               "not executed" if dt is None else f"{dt * 1000:.0f} ms", "executed", dt is not None))
        elif a["action"] == "link_loss":
            # PX4 v1.15: after COM_RC_LOSS_T the failsafe first HOLDS for COM_FAIL_ACT_T,
            # then runs NAV_RCL_ACT (Return). Check both stages against the parameters.
            loss_t = _px4_param(cfg, "COM_RC_LOSS_T", 0.5)
            act_t = _px4_param(cfg, "COM_FAIL_ACT_T", 5.0)
            dt0, mode0 = _mode_change_after(rows, a["t"], ("HOLD", "RETURN_TO_LAUNCH", "LAND", "POSCTL"))
            lim0 = loss_t + 1.0
            checks.append(_chk("FS-RC", "ELRS loss -> FC reacts (leaves the Pi's control)",
                               "no reaction" if dt0 is None else f"{dt0:.2f} s -> {mode0}",
                               f"<= {lim0:.1f} s", dt0 is not None and dt0 <= lim0,
                               f"COM_RC_LOSS_T {loss_t:g} s"))
            dt, mode = _mode_change_after(rows, a["t"], ("RETURN_TO_LAUNCH", "LAND"))
            limit = loss_t + act_t + 1.0
            checks.append(_chk("FS-RC", "ELRS loss -> Return failsafe (NAV_RCL_ACT)",
                               "no failsafe" if dt is None else f"{dt:.2f} s -> {mode}",
                               f"<= {limit:.1f} s", dt is not None and dt <= limit,
                               f"PX4 holds {act_t:g} s first (COM_FAIL_ACT_T)" if act_t else ""))
    if res.get("override_detected"):
        checks.append(_chk("UAS-5b", "Pi stops commanding once the FC leaves OFFBOARD",
                           f"at t={res['override_detected'][0]:.2f} s (FC mode {res['override_detected'][1]})",
                           "yes", True))
    for e in res.get("events_fired", []):
        if e["action"] == "companion_crash":
            dt, mode = _mode_change_after(rows, e["t"], ("POSCTL", "HOLD", "LAND", "RETURN_TO_LAUNCH"))
            checks.append(_chk("FS-OBC", "Pi 5 crash -> FC holds position by itself (COM_OF_LOSS_T)",
                               "stayed in OFFBOARD" if dt is None else f"{dt:.2f} s -> {mode}",
                               "<= 2.0 s", dt is not None and dt <= 2.0))
        if e["action"] == "gps_failure":
            dt, mode = _mode_change_after(rows, e["t"], ("LAND", "ALTCTL", "HOLD", "POSCTL", "RETURN_TO_LAUNCH"))
            checks.append(_chk("FS-GPS", "GPS loss -> FC failsafe", "none" if dt is None else f"{dt:.2f} s -> {mode}",
                               "failsafe", dt is not None))
        if e["action"] == "wifi_outage":
            checks.append(_chk("COMMS", f"Wi-Fi outage {e.get('duration', 0)} s handled", "see UAS-3.4",
                               "-", None))
    w = res.get("wifi", {})
    if w:
        checks.append(_chk("COMMS", "Wi-Fi messages delivered / blocked",
                           f"{w['delivered']} / {w['blocked']}", "-", None,
                           f"{w['bytes_delivered']} bytes delivered" +
                           (f"; blocked by: {', '.join(w['blocked_reasons'])}" if w["blocked_reasons"] else "")))
    if res.get("param_failures"):
        checks.append(_chk("PX4", "All PX4 parameters accepted", res["param_failures"], "none", False))

    # scenario-level expectations
    exp_result = expect.get("mission_result")
    if exp_result:
        allowed = exp_result if isinstance(exp_result, list) else [exp_result]
        checks.append(_chk("SCN", "Mission outcome as expected", res["mission_result"], allowed,
                           res["mission_result"] in allowed))
    for mode in expect.get("modes_seen", []):
        seen = any(r["mode"] == mode for r in rows)
        checks.append(_chk("SCN", f"FC entered {mode}", seen, True, seen))
    # checks this scenario exists to demonstrate failing (e.g. standard GPS vs 30 cm)
    for c in checks:
        if c["id"] in expect.get("known_fails", []) and c["status"] == FAIL:
            c["status"] = "XFAIL"
            c["note"] = (c["note"] + "; " if c["note"] else "") + "expected failure for this configuration"
    return checks


# ---------------------------------------------------------------------------
def write_outputs(cfg: dict, res: dict, rows: list[dict], out: Path, quiet: bool = False,
                  streams: dict | None = None) -> None:
    """Write everything for one run.

    out/
      dashboard.html        open this first: checks, stream table, inspector, all figures
      replay.html           interactive flight replay (time slider, camera footprint, live readouts, events)
      replay.gif            animated replay (only with run_sim.py --video)
      report.md             requirement table + phases (text)
      flight.png            overview (top view + altitude + speed)
      plots/02..10_*.png    detailed figures
      streams/*.csv         every data stream between components (full rate)
      streams_summary.csv   messages / rate / gaps / blocked / bytes per stream
      telemetry.csv         truth + estimate at 50 Hz
      result.json           everything else
    """
    from core.runner import dump_json
    out.mkdir(parents=True, exist_ok=True)
    streams = streams or {}
    if not rows:
        dump_json(res, out / "result.json")
        print(summary_text(res))
        return
    _write_csv(out / "telemetry.csv", rows)
    sdir = out / "streams"
    sdir.mkdir(exist_ok=True)
    for name, srows in streams.items():
        if srows:
            _write_csv(sdir / f"{name}.csv", srows)
    if res.get("stream_summary"):
        _write_csv(out / "streams_summary.csv", res["stream_summary"])
    dump_json(res, out / "result.json")
    from analysis.plots import make_all, overview_plot
    overview_plot(cfg, res, rows, out / "flight.png")
    figures = [out / "flight.png"]
    try:
        figures += make_all(cfg, res, rows, streams, out / "plots")
    except Exception as exc:  # never lose a run because a figure failed
        print(f"WARNING: detailed plots failed: {exc!r}")
    (out / "report.md").write_text(summary_markdown(cfg, res), encoding="utf-8")
    replay = None
    try:
        from analysis.replay import build_replay, make_gif, write_replay_html
        rp = build_replay(cfg, res, rows, streams)
        (out / "replay.json").write_text(json.dumps(rp, separators=(",", ":")), encoding="utf-8")
        replay = write_replay_html(rp, out)
        if cfg["sim"].get("video"):
            if not quiet:
                print("rendering replay.gif ...")
            make_gif(rp, out / "replay.gif")
    except Exception as exc:
        print(f"WARNING: replay failed: {exc!r}")
    dash = None
    try:
        from analysis.dashboard import write_dashboard
        dash = write_dashboard(cfg, res, streams, figures, out)
    except Exception as exc:
        print(f"WARNING: dashboard failed: {exc!r}")
    if not quiet:
        print(summary_text(res))
        print("\nData streams:")
        for s_ in res.get("stream_summary", []):
            extra = []
            if s_["blocked"]:
                extra.append(f"{s_['blocked']} blocked")
            if s_["bytes"]:
                extra.append(f"{s_['bytes']} bytes")
            if s_["max_gap_s"] is not None:
                extra.append(f"max gap {s_['max_gap_s']} s")
            print(f"  {s_['stream']:<22} {s_['from']:>16} -> {s_['to']:<10} {s_['messages']:6d} msgs "
                  f"{s_['rate_hz']:7.2f} Hz  " + ", ".join(extra))
        print(f"\nOutputs: {out}")
        if dash:
            print(f"Dashboard: {dash}")
        if replay:
            print(f"Replay:    {replay}" + (f"   (+ {out / 'replay.gif'})" if (out / "replay.gif").exists() else ""))


def _write_csv(path: Path, rows: list[dict]) -> None:
    cols = list(dict.fromkeys(k for r in rows for k in r.keys()))
    with open(path, "w", newline="", encoding="utf-8") as f:
        wr = csv.DictWriter(f, fieldnames=cols)
        wr.writeheader()
        for r in rows:
            wr.writerow({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items()})


def summary_text(res: dict) -> str:
    gs = res.get("gps_sigma_m", ["?", "?"])
    lines = [f"Scenario: {res['scenario']}  Pi program: {res.get('companion_program')}  backend: {res['backend']}  "
             f"GPS error 1-sigma: {gs[0]} m horiz / {gs[1]} m vert  result: {res['mission_result']}", ""]
    for c in res["checks"]:
        lines.append(f"  [{c['status']:5}] {c['id']:9} {c['requirement']:<58} {c['value']}  (limit {c['limit']})")
    n_fail = sum(c["status"] == FAIL for c in res["checks"])
    n_x = sum(c["status"] == "XFAIL" for c in res["checks"])
    lines.append("")
    lines.append("OVERALL: " + ("PASS" if n_fail == 0 else f"FAIL ({n_fail} check(s))")
                 + (f"  [{n_x} expected failure(s) - see XFAIL]" if n_x else ""))
    return "\n".join(lines)


def _px4_param(cfg: dict, name: str, default: float) -> float:
    """Value of a parameter in px4_sil.params (PX4's default if it is not set there)."""
    from components.flight_controller.px4_params import load_params
    from core.config import ROOT
    try:
        for n, v, _ in load_params(ROOT / cfg["flight_controller"]["px4_params_file"]):
            if n == name:
                return float(v)
    except OSError:
        pass
    return default


def summary_markdown(cfg: dict, res: dict) -> str:
    n_fail = sum(c["status"] == FAIL for c in res["checks"])
    md = [f"# SIL run: {res['scenario']}", "",
          f"- Raspberry Pi program: `{res.get('companion_program')}`",
          f"- Backend: `{res['backend']}` (real PX4 v1.15.4 flight software, SITL)",
          f"- GPS error (1-sigma): {res['gps_sigma_m'][0]} m horizontal / {res['gps_sigma_m'][1]} m vertical",
          f"- Marker truth: N={res['marker_truth'][0]:.2f} m, E={res['marker_truth'][1]:.2f} m",
          f"- Mission result: **{res['mission_result']}**",
          f"- Overall: **{'PASS' if n_fail == 0 else f'FAIL ({n_fail})'}**", "",
          res.get("description", ""), "",
          "| Status | ID | Requirement | Value | Limit | Note |", "|---|---|---|---|---|---|"]
    for c in res["checks"]:
        md.append(f"| {c['status']} | {c['id']} | {c['requirement']} | {c['value']} | {c['limit']} | {c['note']} |")
    md += ["", "## Phases", ""] + [f"- {t:7.2f} s  {p}" for t, p in res["phases"]]
    if res.get("pilot_actions"):
        md += ["", "## Pilot (ELRS) actions", ""] + [f"- {a}" for a in res["pilot_actions"]]
    md += ["", "![flight](flight.png)", "", "Detailed figures in `plots/`, every data stream in `streams/`, "
           "and everything together in `dashboard.html`.", ""]
    return "\n".join(md)
