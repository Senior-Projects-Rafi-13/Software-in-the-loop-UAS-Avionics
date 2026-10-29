"""Detailed per-run figures: position, sensors, attitude, path, data streams, Wi-Fi, camera, ELRS."""
from __future__ import annotations

from pathlib import Path

import numpy as np

BLUE, ORANGE, RED, GREEN, GREY, PURPLE = "#4682B4", "#FF9900", "#C0282D", "#2E8B57", "#888888", "#7B5EA7"
PHASE_COLORS = {"PREFLIGHT": "#eeeeee", "TAKEOFF": "#dbe9f6", "TRANSIT": "#e6f2e6", "SEARCH": "#fff1d6",
                "CONFIRM": "#fde0dd", "REPORT": "#efe1f7", "RETURN": "#e0f3f3", "LAND": "#e8e8f8",
                "PILOT_CONTROL": "#ffd6d6", "COMPANION_CRASH": "#ffc0c0", "DONE": "#f6f6f6", "FAILED": "#ffc0c0"}
MODE_COLORS = {"OFFBOARD": BLUE, "TAKEOFF": "#87C8E8", "HOLD": GREY, "POSCTL": RED, "RETURN_TO_LAUNCH": ORANGE,
               "LAND": PURPLE, "ALTCTL": "#b05050", "MANUAL": "#900000"}


def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    return plt


def _col(rows, k):
    return np.array([r.get(k, np.nan) if r.get(k) is not None else np.nan for r in rows], dtype=float)


def _phase_spans(res, t_end):
    ph = res.get("phases", [])
    spans = []
    for i, (t, p) in enumerate(ph):
        t1 = ph[i + 1][0] if i + 1 < len(ph) else t_end
        spans.append((t, t1, p))
    return spans


def _shade(ax, res, t_end, labels=False):
    for t0, t1, p in _phase_spans(res, t_end):
        ax.axvspan(t0, t1, color=PHASE_COLORS.get(p, "#f4f4f4"), alpha=0.6, lw=0)
        if labels and t1 - t0 > 0.02 * t_end:
            ax.text((t0 + t1) / 2, 1.01, p, transform=ax.get_xaxis_transform(), ha="center", va="bottom",
                    fontsize=6.5, color="0.35", rotation=0 if t1 - t0 > 0.08 * t_end else 90)
    for a in res.get("pilot_actions", []):
        ax.axvline(a["t"], color=RED, lw=1, ls=":")


def _save(fig, out: Path, name: str, files: list):
    p = out / name
    fig.tight_layout()
    fig.savefig(p, dpi=105)
    files.append(p)
    import matplotlib.pyplot as plt
    plt.close(fig)


def make_all(cfg: dict, res: dict, rows: list[dict], streams: dict, out: Path) -> list[Path]:
    plt = _plt()
    out.mkdir(parents=True, exist_ok=True)
    files: list[Path] = []
    if not rows:
        return files
    t = _col(rows, "t")
    t_end = float(t[-1])
    rq = cfg["requirements"]
    sp = streams.get("pi_to_fc.setpoint", [])
    tsp = _col(sp, "t")

    # ---- 1. position vs time ----------------------------------------------
    fig, axs = plt.subplots(3, 1, figsize=(12, 8.5), sharex=True)
    for ax, k, lab, sign in ((axs[0], "n", "North [m]", 1), (axs[1], "e", "East [m]", 1), (axs[2], "d", "Altitude AGL [m]", -1)):
        _shade(ax, res, t_end, labels=(ax is axs[0]))
        ax.plot(t, sign * _col(rows, k), color=BLUE, lw=1.6, label="truth")
        ax.plot(t, sign * _col(rows, "est_" + k), color=ORANGE, lw=1.0, ls="--", label="Pi's estimate (FC telemetry)")
        if len(sp):
            ax.plot(tsp, sign * _col(sp, k), color="k", lw=0.8, ls=":", label="setpoint sent to FC")
        ax.set_ylabel(lab)
        ax.grid(alpha=0.3)
    mk = res["marker_truth"]
    axs[0].axhline(mk[0], color=RED, lw=0.8, ls="--", label="marker N")
    axs[1].axhline(mk[1], color=RED, lw=0.8, ls="--", label="marker E")
    axs[2].axhline(rq["max_alt_agl_m"], color=RED, lw=1, ls="--", label="2 m limit")
    axs[0].legend(fontsize=7, loc="upper left", ncol=4)
    axs[2].legend(fontsize=7, loc="upper right")
    axs[2].set_xlabel("time [s]  (red dotted lines = pilot actions)")
    fig.suptitle(f"{res['scenario']}: position vs time", fontsize=11)
    _save(fig, out, "02_position_vs_time.png", files)

    # ---- 2. tracking + sensor errors (GPS, IMU) -----------------------------------
    fig, axs = plt.subplots(3, 1, figsize=(12, 8.5), sharex=True)
    ax = axs[0]
    _shade(ax, res, t_end, labels=True)
    if len(sp) > 2:
        tn = np.interp(tsp, t, _col(rows, "n")); te = np.interp(tsp, t, _col(rows, "e")); td = np.interp(tsp, t, _col(rows, "d"))
        ax.plot(tsp, np.hypot(_col(sp, "n") - tn, _col(sp, "e") - te), color=BLUE, lw=1, label="horizontal: setpoint - truth")
        ax.plot(tsp, np.abs(_col(sp, "d") - td), color=ORANGE, lw=1, label="vertical: |setpoint - truth|")
    ax.set_ylabel("tracking error [m]")
    ax.set_title("setpoint tracking (a steady ~0.3 m while cruising is the carrot leading the drone)", fontsize=9, pad=20)
    ax.legend(fontsize=7, loc="upper right")
    ax.grid(alpha=0.3)
    ax = axs[1]
    _shade(ax, res, t_end)
    gp = streams.get("gps", [])
    if gp:
        tg = _col(gp, "t")
        ax.plot(tg, _col(gp, "err_n"), ".", ms=2, color=BLUE, label="North")
        ax.plot(tg, _col(gp, "err_e"), ".", ms=2, color=GREEN, label="East")
        ax.plot(tg, _col(gp, "err_d"), ".", ms=2, color=ORANGE, label="Down")
    gs = cfg["gps"]
    for v in (gs["sigma_h_m"], -gs["sigma_h_m"]):
        ax.axhline(v, color=GREY, lw=0.7, ls="--")
    ax.axhline(0, color="k", lw=0.5)
    ax.set_ylabel("GPS reading - truth [m]")
    ax.set_title(f"GPS random error (1-sigma {gs['sigma_h_m']} m horizontal, {gs['sigma_v_m']} m vertical; dashed = +-1 sigma horiz.)", fontsize=9)
    if gp:
        ax.legend(fontsize=7, loc="upper left", ncol=3, markerscale=4)
    ax.grid(alpha=0.3)
    ax = axs[2]
    _shade(ax, res, t_end)
    im = streams.get("imu", [])
    if im:
        ti = _col(im, "t")
        ax.plot(ti, _col(im, "err_roll"), ".", ms=2, color=BLUE, label="roll")
        ax.plot(ti, _col(im, "err_pitch"), ".", ms=2, color=GREEN, label="pitch")
        ax.plot(ti, _col(im, "err_yaw"), ".", ms=2, color=ORANGE, label="yaw")
    ax.axhline(0, color="k", lw=0.5)
    ax.set_xlabel("time [s]")
    ax.set_ylabel("PX4 attitude - truth [deg]")
    ax.set_title("PX4 attitude estimate error (EKF2 on the simulated Pixhawk IMU)", fontsize=9)
    if im:
        ax.legend(fontsize=7, loc="upper left", ncol=3, markerscale=4)
    ax.grid(alpha=0.3)
    _save(fig, out, "03_tracking_and_sensor_error.png", files)

    # ---- 3. velocity + attitude ----------------------------------------------------
    fig, axs = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    ax = axs[0]
    _shade(ax, res, t_end, labels=True)
    for k, c in (("vn", BLUE), ("ve", GREEN), ("vd", ORANGE)):
        ax.plot(t, _col(rows, k), color=c, lw=0.9, label=k)
    ax.set_ylabel("velocity [m/s]"); ax.legend(fontsize=7, ncol=3, loc="upper left"); ax.grid(alpha=0.3)
    ax = axs[1]
    _shade(ax, res, t_end)
    spd = np.hypot(_col(rows, "vn"), _col(rows, "ve"))
    k = max(1, int(round(1.0 / max(float(np.median(np.diff(t))) if len(t) > 2 else 0.02, 1e-3))))
    ax.plot(t, spd, color=ORANGE, lw=0.6, alpha=0.6, label="instantaneous")
    ax.plot(t, np.convolve(spd, np.ones(k) / k, mode="same"), color=RED, lw=1.3, label="1 s average")
    ax.axhline(rq["max_speed_m_s"], color=RED, ls="--", lw=1, label="0.5 m/s limit")
    ax.set_ylabel("horiz. speed [m/s]"); ax.legend(fontsize=7, loc="upper left", ncol=3); ax.grid(alpha=0.3)
    ax = axs[2]
    _shade(ax, res, t_end)
    if "roll" in rows[0]:
        ax.plot(t, _col(rows, "roll"), color=BLUE, lw=0.9, label="roll")
        ax.plot(t, _col(rows, "pitch"), color=GREEN, lw=0.9, label="pitch")
        ax2 = ax.twinx()
        ax2.plot(t, _col(rows, "yaw"), color=GREY, lw=0.8, label="yaw (right)")
        ax2.set_ylabel("yaw [deg]")
    ax.set_ylabel("roll / pitch [deg]"); ax.set_xlabel("time [s]"); ax.legend(fontsize=7, loc="upper left", ncol=2); ax.grid(alpha=0.3)
    _save(fig, out, "04_velocity_attitude.png", files)

    # ---- 4. 3-D path coloured by phase ----------------------------------------------
    fig = plt.figure(figsize=(9, 7))
    ax = fig.add_subplot(111, projection="3d")
    ph_of = [r["phase"] for r in rows]
    n, e, alt = _col(rows, "n"), _col(rows, "e"), -_col(rows, "d")
    for p in dict.fromkeys(ph_of):
        m = np.array([q == p for q in ph_of])
        c = {"TRANSIT": GREEN, "SEARCH": ORANGE, "CONFIRM": RED, "REPORT": PURPLE, "RETURN": BLUE,
             "PILOT_CONTROL": "#d62728", "TAKEOFF": "#87C8E8", "LAND": GREY}.get(p, "k")
        ax.scatter(e[m], n[m], alt[m], s=1.5, color=c, label=p)
    ax.scatter([mk[1]], [mk[0]], [0], color="k", marker="s", s=40, label="marker")
    ax.scatter([0], [0], [0], color=GREEN, marker="^", s=50, label="home")
    ax.set_xlabel("East [m]"); ax.set_ylabel("North [m]"); ax.set_zlabel("Alt [m]")
    ax.set_zlim(0, max(2.2, float(np.nanmax(alt)) + 0.2))
    ax.legend(fontsize=7, markerscale=4, loc="upper left")
    ax.set_title(f"{res['scenario']}: 3-D path by mission phase", fontsize=10)
    _save(fig, out, "05_path_3d.png", files)

    # ---- 5. data streams: message rate + mode timeline ------------------------------
    from core.recorder import STREAMS
    names = [s for s in STREAMS if s != "truth.vehicle"] + [s for s in streams if s not in STREAMS]
    fig, axs = plt.subplots(2, 1, figsize=(12, 7.5), sharex=True, gridspec_kw={"height_ratios": [4, 1]})
    ax = axs[0]
    bins = np.arange(0, t_end + 1.0, 1.0)
    img = np.zeros((len(names), max(len(bins) - 1, 1)))
    for i, s in enumerate(names):
        ts = _col(streams.get(s, []), "t")
        if len(ts):
            img[i], _ = np.histogram(ts, bins=bins)
    vmax = np.maximum(img.max(axis=1, keepdims=True), 1)
    ax.imshow(img / vmax, aspect="auto", cmap="Blues", interpolation="nearest",
              extent=[0, bins[-1], len(names) - 0.5, -0.5], vmin=0, vmax=1)
    ax.set_yticks(range(len(names)))
    ax.set_yticklabels([f"{s}  ({int(img[i].sum())} msgs, peak {int(img[i].max())}/s)" for i, s in enumerate(names)], fontsize=7)
    for a in res.get("pilot_actions", []):
        ax.axvline(a["t"], color=RED, lw=1, ls=":")
    for ev in res.get("events_fired", []):
        ax.axvline(ev["t"], color=RED, lw=1.2)
        ax.text(ev["t"] + 0.005 * t_end, len(names) - 0.7, ev["action"], fontsize=7, color=RED, ha="left",
                va="bottom", rotation=90)
    ax.set_title("message rate per data stream (each row normalised to its own peak; white = silent)", fontsize=9)
    ax = axs[1]
    for i, (t0, t1, p) in enumerate(_phase_spans(res, t_end)):
        ax.barh(1, t1 - t0, left=t0, color=PHASE_COLORS.get(p, "#ddd"), edgecolor="w")
        if t1 - t0 > 0.04 * t_end:
            ax.text((t0 + t1) / 2, 1, p, ha="center", va="center", fontsize=6.5)
    modes = streams.get("fc.mode", [])
    for i, m in enumerate(modes):
        t1 = modes[i + 1]["t"] if i + 1 < len(modes) else t_end
        ax.barh(0, t1 - m["t"], left=m["t"], color=MODE_COLORS.get(m["to_mode"], "#bbb"), edgecolor="w")
        if t1 - m["t"] > 0.04 * t_end:
            ax.text((m["t"] + t1) / 2, 0, m["to_mode"], ha="center", va="center", fontsize=6.5, color="w")
    ax.set_yticks([0, 1]); ax.set_yticklabels(["FC mode", "Pi phase"], fontsize=8)
    ax.set_xlabel("time [s]")
    _save(fig, out, "06_data_streams.png", files)

    # ---- 6. Wi-Fi link: possible? what was transferred? ------------------------------
    wl = streams.get("wifi.link", [])
    fig, axs = plt.subplots(3, 1, figsize=(12, 7.5), sharex=True, gridspec_kw={"height_ratios": [1, 1.4, 1.4]})
    ax = axs[0]
    _shade(ax, res, t_end, labels=True)
    if wl:
        tw = _col(wl, "t")
        ok = np.array([bool(r["delivered"]) for r in wl])
        ax.plot(tw[ok], np.ones(ok.sum()), "|", color=GREEN, ms=12, label="delivered")
        ax.plot(tw[~ok], np.zeros((~ok).sum()), "|", color=RED, ms=12, label="blocked")
    ax.set_ylim(-0.5, 1.5); ax.set_yticks([0, 1]); ax.set_yticklabels(["blocked", "possible"])
    ax.legend(fontsize=7, loc="center right")
    ax.set_title("Wi-Fi: was communication possible for each message?", fontsize=9, pad=20)
    ax = axs[1]
    _shade(ax, res, t_end)
    if wl:
        ax.plot(_col(wl, "t"), _col(wl, "distance_m"), color=BLUE, lw=1.2, label="drone - base station distance")
    ax.axhline(cfg["wifi"]["range_m"], color=RED, ls="--", lw=1, label=f"range {cfg['wifi']['range_m']:.0f} m")
    for o in cfg["wifi"].get("outages", []):
        ax.axvspan(o[0], o[0] + o[1], color=RED, alpha=0.12)
    for ev in res.get("events_fired", []):
        if ev["action"] == "wifi_outage":
            ax.axvspan(ev["t"], ev["t"] + ev.get("duration", 0), color=RED, alpha=0.15, label="outage")
    ax.set_ylabel("distance [m]"); ax.legend(fontsize=7, loc="upper left"); ax.grid(alpha=0.3)
    ax.set_ylim(0, max(cfg["wifi"]["range_m"] * 1.1, float(np.nanmax(_col(wl, "distance_m"))) * 1.1 if wl else 1))
    ax = axs[2]
    _shade(ax, res, t_end)
    for kind, c in (("telemetry", BLUE), ("marker_report", RED), ("ack", GREEN)):
        rr = [r for r in wl if r["type"] == kind and r["delivered"]]
        if rr:
            ax.step(_col(rr, "t"), np.cumsum(_col(rr, "bytes")) / 1024, where="post", color=c,
                    label=f"{kind} ({len(rr)} msgs)")
    ax.set_ylabel("data delivered [kB]"); ax.set_xlabel("time [s]"); ax.legend(fontsize=7, loc="upper left"); ax.grid(alpha=0.3)
    _save(fig, out, "07_wifi_link.png", files)

    # ---- 7. camera: target in field of view ----------------------------------------------
    fr = streams.get("camera.fov", [])
    det = streams.get("pi.marker_fix", [])
    fig, axs = plt.subplots(1, 3, figsize=(14, 4.3), gridspec_kw={"width_ratios": [2.2, 1.6, 1.2]})
    ax = axs[0]
    _shade(ax, res, t_end, labels=True)
    if fr:
        tf = _col(fr, "t")
        inv = np.array([bool(r["in_fov"]) for r in fr])
        ax.plot(tf[~inv], np.zeros((~inv).sum()), "|", color=GREY, ms=10, label="frame: marker not in view")
        ax.plot(tf[inv], np.ones(inv.sum()), "|", color=RED, ms=10, label=f"frame: marker in view ({inv.sum()})")
    ax.set_ylim(-0.5, 1.5); ax.set_yticks([0, 1]); ax.set_yticklabels(["out", "in view"])
    ax.set_xlabel("time [s]"); ax.legend(fontsize=7, loc="center left")
    ax.set_title(f"camera field of view ({cfg['camera']['hfov_deg']:.0f} x {cfg['camera']['vfov_deg']:.0f} deg): "
                 f"{len(fr)} frames", fontsize=9, pad=20)
    ax = axs[1]
    if det:
        errs = np.hypot(_col(det, "n") - mk[0], _col(det, "e") - mk[1])
        ax.plot(_col(det, "t"), errs * 100, ".", color=RED, ms=3, label="each fix")
        if res.get("report"):
            ax.axhline(np.hypot(res["report"]["n"] - mk[0], res["report"]["e"] - mk[1]) * 100, color="k",
                       lw=1.2, label="reported (averaged)")
    ax.axhline(rq["marker_accuracy_m"] * 100, color=RED, ls="--", lw=1, label="30 cm requirement")
    ax.set_ylabel("marker position error [cm]"); ax.set_xlabel("time [s]"); ax.legend(fontsize=7); ax.grid(alpha=0.3)
    ax.set_title("marker fixes (GPS position + camera offset)", fontsize=9)
    ax = axs[2]
    if det:
        ax.scatter((_col(det, "e") - mk[1]) * 100, (_col(det, "n") - mk[0]) * 100, s=8, color=RED, alpha=0.6, label="fixes")
        if res.get("report"):
            ax.plot((res["report"]["e"] - mk[1]) * 100, (res["report"]["n"] - mk[0]) * 100, "x", color="k", ms=12, mew=2.5, label="reported")
    ax.add_patch(plt.Circle((0, 0), rq["marker_accuracy_m"] * 100, fill=False, ec=RED, ls="--"))
    ax.plot(0, 0, "ks", ms=6)
    lim = rq["marker_accuracy_m"] * 100 * 1.4
    ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim); ax.set_aspect("equal")
    ax.set_xlabel("East error [cm]"); ax.set_ylabel("North error [cm]")
    if det:
        ax.legend(fontsize=7, loc="upper right")
    else:
        ax.text(0, -lim * 0.8, "marker never in view", ha="center", fontsize=8, color=GREY)
    ax.set_title("fixes around the true marker", fontsize=9)
    _save(fig, out, "08_camera_fov.png", files)

    # ---- 8. ELRS / manual override ------------------------------------------------------
    st = streams.get("elrs_to_fc.sticks", [])
    fig, axs = plt.subplots(2, 1, figsize=(12, 5.5), sharex=True)
    ax = axs[0]
    _shade(ax, res, t_end, labels=True)
    if st:
        ts = _col(st, "t")
        for k, c in (("pitch", BLUE), ("roll", GREEN), ("throttle", ORANGE), ("yaw", GREY)):
            ax.plot(ts, _col(st, k), color=c, lw=1, label=k)
    ax.axhline(cfg["elrs"]["stick_override_level"], color=RED, lw=0.6, ls=":")
    for sw in streams.get("elrs_to_fc.switch", []):
        ax.axvline(sw["t"], color=PURPLE, lw=1.5)
        ax.text(sw["t"], 1.05, f"switch->{sw['mode']}", color=PURPLE, fontsize=7)
    ax.set_ylim(-1.1, 1.2); ax.set_ylabel("stick input"); ax.legend(fontsize=7, ncol=4, loc="lower left"); ax.grid(alpha=0.3)
    ax.set_title("ELRS stick stream as delivered to the FC (gaps = link loss)", fontsize=9, pad=20)
    ax = axs[1]
    _shade(ax, res, t_end)
    if len(st) > 2:
        ts = _col(st, "t")
        ax.plot(ts[1:], np.diff(ts) * 1000, color=BLUE, lw=0.8, label="packet interval")
        ax.axhline(cfg["elrs"].get("rc_loss_s", 0.5) * 1000, color=RED, ls="--", lw=1, label="COM_RC_LOSS_T (500 ms)")
        ax.set_yscale("log")
    ax.set_ylabel("interval [ms]"); ax.set_xlabel("time [s]"); ax.legend(fontsize=7); ax.grid(alpha=0.3)
    _save(fig, out, "09_elrs_override.png", files)

    # ---- 10. PX4's own state estimate vs the truth ----------------------------------------
    if rows:
        t = _col(rows, "t")
        fig, axs = plt.subplots(2, 1, figsize=(12, 5.5), sharex=True)
        ax = axs[0]
        _shade(ax, res, t_end, labels=True)
        for k, c, lab in (("n", BLUE, "North"), ("e", GREEN, "East"), ("d", ORANGE, "Down")):
            ax.plot(t, _col(rows, "est_" + k) - _col(rows, k), color=c, lw=0.9, label=lab)
        ax.axhline(0, color="k", lw=0.5)
        ax.set_ylabel("PX4 estimate - truth [m]"); ax.legend(fontsize=7, ncol=3, loc="upper left"); ax.grid(alpha=0.3)
        ax.set_title("PX4 EKF2 position error: what the Pixhawk believes minus where the drone really is", fontsize=9, pad=20)
        ax = axs[1]
        _shade(ax, res, t_end)
        alt = -_col(rows, "d")
        ax.plot(t, alt, color=BLUE, lw=1, label="true altitude")
        ax.plot(t, -_col(rows, "est_d"), color=ORANGE, lw=1, ls="--", label="PX4 estimated altitude")
        ax.axhline(cfg["requirements"].get("max_alt_agl_m", 2.0), color=RED, lw=0.8, ls=":", label="2 m limit")
        ax.set_ylabel("altitude [m]"); ax.set_xlabel("time [s]"); ax.legend(fontsize=7, ncol=3, loc="upper left")
        ax.grid(alpha=0.3)
        _save(fig, out, "10_px4_estimate_vs_truth.png", files)

    return files


def overview_plot(cfg: dict, res: dict, rows: list[dict], path: Path) -> None:
    """flight.png: top view + altitude + speed against the limits."""
    plt = _plt()
    from matplotlib.patches import Rectangle

    t = np.array([r["t"] for r in rows])
    n = np.array([r["n"] for r in rows]); e = np.array([r["e"] for r in rows])
    en = np.array([r["est_n"] for r in rows]); ee = np.array([r["est_e"] for r in rows])
    alt = -np.array([r["d"] for r in rows])
    spd = np.hypot([r["vn"] for r in rows], [r["ve"] for r in rows])

    fig = plt.figure(figsize=(13, 6.5))
    ax = fig.add_subplot(1, 2, 1)
    o, sz = cfg["site"]["field_origin_ned"], cfg["site"]["field_size_m"]
    ax.add_patch(Rectangle((o[1], o[0]), sz[1], sz[0], fill=False, ec="0.5", ls="--", label="30x30 m field"))
    aoi = cfg["site"]["area_of_interest"]
    (cn, ce), (sn, se) = aoi["center_ned"], aoi["size_m"]
    ax.add_patch(Rectangle((ce - se / 2, cn - sn / 2), se, sn, fill=True, fc="#FF990022", ec="#FF9900", label="Area of interest"))
    ax.plot(e, n, color="#4682B4", lw=1.6, label="true path")
    ax.plot(ee, en, color="#4682B4", lw=0.8, ls=":", label="Pi's estimate")
    d = res.get("detections", [])
    if d:
        ax.scatter([x["e"] for x in d], [x["n"] for x in d], s=6, c="#C0282D", alpha=0.35, label="marker fixes")
    mt = res["marker_truth"]
    ax.plot(mt[1], mt[0], "ks", ms=8, label="marker (truth)")
    if res.get("report"):
        ax.plot(res["report"]["e"], res["report"]["n"], "x", color="#C0282D", ms=12, mew=2.5, label="reported")
        ax.add_patch(plt.Circle((mt[1], mt[0]), cfg["requirements"]["marker_accuracy_m"], fill=False, ec="k", lw=0.8))
    ax.plot(0, 0, "g^", ms=10, label="home")
    ax.set_xlabel("East [m]"); ax.set_ylabel("North [m]"); ax.set_aspect("equal")
    ax.set_title(f"{res['scenario']} - top view"); ax.legend(fontsize=7, loc="upper left"); ax.grid(alpha=0.3)

    ax2 = fig.add_subplot(2, 2, 2)
    ax2.plot(t, alt, color="#4682B4"); ax2.axhline(cfg["requirements"]["max_alt_agl_m"], color="#C0282D", ls="--", lw=1)
    ax2.set_ylabel("Altitude AGL [m]"); ax2.grid(alpha=0.3)
    ax3 = fig.add_subplot(2, 2, 4, sharex=ax2)
    ax3.plot(t, spd, color="#FF9900"); ax3.axhline(cfg["requirements"]["max_speed_m_s"], color="#C0282D", ls="--", lw=1)
    ax3.set_ylabel("Horiz. speed [m/s]"); ax3.set_xlabel("time [s]"); ax3.grid(alpha=0.3)
    for tp, p in res["phases"]:
        for a in (ax2, ax3):
            a.axvline(tp, color="0.7", lw=0.6)
        ax2.text(tp, ax2.get_ylim()[1] * 0.97, p, rotation=90, fontsize=6, va="top", color="0.4")
    for a in res.get("pilot_actions", []):
        for axx in (ax2, ax3):
            axx.axvline(a["t"], color="#C0282D", lw=1, ls=":")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
