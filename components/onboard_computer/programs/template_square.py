"""Template: take off, fly a 4 m square, land. Copy this file to start a new program.

How to make your own companion program
  1. Copy this file in this folder, e.g. my_nav_test.py.
  2. Write your logic in ``main(pi)`` using the ``pi`` API (see ../pi_api.py).
  3. Run it:  python3 run_sim.py --program my_nav_test --scenario nominal
     (or just run run_sim.py and pick it from the list).
The run produces the usual replay, dashboard and data streams, so you can see
exactly what your code commanded and how the drone responded.
"""
from __future__ import annotations

from components.onboard_computer.pi_api import PiAPI


async def main(pi: PiAPI) -> str:
    alt = 1.5          # metres above the takeoff point
    side = 4.0         # square side [m]

    pi.set_phase("PREFLIGHT")
    await pi.wait_ready()
    await pi.arm()

    pi.set_phase("TAKEOFF")
    await pi.takeoff(alt)
    await pi.start_offboard()                  # the Pi is now flying the drone

    pi.set_phase("SQUARE")
    for n, e in ((side, 0.0), (side, side), (0.0, side), (0.0, 0.0)):
        await pi.fly_to(n, e, alt=alt)         # streams setpoints until there
        s = pi.state()
        pi.log(f"corner reached: N={s.n:.2f} E={s.e:.2f} alt={s.alt:.2f}")
        pi.record("template.corners", n=round(s.n, 3), e=round(s.e, 3), alt=round(s.alt, 3))
        reading = pi.camera()                  # camera: is the marker in view?
        if reading and reading.in_fov:
            pi.log("marker is in view at this corner")
        pi.send_to_rover({"type": "telemetry", "seq": 0, "t": round(s.t, 2),
                          "n": round(s.n, 2), "e": round(s.e, 2), "d": round(-s.alt, 2),
                          "mode": s.mode, "phase": pi.phase})

    pi.set_phase("LAND")
    await pi.land()
    pi.set_phase("DONE")
    return "success"
