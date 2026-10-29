# Onboard computer: Raspberry Pi 5 (4 GB)

**The code that runs on the Pi is one file in `programs/`.** The standard one is `programs/marker_search.py`. Write your own companion code as another file in `programs/` and test it on this system without touching anything else.

| File | Role |
|---|---|
| `programs/marker_search.py` | **The standard Pi program.** Takeoff → transit → search → confirm → report to the rover → return → land |
| `programs/template_square.py` | Minimal example (fly a 4 m square). Copy it to start a new program. |
| `pi_api.py` | The **Pi API**: everything a program can do (state, flight commands, camera, Wi-Fi, logging). The module docstring lists every call. |
| `companion.py` | Finds, loads and runs the chosen program |
| `planner.py` | Lawnmower search-pattern helper used by `marker_search` |

## Writing a program

```python
"""My nav test: one line here becomes the description in the program list."""
from components.onboard_computer.pi_api import PiAPI

async def main(pi: PiAPI) -> str:
    await pi.wait_ready()
    await pi.arm()
    await pi.takeoff(1.5)
    await pi.start_offboard()            # the Pi is now flying the drone
    await pi.fly_to(5.0, 2.0)            # metres north / east of takeoff
    s = pi.state()                       # GPS/IMU-based state the Pi sees
    pi.record("my_test", n=s.n, e=s.e)   # appears as streams/my_test.csv and in the dashboard
    await pi.land()
    return "success"
```

Run it:

```bash
python3 run_sim.py --program my_nav_test --scenario nominal
python3 run_sim.py                     # or pick the scenario and the program from the lists
python3 run_sim.py --program path/to/any_file.py --scenario nominal
```

How it behaves:

- **Outputs:** every run produces the usual replay, dashboard, plots and data streams, so you can see exactly what your program commanded and how the Pixhawk responded.
- **Coordinates:** metres from the takeoff point (`n`, `e`, `alt` up).
- **Phases:** `pi.set_phase("NAME")` labels your mission phases in the plots and replay, and scenario events can trigger on those names (`at_phase: NAME`).
- **Manual override:** if the pilot or a failsafe takes the drone out of OFFBOARD, the next flight call raises `PilotTookControl`. Let it propagate (the system waits for the landing) or catch it.
- **Background loops:** use `pi.spawn(coro)` and `pi.sleep(s, check_control=False)`. They are stopped when `main` returns.
- **Requirement checks:** the marker checks (UAS-3.3 / 3.4) expect a marker report to the rover. A program that doesn't search will show them as FAIL. That's expected.
- **On hardware:** the `pi` calls sit on the same flight-controller interface as the MAVSDK connection, so the flight logic carries over to the real Pixhawk. The camera and Wi-Fi calls would be backed by Picamera2 and a real socket.
