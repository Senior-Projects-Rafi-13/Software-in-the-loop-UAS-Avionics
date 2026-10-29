# SETUP !!!CRITICAL IMPORTANCE!!!

**Do every step, in order, before running anything.** The simulation flies the real PX4 flight software (v1.15.4, the firmware the Pixhawk 6C runs), and PX4 only runs on Linux. On Windows it runs inside WSL (Ubuntu inside Windows). If a step is skipped, `run_sim.py` will not fly.

Time: about 1 hour the first time, mostly the PX4 build (20-40 min). It only has to be done once per computer.

---

## 0. What you need

- Windows 10 (version 2004 or newer) or Windows 11
- About **15 GB** of free disk space
- Admin rights on the PC (Windows asks "Yes / No" a few times)
- Internet connection
- A GitHub account with access to **Senior-Projects-Rafi-13**

All commands below go in **PowerShell** (Start menu → type "PowerShell").

---

## 1. Install Python 3.12 (python.org) and Git

```
winget install --id Python.Python.3.12 -e --source winget
winget install --id Git.Git -e --source winget
```

**Then close PowerShell completely and open a new window**, so it can find the new programs. If you use the terminal inside VS Code, quit VS Code completely and reopen it.

Check that both are found:
```
py --version
git --version
```
Both must print a version number. Use **`py`** to run Python, not `python3` and not MSYS2's Python.

---

## 2. Tell git who you are (once per computer)

```
git config --global user.name "Your Name"
git config --global user.email "you@example.com"
git config --global core.editor notepad
```

---

## 3. Download the code

```
cd "$HOME\Documents"
git clone https://github.com/Senior-Projects-Rafi-13/Software-in-the-loop-UAS-Avionics.git SIL
cd SIL
```
The first time, a browser window opens so you can sign in to GitHub.

---

## 4. Install the Python packages (Windows side)

```
py -m pip install -r requirements.txt
```

---

## 5. Install Ubuntu + PX4 in WSL (the long step)

Run this from inside the `SIL` folder:
```
powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1
```

**First run:** it installs Ubuntu 22.04.
- An Ubuntu prompt asks you to **create a username and password**. Remember the password.
- If it lands you at an Ubuntu prompt (`yourname@PC:~$`), type `exit` and press Enter until you are back at `PS C:\...\SIL>`.
- If Windows says to restart, restart and come back to this step.

**Run the same command again:**
```
powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1
```
This time it downloads and builds PX4 (20-40 min).
- It asks for your **Ubuntu password**. Nothing shows while you type; that is normal.
- A lot of text scrolls past. That is normal.
- **Done** when it prints in green: `Done. Run the standard SIL (real PX4): py run_sim.py`

---

## 6. Check that it works

Quick self-check (seconds, no PX4):
```
py tests/run_tests.py --quick
```
It must end with `ALL OK`.

First real PX4 run (about 4 min):
```
py run_sim.py
```
Press **Enter** twice (nominal scenario, standard Pi program). You should see:
1. `Real PX4 runs in WSL (Ubuntu-22.04): ...`
2. `starting PX4 SITL (px4_sih)` and then `PX4 SITL up`
3. `GPS feed to PX4 running`
4. The mission phases (TAKEOFF → TRANSIT → SEARCH → CONFIRM → REPORT → RETURN → LAND → DONE)
5. The requirement checks, ending with `OVERALL: PASS`

The results are in `runs\<date>_<time>_nominal_px4_sih\`. Open `replay.html` or `dashboard.html` in a browser.

**Setup is finished.** Read `README.md` for scenarios, outputs and how to write your own Raspberry Pi code.

---

## 7. Daily use with git

Get your teammates' changes before you start:
```
git pull
```
Share your changes:
```
git add .
git commit -m "what you changed"
git push
```
Never commit the `runs\` folder. It is ignored automatically, and real-PX4 runs are about 50 MB each.

---

## Troubleshooting

| Problem | Fix |
|---|---|
| `py` / `git` "is not recognized" right after installing | Close and reopen PowerShell (or quit and reopen VS Code). Or refresh the current window: `$env:Path = [System.Environment]::GetEnvironmentVariable("Path","Machine") + ";" + [System.Environment]::GetEnvironmentVariable("Path","User")` |
| `ModuleNotFoundError: No module named 'numpy'` (or yaml, matplotlib) | Step 4 was skipped, or the wrong Python is running. Use `py -m pip install -r requirements.txt` and run with `py`. In VS Code, pick the Python 3.12 interpreter (Ctrl+Shift+P → "Python: Select Interpreter"). |
| `Windows Subsystem for Linux has no installed distributions` / `Real PX4 needs Ubuntu in WSL` | Step 5 was not finished. Run `setup_windows.ps1` again (twice if it installs Ubuntu). |
| `WslRegisterDistribution failed ... 0x80370102` or "virtualization" errors | Virtualization is off in the BIOS. Restart into BIOS/UEFI setup and enable Intel VT-x / AMD-V (SVM), then do step 5 again. |
| `PX4 SITL is not built at ~/PX4-Autopilot` | The second run of step 5 did not finish. Run `setup_windows.ps1` again; it skips what is already done. |
| `PX4 SIH is missing the SIL patch` | Run `setup_windows.ps1` again; it re-applies the patch and rebuilds PX4. |
| `running scripts is disabled on this system` | Include `-ExecutionPolicy Bypass` exactly as written in step 5. |
| `$'\r': command not found` from a `.sh` script | Windows line endings got into a script. Run `git checkout -- scripts` (the repo keeps them correct), then step 5 again. |
| A run hangs or a port is already in use | Close any other `run_sim.py` windows and run again. Each run stops any old PX4 before it starts. |
| A black screen with `~` lines after `git pull` | That is the Vim editor asking for a merge message. Press Esc, type `:wq`, press Enter. (Step 2's `core.editor notepad` avoids it.) |
| `git push` rejected: permission denied / 403 | Ask the owner of the organization to give your GitHub account write access to the repo. |
| `git push` rejected: "fetch first" | Run `git pull`, then `git push` again. |

If you are still stuck, copy the last ~20 lines of the error and send them to the Avionics team.
