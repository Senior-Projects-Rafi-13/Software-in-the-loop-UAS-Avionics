#!/usr/bin/env bash
# One-time setup for the UAS avionics SIL on Ubuntu 22.04 (native or WSL2 on Windows).
#   - PX4-Autopilot v1.15.4 (the firmware the Pixhawk 6C runs) + its build toolchain
#   - the SIL patch for PX4's SIH simulator (Pixhawk IMU noise + wind; the
#     flight software itself is not changed)
#   - Python packages for the Pi-side code (MAVSDK, pymavlink, numpy, ...)
#   - optional: Gazebo Harmonic (only for --backend px4_gz)
# Usage:  ./scripts/setup_ubuntu.sh            (PX4 goes to ~/PX4-Autopilot)
#         PX4_DIR=/some/path ./scripts/setup_ubuntu.sh
#         INSTALL_GZ=1 ./scripts/setup_ubuntu.sh   (also install Gazebo Harmonic)
# Safe to run again: it skips what is already done and re-applies the patch if needed.
set -euo pipefail

SIL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
PX4_TAG="v1.15.4"

. /etc/os-release
if [[ "${VERSION_ID}" != "22.04" ]]; then
  echo "WARNING: tested for Ubuntu 22.04 (you have ${PRETTY_NAME}). PX4 v1.15 + Gazebo Harmonic expect 22.04."
fi

echo "==> base packages"
sudo apt-get update -y
sudo apt-get install -y git curl wget lsb-release gnupg python3-pip bc

echo "==> PX4-Autopilot ${PX4_TAG} -> ${PX4_DIR}"
if [[ ! -d "${PX4_DIR}" ]]; then
  git clone --branch "${PX4_TAG}" --recursive https://github.com/PX4/PX4-Autopilot.git "${PX4_DIR}"
else
  echo "    already present, leaving it alone"
fi

echo "==> PX4 toolchain (no NuttX, no Gazebo Garden - we install Harmonic below)"
bash "${PX4_DIR}/Tools/setup/ubuntu.sh" --no-nuttx --no-sim-tools

if [[ "${INSTALL_GZ:-0}" == "1" ]]; then
  echo "==> Gazebo Harmonic"
  sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
    | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
  sudo apt-get update -y
  sudo apt-get remove -y gz-garden 2>/dev/null || true
  sudo apt-get install -y gz-harmonic \
    libeigen3-dev libopencv-dev protobuf-compiler pkg-config
else
  echo "==> Gazebo skipped (standard runs use PX4's SIH physics; INSTALL_GZ=1 to add Gazebo)"
fi

echo "==> SIL patch for PX4's SIH simulator (IMU noise + wind parameters)"
PATCH="${SIL_DIR}/components/flight_controller/px4_patches/sih_imu_noise_and_wind.patch"
if ( cd "${PX4_DIR}" && git apply --check -R "${PATCH}" 2>/dev/null ); then
  echo "    already applied"
elif ( cd "${PX4_DIR}" && git apply "${PATCH}" ); then
  echo "    applied"
else
  echo "    WARNING: could not apply ${PATCH} - IMU noise / wind settings will not reach PX4"
fi

echo "==> build PX4 SITL (first build takes 5-20 min)"
( cd "${PX4_DIR}" && make px4_sitl_default )

echo "==> Python packages for the Pi-side code and the SIL"
python3 -m pip install --user -r "${SIL_DIR}/requirements.txt" \
  || python3 -m pip install --user --break-system-packages -r "${SIL_DIR}/requirements.txt"


cat <<MSG

Setup done. PX4 is at ${PX4_DIR}.
  Standard run (real PX4):   cd ${SIL_DIR} && python3 run_sim.py
  Windows:                   py run_sim.py   (in the SIL folder - it hands the run to this WSL)
  Self-check on real PX4:    python3 tests/run_tests.py
MSG
