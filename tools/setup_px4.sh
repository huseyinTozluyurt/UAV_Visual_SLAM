#!/usr/bin/env bash
# Download and build PX4, the Micro XRCE-DDS Agent and px4_msgs for this project.
#   bash tools/setup_px4.sh
#
# Never uses sudo. Everything goes into this workspace:
#   external/PX4-Autopilot, external/Micro-XRCE-DDS-Agent, external/px4_venv, src/px4_msgs
# Safe to run again: finished steps are quick.
set -euo pipefail

PX4_VERSION=v1.18.0
PX4_MSGS_BRANCH=release/1.18
AGENT_VERSION=v2.4.3          # the version PX4 documents for ROS 2 Jazzy

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
EXTERNAL=$ROOT/external
ROS_SETUP=${ROS_SETUP:-/opt/ros/jazzy/setup.bash}
JOBS=${JOBS:-$(( $(nproc) < 8 ? $(nproc) : 8 ))}

say() { echo; echo "=== $*"; }
die() { echo "ERROR: $*" >&2; exit 1; }

# --- Checks -----------------------------------------------------------------
[ -f "$ROS_SETUP" ] || die "$ROS_SETUP not found; see docs/installation.md"
packages=(build-essential cmake git ninja-build python3-venv libssl-dev libasio-dev libtinyxml2-dev
          cppzmq-dev libprotobuf-dev protobuf-compiler)
if [ -z "${SKIP_APT_CHECK:-}" ]; then
  missing=()
  for package in "${packages[@]}"; do
    [ "$(dpkg-query -W -f='${db:Status-Status}' "$package" 2>/dev/null)" = installed ] || missing+=("$package")
  done
  [ ${#missing[@]} -eq 0 ] || die "install these first, then run this script again:
  sudo apt install ${missing[*]}"
fi
free_gb=$(df --output=avail -BG "$ROOT" | tail -1 | tr -dc 0-9)
[ "$free_gb" -ge 6 ] || die "about 6 GB of free disk space is needed, found $free_gb GB"

# Build in a clean environment, so that other sourced workspaces, conda or a
# Python venv cannot get in the way. Only Jazzy is sourced, and only for PX4,
# which links against the Gazebo Harmonic libraries that come with it.
clean() { env -i HOME="$HOME" PATH="${CLEAN_PATH:-/usr/bin:/bin}" LANG=C.UTF-8 bash -c "$1"; }

fetch() {   # fetch <url> <branch or tag> <folder>
  if [ -d "$3/.git" ]; then echo "already downloaded: $3"; return; fi
  git -c advice.detachedHead=false clone --depth 1 --branch "$2" "$1" "$3"
}

mkdir -p "$EXTERNAL"
touch "$EXTERNAL/COLCON_IGNORE"      # keeps colcon out of these folders

# --- px4_msgs ---------------------------------------------------------------
say "px4_msgs ($PX4_MSGS_BRANCH)"
fetch https://github.com/PX4/px4_msgs.git "$PX4_MSGS_BRANCH" "$ROOT/src/px4_msgs"

# --- PX4 --------------------------------------------------------------------
say "PX4 $PX4_VERSION: download"
PX4=$EXTERNAL/PX4-Autopilot
fetch https://github.com/PX4/PX4-Autopilot.git "$PX4_VERSION" "$PX4"
# Only the submodules a simulation build uses; the others are for flight hardware.
git -C "$PX4" submodule update --init --recursive --depth 1 --jobs 4 -- \
  Tools/simulation/gz src/drivers/gps/devices src/lib/cdrstream/cyclonedds src/lib/cdrstream/rosidl \
  src/lib/crypto/libtomcrypt src/lib/crypto/libtommath src/lib/crypto/monocypher \
  src/lib/events/libevents src/lib/heatshrink/heatshrink src/modules/mavlink/mavlink \
  src/modules/uxrce_dds_client/Micro-XRCE-DDS-Client

say "PX4: Python build tools (in their own environment)"
VENV=$EXTERNAL/px4_venv
[ -x "$VENV/bin/python" ] || "${PYTHON:-/usr/bin/python3}" -m venv "$VENV"
"$VENV/bin/pip" install --quiet --disable-pip-version-check \
  'empy>=3.3,<4' jinja2 jsonschema kconfiglib lxml numpy packaging pyros-genmsg pyyaml 'setuptools<=81' toml

# A PX4 build variant equal to the default one, minus PX4's optional Gazebo
# plugins. This project does not use them, and they would need OpenCV and GStreamer.
echo 'CONFIG_MODULES_SIMULATION_GZ_PLUGINS=n' > "$PX4/boards/px4/sitl/uavlab.px4board"

say "PX4: build (several minutes)"
clean "set -e; source '$ROS_SETUP'; unset PYTHONPATH; export VIRTUAL_ENV='$VENV' PATH='$VENV/bin':\$PATH GZ_DISTRO=harmonic; ${EXTRA_ENV:-}
       cd '$PX4'; make -j$JOBS px4_sitl_uavlab"

# --- Agent ------------------------------------------------------------------
say "Micro XRCE-DDS Agent $AGENT_VERSION (several minutes)"
AGENT=$EXTERNAL/Micro-XRCE-DDS-Agent
fetch https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$AGENT_VERSION" "$AGENT"
# The logger is left out because it does not compile with every version of the
# system's spdlog and fmt. The peer-to-peer profile is not used here.
clean "set -e; ${EXTRA_ENV:-}
       cmake -S '$AGENT' -B '$AGENT/build' -DCMAKE_BUILD_TYPE=Release \\
         -DUAGENT_LOGGER_PROFILE=OFF -DUAGENT_P2P_PROFILE=OFF
       cmake --build '$AGENT/build' -j$JOBS"

# --- Result -----------------------------------------------------------------
say "Check"
[ -x "$PX4/build/px4_sitl_uavlab/bin/px4" ] || die "PX4 was not built"
[ -x "$PX4/build/px4_sitl_uavlab/bin/px4-gz_bridge" ] || die "PX4 was built without its Gazebo bridge"
[ -x "$AGENT/build/MicroXRCEAgent" ] || die "the agent was not built"
echo "PX4 and the agent are ready. Now build the workspace: colcon build"
