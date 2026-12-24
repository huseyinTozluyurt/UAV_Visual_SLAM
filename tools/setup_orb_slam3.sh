#!/usr/bin/env bash
# Download and build ORB-SLAM3 for this project.
#   bash tools/setup_orb_slam3.sh
#
# Never uses sudo. Everything goes into external/ORB_SLAM3 (about 300 MB).
# Safe to run again: finished steps are quick.
set -euo pipefail

ORB_SLAM3_COMMIT=4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4      # the latest; the project has been stable since 2022

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
SOURCE=$ROOT/external/ORB_SLAM3
BUILD=$SOURCE/build_uav
# Some files need over 1 GB of memory to compile, so not more than 4 at a time.
JOBS=${JOBS:-$(( $(nproc) < 4 ? $(nproc) : 4 ))}

say() { echo; echo "=== $*"; }
die() { echo "ERROR: $*" >&2; exit 1; }

# --- Checks -----------------------------------------------------------------
if [ -z "${SKIP_APT_CHECK:-}" ]; then
  missing=()
  for package in build-essential cmake git libopencv-dev libeigen3-dev libboost-serialization-dev libssl-dev; do
    [ "$(dpkg-query -W -f='${db:Status-Status}' "$package" 2>/dev/null)" = installed ] || missing+=("$package")
  done
  [ ${#missing[@]} -eq 0 ] || die "install these first, then run this script again:
  sudo apt install ${missing[*]}"
fi
mkdir -p "$ROOT/external"
free_gb=$(df --output=avail -BG "$ROOT/external" | tail -1 | tr -dc 0-9)
[ "$free_gb" -ge 2 ] || die "at least 2 GB of free disk space is needed, found $free_gb GB"

# --- Download ---------------------------------------------------------------
say "ORB-SLAM3: download"
touch "$ROOT/external/COLCON_IGNORE"      # keeps colcon out of these folders
if [ ! -e "$SOURCE/.git" ]; then
  git init --quiet "$SOURCE"
  git -C "$SOURCE" remote add origin https://github.com/UZ-SLAMLab/ORB_SLAM3.git
  # Leave out the examples, which take 1.4 GB and are not used.
  git -C "$SOURCE" sparse-checkout set include src Thirdparty Vocabulary
fi
if ! git -C "$SOURCE" rev-parse --quiet --verify HEAD >/dev/null; then
  git -C "$SOURCE" fetch --depth 1 --filter=blob:none origin "$ORB_SLAM3_COMMIT"
  git -C "$SOURCE" -c advice.detachedHead=false checkout --quiet FETCH_HEAD
fi

# Small changes: access to all maps for ROS, saving maps at any moment and in any
# folder, a crash with rectified cameras, and a counter that was declared as a bool.
PATCH=$ROOT/tools/orb_slam3/orb_slam3.patch
if git -C "$SOURCE" apply --check "$PATCH" 2>/dev/null; then
  git -C "$SOURCE" apply "$PATCH"
elif ! git -C "$SOURCE" apply --check --reverse "$PATCH" 2>/dev/null; then
  die "the patch does not fit $SOURCE. Delete that folder and run this script again."
fi

if [ ! -s "$SOURCE/Vocabulary/ORBvoc.txt" ]; then
  tar -xzf "$SOURCE/Vocabulary/ORBvoc.txt.tar.gz" -C "$SOURCE/Vocabulary"
fi

# --- Build ------------------------------------------------------------------
say "ORB-SLAM3: build (several minutes)"
# In a clean environment, so that other sourced workspaces, conda or a Python
# venv cannot get in the way. It needs nothing from ROS.
clean() { env -i HOME="$HOME" PATH="${CLEAN_PATH:-/usr/bin:/bin}" LANG=C.UTF-8 bash -c "$1"; }
clean "set -e; ${EXTRA_ENV:-}
       cmake -S '$ROOT/tools/orb_slam3' -B '$BUILD' -DORB_SLAM3_DIR='$SOURCE' -DCMAKE_BUILD_TYPE=Release
       cmake --build '$BUILD' -j$JOBS"

# --- Result -----------------------------------------------------------------
say "Check"
[ -f "$BUILD/liborb_slam3.so" ] || die "ORB-SLAM3 was not built"
[ -f "$BUILD/orb_slam3-targets.cmake" ] || die "the file for the ROS package is missing"
echo "ORB-SLAM3 is ready. Now build the SLAM package: colcon build --packages-select uav_slam"
