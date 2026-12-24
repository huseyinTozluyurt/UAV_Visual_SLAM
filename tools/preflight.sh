#!/usr/bin/env bash
# Report whether this computer is ready for the project. Changes nothing.
#   bash tools/preflight.sh

ok()   { echo "[ OK ] $*"; }
warn() { echo "[WARN] $*"; }
miss() { echo "[MISS] $*"; missing=1; }
missing=0

. /etc/os-release
if [ "$VERSION_ID" = "24.04" ]; then ok "$PRETTY_NAME"; else miss "Ubuntu 24.04 is required, found $PRETTY_NAME"; fi

packages=(ros-jazzy-ros-base ros-jazzy-rviz2 ros-jazzy-ros-gz ros-jazzy-xacro
          ros-jazzy-robot-state-publisher ros-jazzy-actuator-msgs
          ros-jazzy-stereo-image-proc ros-jazzy-rosbag2-storage-mcap python3-colcon-common-extensions
          python3-rosdep python3-numpy python3-pil python3-yaml)
for package in "${packages[@]}"; do
  version=$(dpkg-query -W -f='${db:Status-Status} ${Version}' "$package" 2>/dev/null)
  if [[ "$version" == installed* ]]; then ok "$package ${version#installed }"; else miss "$package is not installed"; fi
done

# Every installed Gazebo Sim major version. 8 is Harmonic.
others=$(dpkg-query -W -f='${db:Status-Status} ${Package}\n' 'gz-sim*' 'libgz-sim*' 2>/dev/null \
         | awk '$1 == "installed" {print $2}' | grep -oE 'gz-sim[0-9]+' | sort -u | grep -v '^gz-sim8$' | tr '\n' ' ')
if [ -n "$others" ]; then
  warn "Other Gazebo versions are installed: ${others}- PX4 picks the newest one by default"
else
  ok "No Gazebo version other than Harmonic found"
fi
if dpkg-query -W -f='${db:Status-Status}\n' gazebo 2>/dev/null | grep -qx installed; then
  warn "Gazebo Classic is installed; it can shadow the 'gz' command"
fi
if [ -f /opt/ros/jazzy/setup.bash ]; then
  found=$(env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c \
    'source /opt/ros/jazzy/setup.bash; gz sim --versions 2>/dev/null' | tr '\n' ' ')
  if [[ "$found" == *8.* ]]; then ok "gz sim ${found}"; else miss "'gz sim' does not report version 8 (found: ${found:-nothing})"; fi
fi

if [ -n "$VIRTUAL_ENV$CONDA_PREFIX" ]; then
  warn "A Python environment is active (${VIRTUAL_ENV:-$CONDA_PREFIX}); leave it before building"
fi
if [ -n "$ROS_DISTRO" ] && [ "$ROS_DISTRO" != jazzy ]; then
  warn "ROS_DISTRO is '$ROS_DISTRO' in this terminal, not jazzy"
fi
overlays=$(echo "$AMENT_PREFIX_PATH" | tr ':' '\n' | grep -v -e '^/opt/ros/' -e '^$' -e "$(cd "$(dirname "$0")/.." && pwd)" | sort -u)
if [ -n "$overlays" ]; then
  warn "Other ROS workspaces are sourced in this terminal:"; echo "$overlays" | sed 's/^/         /'
fi

gpu=$(lspci 2>/dev/null | grep -iE 'vga|3d controller' | sed 's/.*: //')
echo "[INFO] Graphics: ${gpu:-unknown}"
command -v nvidia-smi >/dev/null && echo "[INFO] NVIDIA driver: $(nvidia-smi --query-gpu=driver_version --format=csv,noheader 2>&1 | head -1)"
echo "[INFO] CPU threads: $(nproc), memory: $(free -h | awk '/^Mem/ {print $2}'), free disk here: $(df -h . | awk 'NR==2 {print $4}')"

echo
if [ "$missing" = 1 ]; then echo "Something is missing: follow docs/installation.md."; else echo "Ready to build."; fi
