# Installation

Start with `bash tools/preflight.sh`. If it ends with "Ready to build", go straight to step 4.

## Versions and why they fit together

| Component | Version | Basis |
|---|---|---|
| Ubuntu | 24.04 | The platform for ROS 2 Jazzy packages, and PX4 v1.18's CI and release target |
| ROS 2 | Jazzy | |
| Gazebo | Harmonic (gz-sim 8) | The Gazebo release paired with Jazzy; `ros-jazzy-ros-gz` installs it |
| PX4 | v1.18.0 | Supports Harmonic on Ubuntu 24.04 |
| Micro XRCE-DDS Agent | v2.4.3 | The version PX4 v1.18 documents for Jazzy. Do not use v3.x |
| px4_msgs | branch `release/1.18` | Must match the PX4 release |

## 1. ROS 2 repository

Skip this if `/opt/ros/jazzy` exists. These are the commands from the [official Jazzy guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html):

```bash
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
```

## 2. ROS 2, Gazebo and tools

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-actuator-msgs ros-jazzy-stereo-image-proc \
  ros-jazzy-rosbag2-storage-mcap ros-dev-tools \
  python3-colcon-common-extensions python3-numpy python3-pil python3-yaml
```

Read apt's summary before you confirm. If it wants to **remove** packages, stop and check why.

If `rosdep` has never been used on this computer:

```bash
sudo rosdep init
rosdep update
```

## 3. Check

```bash
source /opt/ros/jazzy/setup.bash
gz sim --versions          # must print 8.x
bash tools/preflight.sh
```

## 4. PX4

```bash
bash tools/setup_px4.sh
```

The script downloads and builds PX4 v1.18.0, the Micro XRCE-DDS Agent and `px4_msgs` inside this workspace. It needs about 6 GB of disk space and an internet connection. It does not use `sudo` and does not change anything outside this folder. If a system package is missing, it stops and prints the `apt` command to run. You can run it again at any time; finished steps are quick.

**Do not run PX4's own `Tools/setup/ubuntu.sh`.** It installs a second copy of Gazebo and many Python packages system-wide. This project builds PX4 against the Gazebo Harmonic that ROS 2 Jazzy already provides, and keeps PX4's Python tools in `external/px4_venv`.

Then build the workspace as shown in the [README](../README.md#quick-start). The first `colcon build` takes several minutes because of `px4_msgs`.

## Several ROS workspaces on one computer

Source only `/opt/ros/jazzy/setup.bash` and this workspace in the terminals you use here. If `~/.bashrc` sources other workspaces, their packages can shadow the ones used here; `preflight.sh` lists them.
