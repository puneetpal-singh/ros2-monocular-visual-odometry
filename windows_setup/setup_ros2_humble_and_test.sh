#!/usr/bin/env bash
set -euo pipefail

if [[ "$(lsb_release -rs)" != "22.04" ]]; then
  echo "This script expects Ubuntu 22.04. Found: $(lsb_release -ds)"
  exit 1
fi

sudo apt update
sudo apt install -y software-properties-common curl gnupg lsb-release
sudo add-apt-repository universe -y

sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null

sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-pip \
  python3-rosdep \
  ros-humble-desktop \
  ros-humble-cv-bridge \
  ros-humble-v4l2-camera

if ! rosdep --version >/dev/null 2>&1; then
  echo "rosdep was not installed correctly"
  exit 1
fi

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update

mkdir -p "$HOME/ros2_ws/src"
if [[ -d "$HOME/ros2_ws/src/monocular_vo" ]]; then
  rm -rf "$HOME/ros2_ws/src/monocular_vo"
fi
cp -r /mnt/d/M/New_Project/monocular_vo "$HOME/ros2_ws/src/monocular_vo"

cd "$HOME/ros2_ws"
set +u
source /opt/ros/humble/setup.bash
set -u
rosdep install --from-paths src --ignore-src -r -y
python3 -m pip install -r src/monocular_vo/requirements.txt
colcon build --packages-select monocular_vo
set +u
source install/setup.bash
set -u

python3 -m py_compile \
  src/monocular_vo/monocular_vo/vo_node.py \
  src/monocular_vo/monocular_vo/evaluate_ate.py

ros2 pkg executables monocular_vo

echo ""
echo "Build and basic ROS2 package checks passed."
echo "Run with:"
echo "  source ~/ros2_ws/install/setup.bash"
echo "  ros2 launch monocular_vo vo.launch.py use_rviz:=false"
