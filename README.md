# Monocular VO

Monocular VO is a ROS2 Humble Python package for sparse monocular visual odometry. It subscribes to a camera stream, tracks ORB features across frames, estimates frame-to-frame motion with an Essential Matrix, accumulates a unit-scale trajectory, triangulates sparse points, and publishes RViz-friendly debug outputs.

Monocular translation has scale ambiguity: the path shape is useful, but distances are not metrically correct without another scale source.

## Architecture

```text
/camera/image_raw
      |
      v
+-------------------+
| vo_node           |
| ORB + BFMatcher   |
| Essential Matrix  |
| recoverPose       |
| triangulation     |
+-------------------+
   |        |          |
   v        v          v
/vo/path  /vo/pointcloud  /vo/debug_image
```

## Dependencies

Install ROS2 Humble on Ubuntu 22.04, then install ROS dependencies:

```bash
sudo apt update
sudo apt install ros-humble-cv-bridge ros-humble-rviz2 ros-humble-v4l2-camera
```

Install Python dependencies in the same environment you use for colcon:

```bash
pip install -r requirements.txt
```

## Windows Setup

This package targets ROS2 Humble on Ubuntu 22.04. On Windows, the recommended path is to use WSL2 with Ubuntu 22.04. You do not need to replace Windows or dual boot.

The large Ubuntu filesystem and ROS2 install can live on `D:`. The small WSL Windows feature is still part of Windows itself, so Windows may use a small amount of system-drive space for the WSL engine.

In an Administrator PowerShell, enable WSL without installing a Store distro:

```powershell
wsl --install --no-distribution
```

Reboot if Windows asks you to. Then run this project script from PowerShell, adjusting the project path if needed:

```powershell
powershell -ExecutionPolicy Bypass -File D:\path\to\monocular_vo\windows_setup\install_ubuntu22_wsl_on_d.ps1
```

That imports Ubuntu 22.04 as `Ubuntu-22.04-D` into `D:\WSL\Ubuntu-22.04`.

Open the distro:

```powershell
wsl -d Ubuntu-22.04-D
```

Inside Ubuntu, install ROS2 Humble, build the package, and run basic checks:

```bash
bash /mnt/d/path/to/monocular_vo/windows_setup/setup_ros2_humble_and_test.sh
```

After that, launch the node:

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch monocular_vo vo.launch.py
```

For camera input from Windows hardware, WSL camera access can be the tricky part. The simplest reliable test path is to play a ROS2 bag inside WSL. For a live webcam, native Linux or a network/video bridge into WSL is usually easier than direct USB camera access.

## Build

From the workspace that contains this package:

```bash
colcon build --packages-select monocular_vo
source install/setup.bash
```

## Run With TUM RGB-D

Download the `fr1/desk` RGB-D sequence and `groundtruth.txt` from the [TUM RGB-D dataset](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/download).

Convert the image sequence to a ROS2 bag that publishes `sensor_msgs/Image` on `/camera/image_raw`, then run:

```bash
ros2 bag play fr1_desk --clock
ros2 launch monocular_vo vo.launch.py
```

In another terminal:

```bash
ros2 topic echo /vo/path
```

## Run With Webcam

```bash
ros2 run v4l2_camera v4l2_camera_node
ros2 launch monocular_vo vo.launch.py
```

Update `config/params.yaml` with calibrated intrinsics for your camera. The default values are TUM RGB-D fr1 intrinsics:

```yaml
fx: 525.0
fy: 525.0
cx: 319.5
cy: 239.5
```

## Evaluate ATE

Start the evaluator before or during bag playback:

```bash
ros2 run monocular_vo evaluate_ate /path/to/groundtruth.txt --plot ate_trajectory.png
```

When playback ends, press `Ctrl-C`. The evaluator associates estimated `/vo/path` poses with TUM ground truth by timestamp, aligns trajectories using least-squares Sim(3) Horn/Umeyama alignment, prints ATE RMSE in meters, and saves a trajectory plot.

## RViz Output

The launch file starts RViz2 by default and displays:

- `/vo/path` as the accumulated trajectory in frame `map`
- `/vo/pointcloud` as sparse triangulated landmarks
- `/vo/debug_image` as side-by-side matched ORB features

Disable RViz when running headless:

```bash
ros2 launch monocular_vo vo.launch.py use_rviz:=False
```

## Known Limitations

- Translation is unit-length per valid frame because monocular VO cannot recover absolute scale.
- Drift accumulates over long sequences.
- There is no loop closure, relocalization, bundle adjustment, or keyframe map management.
- Sparse triangulated points are primarily for debugging and are not a persistent global map.
- ATE RMSE depends on camera calibration, image quality, motion profile, and timestamp association quality. Run on your local `fr1/desk` conversion to populate a reproducible result and screenshot.
