# RoboSAPIENS / INTO-CPS — CrossModalAnomalyDetection: RGB–LiDAR Cross-Modal Anomaly Detection

**INTO-CPS RoboSAPIENS case study** providing a ROS 2 Jazzy pipeline for runtime monitoring of geometric consistency between planar LiDAR measurements and monocular depth estimated from RGB images.

A robot that relies on several sensors can be misled when one of them degrades, for example through a smeared lens, glare or a partially blocked LiDAR. The pipeline rectifies and cleans the RGB images, estimates **relative monocular depth with Depth Anything V2**, projects the **planar LiDAR scan** into the camera image, and compares the two depth profiles over space and time. Persistent inconsistencies raise an anomaly flag, which is shown together with the robot's motion state in RViz. An optional fault-injection component publishes modified **copies** of the RGB and LiDAR streams for controlled testing, leaving the original sensor topics unchanged.

The implementation was developed and evaluated on a **TurtleBot 4** with an OAK-D Pro RGB camera and a 2D LiDAR. Sensor topics, camera calibration and TF frames are configurable for other ROS 2 platforms.

This repository provides a reusable **runtime-monitoring case study** for cyber-physical systems: monitor RGB and LiDAR sensing, analyze their cross-modal consistency, and report potential sensor or perception faults to downstream components. It focuses on running, configuring and extending the monitor rather than rerunning every experiment.

## Capabilities

| Operation | Description |
| --- | --- |
| RGB preprocessing | Rectification with `image_proc` and border cleaning, with a valid-pixel mask and an 8-pixel edge guard |
| Monocular depth | Depth Anything V2 (ViT-S, relative depth) on the cleaned RGB stream |
| LiDAR projection | Planar scan projected into the camera image with TF and intrinsics; expected-depth points fitted to the RGB depth (C++) |
| Cross-modal anomaly detection | Profile, spatial-irregularity, local-correlation and return-coverage checks with motion awareness and temporal voting |
| Status visualization | Single RViz image combining motion state and anomaly status |
| Fault simulation (optional) | 16 RGB, LiDAR and shared faults (e.g. obstruction, defocus, glare, water, tape, LiDAR blackout, dropout, misindexing, dust, fog, vibration) on separate `/faults/...` topics, controlled by keyboard or GUI |
| Regression tests | ROS-independent checks of modules, manifests, entry points, launch environment, detector defaults and GUI hold/release logic |

The monitor reports **potential inconsistencies**; it does not identify the cause of a fault and is not a safety-certified fault detector.

## Project layout

```text
robosapiens-CrossModalAnomalyDetection/
├── src/
│   ├── rgb_preprocessing/             # image rectification + border cleaner (launch file)
│   ├── depth_estimation/              # Depth Anything V2 wrapper + depth node
│   ├── lidar_projection/              # LiDAR-to-camera projection and expected points (C++)
│   │   └── config/projector.yaml
│   ├── cross_modal_anomaly_detection/ # geometric, irregularity and coverage checks
│   │   └── config/detector.yaml
│   ├── motion_status_rviz/            # motion/anomaly status image for RViz
│   └── sensor_fault_simulation/       # OPTIONAL fault injector and GUI controller
├── scripts/                           # run_*.sh launch wrappers (accept ROS overrides)
├── tests/                             # ROS-independent regression tests
├── assets/                            # example screenshots used in this README
├── LICENSE                            # Apache License 2.0
└── README.md
```

**Models and recordings:** Depth Anything V2 source code and checkpoints, rosbag recordings and build products (`build/`, `install/`, `log/`) are not stored in Git. Keep generated directories out of version control.

## Install

Requirements: **ROS 2 Jazzy** on Ubuntu with `colcon`; publishers for RGB `sensor_msgs/Image` and `CameraInfo`, planar `sensor_msgs/LaserScan`, `nav_msgs/Odometry` and TF; a PyTorch installation compatible with Depth Anything V2; and, for the fault GUI, Tkinter and a desktop session.

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-opencv python3-numpy python3-tk \
  ros-jazzy-image-proc ros-jazzy-cv-bridge ros-jazzy-vision-msgs \
  ros-jazzy-sensor-msgs-py ros-jazzy-image-geometry ros-jazzy-laser-geometry \
  ros-jazzy-tf2-geometry-msgs

git clone https://github.com/INTO-CPS-Association/robosapiens-CrossModalAnomalyDetection.git
cd robosapiens-CrossModalAnomalyDetection
chmod +x scripts/*.sh

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/local_setup.bash
```

The `run_*.sh` wrappers source this workspace's overlay and stop with an error if it is missing, stale or shadowed by another workspace. In each new terminal, source ROS 2 Jazzy (and your Python environment) before running a stage.

**Depth Anything V2:** clone the [Depth Anything V2 implementation](https://github.com/DepthAnything/Depth-Anything-V2), install its dependencies in the same Python environment as ROS 2, and download the relative-depth **ViT-S** checkpoint. The node does not download weights automatically. For example:

```text
~/models/Depth-Anything-V2/
├── depth_anything_v2/
└── checkpoints/
    └── depth_anything_v2_vits.pth
```

```bash
export PYTHONPATH="$HOME/models/Depth-Anything-V2:${PYTHONPATH:-}"
python3 -c 'from depth_anything_v2.dpt import DepthAnythingV2; print("Depth Anything V2 import OK")'
```

## Connect the robot sensors

Start the robot's camera, LiDAR, odometry and TF publishers. The examples assume the TurtleBot 4 topics and frames below; adjust them to your driver:

| Data | Topic or frame |
| --- | --- |
| Raw RGB | `/oakd/rgb/preview/image_raw` |
| Camera calibration | `/oakd/rgb/preview/camera_info` |
| LiDAR scan | `/scan` |
| Odometry | `/odom` |
| Camera optical frame | `oakd_rgb_camera_optical_frame` |
| LiDAR frame | `rplidar_link` |

```bash
ros2 topic list | grep -E '(oakd|scan|odom|tf)'
ros2 topic info /scan -v
ros2 run tf2_ros tf2_echo oakd_rgb_camera_optical_frame rplidar_link
```

The camera-to-LiDAR TF and the camera intrinsics must be valid. `projector.yaml` applies a 2.5° yaw correction (`yaw_correction_deg`) derived from the original platform; review it for another robot.

Run each of the following stages in its own terminal, from the repository root.

## 1. Rectify and clean the RGB images

```bash
./scripts/run_rgb_preprocessing.sh \
  rectify:=true \
  raw_image:=/oakd/rgb/preview/image_raw \
  camera_info:=/oakd/rgb/preview/camera_info \
  rect_image:=/oakd/rgb/preview/image_rect \
  clean_image:=/oakd/rgb/preview/image_rect_clean \
  valid_mask:=/rgb_rectification/valid_mask \
  edge_guard_px:=8
```

If the camera already publishes a rectified image, set `rectify:=false` and point `rect_image:=` to that stream to avoid rectifying twice.

## 2. Estimate monocular depth

```bash
./scripts/run_depth_estimation.sh \
  -p input_topic:=/oakd/rgb/preview/image_rect_clean \
  -p output_topic:=/depth_anything/depth \
  -p checkpoint_dir:="$HOME/models/Depth-Anything-V2/checkpoints"
```

## 3. Project the LiDAR scan into the camera

```bash
./scripts/run_lidar_projection.sh \
  -p image_topic:=/oakd/rgb/preview/image_rect_clean \
  -p scan_topic:=/scan \
  -p camera_info_topic:=/oakd/rgb/preview/camera_info \
  -p relative_depth_topic:=/depth_anything/depth \
  -p expected_max_residual:=0.5 \
  -p show_rejected_expected_overlay:=false
```

The projector publishes `/cross_modal/lidar_projected_points` and `/cross_modal/lidar_expected_projection`.

## 4. Detect cross-modal anomalies

```bash
./scripts/run_anomaly_detection.sh \
  -p projected_points_topic:=/cross_modal/lidar_projected_points \
  -p estimated_points_topic:=/cross_modal/lidar_expected_projection \
  -p depth_topic:=/depth_anything/depth \
  -p return_coverage_scan_topic:=/scan \
  -p valid_mask_topic:=/rgb_rectification/valid_mask \
  -p odom_topic:=/odom
```

Outputs: `/cross_modal_anomaly/status` (`std_msgs/String`, JSON) and `/cross_modal_anomaly/anomaly` (`std_msgs/Bool`).

## 5. Show the status in RViz

```bash
./scripts/run_motion_status.sh \
  --topic /odom \
  --anomaly-topic /cross_modal_anomaly/status \
  --anomaly-type json \
  --linear-threshold 0.035 \
  --angular-threshold 0.10 \
  --stop-delay 0.75
```

In RViz, add an **Image** display with topic `/turtlebot/motion_status/image`. Steps 1–5 are the complete workflow for real sensor data; the fault simulator is not needed.

## 6. Inject simulated RGB/LiDAR faults (optional)

Fault simulation modifies **copies** of the sensor messages on `/faults/...` topics. **Keep navigation, control and safety-related consumers on the original sensor topics.** Run step 1 as above, then start the following, each in its own terminal:

```bash
# A. Fault injector: clean RGB and real scan in, faulted copies out
./scripts/run_fault_injector.sh \
  -p rgb_in:=/oakd/rgb/preview/image_rect_clean -p scan_in:=/scan \
  -p rgb_out:=/faults/rgb/image_rect -p scan_out:=/faults/scan \
  -p keys_topic:=/faults/keys

# B. Depth on the faulted RGB
./scripts/run_depth_estimation.sh \
  -p input_topic:=/faults/rgb/image_rect -p output_topic:=/depth_anything/depth \
  -p checkpoint_dir:="$HOME/models/Depth-Anything-V2/checkpoints"

# C. Projection of the faulted RGB and LiDAR
./scripts/run_lidar_projection.sh \
  -p image_topic:=/faults/rgb/image_rect -p scan_topic:=/faults/scan \
  -p camera_info_topic:=/oakd/rgb/preview/camera_info \
  -p relative_depth_topic:=/depth_anything/depth \
  -p expected_max_residual:=0.5 -p show_rejected_expected_overlay:=false

# D. Anomaly detection on the faulted scan
./scripts/run_anomaly_detection.sh \
  -p projected_points_topic:=/cross_modal/lidar_projected_points \
  -p estimated_points_topic:=/cross_modal/lidar_expected_projection \
  -p depth_topic:=/depth_anything/depth \
  -p return_coverage_scan_topic:=/faults/scan \
  -p valid_mask_topic:=/rgb_rectification/valid_mask -p odom_topic:=/odom

# E. RViz status (as in step 5)
./scripts/run_motion_status.sh

# F. Keyboard/GUI fault controller (desktop required)
./scripts/run_fault_controller.sh -p keys_topic:=/faults/keys
```

Press and hold a key (with the controller window focused) or a GUI button to keep a fault active; release it to deactivate. The GUI option **Toggle GUI buttons instead of holding** keeps faults active until cleared, which is more reliable for longer experiments because display servers handle keyboard auto-repeat differently. `Esc` or `Space` clears all faults. The controller publishes `/faults/keys` (`sensor_msgs/Joy`) at 20 Hz, and the injector reports its state on `/faults/status`. The detector may need several distinct LiDAR scans before raising an alarm.

### Example: simulated camera faults

Both examples show a static TurtleBot 4 scene with a box and a waste bin. Each screenshot has four RViz panels:

- **top left:** the faulted RGB image with the projected LiDAR points (green);
- **bottom left:** the expected LiDAR points on the relative depth map (magenta: accepted points);
- **top right:** the LiDAR and RGB-depth profiles along the image, with the result of each check;
- **bottom right:** the motion and system status image.

**Opaque industrial tape on the lens** (controller key `B`). The tape hides part of the image, so the RGB depth no longer follows the LiDAR profile in the covered region. The local correlation check fails for one pair of neighboring regions (shaded in the profile plot) while LiDAR coverage, spatial irregularity and RGB-depth validity remain OK. All 20 of the last 20 scans vote bad (12 required), so the status changes to **ANOMALY**.

<p align="center">
  <img src="assets/camera_obs_tape.png" alt="Cross-modal anomaly detection with industrial tape covering part of the camera lens" width="900">
</p>

**Camera overexposure / saturation** (controller key `3`). The image is washed out, so the RGB depth flattens and disagrees with the LiDAR profile, most strongly at the box on the left. Again, only the local correlation check fails, all 20 recent scans vote bad, and the system reports **ANOMALY** while the robot is stopped.

<p align="center">
  <img src="assets/camera_overexposure_1.png" alt="Cross-modal anomaly detection with an overexposed camera image" width="900">
</p>

## 7. Override topics and parameters

- RGB preprocessing takes ROS launch arguments, e.g. `rectify:=false rect_image:=/my/rectified/image`.
- The other `run_*.sh` wrappers accept `-p parameter:=value`, which overrides the installed YAML or script defaults.
- The RViz status node takes command-line flags, e.g. `--topic /robot/odom`.

For example, on a robot using `/lidar/scan` instead of `/scan`:

```bash
./scripts/run_lidar_projection.sh -p scan_topic:=/lidar/scan
./scripts/run_anomaly_detection.sh -p return_coverage_scan_topic:=/lidar/scan
```

Selected defaults of the research profile (`detector.yaml`, `projector.yaml` and the RGB launch file):

| Parameter | Default |
| --- | ---: |
| Spatial irregularity threshold | `0.20` |
| Minimum distinct abnormal measurements | `8` |
| Spatial irregularity neighborhood | `7` samples |
| Irregularity regions / overlap | `7` / `0.20` |
| Temporal voting | `12` of `20` scans |
| Weak-evidence confirmation | `3` of `4` |
| Expected-point residual gate | `0.5` |
| RGB edge guard | `8` pixels |

## 8. Diagnostics and tests

```bash
ros2 topic hz /oakd/rgb/preview/image_rect_clean
ros2 topic hz /depth_anything/depth
ros2 topic hz /cross_modal/lidar_projected_points
ros2 topic echo /cross_modal_anomaly/status --once
ros2 topic echo /faults/status --once        # fault simulation only
```

If a node does not behave as expected, check that it subscribes to the intended topics and that timestamps, camera calibration, TF transforms and ROS 2 discovery settings (domain ID, DDS) are valid across machines.

The ROS-independent regression tests run without a robot:

```bash
python3 -m unittest discover -s tests -v
bash -n scripts/*.sh
```

A full `colcon` build, C++ compilation, topic synchronization and end-to-end detection must be verified on a ROS 2 machine with the robot.

## Artifacts, configuration and limitations

Model weights, rosbag recordings and build products are excluded from Git. The detector thresholds are empirically tuned for the TurtleBot 4 setup and should be re-tuned for other robots, sensors and environments. The method assumes a valid camera–LiDAR calibration and compares a **planar** scan with **relative** monocular depth, so it monitors the image row covered by the LiDAR rather than the whole scene. It flags potential inconsistencies without identifying their cause, and it is not a safety-certified failure detector.

## INTO-CPS and RoboSAPIENS context

This case study supports trustworthy and dependable cyber-physical systems through runtime monitoring of robotic sensing and perception. By assessing cross-modal consistency between LiDAR measurements and monocular depth estimates from RGB images, the tool helps identify potentially unreliable sensor measurements and perception inconsistencies that may affect autonomous operation. Its anomaly output can serve as the Monitor/Analyze input of a self-adaptive control loop.

The project is presented through the [INTO-CPS Association](https://github.com/INTO-CPS-Association) as part of the **RoboSAPIENS** (*Robotic Safe Adaptation In unprecedented Situations*) case-study collection.

## Attribution and license

The associated research was supported by the **RoboSAPIENS** project, funded by the European Union's Horizon Europe research and innovation programme under grant agreement **No. 101133807**.

The software is distributed under the Apache License 2.0; preserve attributions and check license compatibility with any assets or third-party code added to this repository. Depth Anything V2 and its checkpoints are obtained separately from the [upstream project](https://github.com/DepthAnything/Depth-Anything-V2) and remain subject to their own terms; no model weights are redistributed here. When using this tool in a publication, reference this repository and identify the release or commit used.
