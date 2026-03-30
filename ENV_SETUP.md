# Environment: Ubuntu 22.04 + ROS 2 Humble + RealSense D455

This workspace provides scripts to install dependencies, run the D455 driver with SLAM-friendly defaults, record a **standard rosbag**, and play it in a loop for **offline** node development (plan §7.1).

## 1) Native install (Ubuntu 22.04)

```bash
chmod +x scripts/*.sh
./scripts/install_ros2_humble_realsense.sh
source /opt/ros/humble/setup.bash
./scripts/verify_env.sh
```

**udev:** RealSense packages normally ship `librealsense2-udev-rules`. After install, replug the camera or run `sudo udevadm control --reload-rules && sudo udevadm trigger`.

**RTAB-Map binaries:** `ros2 launch rtabmap_stack rtabmap_d455.launch.py` needs the Debian packages (not only built workspace). The install script above pulls them; if you see `package 'rtabmap_odom' not found`, run:

```bash
sudo apt install ros-humble-rtabmap-odom ros-humble-rtabmap-slam ros-humble-rtabmap-viz
```

Then `source /opt/ros/humble/setup.bash` again.

## 2) Run the camera (aligned RGB-D, D455)

Terminal A:

```bash
source /opt/ros/humble/setup.bash
./scripts/start_d455_for_slam.sh
```

Defaults: `848x480 @ 15 Hz`, `align_depth.enable=true`, `enable_sync=true`. Override profiles with `DEPTH_PROFILE` / `RGB_PROFILE` (comma-separated width,height,fps).

## 3) Record a standard rosbag

Terminal B (while the camera is running):

```bash
source /opt/ros/humble/setup.bash
./scripts/list_camera_topics.sh   # optional: confirm names match config/standard_bag_topics.txt
./scripts/record_standard_bag.sh
```

This writes under `bags/slam_standard_<timestamp>/`. To choose the output directory:

```bash
./scripts/record_standard_bag.sh /path/to/my_bag_dir
```

Edit `config/standard_bag_topics.txt` if you change `camera_namespace` / `camera_name` or enable extra streams (point cloud, IMU).

## 4) Offline playback (loop)

Terminal A:

```bash
source /opt/ros/humble/setup.bash
RATE_FACTOR=1.0 LOOP=1 ./scripts/play_bag_dev.sh bags/slam_standard_YYYYMMDD_HHMMSS
```

- `LOOP=0` disables `--loop`.
- `CLOCK_HZ=100` adds `ros2 bag play --clock 100` when nodes use `/clock` and `use_sim_time`.

Terminal B: run your nodes (e.g. future `roi_monitor_node`) against the same `ROS_DOMAIN_ID` as playback.

## 5) Phase 2 — calibration (TF, print bed, ROI, timestamps)

Build the workspace package once, then follow **[CALIBRATION.md](CALIBRATION.md)**.

```bash
cd /home/alex/cursor_ws/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select perception_calib
source install/setup.bash
```

With the camera running (`./scripts/start_d455_for_slam.sh`), in another terminal:

```bash
./scripts/phase2_calibration.sh
```

Override the YAML path: `./scripts/phase2_calibration.sh /path/to/my_platform.yaml`.

## 6) Docker (optional)

Useful for a clean, repeatable image; USB access still depends on host rules and privileged/device passthrough. Install Docker or Podman on the host first if you use this path.

```bash
docker compose -f docker/docker-compose.yml build
docker compose -f docker/docker-compose.yml run --rm dev
```

Inside the container: `source /opt/ros/humble/setup.bash` is applied by the entrypoint; mount provides this repo at `/workspace`.

## 7) Checklist (topics)

The standard list targets: color + depth + **aligned depth to color** + camera info + `/tf` + `/tf_static`. Adjust for your launch before long recordings.
