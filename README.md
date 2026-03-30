# cursor_ws — Perception stack (ROS 2 Humble + D455)

**中文说明（架构 + 安装 + 运行）**：请阅读 **[系统架构与运行说明.md](系统架构与运行说明.md)**。

**English quick links**:

- [ENV_SETUP.md](ENV_SETUP.md) — install, camera, rosbag record/play  
- [CALIBRATION.md](CALIBRATION.md) — TF, ROI, timestamps  

**Packages** (`ros2_ws/src/`):

- `perception_calib` — calibration, ROI monitor, defect rules  
- `rtabmap_stack` — RTAB-Map launch for D455 (requires `apt install ros-humble-rtabmap-*`)

**Typical run** (three terminals, after `source`):

1. `./scripts/start_d455_for_slam.sh`  
2. `ros2 launch rtabmap_stack rtabmap_d455.launch.py`  
3. `./scripts/phase2_calibration.sh`  

Details: **系统架构与运行说明.md**.
