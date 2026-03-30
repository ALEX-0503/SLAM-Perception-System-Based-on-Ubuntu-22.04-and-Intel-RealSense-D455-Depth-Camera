# Phase 2: Camera–platform TF, print plane zero, ROI, timestamps

This phase wires **static TF** from the RealSense optical frame to a **`print_bed`** frame (your print plate / platform), records **ROI** bounds in that frame, and **verifies** that color and aligned-depth images share consistent timestamps when synchronized.

**Milestone scope:** calibration is performed on a **bench** (or equivalent); this repo does **not** require integration with a mobile robot base. For boundaries and future migration to a full vehicle stack, see **[PROJECT_SCOPE.md](PROJECT_SCOPE.md)**.

## 1) Build and source

```bash
cd /home/alex/cursor_ws/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select perception_calib
source install/setup.bash
```

## 2) Coordinate conventions

- **`camera_color_optical_frame`** (typical RealSense name): optical frame used with **aligned depth to color**; depth pixels align to this image.
- **`print_bed`**: user-defined platform frame. Recommended convention:
  - **Origin**: a corner of the printable area (e.g. front-left of the bed), or the center—**pick one and document it**.
  - **Z axis**: points **out of the bed plane** (toward the camera or opposite), **consistent with your height checks**.
  - **Print plane “zero”**: once `print_bed` is placed so the physical bed surface lies near **`z = 0`**, nominal layer height checks become “height above bed”.

The static transform **`camera_color_optical_frame` → `print_bed`** encodes both translation and tilt of the bed relative to the camera. Start from rough measurements, then refine using a flat object on the bed and depth checks (see §5).

## 3) Fill `config/phase2_calibration.yaml`

Copy the template if you want a writable copy:

```bash
cp $(ros2 pkg prefix perception_calib)/share/perception_calib/config/phase2_calibration.yaml \
   /home/alex/cursor_ws/ros2_ws/src/perception_calib/config/my_platform.yaml
```

Edit:

1. **`static_platform_tf` → `translation_m` / `rotation_rpy_deg`**  
   Six numbers: where the bed origin sits relative to the camera, and roll/pitch/yaw in **degrees** (fixed-frame XYZ).

2. **`roi_params_log` → axis-aligned box**  
   In **`print_bed`**, set `x_min/x_max`, `y_min/y_max`, `z_min/z_max` (meters) around the region you will monitor (e.g. the current print footprint).

3. **`timestamp_verifier`**  
   Only if your topics differ from `/camera/camera/...` (see `start_d455_for_slam.sh`).

## 4) Run camera + phase 2 stack

Terminal A (camera):

```bash
source /opt/ros/humble/setup.bash
/home/alex/cursor_ws/scripts/start_d455_for_slam.sh
```

Terminal B (calibration launch):

```bash
source /opt/ros/humble/setup.bash
source /home/alex/cursor_ws/ros2_ws/install/setup.bash
ros2 launch perception_calib phase2_calibration.launch.py \
  config_file:=/home/alex/cursor_ws/ros2_ws/src/perception_calib/config/phase2_calibration.yaml
```

Expected:

- Logs from **`roi_params_log`**: confirms ROI bounds are valid (`x_min<x_max`, etc.) and prints the box in `print_bed`.
- Log from **`tf_chain_verifier`**: `TF verified: camera_color_optical_frame -> print_bed translation_m=(...)` once the static TF is visible on `/tf_static` (runs after `static_platform_tf`).
- Periodic logs from **`timestamp_verifier`**: `|t_color - t_depth|` should stay small (often **&lt; 1–3 ms** with `enable_sync`); “latency |now - stamp|” depends on exposure and pipeline (tens of ms is common). If the **max** sync delta exceeds `warn_max_sync_delta_ms` in the yaml, the node emits a **warning** (raise `slop_sec` or fix camera sync if that happens often).

If sync never pairs: increase `slop_sec` slightly (e.g. `0.08`) or `queue_size`, and confirm topic names with:

```bash
ros2 topic list | grep -E 'color|aligned_depth'
```

## 5) Practical TF calibration (iterative)

1. Place a **flat** object (metal ruler or calibration plate) on the bed.
2. Set **`translation_m` / `rotation_rpy_deg`** so that across the object surface, points transformed into **`print_bed`** have **Z ≈ constant** (and near **0** if you want the bed as `z = 0`).
3. Use RViz: **Fixed Frame** = `print_bed`, add **TF**, add **Image** or **PointCloud2** if you enable point cloud later.
4. Optional: `ros2 run tf2_tools view_frames` → open generated PDF to inspect the tree.

Exact metrology (tape measure + inclinometer) is enough for a first pass; sub-millimeter refinement can wait until ROI monitoring is running.

## 6) Bag playback (no camera)

Use the same `config_file` while playing a bag that contains the camera topics (and `/tf` if you recorded it). **Static TF** from this launch still publishes `print_bed`; if the bag also publishes camera TF, verify there is no conflicting `print_bed` definition.

## 7) Checklist

- [ ] `ros2 topic echo /tf_static --once` shows `camera_color_optical_frame` → `print_bed` (after launch), or rely on **`tf_chain_verifier`** logging `TF verified`.
- [ ] Timestamp verifier reports paired messages and reasonable sync deltas (no repeated `warn_max_sync_delta_ms` warnings).
- [ ] ROI box matches the physical print area in `print_bed` (roughly); invalid min/max order fails fast at launch with `roi_params_log`.
- [ ] Document your **origin choice** and **Z direction** for the thesis / handoff.
