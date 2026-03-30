#!/usr/bin/env python3
"""ROI monitor: mean height and volume proxy vs nominal layer height; publish deviation topics."""
from __future__ import annotations

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float64, Float64MultiArray, MultiArrayDimension, MultiArrayLayout
import tf2_ros


def _quat_to_rot_mat(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Rotation matrix from quaternion (x,y,z,w)."""
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array(
        [
            [1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy)],
            [2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx)],
            [2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy)],
        ],
        dtype=np.float64,
    )


def _transform_stamped_to_mat44(msg: TransformStamped) -> np.ndarray:
    """4x4 row-major: p_dst = R @ p_src + t (column vectors)."""
    t = msg.transform.translation
    q = msg.transform.rotation
    r = _quat_to_rot_mat(q.x, q.y, q.z, q.w)
    m = np.eye(4, dtype=np.float64)
    m[:3, :3] = r
    m[:3, 3] = [t.x, t.y, t.z]
    return m


class RoiMonitorNode(Node):
    """Depth → ROI in print_bed: mean Z, point count vs nominal height."""

    STATS_LAYOUT_LABEL = (
        "measured_mean_height_m;nominal_height_m;height_deviation_m;"
        "invalid_depth_ratio;volume_proxy_points;height_std_m;warping_gradient_proxy_m"
    )

    def __init__(self):
        super().__init__("roi_monitor")

        self.declare_parameter("depth_topic", "/camera/camera/aligned_depth_to_color/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera/aligned_depth_to_color/camera_info")
        self.declare_parameter("roi_frame_id", "print_bed")
        self.declare_parameter("x_min", -0.1)
        self.declare_parameter("x_max", 0.1)
        self.declare_parameter("y_min", -0.1)
        self.declare_parameter("y_max", 0.1)
        self.declare_parameter("z_min", -0.02)
        self.declare_parameter("z_max", 0.05)
        self.declare_parameter("layer_height_m", 0.0002)
        self.declare_parameter("layer_index", 0)
        self.declare_parameter("depth_scale", 0.001)
        self.declare_parameter("depth_decimation", 2)
        self.declare_parameter("min_valid_points", 10)
        self.declare_parameter("log_period_sec", 0.5)
        self.declare_parameter("tf_lookup_timeout_sec", 0.5)

        self._roi_frame = self.get_parameter("roi_frame_id").get_parameter_value().string_value
        self._x0 = self.get_parameter("x_min").get_parameter_value().double_value
        self._x1 = self.get_parameter("x_max").get_parameter_value().double_value
        self._y0 = self.get_parameter("y_min").get_parameter_value().double_value
        self._y1 = self.get_parameter("y_max").get_parameter_value().double_value
        self._z0 = self.get_parameter("z_min").get_parameter_value().double_value
        self._z1 = self.get_parameter("z_max").get_parameter_value().double_value
        self._layer_h = self.get_parameter("layer_height_m").get_parameter_value().double_value
        self._layer_index = self.get_parameter("layer_index").get_parameter_value().integer_value
        self._depth_scale = self.get_parameter("depth_scale").get_parameter_value().double_value
        self._decim = max(1, int(self.get_parameter("depth_decimation").get_parameter_value().integer_value))
        self._min_pts = max(0, int(self.get_parameter("min_valid_points").get_parameter_value().integer_value))
        self._log_period = self.get_parameter("log_period_sec").get_parameter_value().double_value
        self._tf_timeout = self.get_parameter("tf_lookup_timeout_sec").get_parameter_value().double_value

        if not (self._x0 < self._x1 and self._y0 < self._y1 and self._z0 < self._z1):
            raise ValueError("roi_monitor: require x_min<x_max, y_min<y_max, z_min<z_max")

        self._k: tuple[float, float, float, float] | None = None
        self._w = 0
        self._h = 0
        self._warned_encoding = False

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        depth_topic = self.get_parameter("depth_topic").get_parameter_value().string_value
        cam_topic = self.get_parameter("camera_info_topic").get_parameter_value().string_value

        self._pub_stats = self.create_publisher(Float64MultiArray, "~/roi_stats", 10)
        self._pub_mean = self.create_publisher(Float64, "~/measured_mean_height_m", 10)
        self._pub_nominal = self.create_publisher(Float64, "~/nominal_height_m", 10)
        self._pub_dev = self.create_publisher(Float64, "~/height_deviation_m", 10)
        self._pub_invalid = self.create_publisher(Float64, "~/invalid_depth_ratio", 10)
        self._pub_vol = self.create_publisher(Float64, "~/volume_proxy_points", 10)
        self._pub_height_std = self.create_publisher(Float64, "~/height_std_m", 10)
        self._pub_warp_grad = self.create_publisher(Float64, "~/warping_gradient_proxy_m", 10)

        self._sub_info = self.create_subscription(CameraInfo, cam_topic, self._on_cam_info, 10)
        self._sub_depth = self.create_subscription(
            Image, depth_topic, self._on_depth, qos_profile_sensor_data
        )

        self._last_log = self.get_clock().now()
        self._nominal = float(self._layer_index) * float(self._layer_h)

        self.get_logger().info(
            f"ROI in '{self._roi_frame}': x=[{self._x0:.4f},{self._x1:.4f}] "
            f"y=[{self._y0:.4f},{self._y1:.4f}] z=[{self._z0:.4f},{self._z1:.4f}]"
        )
        self.get_logger().info(
            f"Nominal height: layer_index={self._layer_index} * layer_height_m={self._layer_h:.6f} "
            f"= {self._nominal:.6f} m"
        )
        self.get_logger().info(
            f"Topics: depth='{depth_topic}' camera_info='{cam_topic}' "
            f"decimation={self._decim} depth_scale={self._depth_scale}"
        )
        self.get_logger().info(f"roi_stats layout (Float64MultiArray.data): {self.STATS_LAYOUT_LABEL}")

    def _on_cam_info(self, msg: CameraInfo):
        if msg.width <= 0 or msg.height <= 0:
            return
        k = msg.k
        if len(k) < 9:
            return
        fx, fy, cx, cy = float(k[0]), float(k[4]), float(k[2]), float(k[5])
        if fx <= 0 or fy <= 0:
            return
        self._k = (fx, fy, cx, cy)
        self._w, self._h = int(msg.width), int(msg.height)

    def _on_depth(self, msg: Image):
        if self._k is None:
            return
        if msg.encoding not in ("16UC1", "mono16"):
            if not self._warned_encoding:
                self._warned_encoding = True
                self.get_logger().warn(
                    f"Unexpected depth encoding '{msg.encoding}' (expected 16UC1); skipping frames"
                )
            return

        h, w = int(msg.height), int(msg.width)
        if h != self._h or w != self._w:
            return

        fx, fy, cx, cy = self._k
        step = self._decim
        raw = np.frombuffer(msg.data, dtype=np.uint16).reshape((h, w))
        z_m = raw.astype(np.float64) * self._depth_scale
        valid = z_m > 0.0
        invalid_count = int(np.sum(~valid))
        total = h * w
        invalid_ratio = float(invalid_count) / float(total) if total else 1.0

        zs = z_m[::step, ::step]
        val = valid[::step, ::step]
        hh, ww = zs.shape
        # Pixel indices (column u, row v) in the full depth image for each decimated cell.
        cols = np.arange(ww, dtype=np.float64) * float(step)
        rows = np.arange(hh, dtype=np.float64) * float(step)
        uu, vv = np.meshgrid(cols, rows)

        z = zs
        x = (uu - cx) * z / fx
        y = (vv - cy) * z / fy

        mask = val & (z > 0.0)
        if not np.any(mask):
            self._publish_nan_stats(invalid_ratio)
            self._maybe_log(None, None, None, invalid_ratio, 0)
            return

        x = x[mask].ravel()
        y = y[mask].ravel()
        z = z[mask].ravel()
        n = x.shape[0]
        pts = np.stack([x, y, z, np.ones(n, dtype=np.float64)], axis=0)

        try:
            tmsg = self._tf_buffer.lookup_transform(
                self._roi_frame,
                msg.header.frame_id,
                rclpy.time.Time.from_msg(msg.header.stamp),
                timeout=Duration(seconds=self._tf_timeout),
            )
        except tf2_ros.TransformException as ex:
            self.get_logger().warning(f"TF lookup failed ({self._roi_frame} <- {msg.header.frame_id}): {ex}")
            self._publish_nan_stats(invalid_ratio)
            return

        t44 = _transform_stamped_to_mat44(tmsg)
        bed = (t44 @ pts)[:3, :]
        bx, by, bz = bed[0], bed[1], bed[2]

        in_roi = (
            (bx >= self._x0)
            & (bx <= self._x1)
            & (by >= self._y0)
            & (by <= self._y1)
            & (bz >= self._z0)
            & (bz <= self._z1)
        )
        n_roi = int(np.sum(in_roi))
        if n_roi < self._min_pts:
            self._publish_partial(invalid_ratio, n_roi)
            self._maybe_log(None, self._nominal, None, invalid_ratio, n_roi)
            return

        bz_roi = bz[in_roi]
        mean_z = float(np.mean(bz_roi))
        deviation = mean_z - self._nominal
        height_std = float(np.std(bz_roi)) if bz_roi.size > 1 else 0.0

        # Full grid in print_bed for gradient / warping proxy (decimated image plane).
        bx_g = np.full((hh, ww), np.nan, dtype=np.float64)
        by_g = np.full((hh, ww), np.nan, dtype=np.float64)
        bz_g = np.full((hh, ww), np.nan, dtype=np.float64)
        bx_g[mask] = bx
        by_g[mask] = by
        bz_g[mask] = bz
        in_roi_g = (
            (bx_g >= self._x0)
            & (bx_g <= self._x1)
            & (by_g >= self._y0)
            & (by_g <= self._y1)
            & (bz_g >= self._z0)
            & (bz_g <= self._z1)
            & np.isfinite(bz_g)
        )
        h_roi = np.where(in_roi_g, bz_g, np.nan)
        gx = np.abs(np.diff(h_roi, axis=1))
        gy = np.abs(np.diff(h_roi, axis=0))
        mx, my = float(np.nanmean(gx)), float(np.nanmean(gy))
        if not np.isfinite(mx):
            mx = 0.0
        if not np.isfinite(my):
            my = 0.0
        warp_grad = float(np.hypot(mx, my))

        self._pub_mean.publish(Float64(data=mean_z))
        self._pub_nominal.publish(Float64(data=self._nominal))
        self._pub_dev.publish(Float64(data=deviation))
        self._pub_invalid.publish(Float64(data=invalid_ratio))
        self._pub_vol.publish(Float64(data=float(n_roi)))
        self._pub_height_std.publish(Float64(data=height_std))
        self._pub_warp_grad.publish(Float64(data=warp_grad))

        stats = Float64MultiArray(
            layout=MultiArrayLayout(
                dim=[MultiArrayDimension(label="stats", size=7, stride=7)],
                data_offset=0,
            ),
            data=[
                mean_z,
                self._nominal,
                deviation,
                invalid_ratio,
                float(n_roi),
                height_std,
                warp_grad,
            ],
        )
        self._pub_stats.publish(stats)

        self._maybe_log(mean_z, self._nominal, deviation, invalid_ratio, n_roi)

    def _publish_nan_stats(self, invalid_ratio: float):
        nan = float("nan")
        self._pub_mean.publish(Float64(data=nan))
        self._pub_dev.publish(Float64(data=nan))
        self._pub_invalid.publish(Float64(data=invalid_ratio))
        self._pub_vol.publish(Float64(data=0.0))
        self._pub_nominal.publish(Float64(data=self._nominal))
        self._pub_height_std.publish(Float64(data=nan))
        self._pub_warp_grad.publish(Float64(data=nan))
        self._pub_stats.publish(
            Float64MultiArray(
                layout=MultiArrayLayout(
                    dim=[MultiArrayDimension(label="stats", size=7, stride=7)], data_offset=0
                ),
                data=[nan, self._nominal, nan, invalid_ratio, 0.0, nan, nan],
            )
        )

    def _publish_partial(self, invalid_ratio: float, n_roi: int):
        nan = float("nan")
        self._pub_mean.publish(Float64(data=nan))
        self._pub_dev.publish(Float64(data=nan))
        self._pub_invalid.publish(Float64(data=invalid_ratio))
        self._pub_vol.publish(Float64(data=float(n_roi)))
        self._pub_nominal.publish(Float64(data=self._nominal))
        self._pub_height_std.publish(Float64(data=nan))
        self._pub_warp_grad.publish(Float64(data=nan))
        self._pub_stats.publish(
            Float64MultiArray(
                layout=MultiArrayLayout(
                    dim=[MultiArrayDimension(label="stats", size=7, stride=7)], data_offset=0
                ),
                data=[nan, self._nominal, nan, invalid_ratio, float(n_roi), nan, nan],
            )
        )

    def _maybe_log(
        self,
        mean_z: float | None,
        nominal: float | None,
        deviation: float | None,
        invalid_ratio: float,
        n_roi: int,
    ):
        if self._log_period <= 0.0:
            return
        now = self.get_clock().now()
        if (now - self._last_log).nanoseconds / 1e9 < self._log_period:
            return
        self._last_log = now
        if mean_z is None or deviation is None:
            self.get_logger().info(
                f"ROI: invalid_ratio={invalid_ratio:.3f} volume_proxy_pts={n_roi} "
                f"(mean/dev N/A; min_valid={self._min_pts})"
            )
            return
        direction = "high" if deviation > 0 else "low" if deviation < 0 else "on_nominal"
        self.get_logger().info(
            f"ROI: mean_z={mean_z:.6f} m nominal={nominal:.6f} m deviation={deviation:+.6f} m ({direction}) "
            f"invalid_ratio={invalid_ratio:.3f} volume_proxy_pts={n_roi}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = RoiMonitorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
