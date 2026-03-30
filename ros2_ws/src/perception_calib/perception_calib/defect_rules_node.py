#!/usr/bin/env python3
"""Fuse ROI stats, depth quality, and map→camera TF: drift / warping / deposition rules with graded alerts."""
from __future__ import annotations

import json
import math
from collections import deque

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, String
import tf2_ros


# Alert levels: 0=ok, 1=info, 2=warn, 3=crit
_LEVEL_NAMES = ("ok", "info", "warn", "crit")


def _finite(x: float | None) -> bool:
    return x is not None and math.isfinite(x)


class DefectRulesNode(Node):
    """Observation gating (invalid depth + temporal variance) and graded geometric defect rules."""

    def __init__(self):
        super().__init__("defect_rules")

        self.declare_parameter("map_frame", "map")
        self.declare_parameter("camera_frame", "camera_link")
        self.declare_parameter("tf_lookup_timeout_sec", 0.5)
        self.declare_parameter("poll_tf_period_sec", 0.1)
        self.declare_parameter("drift_origin_delay_sec", 0.5)

        self.declare_parameter("drift_xy_warn_m", 0.02)
        self.declare_parameter("drift_xy_crit_m", 0.05)
        self.declare_parameter("drift_z_warn_m", 0.015)
        self.declare_parameter("drift_z_crit_m", 0.04)

        self.declare_parameter("dep_height_warn_m", 0.0008)
        self.declare_parameter("dep_height_crit_m", 0.002)
        self.declare_parameter("dep_volume_under_ratio", 0.75)
        self.declare_parameter("dep_volume_over_ratio", 1.25)
        self.declare_parameter("volume_baseline_median_samples", 30)

        self.declare_parameter("warp_std_warn_m", 0.0015)
        self.declare_parameter("warp_std_crit_m", 0.004)
        self.declare_parameter("warp_grad_warn_m", 0.0008)
        self.declare_parameter("warp_grad_crit_m", 0.0025)

        self.declare_parameter("max_invalid_depth_ratio", 0.35)
        self.declare_parameter("max_mean_height_temporal_variance_m2", 2.5e-7)
        self.declare_parameter("temporal_history_length", 12)
        self.declare_parameter("min_samples_for_temporal_var", 5)

        self.declare_parameter("topic_measured_mean_height", "/roi_monitor/measured_mean_height_m")
        self.declare_parameter("topic_height_deviation", "/roi_monitor/height_deviation_m")
        self.declare_parameter("topic_invalid_ratio", "/roi_monitor/invalid_depth_ratio")
        self.declare_parameter("topic_volume_proxy", "/roi_monitor/volume_proxy_points")
        self.declare_parameter("topic_height_std", "/roi_monitor/height_std_m")
        self.declare_parameter("topic_warp_grad", "/roi_monitor/warping_gradient_proxy_m")

        self._map_frame = self.get_parameter("map_frame").get_parameter_value().string_value
        self._cam_frame = self.get_parameter("camera_frame").get_parameter_value().string_value
        self._tf_timeout = self.get_parameter("tf_lookup_timeout_sec").get_parameter_value().double_value
        self._drift_origin_delay_sec = self.get_parameter("drift_origin_delay_sec").get_parameter_value().double_value

        self._drift_xy_w = self.get_parameter("drift_xy_warn_m").get_parameter_value().double_value
        self._drift_xy_c = self.get_parameter("drift_xy_crit_m").get_parameter_value().double_value
        self._drift_z_w = self.get_parameter("drift_z_warn_m").get_parameter_value().double_value
        self._drift_z_c = self.get_parameter("drift_z_crit_m").get_parameter_value().double_value

        self._dep_hw = self.get_parameter("dep_height_warn_m").get_parameter_value().double_value
        self._dep_hc = self.get_parameter("dep_height_crit_m").get_parameter_value().double_value
        self._dep_vol_under_r = self.get_parameter("dep_volume_under_ratio").get_parameter_value().double_value
        self._dep_vol_over_r = self.get_parameter("dep_volume_over_ratio").get_parameter_value().double_value
        self._vol_base_n = max(5, int(self.get_parameter("volume_baseline_median_samples").get_parameter_value().integer_value))

        self._w_std_w = self.get_parameter("warp_std_warn_m").get_parameter_value().double_value
        self._w_std_c = self.get_parameter("warp_std_crit_m").get_parameter_value().double_value
        self._w_g_w = self.get_parameter("warp_grad_warn_m").get_parameter_value().double_value
        self._w_g_c = self.get_parameter("warp_grad_crit_m").get_parameter_value().double_value

        self._max_inv = self.get_parameter("max_invalid_depth_ratio").get_parameter_value().double_value
        self._max_var = self.get_parameter("max_mean_height_temporal_variance_m2").get_parameter_value().double_value
        self._hist_len = max(2, int(self.get_parameter("temporal_history_length").get_parameter_value().integer_value))
        self._min_var_samples = max(2, int(self.get_parameter("min_samples_for_temporal_var").get_parameter_value().integer_value))

        t_mh = self.get_parameter("topic_measured_mean_height").get_parameter_value().string_value
        t_hd = self.get_parameter("topic_height_deviation").get_parameter_value().string_value
        t_ir = self.get_parameter("topic_invalid_ratio").get_parameter_value().string_value
        t_vp = self.get_parameter("topic_volume_proxy").get_parameter_value().string_value
        t_hs = self.get_parameter("topic_height_std").get_parameter_value().string_value
        t_wg = self.get_parameter("topic_warp_grad").get_parameter_value().string_value

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._mean_hist: deque[float] = deque(maxlen=self._hist_len)
        self._vol_hist_for_base: deque[float] = deque(maxlen=self._vol_base_n)

        self._origin: tuple[float, float, float] | None = None
        self._drift_xy_m = 0.0
        self._drift_z_m = 0.0
        self._tf_seen = False
        self._startup_time = self.get_clock().now()
        self._drift_origin_armed = False
        self._last_log_level = -1

        self._last_mean: float | None = None
        self._last_dev: float | None = None
        self._last_inv: float | None = None
        self._last_vol: float | None = None
        self._last_std: float | None = None
        self._last_grad: float | None = None

        self._pub_alert = self.create_publisher(String, "~/defect_alert", 10)
        self._pub_sensor_ok = self.create_publisher(Bool, "~/sensor_reliable", 10)
        self._pub_level = self.create_publisher(Float64, "~/alert_level", 10)

        self.create_subscription(Float64, t_mh, self._on_mean, 10)
        self.create_subscription(Float64, t_hd, self._on_dev, 10)
        self.create_subscription(Float64, t_ir, self._on_inv, 10)
        self.create_subscription(Float64, t_vp, self._on_vol, 10)
        self.create_subscription(Float64, t_hs, self._on_std, 10)
        self.create_subscription(Float64, t_wg, self._on_grad, 10)

        poll = self.get_parameter("poll_tf_period_sec").get_parameter_value().double_value
        self._timer = self.create_timer(max(0.05, poll), self._on_tf_timer)

        self.get_logger().info(
            f"defect_rules: map='{self._map_frame}' camera='{self._cam_frame}' "
            f"gate invalid<={self._max_inv:.3f} var<={self._max_var:.2e}"
        )

    def _on_mean(self, msg: Float64):
        v = float(msg.data)
        if _finite(v):
            self._last_mean = v
            self._mean_hist.append(v)
        self._evaluate()

    def _on_dev(self, msg: Float64):
        v = float(msg.data)
        self._last_dev = v if _finite(v) else None
        self._evaluate()

    def _on_inv(self, msg: Float64):
        self._last_inv = float(msg.data)
        self._evaluate()

    def _on_vol(self, msg: Float64):
        v = float(msg.data)
        if _finite(v) and v > 0.0:
            self._last_vol = v
        self._evaluate()

    def _on_std(self, msg: Float64):
        v = float(msg.data)
        self._last_std = v if _finite(v) else None
        self._evaluate()

    def _on_grad(self, msg: Float64):
        v = float(msg.data)
        self._last_grad = v if _finite(v) else None
        self._evaluate()

    def _on_tf_timer(self):
        now = self.get_clock().now()
        age = (now - self._startup_time).nanoseconds / 1e9
        if age >= self._drift_origin_delay_sec:
            self._drift_origin_armed = True

        try:
            tmsg: TransformStamped = self._tf_buffer.lookup_transform(
                self._map_frame,
                self._cam_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=self._tf_timeout),
            )
        except tf2_ros.TransformException:
            return

        self._tf_seen = True
        tr = tmsg.transform.translation
        px, py, pz = float(tr.x), float(tr.y), float(tr.z)
        if self._origin is None:
            if self._drift_origin_armed:
                self._origin = (px, py, pz)
                self.get_logger().info(
                    f"Drift origin set in '{self._map_frame}': ({px:.4f}, {py:.4f}, {pz:.4f})"
                )
            return

        ox, oy, oz = self._origin
        dx, dy, dz = px - ox, py - oy, pz - oz
        self._drift_xy_m = float(math.hypot(dx, dy))
        self._drift_z_m = float(abs(dz))
        self._evaluate()

    def _temporal_variance(self) -> float | None:
        if len(self._mean_hist) < self._min_var_samples:
            return None
        vals = list(self._mean_hist)
        m = sum(vals) / len(vals)
        var = sum((x - m) ** 2 for x in vals) / len(vals)
        return float(var)

    def _volume_baseline(self) -> float | None:
        if len(self._vol_hist_for_base) < max(5, self._vol_base_n // 3):
            return None
        s = sorted(self._vol_hist_for_base)
        return float(s[len(s) // 2])

    def _evaluate(self):
        if self._last_inv is None:
            return

        inv = self._last_inv
        var_m = self._temporal_variance()
        bad_inv = inv > self._max_inv
        bad_var = var_m is not None and var_m > self._max_var
        sensor_reliable = not bad_inv and not bad_var

        codes: list[str] = []

        # --- Drift (TF vs origin) ---
        drift_lvl = 0
        if self._tf_seen and self._origin is not None:
            if self._drift_xy_m >= self._drift_xy_c or self._drift_z_m >= self._drift_z_c:
                drift_lvl = 3
                codes.append("DRIFT_CRIT")
            elif self._drift_xy_m >= self._drift_xy_w or self._drift_z_m >= self._drift_z_w:
                drift_lvl = 2
                codes.append("DRIFT_WARN")

        # --- Deposition (height deviation + volume vs rolling median) ---
        dep_lvl = 0
        dep_over = False
        dep_under = False
        vol_base = self._volume_baseline()
        if _finite(self._last_dev) and self._last_vol is not None and vol_base is not None:
            dev = float(self._last_dev)
            vol = float(self._last_vol)
            if dev >= self._dep_hc and vol >= vol_base * self._dep_vol_over_r * 0.9:
                dep_lvl = max(dep_lvl, 3)
                dep_over = True
                codes.append("DEP_OVER_CRIT")
            elif dev <= -self._dep_hc and vol <= vol_base * self._dep_vol_under_r * 1.1:
                dep_lvl = max(dep_lvl, 3)
                dep_under = True
                codes.append("DEP_UNDER_CRIT")
            elif dev >= self._dep_hw and vol >= vol_base * 0.85:
                dep_lvl = max(dep_lvl, 2)
                dep_over = True
                codes.append("DEP_OVER_WARN")
            elif dev <= -self._dep_hw and vol <= vol_base * self._dep_vol_under_r:
                dep_lvl = max(dep_lvl, 2)
                dep_under = True
                codes.append("DEP_UNDER_WARN")

        # --- Warping ---
        warp_lvl = 0
        if self._last_std is not None and self._last_grad is not None:
            ws, wg = float(self._last_std), float(self._last_grad)
            if ws >= self._w_std_c or wg >= self._w_g_c:
                warp_lvl = 3
                codes.append("WARP_CRIT")
            elif ws >= self._w_std_w or wg >= self._w_g_w:
                warp_lvl = 2
                codes.append("WARP_WARN")

        geom_max = max(drift_lvl, dep_lvl, warp_lvl)
        suppressed: list[str] = []
        if not sensor_reliable:
            suppressed.append("GEOM_SUPPRESSED_BAD_OBS")
            if bad_inv:
                codes.append("SENSOR_HIGH_INVALID_DEPTH")
            if bad_var:
                codes.append("SENSOR_HIGH_TEMPORAL_VAR")
        elif self._last_vol is not None and _finite(self._last_dev):
            self._vol_hist_for_base.append(float(self._last_vol))

        obs_lvl = 0
        if bad_inv or bad_var:
            obs_lvl = 2
        effective_geom = geom_max if sensor_reliable else 0
        final_level = max(effective_geom, obs_lvl)

        payload = {
            "level": int(final_level),
            "level_name": _LEVEL_NAMES[min(3, final_level)],
            "sensor_reliable": sensor_reliable,
            "observation": {
                "invalid_depth_ratio": inv,
                "mean_height_temporal_variance_m2": var_m,
                "max_invalid_threshold": self._max_inv,
                "max_temporal_variance_threshold_m2": self._max_var,
            },
            "drift_m": {
                "xy": self._drift_xy_m,
                "z": self._drift_z_m,
                "tf_available": self._tf_seen and self._origin is not None,
            },
            "deposition": {
                "over": dep_over,
                "under": dep_under,
                "volume_baseline_points": vol_base,
            },
            "warping": {
                "height_std_m": self._last_std,
                "gradient_proxy_m": self._last_grad,
            },
            "codes": codes,
            "suppressed": suppressed,
            "raw_geometric_level": int(geom_max),
            "effective_geometric_level": int(effective_geom),
        }

        self._pub_alert.publish(String(data=json.dumps(payload, separators=(",", ":"))))
        self._pub_sensor_ok.publish(Bool(data=sensor_reliable))
        self._pub_level.publish(Float64(data=float(final_level)))

        if final_level != self._last_log_level:
            self._last_log_level = final_level
            if final_level >= 2:
                self.get_logger().warning(f"defect alert level={final_level} codes={codes}")
            elif final_level == 1:
                self.get_logger().info(f"defect info level={final_level} codes={codes}")


def main(args=None):
    rclpy.init(args=args)
    node = DefectRulesNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
