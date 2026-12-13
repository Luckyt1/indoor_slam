#!/usr/bin/env python3
"""Fuse /scan_merged (dual Livox MID-360) with /scan_depth (Gemini 335 ground fill).

For every angular bin where a fresh /scan_depth reading is finite and closer than
the LiDAR range (or where LiDAR is inf/nan), takes min(r_lidar, r_depth) so:
  1. Low ground obstacles in the MID-360 front blind zone appear immediately in
     /sliding_map, /scan_360, NeuPAN, and map_planner.
  2. LiDAR rays passing OVER a low obstacle stop at r_depth instead of ray-clearing
     the obstacle cell back to FREE.
  3. If /scan_depth is absent or stale (> 0.5 s), passes /scan_merged through 1:1.
"""

import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan


class ScanDepthFusionNode(Node):
    def __init__(self):
        super().__init__("scan_depth_fusion")
        self.declare_parameter("lidar_topic", "/scan_merged")
        self.declare_parameter("depth_topic", "/scan_depth")
        self.declare_parameter("output_topic", "/scan_nav_fused")
        self.declare_parameter("depth_max_age_sec", 0.5)

        lidar_topic = self.get_parameter("lidar_topic").value
        depth_topic = self.get_parameter("depth_topic").value
        output_topic = self.get_parameter("output_topic").value
        self._depth_max_age = float(self.get_parameter("depth_max_age_sec").value)

        self._latest_depth = None
        self._latest_depth_t = 0.0
        self._fused_frames = 0
        self._injected_bins_total = 0
        self._last_log_t = time.monotonic()

        qos_be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._pub = self.create_publisher(LaserScan, output_topic, 5)
        self.create_subscription(LaserScan, depth_topic, self._on_depth, qos_be)
        self.create_subscription(LaserScan, lidar_topic, self._on_lidar, qos_be)
        self.get_logger().info(
            f"[scan_depth_fusion] {lidar_topic} + {depth_topic} -> {output_topic} "
            f"(depth_max_age={self._depth_max_age:.2f}s)"
        )

    def _on_depth(self, msg: LaserScan):
        self._latest_depth = msg
        self._latest_depth_t = time.monotonic()

    def _on_lidar(self, msg: LaserScan):
        now = time.monotonic()
        depth_msg = self._latest_depth
        if depth_msg is None or (now - self._latest_depth_t) > self._depth_max_age:
            self._pub.publish(msg)
            return

        lidar_ranges = np.asarray(msg.ranges, dtype=np.float32).copy()
        n_l = lidar_ranges.size
        if n_l == 0 or msg.angle_increment <= 0.0:
            self._pub.publish(msg)
            return

        depth_ranges = np.asarray(depth_msg.ranges, dtype=np.float32)
        finite = np.isfinite(depth_ranges) & (depth_ranges >= depth_msg.range_min) & (depth_ranges <= depth_msg.range_max)
        injected = 0
        if np.any(finite):
            d_idx = np.nonzero(finite)[0]
            d_vals = depth_ranges[d_idx]
            d_angs = depth_msg.angle_min + d_idx.astype(np.float64) * depth_msg.angle_increment
            # Wrap into [msg.angle_min, msg.angle_min + 2*pi)
            rel = (d_angs - msg.angle_min) % (2.0 * math.pi)
            l_idx = np.rint(rel / msg.angle_increment).astype(np.int32)
            valid_bin = (l_idx >= 0) & (l_idx < n_l)
            if np.any(valid_bin):
                l_idx = l_idx[valid_bin]
                d_vals = d_vals[valid_bin]
                # For bins where LiDAR is NaN/Inf or farther than depth, take depth
                for bi, rv in zip(l_idx.tolist(), d_vals.tolist()):
                    cur = float(lidar_ranges[bi])
                    if (not math.isfinite(cur)) or rv < cur:
                        lidar_ranges[bi] = rv
                        injected += 1

        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = min(float(msg.range_min), float(depth_msg.range_min))
        out.range_max = msg.range_max
        out.ranges = lidar_ranges.tolist()
        out.intensities = list(msg.intensities)
        self._pub.publish(out)

        self._fused_frames += 1
        self._injected_bins_total += injected
        if (now - self._last_log_t) >= 10.0:
            self._last_log_t = now
            self.get_logger().info(
                f"[scan_depth_fusion] fused_frames={self._fused_frames} "
                f"injected_bins={self._injected_bins_total} last_injected={injected}"
            )


def main():
    rclpy.init()
    node = ScanDepthFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
