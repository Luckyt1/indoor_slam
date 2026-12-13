#!/usr/bin/env python3
"""Remove car2 body returns before scan projection, in level LiDAR coordinates."""

import math

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import dtype_from_fields
from tf2_ros import Buffer, TransformException, TransformListener


def filter_cloud(cloud, cloud_to_base, lidar_origin, bounds):
    """Mask in the level frame; keep original point records and acquisition time."""
    dtype = dtype_from_fields(cloud.fields, point_step=cloud.point_step)
    dtype = dtype.newbyteorder(">" if cloud.is_bigendian else "<")
    points = np.ndarray(
        shape=(cloud.height, cloud.width), dtype=dtype, buffer=cloud.data,
        strides=(cloud.row_step, cloud.point_step),
    )
    xyz = np.stack([points[axis] for axis in ("x", "y", "z")], axis=-1)
    q = cloud_to_base.rotation
    quaternion = np.array([q.x, q.y, q.z], dtype=np.float64)
    # Unit-quaternion rotation, applied only to the mask coordinates.
    rotated = xyz + 2.0 * np.cross(
        quaternion, np.cross(quaternion, xyz) + q.w * xyz)
    translation = cloud_to_base.translation
    relative = rotated + np.array([
        translation.x - lidar_origin.x,
        translation.y - lidar_origin.y,
        translation.z - lidar_origin.z,
    ])
    x_min, x_max, y_min, y_max = bounds
    # Float32 sensor coordinates and TF arithmetic round exact body edges.
    epsilon = 1e-6
    inside = (
        (relative[..., 0] >= x_min - epsilon) & (relative[..., 0] <= x_max + epsilon)
        & (relative[..., 1] >= y_min - epsilon) & (relative[..., 1] <= y_max + epsilon)
    )
    keep = ~inside & np.isfinite(xyz).all(axis=-1)
    # Select whole byte records, including padding and fields not used above.
    records = np.ndarray(
        shape=(cloud.height, cloud.width, cloud.point_step), dtype=np.uint8,
        buffer=cloud.data, strides=(cloud.row_step, cloud.point_step, 1),
    )
    data = records[keep].tobytes()
    width = int(np.count_nonzero(keep))
    return PointCloud2(
        header=cloud.header, height=1, width=width, fields=cloud.fields,
        is_bigendian=cloud.is_bigendian, point_step=cloud.point_step,
        row_step=width * cloud.point_step, data=data, is_dense=True,
    )


class CloudSelfFilter(Node):
    def __init__(self):
        super().__init__("cloud_self_filter")
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.lidar_frame = self.declare_parameter("lidar_frame", "lidar_mapping").value
        self.bounds = tuple(self.declare_parameter(name, value).value for name, value in (
            ("x_min", -0.4), ("x_max", 0.4), ("y_min", -0.2), ("y_max", 0.6),
        ))
        if (not all(math.isfinite(value) for value in self.bounds)
                or self.bounds[0] >= self.bounds[1] or self.bounds[2] >= self.bounds[3]):
            raise ValueError("self-filter bounds must be finite, ordered meters")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(PointCloud2, "/cloud_registered", 1)
        self.subscription = self.create_subscription(
            PointCloud2, "/cloud_registered_unfiltered", self.on_cloud,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.get_logger().info(
            f"Self-filter relative to {self.lidar_frame}, axes of {self.base_frame}: "
            f"x=[{self.bounds[0]}, {self.bounds[1]}], "
            f"y=[{self.bounds[2]}, {self.bounds[3]}] m")

    def on_cloud(self, cloud):
        try:
            stamp = Time.from_msg(cloud.header.stamp)
            timeout = Duration(seconds=0.05)
            cloud_to_base = self.buffer.lookup_transform(
                self.base_frame, cloud.header.frame_id, stamp, timeout).transform
            lidar_to_base = self.buffer.lookup_transform(
                self.base_frame, self.lidar_frame, stamp, timeout).transform
            output = filter_cloud(
                cloud, cloud_to_base, lidar_to_base.translation, self.bounds)
        except (TransformException, ValueError, TypeError, KeyError, AssertionError) as exc:
            # Never leak unfiltered data when the geometry cannot be established.
            self.get_logger().warning(f"Dropping cloud: {exc}", throttle_duration_sec=5.0)
            return
        self.publisher.publish(output)


def main():
    rclpy.init()
    node = CloudSelfFilter()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
