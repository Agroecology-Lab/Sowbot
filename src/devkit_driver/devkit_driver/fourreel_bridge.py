#!/usr/bin/env python3
"""Publish 4reel stereo depth as a PointCloud2 for Nav2 collision_monitor."""
import contextlib
import http.client

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

from .fourreel_depth import FourReelClient, project


class FourReelBridge(Node):
    """Poll the camera and publish one cloud per new frame.

    Nothing is published while the camera is unreachable, stalled, uncalibrated or mostly
    without depth, so collision_monitor's source_timeout stops the robot.
    """

    def __init__(self):
        """Read parameters and start polling."""
        super().__init__('fourreel_bridge')
        url = self.declare_parameter('url', 'http://192.168.77.1').value
        self._intrinsics = tuple(float(self.declare_parameter(name, 0.0).value) for name in ('fx', 'fy', 'cx', 'cy'))
        if min(self._intrinsics) <= 0.0:
            raise ValueError('set fx, fy, cx, cy for the 160x100 left image in fourreel.yaml')
        self._mount = tuple(float(self.declare_parameter(name, 0.0).value)
                            for name in ('mount_x', 'mount_y', 'mount_z', 'mount_pitch_deg'))
        self._frame_id = self.declare_parameter('frame_id', 'base_link').value
        self._min_valid_fraction = float(self.declare_parameter('min_valid_fraction', 0.05).value)
        source_timeout = self.declare_parameter('source_timeout', 0.5).value
        self._source_timeout_ns = int(source_timeout * 1_000_000_000)
        auto_start = self.declare_parameter('auto_start', True).value
        rate_hz = float(self.declare_parameter('poll_rate_hz', 10.0).value)
        self._client = FourReelClient(url, auto_start=auto_start)
        self._publisher = self.create_publisher(PointCloud2, 'obstacle_points', qos_profile_sensor_data)
        self.create_timer(1.0 / rate_hz, self._poll)

    def _poll(self):
        clock = self.get_clock()
        # The camera supplies no capture timestamp; include the whole HTTP read in the age.
        started = clock.now()
        try:
            depth = self._client.read()
        except (OSError, ValueError, KeyError, http.client.HTTPException) as error:
            self.get_logger().warning(f'4reel read failed: {error}', throttle_duration_sec=5.0)
            return
        if depth is None:
            return
        valid = np.count_nonzero(depth) / depth.size
        if valid < self._min_valid_fraction:
            self.get_logger().warning(f'4reel depth only {valid:.0%} valid', throttle_duration_sec=5.0)
            return
        cloud = self._cloud(project(depth, self._intrinsics, self._mount), started.to_msg())
        age_ns = (clock.now() - started).nanoseconds
        # Match collision_monitor: zero disables expiry, and the limit is inclusive.
        if age_ns < 0 or (self._source_timeout_ns and age_ns > self._source_timeout_ns):
            self.get_logger().warning('4reel acquisition expired', throttle_duration_sec=5.0)
            return
        self._publisher.publish(cloud)

    def _cloud(self, points, stamp) -> PointCloud2:
        cloud = PointCloud2()
        cloud.header.stamp = stamp
        cloud.header.frame_id = self._frame_id
        cloud.height = 1
        cloud.width = len(points)
        cloud.fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, name in enumerate('xyz')]
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = 12 * len(points)
        cloud.data = points.astype('<f4').tobytes()
        cloud.is_dense = True
        return cloud


def main(args=None):  # pragma: no cover
    """Run the bridge until shutdown."""
    rclpy.init(args=args)
    node = FourReelBridge()
    try:
        with contextlib.suppress(KeyboardInterrupt):
            rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':  # pragma: no cover
    main()
