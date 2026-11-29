#!/usr/bin/env python3
"""Publish frames from a video file as sensor_msgs/Image for testing crop_row_node.

The video file must be accessible inside the Docker container. The easiest
way is to put it in one of the bind-mounted directories:

    cp my_video.mp4 maps/       # or uploads/ or tools/
    ./tools/login.sh            # enter the container
    cd /workspace

Usage (inside the Docker container):
    python3 tools/video_publisher.py maps/my_video.mp4
    python3 tools/video_publisher.py maps/my_video.mp4 --topic /devkit/camera/image_raw
    python3 tools/video_publisher.py maps/my_video.mp4 --no-loop --rate 5

Then, in a second terminal inside the container, launch the row-follow
pipeline in subscribe-only mode:

    ros2 launch sowbot_row_follow crop_row_nav.launch.py \
        use_camera:=false \
        image_topic:=/devkit/camera/image_raw

Visual output is served by web_video_server at:
    http://localhost:8081/stream?topic=/caatinga_vision/row_nav/debug_image
"""
from __future__ import annotations

import argparse
import signal
import sys
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image


class VideoPublisher(Node):
    """Read frames from a video file and publish them as sensor_msgs/Image."""

    def __init__(self, video_path: str, topic: str, loop: bool, rate: float | None) -> None:
        super().__init__('video_publisher')
        self._pub = self.create_publisher(Image, topic, 10)
        self._bridge = CvBridge()
        self._loop = loop
        self._frame_count = 0
        self._paused = False

        self._cap = cv2.VideoCapture(video_path)
        if not self._cap.isOpened():
            raise FileNotFoundError(f"Cannot open video file: {video_path}")

        self._native_fps = self._cap.get(cv2.CAP_PROP_FPS)
        if self._native_fps <= 0:
            self._native_fps = 10.0  # fallback

        self._period = 1.0 / (rate if rate and rate > 0 else self._native_fps)
        self._timer = self.create_timer(self._period, self._publish_frame)

        width = int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        height = int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        frames = int(self._cap.get(cv2.CAP_PROP_FRAME_COUNT))
        self.get_logger().info(
            f'Video: {video_path}  {width}x{height}  {self._native_fps:.1f} fps  '
            f'{frames} frames  topic={topic}  period={self._period:.3f}s  '
            f'loop={loop}'
        )

    def _publish_frame(self) -> None:
        if self._paused:
            return

        ret, frame = self._cap.read()
        if not ret:
            if self._loop:
                self._cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                ret, frame = self._cap.read()
                if not ret:
                    self.get_logger().error('Cannot restart video — shutting down')
                    raise SystemExit(1)
                self.get_logger().info(f'Looped — restarting from frame 0')
            else:
                self.get_logger().info('End of video — shutting down (use --loop to repeat)')
                raise SystemExit(0)

        msg = self._bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        self._pub.publish(msg)

        self._frame_count += 1
        if self._frame_count % 100 == 0:
            pos = self._cap.get(cv2.CAP_PROP_POS_FRAMES)
            total = self._cap.get(cv2.CAP_PROP_FRAME_COUNT)
            self.get_logger().info(f'Frame {self._frame_count}  (video frame {int(pos)}/{int(total)})')

    def destroy_node(self) -> None:
        self._cap.release()
        super().destroy_node()


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description='Publish video frames as ROS 2 sensor_msgs/Image for crop-row testing',
    )
    parser.add_argument(
        'video',
        help='Path to the video file (MP4, AVI, etc. — anything OpenCV can read)',
    )
    parser.add_argument(
        '--topic', '-t',
        default='/devkit/camera/image_raw',
        help='ROS 2 topic to publish images on (default: /devkit/camera/image_raw)',
    )
    parser.add_argument(
        '--loop', '-l',
        action='store_true',
        default=True,
        help='Loop the video endlessly (default).',
    )
    parser.add_argument(
        '--no-loop',
        dest='loop',
        action='store_false',
        help='Publish once and exit.',
    )
    parser.add_argument(
        '--rate', '-r',
        type=float,
        default=None,
        help='Publish rate in Hz (default: use the video native frame rate).',
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> None:
    args = _parse_args(argv)

    if not Path(args.video).is_file():
        print(f'ERROR: video file not found: {args.video}', file=sys.stderr)
        sys.exit(1)

    rclpy.init(args=argv)
    node = VideoPublisher(args.video, args.topic, args.loop, args.rate)

    # Graceful shutdown on Ctrl-C so OpenCV releases the file handle.
    def _on_sigint(signum, frame):
        node.get_logger().info('Shutting down…')
        node.destroy_node()
        rclpy.shutdown()

    signal.signal(signal.SIGINT, _on_sigint)

    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()