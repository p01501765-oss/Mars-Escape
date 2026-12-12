#!/usr/bin/env python3
"""Recognize ground samples from the downward Gazebo RGB camera."""

import argparse
import math
from time import monotonic

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


def color_blobs(image, encoding):
    import cv2

    conversion = cv2.COLOR_RGB2HSV if encoding == 'rgb8' else cv2.COLOR_BGR2HSV
    hsv = cv2.cvtColor(image, conversion)
    ranges = {'red': ((0, 10), (170, 179)), 'green': ((37, 87),), 'blue': ((94, 132),)}
    for color, intervals in ranges.items():
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lo, hi in intervals:
            mask |= cv2.inRange(hsv, (lo, 125, 55), (hi, 255, 255))
        count, _, sizes, centers = cv2.connectedComponentsWithStats(mask)
        candidates = [i for i in range(1, count)
                      if 12 <= sizes[i, cv2.CC_STAT_AREA] <= .04 * mask.size]
        if candidates:
            index = max(candidates, key=lambda i: sizes[i, cv2.CC_STAT_AREA])
            yield color, tuple(float(v) for v in centers[index])


def point_on_sample_plane(u, v, width, height, base_z, sample_plane_z, camera_y=.40):
    """Project a pixel to a specified horizontal plane with a level base."""
    depth = base_z + .55 - sample_plane_z
    if not math.isfinite(depth) or depth <= 0:
        raise ValueError('Sample plane must lie below the camera')
    focal = width / (2 * math.tan(.60))
    return (.25 - (v - (height - 1) / 2) * depth / focal,
            camera_y - (u - (width - 1) / 2) * depth / focal,
            sample_plane_z - base_z)


class TargetDetector(Node):
    def __init__(self, color=None):
        super().__init__('mars_target_detector')
        self.result = None
        self.last_image = None
        self.max_pixels = 0
        self.color = color
        self.create_subscription(Image, '/target/image_raw', self.on_image, 10)

    def on_image(self, message):
        if message.encoding not in ('rgb8', 'bgr8'):
            return
        data = np.frombuffer(message.data, dtype=np.uint8)
        if data.size < message.height * message.step:
            return
        image = data.reshape(message.height, message.step)[:, :message.width * 3]
        image = image.reshape(message.height, message.width, 3)
        self.last_image = image.copy()
        if self.color:
            blobs = dict(color_blobs(image, message.encoding))
            if self.color in blobs:
                self.result = (*blobs[self.color], message.width, message.height)
            return
        red, green, blue = (image[:, :, i].astype(np.int16)
                            for i in ((0, 1, 2) if message.encoding == 'rgb8' else (2, 1, 0)))
        orange = ((red > 140) & (red > green * 1.6) & (green > 15)
                  & (green < 150) & (blue < 100))
        ys, xs = np.nonzero(orange)
        self.max_pixels = max(self.max_pixels, len(xs))
        if len(xs) >= 12:
            self.result = (len(xs), float(np.median(xs)), float(np.median(ys)),
                           message.width, message.height)


def detect(timeout=8.0):
    node = TargetDetector()
    try:
        deadline = monotonic() + timeout
        while monotonic() < deadline and node.result is None:
            rclpy.spin_once(node, timeout_sec=.2)
        if node.result is None:
            raise RuntimeError(f'No orange ground sample detected in /target/image_raw '
                               f'(largest orange count {node.max_pixels})')
        count, x, y, width, height = node.result
        node.get_logger().info(
            f'TARGET DETECTED: orange sample, pixels={count}, '
            f'image centroid=({x:.1f}, {y:.1f}) in {width}x{height}'
        )
        return node.result
    finally:
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--color', required=True, choices=('red', 'green', 'blue'))
    parser.add_argument('--base-z', type=float, default=.27)
    parser.add_argument('--sample-plane-z', type=float, default=.045)
    parser.add_argument('--me332-stairs', action='store_true', help='Use the official bonus camera mount')
    args = parser.parse_args()
    rclpy.init()
    node = TargetDetector(args.color)
    try:
        deadline = monotonic() + 8
        while node.result is None and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
        if node.result is None:
            print(f'COLOR FAIL: {args.color} not detected in /target/image_raw', flush=True)
            return 1
        u, v, width, height = node.result
        x, y, z = point_on_sample_plane(u, v, width, height, args.base_z, args.sample_plane_z,
                                        -.40 if args.me332_stairs else .40)
        print(f'COLOR: {args.color} pixel=({u:.1f}, {v:.1f}) '
              f'estimated base point=({x:.3f}, {y:.3f}, {z:.3f}) m', flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
