#!/usr/bin/env python3
"""Save one downward-camera frame for detector debugging."""

import sys
from time import monotonic

from PIL import Image
import rclpy

from target_detection import TargetDetector


def main():
    rclpy.init()
    node = TargetDetector()
    try:
        deadline = monotonic() + 10
        while node.last_image is None and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
        if node.last_image is None:
            raise RuntimeError('No /target/image_raw frame received')
        Image.fromarray(node.last_image).save(sys.argv[1])
        print(f'Saved frame; max orange pixels: {node.max_pixels}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
