#!/usr/bin/env python3
"""Alias compatible con pxp_yolo_node del proyecto Jazzy, migrado a ROS 2 Lyrical para PVC."""

import rclpy

from pincher_vision.pvc_vision_node import PvcVisionNode


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PvcVisionNode(node_name='pxp_yolo_node', default_detector_mode='yolo')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
