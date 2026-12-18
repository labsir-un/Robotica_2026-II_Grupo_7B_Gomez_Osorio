#!/usr/bin/env python3
"""Utilidad CLI para publicar poses de prueba de codo, unión, tee y tubo PVC en ROS 2 Lyrical."""

from __future__ import annotations

import argparse
import sys
import time

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node


def _make_pose(stamp, x_cm: float, y_cm: float, z_cm: float) -> PoseStamped:
    msg = PoseStamped()
    msg.header.stamp = stamp
    msg.header.frame_id = 'world'
    msg.pose.position.x = x_cm / 100.0
    msg.pose.position.y = y_cm / 100.0
    msg.pose.position.z = z_cm / 100.0
    msg.pose.orientation.w = 1.0
    return msg


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description='Publica poses simuladas de codo, unión, tee y tubo PVC.')
    parser.add_argument('--codo-x', type=float, default=13.5)
    parser.add_argument('--codo-y', type=float, default=-5.0)
    parser.add_argument('--codo-z', type=float, default=6.0)
    parser.add_argument('--union-x', type=float, default=11.5)
    parser.add_argument('--union-y', type=float, default=-1.5)
    parser.add_argument('--union-z', type=float, default=6.0)
    parser.add_argument('--tee-x', type=float, default=16.5)
    parser.add_argument('--tee-y', type=float, default=-2.5)
    parser.add_argument('--tee-z', type=float, default=6.0)
    parser.add_argument('--tubo-x', type=float, default=14.5)
    parser.add_argument('--tubo-y', type=float, default=5.5)
    parser.add_argument('--tubo-z', type=float, default=8.5)
    parser.add_argument('--count', type=int, default=10)
    args = parser.parse_args(sys.argv[1:] if argv is None else argv)

    rclpy.init()
    node = Node('pvc_test_publisher')
    pub_codo = node.create_publisher(PoseStamped, '/vision/codo_pvc', 10)
    pub_union = node.create_publisher(PoseStamped, '/vision/union_pvc', 10)
    pub_tee = node.create_publisher(PoseStamped, '/vision/tee_pvc', 10)
    pub_tubo = node.create_publisher(PoseStamped, '/vision/tubo_pvc', 10)

    time.sleep(0.5)
    for _ in range(max(1, args.count)):
        stamp = node.get_clock().now().to_msg()
        pub_codo.publish(_make_pose(stamp, args.codo_x, args.codo_y, args.codo_z))
        pub_union.publish(_make_pose(stamp, args.union_x, args.union_y, args.union_z))
        pub_tee.publish(_make_pose(stamp, args.tee_x, args.tee_y, args.tee_z))
        pub_tubo.publish(_make_pose(stamp, args.tubo_x, args.tubo_y, args.tubo_z))
        rclpy.spin_once(node, timeout_sec=0.05)
        time.sleep(0.1)

    node.get_logger().info(
        f'Publicadas poses PVC -> Codo=({args.codo_x},{args.codo_y}) | '
        f'Union=({args.union_x},{args.union_y}) | Tee=({args.tee_x},{args.tee_y}) | '
        f'Tubo=({args.tubo_x},{args.tubo_y}) cm'
    )
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
