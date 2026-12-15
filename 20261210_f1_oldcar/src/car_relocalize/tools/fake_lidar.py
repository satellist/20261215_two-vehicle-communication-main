#!/usr/bin/env python3
"""假雷達（+ 假 IMU）：把一台「靜止的車」放在地圖上的某個位置，發布它會看到的 /scan。不需要車。

    python3 fake_lidar.py --map map.yaml --random 3                 # 隨機位置（種子 3）
    python3 fake_lidar.py --map map.yaml --pose 1.0 2.0 0.5 --imu   # 指定位置，另外發 IMU
會發布固定 TF base_link→laser（和 base_link→imu），並印出車子真正的位置，用來驗證重定位。
"""
import argparse
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import StaticTransformBroadcaster

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from car_relocalize import poses  # noqa: E402
from car_relocalize.core import GridMap  # noqa: E402
from car_relocalize.simscan import random_free_pose, raycast  # noqa: E402


def tf(parent, child, x, y, z, yaw, stamp):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
    t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return t


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--map', required=True)
    p.add_argument('--pose', type=float, nargs=3, metavar=('X', 'Y', 'YAW'))
    p.add_argument('--random', type=int, default=None)
    p.add_argument('--laser', type=float, nargs=3, default=[0.275, 0.0, 0.0369])
    p.add_argument('--fov', type=float, default=270.0)
    p.add_argument('--beams', type=int, default=541)
    p.add_argument('--max-range', type=float, default=8.0)
    p.add_argument('--noise', type=float, default=0.01)
    p.add_argument('--imu', action='store_true', help='發布 /sensors/imu/raw（50 Hz）和 TF base_link→imu')
    a = p.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    grid = GridMap.from_yaml(a.map)
    rng = np.random.default_rng(a.random or 0)
    base = tuple(a.pose) if a.pose else random_free_pose(grid, rng)
    laser = poses.compose(base, tuple(a.laser))
    print(f'TRUE_POSE {base[0]:.3f} {base[1]:.3f} {base[2]:.4f}', flush=True)

    rclpy.init()
    node = rclpy.create_node('fake_lidar')
    stb = StaticTransformBroadcaster(node)
    now = node.get_clock().now().to_msg()
    tfs = [tf('base_link', 'laser', a.laser[0], a.laser[1], 0.12, a.laser[2], now)]
    if a.imu:
        tfs.append(tf('base_link', 'imu', -0.1, 0.0, 0.12, 0.0, now))
    stb.sendTransform(tfs)
    pub = node.create_publisher(LaserScan, '/scan', 10)
    pub_imu = node.create_publisher(Imu, '/sensors/imu/raw', 50) if a.imu else None

    def scan():
        r, a0, da = raycast(grid, laser, a.fov, a.beams, a.max_range, a.noise, rng)
        m = LaserScan()
        m.header.stamp, m.header.frame_id = node.get_clock().now().to_msg(), 'laser'
        m.angle_min, m.angle_increment, m.angle_max = a0, da, a0 + da * (len(r) - 1)
        m.range_min, m.range_max = 0.06, a.max_range
        m.scan_time, m.time_increment = 0.1, 0.0
        m.ranges = [float(v) for v in r]
        pub.publish(m)

    def imu():
        m = Imu()
        m.header.stamp, m.header.frame_id = node.get_clock().now().to_msg(), 'imu'
        m.linear_acceleration.z = 9.80665
        m.orientation.w = 1.0
        pub_imu.publish(m)

    node.create_timer(0.1, scan)
    if a.imu:
        node.create_timer(0.02, imu)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
