#!/usr/bin/env python3
"""Record FAST-LIO odometry and its last accumulated map until the bag ends."""
import argparse
import csv
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2


class Recorder(Node):
    """Keeps /Odometry poses, the recorded /odom and the last /Laser_map."""

    def __init__(self):
        super().__init__("lio_recorder")
        self.rows = []
        self.cloud = None
        self.sizes = []
        self.last = None
        self.create_subscription(Odometry, "/Odometry", self.on_odom, 50)
        self.create_subscription(PointCloud2, "/Laser_map", self.on_map, 2)

    def on_odom(self, msg):
        p, s = msg.pose.pose.position, msg.header.stamp
        self.rows.append((s.sec + s.nanosec * 1e-9, p.x, p.y, p.z))
        self.last = time.monotonic()

    def on_map(self, msg):
        self.cloud = msg
        stamp = msg.header.stamp
        self.sizes.append((stamp.sec + stamp.nanosec * 1e-9, msg.width * msg.height))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", required=True)
    parser.add_argument("--map", required=True, help="output .npy (N x 3)")
    parser.add_argument("--idle", type=float, default=8.0)
    parser.add_argument("--start-timeout", type=float, default=60.0)
    args = parser.parse_args()
    rclpy.init()
    node = Recorder()
    begin = time.monotonic()
    while True:
        rclpy.spin_once(node, timeout_sec=0.2)
        now = time.monotonic()
        if node.last is None and now - begin > args.start_timeout:
            break
        if node.last is not None and now - node.last > args.idle:
            break
    with open(args.csv, "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["time", "position.x", "position.y", "position.z"])
        writer.writerows(node.rows)
    if node.cloud is not None:
        msg = node.cloud
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        raw = raw.reshape(-1, msg.point_step)[:, :12]
        np.save(args.map, raw.copy().view(np.float32))
        np.savetxt(args.map + ".sizes.csv", node.sizes, fmt="%.6f", delimiter=",")
    print(f"recorded {len(node.rows)} poses")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
