#!/usr/bin/env python3
"""Closed-loop kinematic simulator for the two MPC controllers (own addition).

The repo's odometry_simulator.py publishes a fixed motion and ignores cmd_vel,
so it cannot close the loop. This node integrates the kinematic model that the
controller itself assumes (scripts/robot_model.py), with an optional error of the
speed gain and a first-order lag, and publishes /odom at 10 Hz.
"""
import argparse
import csv
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node

# shell speed / cmd_vel.linear.x, yaw rate / cmd_vel.angular.z
MODELS = {
    # mpc_controller/scripts/robot_model.py
    "16cm": (1.712063, 1.0),
    # nmpc_acados: model per wheel speed, divided by the node's conversion
    "25cm": (2 * 0.027835412 / 0.017, 0.161031312 * 0.125 / 0.017),
}


class Plant(Node):
    """Unicycle driven by /cmd_vel."""

    def __init__(self, args):
        super().__init__("closed_loop_plant")
        self.gain_v, self.gain_w = MODELS[args.robot]
        self.gain_v *= args.gain
        self.lag = args.lag
        self.x = self.y = self.yaw = self.v = self.w = 0.0
        self.cmd = None
        self.path = None
        self.rows = []
        self.steps = 0
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Path, args.path_topic, self.on_path, 1)
        self.pub = self.create_publisher(Odometry, "/odom", 10)
        self.create_timer(0.02, self.step)

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x * self.gain_v, msg.angular.z * self.gain_w)

    def on_path(self, msg):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def step(self):
        dt = 0.02
        if self.cmd is not None:
            k = 1.0 if self.lag <= 0 else dt / (self.lag + dt)
            self.v += k * (self.cmd[0] - self.v)
            self.w += k * (self.cmd[1] - self.w)
            self.x += self.v * math.cos(self.yaw) * dt
            self.y += self.v * math.sin(self.yaw) * dt
            self.yaw += self.w * dt
        self.steps += 1
        if self.steps % 5:
            return
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2)
        self.pub.publish(msg)
        if self.cmd is not None:
            self.rows.append((len(self.rows) * 0.1, self.x, self.y))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", choices=sorted(MODELS), required=True)
    parser.add_argument("--path-topic", required=True)
    parser.add_argument("--gain", type=float, default=1.0)
    parser.add_argument("--lag", type=float, default=0.0)
    parser.add_argument("--seconds", type=float, default=80.0)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    rclpy.init()
    plant = Plant(args)
    end = plant.get_clock().now().nanoseconds + int(args.seconds * 1e9)
    while plant.get_clock().now().nanoseconds < end:
        rclpy.spin_once(plant, timeout_sec=0.1)
    with open(args.out, "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(["time", "position.x", "position.y"])
        writer.writerows(plant.rows)
    plant.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
