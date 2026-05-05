#!/usr/bin/env python3
# Copyright 2026 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


LEFT_JOINTS = [f"openarm_left_joint{i}" for i in range(1, 8)]
RIGHT_JOINTS = [f"openarm_right_joint{i}" for i in range(1, 8)]

# (name, left_positions, right_positions, time_from_start_sec)
POSES = [
    ("home",     [0.0]*7,                                 [0.0]*7,                                 3.0),
    ("hands_up", [0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0],     [0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0],     3.0),
    ("twist_a",  [0.5, 0.5, -0.3, 1.5, 0.5, 0.3, 0.0],    [-0.5, -0.5, 0.3, 1.5, -0.5, -0.3, 0.0], 3.0),
    ("twist_b",  [-0.5, -0.5, 0.3, 1.0, -0.5, -0.3, 0.0], [0.5, 0.5, -0.3, 1.0, 0.5, 0.3, 0.0],    3.0),
    ("home",     [0.0]*7,                                 [0.0]*7,                                 3.0),
]


def make_goal(joint_names, positions, t_sec):
    pt = JointTrajectoryPoint()
    pt.positions = list(positions)
    pt.time_from_start = Duration(sec=int(t_sec), nanosec=int((t_sec % 1) * 1e9))

    traj = JointTrajectory()
    traj.joint_names = list(joint_names)
    traj.points = [pt]

    goal = FollowJointTrajectory.Goal()
    goal.trajectory = traj
    return goal


class P2PTester(Node):
    def __init__(self):
        super().__init__("test_p2p")
        self.left = ActionClient(
            self, FollowJointTrajectory,
            "/left_joint_trajectory_controller/follow_joint_trajectory",
        )
        self.right = ActionClient(
            self, FollowJointTrajectory,
            "/right_joint_trajectory_controller/follow_joint_trajectory",
        )
        self.get_logger().info("Waiting for trajectory controllers...")
        self.left.wait_for_server()
        self.right.wait_for_server()
        self.get_logger().info("Controllers ready.")

    def go(self, name, left_q, right_q, t_sec):
        self.get_logger().info(f"-> {name} (T={t_sec}s)")
        lf = self.left.send_goal_async(make_goal(LEFT_JOINTS, left_q, t_sec))
        rf = self.right.send_goal_async(make_goal(RIGHT_JOINTS, right_q, t_sec))
        rclpy.spin_until_future_complete(self, lf)
        rclpy.spin_until_future_complete(self, rf)

        l_handle = lf.result()
        r_handle = rf.result()
        if not l_handle.accepted or not r_handle.accepted:
            self.get_logger().error("Goal rejected by controller")
            return False

        l_res = l_handle.get_result_async()
        r_res = r_handle.get_result_async()
        rclpy.spin_until_future_complete(self, l_res)
        rclpy.spin_until_future_complete(self, r_res)

        ok = (l_res.result().result.error_code == 0
              and r_res.result().result.error_code == 0)
        if not ok:
            self.get_logger().error(
                f"Trajectory failed: left={l_res.result().result.error_code} "
                f"right={r_res.result().result.error_code}")
        return ok


def main():
    rclpy.init()
    node = P2PTester()
    try:
        for name, lq, rq, t in POSES:
            if not node.go(name, lq, rq, t):
                break
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
