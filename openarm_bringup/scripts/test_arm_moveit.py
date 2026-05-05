#!/usr/bin/env python3

import math
import sys
import time

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, RobotState
from moveit_msgs.srv import GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker


class OpenArmMoveItTest(Node):
    def __init__(self, side, reach_level):
        super().__init__(f"openarm_moveit_test_{side}")
        self.side = side
        self.reach_level = reach_level
        self.group_name = f"{self.side}_arm"

        self.joint_names = [
            f"openarm_{self.side}_joint1",
            f"openarm_{self.side}_joint2",
            f"openarm_{self.side}_joint3",
            f"openarm_{self.side}_joint4",
            f"openarm_{self.side}_joint5",
            f"openarm_{self.side}_joint6",
            f"openarm_{self.side}_joint7",
        ]

        self.action_client = ActionClient(self, MoveGroup, "move_action")
        self.ik_client = self.create_client(GetPositionIK, "compute_ik")
        self.marker_pub = self.create_publisher(
            Marker, f"test_markers_moveit_{self.side}", 10
        )

        self.get_logger().info(
            f"Initialized MoveIt Test for {self.side} arm, reach level: {self.reach_level}"
        )

    def get_cartesian_pose(self, step):
        pose = Pose()

        # Reach distance from base
        dist = 0.25
        if self.reach_level == "more":
            dist = 0.35
        elif self.reach_level == "more_more":
            dist = 0.45

        # Base Y is +/- 0.031. Target should be close to base Y for Step 1
        y_base = 0.1 if self.side == "left" else -0.1
        z_level = 0.65  # Close to base height 0.698

        if step == 1:
            # Up + Reach Forward
            pose.position.x = dist
            pose.position.y = y_base
            pose.position.z = z_level
        elif step == 2:
            # Side (Move outward)
            side_offset = 0.15 if self.side == "left" else -0.15
            pose.position.x = dist
            pose.position.y = y_base + side_offset
            pose.position.z = z_level
        elif step == 3:
            # Back (Centered)
            pose.position.x = dist
            pose.position.y = y_base
            pose.position.z = z_level
        elif step == 4:
            # Home
            pose.position.x = 0.1
            pose.position.y = y_base
            pose.position.z = 0.4

        # Simpler orientation: Pointing forward (+X)
        # For a horizontal arm, this is often neutral
        pose.orientation.w = 1.0

        return pose

    def call_ik(self, pose):
        if not self.ik_client.wait_for_service(timeout_sec=5.0):
            return None

        req = GetPositionIK.Request()
        req.ik_request.group_name = self.group_name
        req.ik_request.pose_stamped.header.frame_id = "openarm_body_link0"
        req.ik_request.pose_stamped.header.stamp = self.get_clock().now().to_msg()
        req.ik_request.pose_stamped.pose = pose
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout.sec = 1  # Allow 1 second for IK

        # Help IK with a seed (current home)
        seed_state = RobotState()
        seed_state.joint_state = JointState()
        seed_state.joint_state.name = self.joint_names
        seed_state.joint_state.position = [0.0] * 7
        req.ik_request.robot_state = seed_state

        future = self.ik_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()

        if res.error_code.val == 1:
            return res.solution.joint_state
        else:
            # Try again with a different orientation if neutral fails
            # Pointing slightly down
            pose.orientation.y = 0.2588
            pose.orientation.w = 0.9659
            req.ik_request.pose_stamped.pose = pose
            future = self.ik_client.call_async(req)
            rclpy.spin_until_future_complete(self, future)
            res = future.result()
            if res.error_code.val == 1:
                return res.solution.joint_state

            self.get_logger().error(
                f"IK failed for {self.side} with error code {res.error_code.val}"
            )
            return None

    def publish_marker(self, step, pose):
        marker = Marker()
        marker.header.frame_id = "openarm_body_link0"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = f"test_points_moveit_{self.side}"
        marker.id = step
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose = pose
        marker.scale.x = 0.05
        marker.scale.y = 0.05
        marker.scale.z = 0.05
        marker.color.a = 0.8
        if self.side == "left":
            marker.color.g = 1.0
            marker.color.b = 1.0
        else:
            marker.color.r = 1.0
            marker.color.b = 1.0
        self.marker_pub.publish(marker)

    def move_to_joints(self, joint_state):
        goal_msg = MoveGroup.Goal()
        req = goal_msg.request
        req.group_name = self.group_name
        req.num_planning_attempts = 10
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.2
        req.max_acceleration_scaling_factor = 0.2

        req.start_state = RobotState()
        req.start_state.is_diff = True

        constraints = Constraints()
        for name, pos in zip(joint_state.name, joint_state.position):
            if name in self.joint_names:
                jc = JointConstraint()
                jc.joint_name = name
                jc.position = pos
                jc.tolerance_above = 0.05  # Increased tolerance
                jc.tolerance_below = 0.05
                jc.weight = 1.0
                constraints.joint_constraints.append(jc)
        req.goal_constraints.append(constraints)
        return self.action_client.send_goal_async(goal_msg)


def main(args=None):
    rclpy.init(args=args)

    side = None
    reach = "normal"

    if len(sys.argv) > 1:
        side = sys.argv[1]
    if len(sys.argv) > 2:
        reach = sys.argv[2]

    if side not in ["left", "right", "both"]:
        print("\nSelect arm to test (MoveIt):")
        print("1) Left Arm")
        print("2) Right Arm")
        print("3) Both Arms")
        choice = input("Choice (1-3): ")
        if choice == "1":
            side = "left"
        elif choice == "2":
            side = "right"
        elif choice == "3":
            side = "both"
        else:
            return

    if reach not in ["normal", "more", "more_more"]:
        print("\nSelect reach level:")
        print("1) Normal")
        print("2) More")
        print("3) More More")
        choice = input("Choice (1-3): ")
        if choice == "1":
            reach = "normal"
        elif choice == "2":
            reach = "more"
        elif choice == "3":
            reach = "more_more"

    sides_to_test = [side] if side != "both" else ["left", "right"]
    nodes = [OpenArmMoveItTest(s, reach) for s in sides_to_test]

    try:
        for node in nodes:
            if not node.action_client.wait_for_server(timeout_sec=5.0):
                node.get_logger().error(
                    f"MoveGroup action server for {node.side} not found!"
                )
                return

        steps = [1, 2, 3, 4]
        for step in steps:
            print(f"\n--- EXECUTING STEP {step} ---")
            futures = []
            for node in nodes:
                pose = node.get_cartesian_pose(step)
                node.publish_marker(step, pose)
                joint_state = node.call_ik(pose)
                if joint_state:
                    futures.append((node, node.move_to_joints(joint_state)))
                else:
                    node.get_logger().error(f"IK failed for {node.side} step {step}")

            # Wait for goals
            for node, future in futures:
                rclpy.spin_until_future_complete(node, future)

            # Wait for results
            for node, future in futures:
                handle = future.result()
                if handle and handle.accepted:
                    res_future = handle.get_result_async()
                    rclpy.spin_until_future_complete(node, res_future)
                    node.get_logger().info(f"Step {step} completed.")

            time.sleep(1.0)

    except KeyboardInterrupt:
        pass
    finally:
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
