#!/usr/bin/env python3

import math
import sys
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import Marker


class OpenArmDirectTest(Node):
    def __init__(self, side, reach_level):
        super().__init__(f"openarm_direct_test_{side}")
        self.side = side  # 'left' or 'right'
        self.reach_level = reach_level  # 'normal', 'more', 'more_more'

        self.joint_names = [
            f"openarm_{self.side}_joint1",
            f"openarm_{self.side}_joint2",
            f"openarm_{self.side}_joint3",
            f"openarm_{self.side}_joint4",
            f"openarm_{self.side}_joint5",
            f"openarm_{self.side}_joint6",
            f"openarm_{self.side}_joint7",
        ]

        controller_name = f"{self.side}_joint_trajectory_controller"
        self.action_client = ActionClient(
            self, FollowJointTrajectory, f"/{controller_name}/follow_joint_trajectory"
        )

        self.marker_pub = self.create_publisher(Marker, f"test_markers_{self.side}", 10)

        self.get_logger().info(
            f"Initialized Direct Test for {self.side} arm, reach level: {self.reach_level}"
        )

    def get_joint_positions(self, step):
        # Base values (mostly for left arm)
        j1 = 0.0
        j2 = 0.0
        j3 = 0.0
        j4 = 0.0
        j5 = 0.0
        j6 = 0.0
        j7 = 0.0

        if step == 0 or step == 4:
            # Home
            pass
        elif step == 1:
            # Up + Reach Forward
            if self.reach_level == "normal":
                j2 = -0.5
                j4 = 1.0
            elif self.reach_level == "more":
                j2 = -0.8
                j4 = 1.2
            elif self.reach_level == "more_more":
                j2 = -1.1
                j4 = 1.5
        elif step == 2:
            # Side (Move Left/Right)
            if self.reach_level == "normal":
                j2 = -0.5
                j4 = 1.0
            elif self.reach_level == "more":
                j2 = -0.8
                j4 = 1.2
            elif self.reach_level == "more_more":
                j2 = -1.1
                j4 = 1.5
            j1 = 0.6  # Standard side movement
        elif step == 3:
            # Back (Return to forward)
            if self.reach_level == "normal":
                j2 = -0.5
                j4 = 1.0
            elif self.reach_level == "more":
                j2 = -0.8
                j4 = 1.2
            elif self.reach_level == "more_more":
                j2 = -1.1
                j4 = 1.5
            j1 = 0.0

        # ADJUST SIGNS FOR RIGHT ARM (Correcting the "opposite direction" issue)
        if self.side == "right":
            # Joint 1: Left arm positive moves left (+Y),
            # Right arm needs negative to move right (-Y).
            j1 = -j1

            # Joint 2: Left arm lift is negative (limit [-3.3, 0.1]),
            # Right arm lift is positive (limit [-0.1, 3.3]).
            j2 = -j2

            # Joint 4: Both arms have same limit [0, 2.4], usually no flip needed
            # unless axis is mirrored. Let's keep it same for now.

            # Joint 6: Usually flip if axis is mirrored
            j6 = -j6

        return [j1, j2, j3, j4, j5, j6, j7]

    def publish_marker(self, step, positions):
        marker = Marker()
        marker.header.frame_id = "openarm_body_link0"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = f"test_points_{self.side}"
        marker.id = step
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        # Estimation of EE position for markers
        r = (
            0.3
            if self.reach_level == "normal"
            else (0.4 if self.reach_level == "more" else 0.5)
        )
        j1 = positions[0]

        marker.pose.position.x = r * math.cos(j1)
        marker.pose.position.y = r * math.sin(j1) + (
            0.2 if self.side == "left" else -0.2
        )
        marker.pose.position.z = 0.5

        marker.scale.x = 0.05
        marker.scale.y = 0.05
        marker.scale.z = 0.05
        marker.color.a = 0.8
        if self.side == "left":
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
        else:
            marker.color.r = 0.0
            marker.color.g = 0.0
            marker.color.b = 1.0

        self.marker_pub.publish(marker)

    def send_goal(self, step):
        positions = self.get_joint_positions(step)
        self.publish_marker(step, positions)

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = self.joint_names
        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start.sec = 5
        goal_msg.trajectory.points = [point]

        self.get_logger().info(f"Step {step}: Sending goal...")
        return self.action_client.send_goal_async(goal_msg)


def main(args=None):
    rclpy.init(args=args)

    # CLI / Interactive selection
    side = None
    reach = "normal"

    if len(sys.argv) > 1:
        side = sys.argv[1]
    if len(sys.argv) > 2:
        reach = sys.argv[2]

    if side not in ["left", "right", "both"]:
        print("\nSelect arm to test:")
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
            print("Invalid choice.")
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
    nodes = []
    for s in sides_to_test:
        nodes.append(OpenArmDirectTest(s, reach))

    try:
        # Wait for all servers
        for node in nodes:
            node.get_logger().info("Waiting for action server...")
            if not node.action_client.wait_for_server(timeout_sec=5.0):
                node.get_logger().error(f"Action server for {node.side} not found!")
                return

        steps = [1, 2, 3, 4]
        for step in steps:
            print(f"\n--- EXECUTING STEP {step} ---")
            futures = []
            for node in nodes:
                futures.append((node, node.send_goal(step)))

            # Wait for goals to be accepted
            for node, future in futures:
                rclpy.spin_until_future_complete(node, future)
                handle = future.result()
                if not handle.accepted:
                    node.get_logger().error(f"Goal for {node.side} rejected!")
                    return

            # Wait for results
            result_futures = []
            for node, future in futures:
                handle = future.result()
                result_futures.append((node, handle.get_result_async()))

            for node, res_future in result_futures:
                rclpy.spin_until_future_complete(node, res_future)
                node.get_logger().info(f"Step {step} completed.")

            time.sleep(2.0)

    except KeyboardInterrupt:
        pass
    finally:
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
