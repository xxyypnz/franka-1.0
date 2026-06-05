#!/usr/bin/env python3
"""
Move FR3 to a known home joint configuration via MoveIt2.

Usage:
  source /opt/ros/humble/setup.bash
  source /home/data/pnz/real_robot/colcon_ws/install/setup.bash
  python3 /home/data/pnz/workspace/fr3_go_home.py

The script reads home_joints from:
  /home/data/pnz/real_robot/config/camera.yaml

It only talks to MoveIt2's /move_action. Terminal 1 must already be running:
  ros2 launch anygrasp_fr3_moveit moveit_user_flange.launch.py robot_ip:=172.16.0.2
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import List

import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, Constraints, JointConstraint


DEFAULT_CONFIG = Path('/home/data/pnz/real_robot/config/camera.yaml')
DEFAULT_HOME = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
DEFAULT_JOINT_NAMES = [f'fr3_joint{i}' for i in range(1, 8)]


class Fr3HomeNode(Node):
    def __init__(self, move_group: str, base_frame: str, velocity: float, acceleration: float):
        super().__init__('fr3_go_home_once')
        self.move_group = move_group
        self.base_frame = base_frame
        self.velocity = max(0.0, min(float(velocity), 0.10))
        self.acceleration = max(0.0, min(float(acceleration), 0.10))
        self.client = ActionClient(self, MoveGroup, '/move_action')

    def wait_ready(self, timeout_sec: float = 15.0) -> bool:
        self.get_logger().info('Waiting for MoveIt /move_action ...')
        ok = self.client.wait_for_server(timeout_sec=timeout_sec)
        if ok:
            self.get_logger().info('MoveIt /move_action is ready.')
        else:
            self.get_logger().error('MoveIt /move_action is not available. Start terminal 1 first.')
        return ok

    def move_home(self, joint_names: List[str], joints: List[float], timeout_sec: float = 60.0) -> bool:
        if len(joint_names) != 7 or len(joints) != 7:
            raise ValueError('FR3 home move requires exactly 7 joint names and 7 joint values.')

        constraints = Constraints()
        constraints.name = 'fr3_home_joint_goal'
        for name, value in zip(joint_names, joints):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(value)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)

        req = MotionPlanRequest()
        req.group_name = self.move_group
        req.num_planning_attempts = 10
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = self.velocity
        req.max_acceleration_scaling_factor = self.acceleration
        req.workspace_parameters.header.frame_id = self.base_frame
        req.workspace_parameters.min_corner.x = -1.0
        req.workspace_parameters.min_corner.y = -1.0
        req.workspace_parameters.min_corner.z = 0.02
        req.workspace_parameters.max_corner.x = 1.5
        req.workspace_parameters.max_corner.y = 1.5
        req.workspace_parameters.max_corner.z = 1.5
        req.goal_constraints.append(constraints)

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 3

        self.get_logger().info(
            'Sending FR3 home goal: [' + ', '.join(f'{v:.3f}' for v in joints) + ']'
        )
        self.get_logger().info(
            f'Speed scaling: velocity={self.velocity:.3f}, acceleration={self.acceleration:.3f}'
        )

        send_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        if not send_future.done():
            self.get_logger().error('Timed out while sending MoveGroup goal.')
            return False

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error('MoveGroup rejected the home goal.')
            return False

        self.get_logger().info('MoveGroup accepted the goal. Waiting for result ...')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=timeout_sec)
        if not result_future.done():
            self.get_logger().error(f'Home motion timed out after {timeout_sec:.0f}s.')
            try:
                goal_handle.cancel_goal_async()
            except Exception:
                pass
            return False

        result = result_future.result().result
        code = int(result.error_code.val)
        if code == 1:
            self.get_logger().info('FR3 reached home successfully.')
            return True

        self.get_logger().error(f'Home motion failed. MoveItErrorCode={code}')
        return False


def load_config(path: Path):
    if not path.exists():
        return {}, {}
    raw = yaml.safe_load(path.read_text()) or {}
    return raw.get('robot', {}) or {}, raw.get('safety', {}) or {}


def parse_args():
    ap = argparse.ArgumentParser(description='Move Franka FR3 to home joints via MoveIt2.')
    ap.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    ap.add_argument('--yes', action='store_true', help='Skip interactive confirmation.')
    ap.add_argument('--velocity', type=float, default=None, help='Velocity scaling, capped at 0.10.')
    ap.add_argument('--acceleration', type=float, default=None, help='Acceleration scaling, capped at 0.10.')
    ap.add_argument('--timeout', type=float, default=60.0)
    return ap.parse_args()


def main() -> int:
    args = parse_args()
    robot_cfg, _ = load_config(args.config)

    joints = robot_cfg.get('home_joints', DEFAULT_HOME)
    joint_names = DEFAULT_JOINT_NAMES
    move_group = robot_cfg.get('move_group', 'fr3_arm')
    base_frame = robot_cfg.get('base_frame', 'fr3_link0')
    velocity = args.velocity if args.velocity is not None else robot_cfg.get('velocity_scaling', 0.04)
    acceleration = args.acceleration if args.acceleration is not None else robot_cfg.get('acceleration_scaling', 0.04)

    if len(joints) != 7:
        print(f'Invalid home_joints in {args.config}: expected 7 values, got {len(joints)}', file=sys.stderr)
        return 2

    print('FR3 home target:')
    for name, value in zip(joint_names, joints):
        print(f'  {name}: {float(value): .4f} rad')
    print(f'Move group: {move_group}')
    print(f'Base frame: {base_frame}')

    if not args.yes:
        ans = input('Move FR3 to this home pose now? [y/N]: ').strip().lower()
        if ans not in ('y', 'yes'):
            print('Cancelled.')
            return 1

    rclpy.init()
    node = Fr3HomeNode(move_group, base_frame, velocity, acceleration)
    try:
        if not node.wait_ready():
            return 3
        ok = node.move_home(joint_names, [float(v) for v in joints], timeout_sec=args.timeout)
        return 0 if ok else 4
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
