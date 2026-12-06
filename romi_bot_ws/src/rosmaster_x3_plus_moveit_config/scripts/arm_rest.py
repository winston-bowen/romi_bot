#!/usr/bin/env python3
"""Puts the X3 Plus's arm in its rest pose, the carry pose of the parcel delivery, in which the wrist camera looks
ahead: arm_rest.py [seconds to take, 5]

It asks the arm controller's follow_joint_trajectory action, as the supervision does, and waits until the arm is there."""
import signal
import sys

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from trajectory_msgs.msg import JointTrajectoryPoint

# as parcel_manipulator.py's REST
REST = (0., 1.2, -1., -1.4, 0.)


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 5.
    # Ctrl-C stops the arm: rclpy's own handler would shut the context down before the cancel could be sent
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('arm_rest')
    client = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    if not client.wait_for_server(timeout_sec=15.):
        node.get_logger().error('No /arm_controller/follow_joint_trajectory: is the robot up?')
        sys.exit(1)
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = [f'arm_joint{i}' for i in range(1, 6)]
    goal.trajectory.points = [JointTrajectoryPoint(
        positions=list(REST), time_from_start=Duration(sec=int(seconds), nanosec=int(seconds % 1 * 1e9)))]
    sent = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, sent)
    handle = sent.result()
    if not handle.accepted:
        node.get_logger().error('The arm controller did not accept the goal')
        sys.exit(1)
    interrupted = []
    signal.signal(signal.SIGINT, lambda *_: interrupted.append(True))
    done = handle.get_result_async()
    while not done.done() and not interrupted:
        rclpy.spin_once(node, timeout_sec=0.2)
    if interrupted:
        rclpy.spin_until_future_complete(node, handle.cancel_goal_async(), timeout_sec=2.)
        node.get_logger().warn('Interrupted: the arm was told to stop')
        sys.exit(130)
    result = done.result()
    if result.status != GoalStatus.STATUS_SUCCEEDED:
        node.get_logger().error(f'The arm did not reach its rest pose (status {result.status}, '
                                f'error {result.result.error_code}: {result.result.error_string})')
        sys.exit(1)
    node.get_logger().info('The arm is in its rest pose')
    rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:  # before the arm has been asked to move
        sys.exit(130)
