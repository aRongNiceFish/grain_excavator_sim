"""Submit the SDF plan to the standard trajectory action, in assembled coordinates."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Bool, Float64
from trajectory_msgs.msg import JointTrajectoryPoint


def goal_for(plan):
    goal = FollowJointTrajectory.Goal()
    path = goal.trajectory
    path.joint_names = ['swing_joint', 'boom_joint', 'arm_joint', 'bucket_joint']
    stages = [list(map(float, s.text.split())) for s in plan.findall('stage')]
    zero = stages[0][1:]
    elapsed = 0.
    for _ in range(int(plan.findtext('cycles'))):
        for duration, *angles in stages:
            elapsed += duration
            path.points.append(JointTrajectoryPoint(
                positions=[v-offset for v, offset in zip(angles, zero)],
                velocities=[0.]*4, time_from_start=Duration(seconds=elapsed).to_msg()))
    return goal


def main():
    plan = ET.parse(Path(sys.argv[1])).find(".//plugin[@name='grain_cycle']")
    goal = goal_for(plan)
    rclpy.init()
    node = rclpy.create_node('grain_trajectory')
    client = ActionClient(node, FollowJointTrajectory, '/upper_arm_controller/follow_joint_trajectory')
    progress = node.create_publisher(Float64, '/grain/trajectory_time', 1)
    stop = False

    def estop(msg):
        nonlocal stop
        stop |= msg.data

    def feedback(msg):
        elapsed = msg.feedback.desired.time_from_start
        progress.publish(Float64(data=elapsed.sec+elapsed.nanosec*1e-9))

    node.create_subscription(Bool, '/grain/estop', estop, 1)
    while rclpy.ok() and not client.wait_for_server(timeout_sec=1.):
        rclpy.spin_once(node, timeout_sec=0.)
    if not rclpy.ok():
        return
    pending = client.send_goal_async(goal, feedback_callback=feedback)
    rclpy.spin_until_future_complete(node, pending)
    if not rclpy.ok():
        return
    handle = pending.result()
    if not handle.accepted:
        raise RuntimeError('Trajectory rejected')
    result = handle.get_result_async()
    cancelling = False
    while rclpy.ok() and not result.done():
        rclpy.spin_once(node, timeout_sec=.1)
        if stop and not cancelling:
            handle.cancel_goal_async()
            cancelling = True
    if rclpy.ok():
        reply = result.result()
        success = reply.status == GoalStatus.STATUS_SUCCEEDED
        progress.publish(Float64(data=1e9 if success else -2.))
        node.get_logger().info(f'Trajectory status {reply.status}: {reply.result.error_string}')
        progress.wait_for_all_acked(Duration(seconds=.5))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
