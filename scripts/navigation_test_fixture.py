"""Synthetic nav_status messages shared by ROS 2 mission and inspection tests."""
import json

from nav_status.msg import NavigationExecution
from rclpy.time import Time


def navigation_message(manager):
    msg = NavigationExecution()
    msg.execution_id = manager.navigation_execution_id
    msg.goal.header.frame_id = "map"
    msg.goal.header.stamp = Time(nanoseconds=manager.goal_sent_ns).to_msg()
    msg.stamp = manager.get_clock().now().to_msg()
    path_ns = manager.goal_sent_ns + 1_000_000
    msg.path_stamp = Time(nanoseconds=path_ns).to_msg()
    target = manager._navigation_target()
    pose = msg.goal.pose
    pose.position.x, pose.position.y = float(target["x"]), float(target["y"])
    pose.orientation.z, pose.orientation.w = float(target["z"]), float(target["w"])
    msg.result_json = json.dumps({
        "source": "nav_status", "policy_version": 1, "verified": True,
        "execution_id": msg.execution_id, "goal_stamp_ns": manager.goal_sent_ns,
        "path_stamp_ns": path_ns, "target": target, "observed_pose": target,
        "pose_frame": "map", "linear_speed": 0.0, "stable_stop_seconds": 1.0,
    })
    return msg
