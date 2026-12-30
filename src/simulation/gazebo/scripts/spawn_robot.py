#!/usr/bin/env python3
"""Spawn the robot, verifying insertion independently of factory clock jumps."""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from gazebo_msgs.srv import SpawnEntity, GetModelList
from std_msgs.msg import String


def main():
    rclpy.init()
    node=Node('spawn_robot')
    node.declare_parameter('entity','ackermann_robot')
    node.declare_parameter('spawn_y',0.0)
    node.declare_parameter('spawn_z',0.1)
    name=node.get_parameter('entity').value
    descriptions=[]
    sub=node.create_subscription(String,'/robot_description',descriptions.append,
                                QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    deadline=time.monotonic()+60
    result=1
    try:
        while rclpy.ok() and not descriptions and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=0.1)
        if not descriptions: raise RuntimeError('Timed out waiting for robot_description')
        spawn=node.create_client(SpawnEntity,'/spawn_entity')
        if not spawn.wait_for_service(timeout_sec=60): raise RuntimeError('Gazebo spawn service unavailable')
        req=SpawnEntity.Request();req.name=name;req.xml=descriptions[-1].data
        req.initial_pose.position.y=node.get_parameter('spawn_y').value
        req.initial_pose.position.z=float(node.get_parameter('spawn_z').value)
        req.initial_pose.orientation.w=1.0
        future=spawn.call_async(req)
        rclpy.spin_until_future_complete(node,future,timeout_sec=60)
        if not future.done(): raise RuntimeError('Spawn service did not respond')
        response=future.result()
        if not response.success and 'Entity pushed to spawn queue' not in response.status_message:
            raise RuntimeError(response.status_message)
        # Some Gazebo versions time out against /clock while the model's
        # sensor/control plugins are still loading. Do not spawn it twice.
        models=node.create_client(GetModelList,'/get_model_list')
        if not models.wait_for_service(timeout_sec=10): raise RuntimeError('Gazebo model-list service unavailable')
        deadline=time.monotonic()+60
        while rclpy.ok() and time.monotonic()<deadline:
            future=models.call_async(GetModelList.Request())
            rclpy.spin_until_future_complete(node,future,timeout_sec=5)
            if future.done() and future.result().success and name in future.result().model_names:
                node.get_logger().info(f'Confirmed Gazebo model {name}; controllers may start')
                result=0
                break
            rclpy.spin_once(node,timeout_sec=0.1)
        if result: raise RuntimeError('Robot insertion not confirmed before deadline')
    except (RuntimeError,KeyboardInterrupt) as error:
        node.get_logger().error(str(error))
    finally:
        node.destroy_subscription(sub)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    return result


if __name__=='__main__':
    raise SystemExit(main())
