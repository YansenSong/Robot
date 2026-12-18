#!/usr/bin/env python3
"""Exercise real mini.world, controllers, native MID360, FAST-LIO, TF and PCD export.
Source install/setup.bash first. Uses isolated ROS domain 88 / Gazebo port 11488.
"""
import argparse
import json
import math
import os
import re
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
import yaml

parser=argparse.ArgumentParser()
parser.add_argument('--output',type=Path)
parser.add_argument('--loop-closure', action='store_true')
parser.add_argument('--check-reset', action='store_true')
args=parser.parse_args()
output=args.output.resolve() if args.output else Path(tempfile.mkdtemp(prefix='ackermann-fastlio-smoke-'))
if args.output:
    output.mkdir(parents=True,exist_ok=False)
os.environ.update(ROS_DOMAIN_ID='88', GAZEBO_MASTER_URI='http://127.0.0.1:11488',
                  ROS_LOG_DIR=str(output/'roslogs'), GAZEBO_MODEL_DATABASE_URI='')
with socket.socket() as port:
    port.bind(('127.0.0.1',11488))  # fail immediately if another test owns the port

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from gazebo_msgs.msg import ModelStates
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
from rclpy.qos import qos_profile_sensor_data
from better_fastlio2.srv import SaveMap,SavePose

world=ET.parse(Path(get_package_share_directory('simulation'))/'gazebo/worlds/mini/mini.world')
plugin=ET.SubElement(world.getroot().find('world'),'plugin',
                     name='validation_state',filename='libgazebo_ros_state.so')
ET.SubElement(ET.SubElement(plugin,'ros'),'namespace').text='/gazebo'
ET.SubElement(plugin,'update_rate').text='20'
world_file=output/'mini.world'; world.write(world_file)
config=Path(get_package_share_directory('better_fastlio2'))/'config/mid360_sim.yaml'
if args.loop_closure:
    # Short replay: accelerate only the test's revisit gate, not production defaults.
    params=yaml.safe_load(config.read_text())
    params['/**']['ros__parameters']['loop.historyKeyframeSearchTimeDiff']=3.0
    params['/**']['ros__parameters']['loop.historyKeyframeSearchRadius']=0.7
    config=output/'loop_validation.yaml';config.write_text(yaml.safe_dump(params))
log=(output/'mapping.log').open('w')
process=subprocess.Popen(['ros2','launch','robot_bringup','mapping.launch.py',
                          'gui:=false','use_rviz:=false',f'world:={world_file}',
                          f'map_directory:={output / "session"}', f'mapping_config:={config}',
                          f'software_stop_state_file:={output / "software_stop.json"}',
                          f'loop_closure:={str(args.loop_closure).lower()}'],
                         stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
rclpy.init()
node=rclpy.create_node('mid360_mapping_validation')
odoms=[]; base=[]; clouds=[]; truth=[]
def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
def odometry(msg):
    assert msg.header.frame_id=='map' and msg.child_frame_id=='livox_imu_link'
    p=msg.pose.pose.position; q=msg.pose.pose.orientation
    assert all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w))
    assert abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<1e-4
    odoms.append((stamp(msg),p.x,p.y,p.z))
def tf(msg):
    for t in msg.transforms:
        if t.child_frame_id=='base_link':
            assert t.header.frame_id=='odom'
            p=t.transform.translation
            base.append((stamp(t),p.x,p.y,p.z))
def model(msg):
    if 'ackermann_robot' in msg.name:
        p=msg.pose[msg.name.index('ackermann_robot')].position
        truth.append((p.x,p.y,p.z))
def cloud(msg):
    assert msg.header.frame_id=='map' and msg.width*msg.height>0
    clouds.append((stamp(msg),msg.width*msg.height))
subscriptions=[node.create_subscription(Odometry,'/Odometry',odometry,10),
               node.create_subscription(TFMessage,'/tf',tf,100),
               node.create_subscription(ModelStates,'/gazebo/model_states',model,qos_profile_sensor_data),
               node.create_subscription(PointCloud2,'/cloud_registered',cloud,qos_profile_sensor_data)]
command=node.create_publisher(Twist,'/cmd_vel',10)
summary={}
def spin_until(condition,timeout=90):
    deadline=time.monotonic()+timeout
    while not condition():
        assert process.poll() is None, 'Mapping launch exited; inspect mapping.log'
        if time.monotonic()>deadline:raise TimeoutError(f'No progress: odom={len(odoms)}, tf={len(base)}, truth={len(truth)}, cloud={len(clouds)}')
        rclpy.spin_once(node,timeout_sec=0.05)
def drive(speed,yaw_rate,seconds):
    start=odoms[-1][0]
    deadline=time.monotonic()+120
    while odoms[-1][0]-start<seconds:
        assert time.monotonic()<deadline,'Simulation/estimator stopped advancing'
        msg=Twist();msg.linear.x=speed;msg.angular.z=yaw_rate
        command.publish(msg)
        rclpy.spin_once(node,timeout_sec=0.04)
def call(kind,name,resolution):
    client=node.create_client(kind,name)
    assert client.wait_for_service(timeout_sec=10),name
    request=kind.Request(); request.destination=str(output/'export');request.resolution=resolution
    future=client.call_async(request)
    spin_until(future.done,timeout=30)
    response=future.result();node.destroy_client(client)
    return response.success
try:
    spin_until(lambda: len(odoms)>=12 and len(base)>=12 and len(truth)>=10 and len(clouds)>=10)
    start_base=np.array(base[-1][1:]);start_truth=np.array(truth[-1])
    drive(0.25,0.0,4.0)
    drive(0.0,0.0,1.0)
    drive(-0.25,0.0,4.0)
    drive(0.0,0.0,1.0)
    # Exercise steering and lever-arm handling as well as straight travel.
    drive(0.2,0.12,3.0)
    drive(0.0,0.0,1.0)
    estimated=np.array(base[-1][1:])-start_base
    actual=np.array(truth[-1])-start_truth
    error=float(np.linalg.norm(estimated[:2]-actual[:2]))
    traveled=max(float(np.linalg.norm(np.array(p[:2])-start_truth[:2])) for p in truth)
    assert traveled>0.5,('Vehicle never moved through the manual command mux',traveled)
    assert error<0.3,('Short-run FAST-LIO vs Gazebo displacement error',error,estimated,actual)
    assert all(b[0]>a[0] for a,b in zip(odoms,odoms[1:])), 'Nonmonotonic odometry'
    assert not call(SaveMap,'/save_map',-0.1),'Invalid resolution accepted'
    assert call(SaveMap,'/save_map',0.2),'Map save failed'
    assert call(SavePose,'/save_pose',0.0),'Pose save failed'
    pcd=output/'export/GlobalMap.pcd'
    with pcd.open('rb') as stream:
        header={}
        while True:
            line=stream.readline().decode('ascii').strip()
            if not line or line.startswith('#'):continue
            key,*values=line.split();header[key]=values
            if key=='DATA':break
        assert header['DATA']==['binary']
        dtype=[]
        for i,(name,size,kind,count) in enumerate(zip(header['FIELDS'],header['SIZE'],header['TYPE'],header['COUNT'])):
            code={'F':'f','U':'u','I':'i'}[kind]+size
            dtype.append((name if name!='_' else f'pad{i}',code,int(count)))
        points=np.frombuffer(stream.read(),dtype=np.dtype(dtype),count=int(header['POINTS'][0]))
    xyz=np.column_stack([points[a].reshape(-1) for a in ('x','y','z')])
    assert len(xyz)>1000 and np.isfinite(xyz).all()
    # Starting base frame origin: the floor should be near -spawned base height,
    # not shifted by either the LiDAR-to-IMU or IMU-to-base mounting distance.
    floor_z=float(np.percentile(xyz[:,2],1))
    assert abs(floor_z+start_truth[2])<0.025,('Exported floor is in the wrong frame',floor_z,start_truth)
    assert len((output/'export/optimized_pose.txt').read_text().splitlines())>=3
    before=len(odoms);drive(0.0,0.0,2.0)
    assert len(odoms)>=before+5,'Mapping did not continue after save'
    summary=dict(odometry=len(odoms),registered_clouds=len(clouds),base_tf=len(base),
                 max_displacement_m=traveled,estimated_displacement=estimated.tolist(),
                 gazebo_displacement=actual.tolist(),displacement_error_m=error,
                 map_points=len(xyz),floor_z=floor_z,initial_gazebo_base=start_truth.tolist(),loop_closure=args.loop_closure,
                 export=str(output/'export'))
    if args.check_reset:
        subprocess.run(['gz','world','-r'],check=True,timeout=10)
        deadline=time.monotonic()+10
        stopped=False
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=0.1)
            text=(output/'mapping.log').read_text()
            if 'restart mapping to begin a new map session' in text and re.search(r'\[fastlio_sam_mapping-\d+\]: process has finished cleanly',text):
                stopped=True
                break
        assert stopped,'Mapping did not stop cleanly after a clock rollback'
        assert pcd.is_file(),'Clock reset removed the saved map'
        summary['clock_rollback_stops_mapping']=True
finally:
    command.publish(Twist())
    node.destroy_node();rclpy.shutdown()
    if process.poll() is None:
        os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=30)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGTERM)
            try:process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=5)
    log.close()
    summary['launch_exit_code']=process.returncode
    summary['loop_matches']=Path(output/'mapping.log').read_text().count('[ICP Regiteration success')
    (output/'summary.json').write_text(json.dumps(summary,indent=2))
if args.loop_closure:
    assert summary['loop_matches']>0,'No independent loop accepted; inspect mapping.log'
print(json.dumps(summary,indent=2),flush=True)
print(f'PASS: MID-360 mapping integration; logs and exports: {output}',flush=True)
