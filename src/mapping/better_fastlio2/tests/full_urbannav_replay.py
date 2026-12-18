#!/usr/bin/env python3
"""Full UrbanNav 2 rosbag2 replay through the native better_fastlio2 Humble node."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
from scipy.spatial.transform import Rotation


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def cloud_array(msg):
    formats = {1:'i1', 2:'u1', 3:'<i2', 4:'<u2', 5:'<i4', 6:'<u4', 7:'<f4', 8:'<f8'}
    fields = {f.name:f for f in msg.fields}
    names = ('x','y','z','intensity')
    dtype = np.dtype({'names':names,
                      'formats':[formats[fields[n].datatype] for n in names],
                      'offsets':[fields[n].offset for n in names],
                      'itemsize':msg.point_step})
    points = np.ndarray((msg.width * msg.height,), dtype=dtype, buffer=bytes(msg.data))
    out = np.empty(len(points), dtype=[('x','<f4'),('y','<f4'),('z','<f4'),('intensity','<f4')])
    for name in names:
        out[name] = points[name]
    xyz = np.column_stack((out['x'],out['y'],out['z']))
    if not np.isfinite(xyz).all():
        raise RuntimeError('Registered point cloud contains nonfinite points')
    return out


class Collector(Node):
    def __init__(self, folder, stride, extrinsic_t, extrinsic_r):
        super().__init__('better_fastlio2_urbannav_collector')
        self.folder = folder
        self.stride = stride
        self.t_il = np.asarray(extrinsic_t, dtype=float)
        self.r_il = Rotation.from_matrix(np.asarray(extrinsic_r, dtype=float).reshape(3,3))
        self.counts = {'input_scans':0, 'input_imu':0, 'odometry':0,
                       'registered_scans':0, 'matched':0, 'map_chunks':0}
        self.poses = {}
        self.clouds = {}
        self.input_stamps = []
        self.last_output = time.monotonic()
        self.trajectory = (folder/'trajectory.tum').open('w')
        self.trajectory_imu = (folder/'trajectory_imu.tum').open('w')
        self.frame_file = (folder/'per_frame.csv').open('w', newline='')
        self.frame_csv = csv.writer(self.frame_file)
        self.frame_csv.writerow(['stamp_ns','point_count','x','y','z'])
        sensor_qos = QoSProfile(depth=80, reliability=ReliabilityPolicy.RELIABLE,
                                history=HistoryPolicy.KEEP_LAST)
        self.subs = [
            self.create_subscription(PointCloud2,'/velodyne_points',self.on_input_cloud,sensor_qos),
            self.create_subscription(Imu,'/imu/data',self.on_imu,1000),
            self.create_subscription(Odometry,'/Odometry',self.on_pose,200),
            self.create_subscription(PointCloud2,'/cloud_registered',self.on_cloud,30),
        ]

    def on_input_cloud(self, msg):
        self.counts['input_scans'] += 1
        self.input_stamps.append(stamp_ns(msg.header))

    def on_imu(self, _msg):
        self.counts['input_imu'] += 1

    def on_pose(self, msg):
        self.counts['odometry'] += 1
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        body = np.array([p.x,p.y,p.z,q.x,q.y,q.z,q.w], dtype=float)
        if not np.isfinite(body).all():
            raise RuntimeError('Odometry contains nonfinite values')
        stamp = stamp_ns(msg.header)
        self.trajectory_imu.write(f'{stamp/1e9:.9f} ' + ' '.join(f'{v:.9f}' for v in body) + '\n')
        r_wi = Rotation.from_quat(body[3:])
        # p_IMU = R_IL * p_LiDAR + t_IL; t_IL is the LiDAR origin in IMU coordinates.
        position_l = body[:3] + r_wi.apply(self.t_il)
        orientation_l = r_wi * self.r_il
        lidar = np.r_[position_l, orientation_l.as_quat()]
        self.trajectory.write(f'{stamp/1e9:.9f} ' + ' '.join(f'{v:.9f}' for v in lidar) + '\n')
        self.poses[stamp] = lidar
        self.match(stamp)

    def on_cloud(self, msg):
        self.counts['registered_scans'] += 1
        stamp = stamp_ns(msg.header)
        self.clouds[stamp] = cloud_array(msg)
        self.match(stamp)

    def match(self, stamp):
        if stamp not in self.poses or stamp not in self.clouds:
            if len(self.poses) > 100 or len(self.clouds) > 100:
                raise RuntimeError('Odometry/cloud matching backlog exceeded 100')
            return
        pose = self.poses.pop(stamp)
        cloud = self.clouds.pop(stamp)
        index = self.counts['matched']
        self.counts['matched'] += 1
        self.last_output = time.monotonic()
        self.frame_csv.writerow([stamp,len(cloud),*pose[:3]])
        if index % self.stride == 0:
            np.save(self.folder/'map_chunks'/f'{index:06d}.npy', cloud)
            self.counts['map_chunks'] += 1

    def snapshot(self):
        for stream in (self.trajectory,self.trajectory_imu,self.frame_file):
            stream.flush()
        status = {**self.counts, 'unmatched_poses':len(self.poses), 'unmatched_clouds':len(self.clouds)}
        (self.folder/'progress.json').write_text(json.dumps(status,indent=2)+'\n')
        return status

    def close(self):
        self.trajectory.close()
        self.trajectory_imu.close()
        self.frame_file.close()


def stop_process(process, launch=False):
    if process is None or process.poll() is not None:
        return
    try:
        if launch:
            children = Path(f'/proc/{process.pid}/task/{process.pid}/children').read_text().split()
            os.kill(int(children[0]) if children else process.pid, signal.SIGINT)
        else:
            os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        pass
    try:
        process.wait(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag',type=Path,default=Path('data/UrbanNav/UrbanNav_2_ros2'))
    parser.add_argument('--ground-truth',type=Path,default=Path('data/UrbanNav/GT_UrbanNav_2.txt'))
    parser.add_argument('--config',type=Path,default=Path('src/better_fastlio2/config/urbannav.yaml'))
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--rate',type=float,default=1.0)
    parser.add_argument('--map-stride',type=int,default=5)
    args = parser.parse_args()
    if args.rate <= 0 or args.map_stride < 1:
        parser.error('rate and map-stride must be positive')
    folder = args.output.resolve()
    folder.mkdir(parents=True,exist_ok=False)
    (folder/'map_chunks').mkdir()
    import yaml
    config = yaml.safe_load(args.config.read_text())
    params = config['/**']['ros__parameters']
    params['common.rootDir'] = str(folder/'native') + '/'
    params['common.saveLOG'] = True
    params['common.saveLOGDirectory'] = 'native_logs/'
    params['common.savePCD'] = False
    params['common.saveSCD'] = False
    params['common.map_save_en'] = False
    params['common.reliable_lidar_qos'] = True
    params['loop.loopClosureEnableFlag'] = True
    (folder/'params.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
    t_il = params['mapping.extrinsic_T']
    r_il = params['mapping.extrinsic_R']
    np.save(folder/'input_extrinsic.npy', np.array([*t_il,*r_il]))
    os.environ.setdefault('ROS_DOMAIN_ID','194')
    rclpy.init()
    node = Collector(folder,args.map_stride,t_il,r_il)
    launch = ['ros2','launch','better_fastlio2','mapping_urbannav.launch.py',
              f'config:={folder/"params.yaml"}','use_sim_time:=true']
    playback = ['ros2','bag','play',str(args.bag.resolve()),'--topics','/velodyne_points','/imu/data',
                '--clock','100','--rate',str(args.rate),'--disable-keyboard-controls','--delay','1',
                '--qos-profile-overrides-path',str(folder/'playback_qos.yaml')]
    (folder/'playback_qos.yaml').write_text(yaml.safe_dump({
        '/velodyne_points':{'reliability':'reliable','durability':'volatile','history':'keep_last','depth':30},
        '/imu/data':{'reliability':'reliable','durability':'volatile','history':'keep_last','depth':1000},
    }))
    (folder/'commands.json').write_text(json.dumps({'launch':launch,'playback':playback,
        'domain':os.environ['ROS_DOMAIN_ID'],'map_stride':args.map_stride},indent=2)+'\n')
    process = playback_process = None
    success = False
    start = time.monotonic()
    try:
        with (folder/'lio.log').open('w') as log, (folder/'playback.log').open('w') as playlog:
            process = subprocess.Popen(['/usr/bin/time','-v','-o',str(folder/'resources.txt'),*launch],
                                       stdout=log,stderr=log,start_new_session=True)
            deadline = time.monotonic()+30
            while time.monotonic() < deadline:
                rclpy.spin_once(node,timeout_sec=.1)
                if node.count_subscribers('/velodyne_points') >= 1 and node.count_subscribers('/imu/data') >= 1:
                    break
                if process.poll() is not None:
                    raise RuntimeError('Mapping launch exited before sensor subscriptions were ready')
            else:
                raise RuntimeError('Mapping sensor subscriptions were not discovered')
            playback_process = subprocess.Popen(playback,stdout=playlog,stderr=playlog,start_new_session=True)
            next_status = time.monotonic()+10
            while playback_process.poll() is None:
                rclpy.spin_once(node,timeout_sec=.02)
                if process.poll() is not None:
                    raise RuntimeError('Mapping node exited during full replay')
                now = time.monotonic()
                if now >= next_status:
                    status = node.snapshot()
                    status['elapsed_seconds'] = round(now-start,1)
                    print(json.dumps(status),flush=True)
                    next_status = now+30
                    if status['input_scans'] > 100 and now-node.last_output > 30:
                        raise RuntimeError('No matched output for 30 seconds')
            deadline = time.monotonic()+5
            while time.monotonic() < deadline:
                rclpy.spin_once(node,timeout_sec=.05)
            if playback_process.returncode != 0:
                raise RuntimeError(f'Full bag playback returned {playback_process.returncode}')
            status = node.snapshot()
            if status['input_scans'] < 2900 or status['input_imu'] < 50000 or status['matched'] < 2500:
                raise RuntimeError(f'Input or mapping output incomplete: {status}')
            log_text = (folder/'lio.log').read_text(errors='replace')
            if 'process has died' in log_text or 'terminate called' in log_text:
                raise RuntimeError('Mapping process crashed')
            success = True
    finally:
        stop_process(playback_process)
        stop_process(process,launch=True)
        status = node.snapshot()
        status.update(success=success,wall_seconds=time.monotonic()-start,
                      loop_closure_enabled=params['loop.loopClosureEnableFlag'],
                      multi_session_started=False,relocalization_started=False,dynamic_removal_started=False)
        (folder/'run_summary.json').write_text(json.dumps(status,indent=2)+'\n')
        np.save(folder/'input_scan_stamps_ns.npy',np.asarray(node.input_stamps,dtype=np.int64))
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print(json.dumps(status,indent=2),flush=True)
    if not success:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
