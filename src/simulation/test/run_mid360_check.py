#!/usr/bin/env python3
"""Headless static robot integration check; source install/setup.bash first."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory, get_package_prefix

parser = argparse.ArgumentParser()
parser.add_argument('--xfer-format', type=int, choices=(0,1), default=1)
parser.add_argument('--publish-freq', type=float, default=10.0)
parser.add_argument('--expect-empty', action='store_true')
args = parser.parse_args()
here = Path(__file__).resolve().parent
share = Path(get_package_share_directory('simulation'))
prefix = Path(get_package_prefix('simulation'))
env = os.environ.copy()
env.update(ROS_DOMAIN_ID='87', GAZEBO_MASTER_URI='http://127.0.0.1:11487',
           GAZEBO_MODEL_DATABASE_URI='')
env['GAZEBO_MODEL_PATH'] = str(share.parent) + ':' + env.get('GAZEBO_MODEL_PATH', '')
env['GAZEBO_PLUGIN_PATH'] = str(prefix/'lib') + ':' + env.get('GAZEBO_PLUGIN_PATH', '')
with tempfile.TemporaryDirectory(prefix='mid360-check-') as tmp:
    env['ROS_LOG_DIR'] = tmp
    urdf = Path(tmp)/'robot.urdf'
    subprocess.run(['xacro', str(share/'robot/xacro/robot.xacro'), f'xfer_format:={args.xfer_format}',
                    f'publish_freq:={args.publish_freq}', '-o', str(urdf)], check=True)
    model = ET.fromstring(subprocess.check_output(['gz','sdf','-p',str(urdf)], env=env)).find('model')
    assert model.find("link[@name='laser_link']") is not None
    assert model.find("plugin[@name='mid360_lidar']") is not None
    # Freeze the robot to isolate geometry and sensor output from controllers.
    model.find('static').text = 'true'
    for plugin in list(model.findall('plugin')):
        if plugin.get('name') != 'mid360_lidar': model.remove(plugin)
    for link in model.findall('link'):
        for sensor in list(link.findall('sensor')):
            if sensor.get('type') != 'imu': link.remove(sensor)
    internal = model.find("link[@name='laser_link']/sensor[@name='mid360_internal_imu']")
    assert internal is not None and float(internal.findtext('update_rate')) == 200
    assert [float(v) for v in internal.findtext('pose').split()[:3]] == [0.011,0.02329,-0.04412]
    if args.expect_empty:
        model.find("plugin[@name='mid360_lidar']/default_reflectivity").text = '0'
    world = ET.parse(here/'mid360_room.world')
    world.getroot().find('world').append(model)
    world_path = Path(tmp)/'test.world'; world.write(world_path)
    with open(Path(tmp)/'gazebo.log', 'w+') as log:
        server = subprocess.Popen(['gzserver','--verbose','-s','libgazebo_ros_init.so',str(world_path)],
                                  env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            result = subprocess.run(['/usr/bin/python3', str(here/'check_mid360.py'),
                                     '--xfer-format', str(args.xfer_format),
                                     '--publish-freq', str(args.publish_freq)] +
                                    (['--expect-empty'] if args.expect_empty else []), env=env, timeout=50)
        finally:
            if server.poll() is None:
                os.killpg(server.pid, signal.SIGINT)
                try:
                    server.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid, signal.SIGTERM)
                    try: server.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(server.pid, signal.SIGKILL)
                        server.wait(timeout=5)
                    raise AssertionError('Gazebo did not stop gracefully after SIGINT')
        if result.returncode:
            log.seek(0); print(log.read()[-6000:])
        raise SystemExit(result.returncode)
