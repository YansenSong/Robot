# MID-360 simulation mapping in this workspace

## Start and save

Build from the workspace root (dependencies may already be installed):

```bash
MAKEFLAGS=-j2 colcon build --packages-select livox_ros_driver2 simulation better_fastlio2 robot_bringup --executor sequential
source install/setup.bash
bash scripts/mapping_mini.sh
```

Close any previous mapping/Gazebo run in the same ROS domain first. The keyboard
script waits for the first `/Odometry` message. Keep the robot stationary while
the IMU initializes. Hold up/down to drive or left/right to spin in place.
Use +/- for speed and ]/[ for yaw rate. Space commands zero, Q exits teleop.

```bash
# Optional loop backend (off by default):
bash scripts/mapping_mini.sh loop_closure:=true
# Headless, without interactive keyboard:
ros2 launch robot_bringup mapping.launch.py gui:=false use_rviz:=false
# Custom sensor/backend config:
ros2 launch robot_bringup mapping.launch.py mapping_config:=/absolute/config.yaml
```

Before closing, save from another sourced terminal:

```bash
ros2 service call /save_map better_fastlio2/srv/SaveMap "{resolution: 0.2, destination: '$PWD/maps/mini'}"
ros2 service call /save_pose better_fastlio2/srv/SavePose "{resolution: 0.0, destination: '$PWD/maps/mini'}"
bash scripts/pcd_to_map.sh maps/mini
```

The services create the destination directory. They do not delete it recursively.
`GlobalMap.pcd` contains the dense retained keyframe map; `SurfMap.pcd` and
`filterGlobalMap.pcd` are voxel-filtered exports at the requested resolution.
`trajectory.pcd` and `transformations.pcd` contain IMU keyframe positions/poses;
`optimized_pose.txt` and `without_optimized_pose.txt` are produced by `/save_pose`.
Zero resolution selects the existing default export voxel size; negative or
nonfinite resolutions fail. Saving does not alter the live mapping filter.

`map_directory` selects the runtime session directory (default `maps/date_time/`).
Logs/posegraph/session poses go there. **Final map export is explicit**: the
simulation config disables the old uncorrected all-frame automatic accumulation
and exit export. Thus stopping without `/save_map` does not save `GlobalMap.pcd`.
A saved map is built from retained keyframes, not every received scan.

## Native sensor input

`config/mid360_sim.yaml` consumes:

- `/livox/lidar`: official `livox_ros_driver2/msg/CustomMsg`, normally 10 Hz.
- `/livox/imu`: internal IMU, 200 Hz, acceleration in g, gyro in rad/s. The
  existing FAST-LIO normalization uses the initial gravity norm, so do not
  externally multiply these accelerations a second time.
- Four channel IDs, preserved acquisition offsets (ns -> internal ms), no
  azimuth reconstruction or artificial mechanical scan lines.
- Static LiDAR-to-internal-IMU extrinsics: translation
  `[-0.011, -0.02329, 0.04412]` m and identity rotation. Online estimation is off.
- Features off; point thinning 3; scan/map voxels 0.2 m. These are initial
  tuning choices for mini.world, not claimed optimum settings for all scenes.

The non-feature CustomMsg path checks count/vector bounds, channel/tag, finite
coordinates and blind range, then sorts by the provided acquisition offsets.
The sensor simulator must stay in `xfer_format=1`; native PointCloud2 mode is
not consumed by this mapping preset. The chassis `/imu/data` remains separate.

## Frames

The forward-facing MID-360 internal IMU is at
`[0.11588, 0.02329, 0.59345]` m in `base_link`, pitched +90° around Y.
Set `frames.body_in_child_pitch` in radians (default 0). The filter starts
with the vehicle frame defining the map axes and rotates gravity into those axes.
The nominal ground plane is 4.45 mm below the initial base frame.

- Registered cloud and trajectories: `map`.
- `/Odometry`: IMU pose, `map -> livox_imu_link` (message frames).
- Actual dynamic TF: `odom -> base_link`, computed with the inverse IMU mount
  transform. `robot_state_publisher` remains the sole publisher of robot internal TFs.
- Static TF: `map -> odom` identity. Wheel EKF `publish_tf=false`; controller
  odometry TF is also off. There is one owner for `odom -> base_link`.

This is a **mapping** arrangement: loop correction can move the odom/world
estimate discontinuously. Do not run autonomous navigation with this mapping
launch. The separate existing localization/navigation workflow is unchanged.
If mounting geometry changes, update both IMU-in-base fields in the config and
LiDAR-to-IMU extrinsics to match the model.

## Correctness changes

- Initialize previous IMU time/acceleration; wait at least 0.5 s of valid,
  low-angular-rate gravity samples, rejecting Gazebo spawn/free-fall/contact
  transients. Use signed propagation duration and protect empty deskew clouds.
- Store retained keyframe clouds in IMU/body coordinates. Pose graph vertices
  already represent IMU poses, so all later export/submap transforms now apply
  the correct lever arm exactly once. New keyframe session clouds use this
  convention; do not mix them with old incorrectly labeled LiDAR-frame exports.
- Make point pointers private to each iteration of the OpenMP point transform.
- Run loop detection in the mapping execution thread at its configured
  simulation-time frequency. This removes races on keyframes/constraint queues;
  ICP may temporarily delay message processing. Real-time factor/latency should
  be monitored in large scenes.
- Loop ICP registers a current-only source against temporally separated history,
  seeded by relative odometry. It does not include the source frame in the
  target submap. Between-factor direction is explicitly current->previous.
- After a loop, update historical poses and rebuild the local map; do not leave
  the filter corrected against an old map. Rotate velocity/gravity consistently.
  Publish the post-backend quaternion, not a stale pre-loop quaternion.
- Map export uses a local voxel filter; service failures return false. Empty
  maps are rejected. ROS clock rollback clears paired queues and stops mapping
  rather than attaching new sensor time to the old estimator/map. After Gazebo
  reset or a looped bag, restart mapping to create a new map session.
- Simulation launch serializes a comment-free URDF for gazebo_ros2_control's
  CLI parameter parser. The robot spawner confirms model insertion using the
  factory model-list service even when Gazebo reports a clock-related timeout.
  Duplicate tabletop visual/collision names in mini.world have been separated.

The old optional Livox PointCloud2/HAP preset and unrelated multi-session,
camera and offline dynamic-removal paths were not the target of this adaptation.

## Verification

```bash
colcon test --packages-select better_fastlio2
python3 src/mapping/better_fastlio2/tests/mid360_sim_smoke.py --output /tmp/new-validation-run
python3 src/mapping/better_fastlio2/tests/mid360_sim_smoke.py --output /tmp/new-loop-run --loop-closure --check-reset
```

Output directories must not already exist. Live tests use ROS domain 88 and
Gazebo master port 11488; they must be free. The test adds only a state publisher
to a temporary copy of mini.world for ground-truth comparison. It drives via
`/cmd_vel` and the actual command mux/controller, checks IMU-frame odometry,
vehicle TF, finite registered clouds, forward/reverse/steering displacement,
map/pose export and continued mapping after saving. It uses a separate software
stop-state file and shuts down only its own launch process group.

The loop test shortens its **test-only** revisit gate and requires an accepted
loop; production defaults retain a 15 s separation. This is a short controlled
integration check, not a long-range ATE/loop-closure benchmark or validation of
real hardware performance. The finite scan-table and sensor-noise approximations
in `src/simulation/MID360.md` still apply.

### Local validation, 2026-10-24

`simulation`, `better_fastlio2` (all four installed executables) and
`robot_bringup` build successfully. Both CTest cases pass: native point/time
filtering, malformed counts, parallel cloud transforms, stationary IMU startup,
empty-IMU stale-cloud rejection, and the sensor response anchors.

The final mini.world run exercised forward/reverse travel and steering, with
176 IMU-pose odometry messages, 175 registered clouds and 175 vehicle TFs.
Maximum displacement from the start was 0.927 m; the final planar displacement
estimate differed from Gazebo by 0.00454 m on this short controlled route.
The test-only shortened revisit gate accepted three independent ICP loops;
the loop scores were approximately 0.0804, 0.0301 and 0.0204 (not the trivial
near-zero scores caused by overlapping source/target frames).

The saved dense map contained 13,843 finite XYZ points; map and pose services
succeeded, invalid resolution was rejected, and mapping continued after saving.
Resetting Gazebo caused an explicit clock-rollback stop and clean mapping-node
exit without deleting the export. The test launch exited with code 0 and left
no test Gazebo server behind. Runtime outputs/logs are under
`/tmp/ackermann-fastlio-confirmed-validation/` on this machine.

This is functional integration evidence, not full trajectory ATE/RPE, a
large-loop benchmark, real sensor validation, or a guarantee of millimeter
mapping accuracy. No TGRS/multi-session/camera validation is implied.
