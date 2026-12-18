# Point cloud self filter

`self_filter_node` removes returns from inside the vehicle body from a
converted MID-360s PointCloud2 stream for navigation. MID-360s mapping consumes native
Livox CustomMsg directly and does not use this filter.

| Consumer | Launch | Output | Offset |
|---|---|---|---|
| Navigation | `nav_neupan_bringup/navigation.launch.py` | `/navigation/points_no_body` → `pointcloud_to_laserscan` | `xy_inset: +0.02` (shrink: keep the vehicle edge visible in `/scan`) |

The filter transforms each point into `rear_axle_link` at the cloud timestamp
and rejects points within a rectangular body volume. The XY bounds come from
`vehicle.planning.footprint` in `config/vehicle.yaml`; the Z bounds run from
-0.05 m to the measured LiDAR mounting height.

## Offsets

`xy_inset` is an offset from the measured footprint, and the membership test is
written `-rear_ + inset` / `front_ - inset` / `half_width_ - inset`, so a
**negative value widens** the box. Values below -0.5 are rejected: past that it
is no longer a body box.

## Interface

`points_in` / `points_out` are `sensor_msgs/PointCloud2`. The output retains
each surviving point's complete binary record, including `ring` and `time`, as
well as the original timestamp and frame. Invalid XYZ points are discarded. If the
timestamped transform is unavailable, that frame is dropped rather than
publishing an unfiltered cloud.
