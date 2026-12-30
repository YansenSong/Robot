#!/usr/bin/env python3
"""Filter TurtleBot4 self returns without changing the MID-360 point layout."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener


def body_returns(points, origin):
    """Test in base_link, metres. Never crop a cylinder around the scanner."""
    x, y, z = points.T
    # rounded_chassis.stl has a narrow lower lip and an inset top.
    dx = np.maximum(abs(x) - .2305, 0)
    dy = np.maximum(abs(y) - .2205, 0)
    shell = (dx*dx + dy*dy <= .0395**2) & (z >= .14) & (z <= .31)
    # A return measured beyond the opaque top can land outside the footprint.
    # Only discard it if its ray crosses the top BEFORE reaching the point.
    ox, oy, oz = origin
    scale = (oz - .229) / np.maximum(oz - z, 1e-6)
    u = np.maximum(abs(ox + scale*(x-ox)) - .2305, 0)
    v = np.maximum(abs(oy + scale*(y-oy)) - .2205, 0)
    # Allow 3 mm angular uncertainty on the projected rim only.
    occluded = (z >= .12) & (z < .229) & (u*u + v*v <= (.0315 + .003)**2)
    plate = (x*x + y*y <= .137**2) & (z >= .24) & (z <= .41)
    # Short range readings shift deck and camera hits toward the pitched
    # scanner. Limit the extra clearance to the interior of the chassis.
    deck = (x >= .08) & (x <= .25) & (abs(y) <= .21) & (z > .31) & (z <= .38)
    # The forward mount also sees the front lip down to the floor.
    lip = (x >= .25) & (x <= .27) & (abs(y) <= .26) & (z >= .04) & (z <= .38)
    camera = (abs(x-.13) <= .035) & (abs(y) <= .085) & (z >= .295) & (z <= .48)
    mast = (abs(x) <= .028) & (abs(y) <= .028) & (z >= .35) & (z <= 1.005)
    arm = (x >= .025) & (x <= ox) & (abs(y) <= .038) & (abs(z-.60445) <= .038)
    return shell | deck | lip | occluded | plate | camera | mast | arm


def isolated_floor_noise(points):
    """Gazebo flat floor: reject sparse range-noise peaks only near the ground."""
    x, y, z = points.T
    candidate = (z >= .074) & (z < .14) & (x*x + y*y < 1.0)
    support = points[(z >= .07) & (z <= .19) & (x*x + y*y < 1.21)]
    # Keep dense scenes intact and bound memory for malformed inputs.
    if len(support) > 512:
        return np.zeros(len(points), dtype=bool)
    offsets = points[candidate, None, :] - support
    count = np.count_nonzero(np.sum(offsets**2, axis=2) < .045**2, axis=1)
    candidate[candidate] = count < 3
    return candidate


def filter_cloud(msg, transform, simulation_floor=False):
    fields = {field.name: field for field in msg.fields}
    if any(k not in fields or fields[k].datatype != PointField.FLOAT32
           or fields[k].count != 1 for k in 'xyz'):
        raise ValueError('Expected scalar float32 x, y, z')
    dtype = np.dtype(dict(names=list('xyz'), formats=['>f4' if msg.is_bigendian else '<f4']*3,
                          offsets=[fields[k].offset for k in 'xyz'], itemsize=msg.point_step))
    records = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                         strides=(msg.row_step, msg.point_step))
    xyz = np.stack([records[k] for k in 'xyz'], axis=-1).reshape(-1, 3)
    q, t = transform.rotation, transform.translation
    origin = np.array([t.x, t.y, t.z])
    axis = np.array([q.x, q.y, q.z])
    cross = 2 * np.cross(axis, xyz)
    base = xyz + q.w*cross + np.cross(axis, cross) + origin
    keep = np.isfinite(base).all(axis=1) & ~body_returns(base, origin)
    if simulation_floor:
        # Pitched MID-360 rays graze the front lip. Limit the 3 mm
        # simulation tolerance to that face, below the chassis top.
        x, y, z = base.T
        keep &= ~((x > .27) & (x < .273) & (abs(y) < .26) & (z >= .04) & (z < .23))
        # Rejected chassis hits cannot support a cluster of floor returns.
        keep[keep] = ~isolated_floor_noise(base[keep])
    # Copy entire original records, including padding, ring and per-point time.
    raw = records.view(np.dtype('V%d' % msg.point_step))
    msg.data = raw[keep.reshape(records.shape)].tobytes()
    msg.height, msg.width = 1, int(keep.sum())
    msg.row_step = msg.point_step * msg.width
    msg.is_dense = True
    return msg


class BodyFilter(Node):
    def __init__(self):
        super().__init__('body_filter')
        self.simulation_floor = self.declare_parameter('simulation_floor', False).value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.output = self.create_publisher(PointCloud2, '/points_filtered', 2)
        self.create_subscription(PointCloud2, '/points_raw', self.receive, qos_profile_sensor_data)

    def receive(self, msg):
        try:
            tf = self.buffer.lookup_transform('base_link', msg.header.frame_id, Time())
            self.output.publish(filter_cloud(msg, tf.transform, self.simulation_floor))
        except (TransformException, ValueError) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5.0)


def main():
    rclpy.init()
    node = BodyFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
