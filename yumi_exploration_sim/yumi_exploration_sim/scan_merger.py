"""Stand-in for dual_laser_merger: merge the two filtered scans into /merged.

Uses the same topics, target frame and beam layout as
yumi_robot_pkg/launch/merge_lidar.launch.py, so SLAM, Nav2 and the mission see
the same /merged as on the robot. Launch with merger:=dual_laser_merger to use
the real node instead (needs ros-jazzy-dual-laser-merger).
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def merge_scans(scans, transforms, angle_min, angle_increment, beam_count,
                range_min, range_max, self_box=None):
    """Project scans (with base-frame transforms (x, y, yaw)) into one scan.

    self_box = (half_x, half_y): drop points inside this base_link box (the
    robot's own body, which the simulated LiDARs see through the 270-degree
    window).
    """
    out = np.full(beam_count, np.inf, dtype=np.float64)
    for scan, (tx, ty, yaw) in zip(scans, transforms):
        r = np.asarray(scan.ranges, dtype=np.float64)
        ok = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
        if not ok.any():
            continue
        a = scan.angle_min + np.arange(r.size) * scan.angle_increment + yaw
        x = tx + r[ok] * np.cos(a[ok])
        y = ty + r[ok] * np.sin(a[ok])
        rr = np.hypot(x, y)
        keep = (rr >= range_min) & (rr <= range_max)
        if self_box is not None:
            keep &= ~((np.abs(x) <= self_box[0]) & (np.abs(y) <= self_box[1]))
        idx = np.rint((np.arctan2(y[keep], x[keep]) - angle_min) / angle_increment)
        idx = np.clip(idx.astype(np.int64), 0, beam_count - 1)
        np.minimum.at(out, idx, rr[keep])
    return out


class ScanMerger(Node):
    def __init__(self):
        super().__init__('dual_laser_merger')
        self.declare_parameter('laser_1_topic', '/scan_front_lidar_filter')
        self.declare_parameter('laser_2_topic', '/scan_rear_lidar_filter')
        self.declare_parameter('merged_scan_topic', '/merged')
        self.declare_parameter('target_frame', 'base_link')
        self.declare_parameter('angle_min', -math.pi)
        self.declare_parameter('angle_max', math.pi)
        self.declare_parameter('angle_increment', 0.003482897)
        self.declare_parameter('range_min', 0.15)
        self.declare_parameter('range_max', 16.0)
        self.declare_parameter('max_stamp_difference', 0.06)
        # Half extents of the body box removed from the merged scan; 0 disables.
        self.declare_parameter('self_filter_half_x', 0.57)
        self.declare_parameter('self_filter_half_y', 0.49)
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._latest = [None, None]
        self._last_pair = None
        self._pub = self.create_publisher(
            LaserScan, self.get_parameter('merged_scan_topic').value,
            qos_profile_sensor_data)
        for i, name in enumerate(('laser_1_topic', 'laser_2_topic')):
            self.create_subscription(
                LaserScan, self.get_parameter(name).value,
                lambda msg, i=i: self._on_scan(i, msg), qos_profile_sensor_data)

    def _transform(self, frame):
        t = self._tf.lookup_transform(self.get_parameter('target_frame').value, frame, Time())
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def _on_scan(self, index, msg):
        self._latest[index] = msg
        if None in self._latest:
            return
        front, rear = self._latest
        # Publish once per matching pair, whichever scan of the pair arrives last
        # (like the ApproximateTime sync in dual_laser_merger).
        stamps = [Time.from_msg(s.header.stamp).nanoseconds for s in (front, rear)]
        if abs(stamps[0] - stamps[1]) * 1e-9 > float(
                self.get_parameter('max_stamp_difference').value):
            return
        if max(stamps) == self._last_pair:
            return
        self._last_pair = max(stamps)
        try:
            transforms = [self._transform(s.header.frame_id) for s in (front, rear)]
        except TransformException:
            return
        p = self.get_parameter
        angle_min = float(p('angle_min').value)
        angle_max = float(p('angle_max').value)
        inc = float(p('angle_increment').value)
        beams = int(round((angle_max - angle_min) / inc)) + 1
        out = LaserScan()
        out.header.stamp = front.header.stamp
        out.header.frame_id = p('target_frame').value
        out.angle_min, out.angle_increment = angle_min, inc
        out.angle_max = angle_min + (beams - 1) * inc
        out.scan_time = front.scan_time
        out.range_min = float(p('range_min').value)
        out.range_max = float(p('range_max').value)
        box = (float(p('self_filter_half_x').value), float(p('self_filter_half_y').value))
        out.ranges = merge_scans([front, rear], transforms, angle_min, inc, beams,
                                 out.range_min, out.range_max,
                                 self_box=box if min(box) > 0.0 else None).astype(np.float32).tolist()
        self._pub.publish(out)


def main():
    rclpy.init()
    node = ScanMerger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
