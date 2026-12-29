"""Navigation copy of the SLAM map with "seen-through" obstacles removed.

slam_toolbox keeps a cell occupied while enough of the beams through it hit,
so a person who walked through the corridor stays in /map for a long time and
the global costmap (static layer) keeps the corridor closed. This node
publishes /map_nav = /map, except occupied cells that the current LiDAR beams
clearly pass through:

* each beam of /merged clears the cells it crosses up to
  (range - endpoint_margin_m); inf beams clear up to max_clear_range_m;
* a cell is cleared after min_clear_scans scans saw through it, and stays
  cleared for hold_s or until a beam ends on it (or next to it) again;
* cells around beam endpoints (protect_radius_cells) are never cleared, so
  walls the LiDAR is looking at stay in the map.

People that are still there are seen by the costmap obstacle layer, so the
robot still avoids them. /map itself is unchanged (map saving uses it).
"""

import math

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

OCCUPIED = 65


def ray_cells(ox, oy, angles, ranges, resolution, step_fraction=0.5):
    """World points sampled along rays from (ox, oy); returns (xs, ys) arrays."""
    step = resolution * step_fraction
    max_len = float(np.max(ranges)) if len(ranges) else 0.0
    if max_len <= 0.0:
        return np.empty(0), np.empty(0)
    s = np.arange(step, max_len, step)
    keep = s[None, :] <= ranges[:, None]
    xs = ox + np.cos(angles)[:, None] * s[None, :]
    ys = oy + np.sin(angles)[:, None] * s[None, :]
    return xs[keep], ys[keep]


class SeenThroughClearing:
    """Grid bookkeeping, independent of ROS for testing."""

    def __init__(self, min_clear_scans=2, hold_s=120.0, protect_radius_cells=2):
        self.min_clear_scans = int(min_clear_scans)
        self.hold_s = float(hold_s)
        self.protect = int(protect_radius_cells)
        self.shape = None
        self.key = None
        self.counts = None
        self.cleared_until = None

    def ensure(self, info):
        key = (info.width, info.height, round(info.resolution, 6),
               round(info.origin.position.x, 4), round(info.origin.position.y, 4))
        if key != self.key:
            # slam_toolbox grows the map; restart bookkeeping (refills in a few scans).
            self.key = key
            self.shape = (info.height, info.width)
            self.counts = np.zeros(self.shape, np.int16)
            self.cleared_until = np.zeros(self.shape, np.float64)

    def to_cells(self, info, xs, ys):
        c = np.floor((xs - info.origin.position.x) / info.resolution).astype(np.int64)
        r = np.floor((ys - info.origin.position.y) / info.resolution).astype(np.int64)
        ok = (c >= 0) & (r >= 0) & (c < info.width) & (r < info.height)
        return r[ok], c[ok]

    def update(self, grid, info, now, pass_xy, hit_xy):
        """grid: (H, W) int array of /map; pass/hit: world point arrays."""
        self.ensure(info)
        pr, pc = self.to_cells(info, *pass_xy)
        hr, hc = self.to_cells(info, *hit_xy)
        protected = np.zeros(self.shape, bool)
        k = self.protect
        for dr in range(-k, k + 1):
            for dc in range(-k, k + 1):
                rr, cc = hr + dr, hc + dc
                ok = (rr >= 0) & (cc >= 0) & (rr < self.shape[0]) & (cc < self.shape[1])
                protected[rr[ok], cc[ok]] = True
        seen = np.zeros(self.shape, bool)
        seen[pr, pc] = True
        seen &= ~protected & (grid >= OCCUPIED)
        # Something is there again: forget clearing evidence immediately.
        self.counts[protected] = 0
        self.cleared_until[protected] = 0.0
        self.counts[seen] += 1
        newly = seen & (self.counts >= self.min_clear_scans)
        self.cleared_until[newly] = now + self.hold_s
        self.counts[newly] = 0

    def apply(self, grid, now):
        out = grid.copy()
        if self.cleared_until is not None and self.cleared_until.shape == grid.shape:
            out[(self.cleared_until > now) & (grid >= OCCUPIED)] = 0
        return out

    def cleared_count(self, now):
        return 0 if self.cleared_until is None else int((self.cleared_until > now).sum())


class MapNav(Node):
    def __init__(self):
        super().__init__('map_nav')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('scan_topic', '/merged')
        self.declare_parameter('output_topic', '/map_nav')
        self.declare_parameter('max_clear_range_m', 10.0)
        self.declare_parameter('endpoint_margin_m', 0.15)
        self.declare_parameter('min_clear_scans', 2)
        self.declare_parameter('hold_s', 120.0)
        self.declare_parameter('protect_radius_cells', 2)
        self.declare_parameter('scan_rate_hz', 5.0)
        self.declare_parameter('publish_rate_hz', 2.0)
        p = self.get_parameter
        self.clearing = SeenThroughClearing(p('min_clear_scans').value, p('hold_s').value,
                                            p('protect_radius_cells').value)
        self.map = None
        self.grid = None
        self.last_scan_at = 0.0
        self.dirty = True
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(OccupancyGrid, p('output_topic').value, latched)
        self.create_subscription(OccupancyGrid, p('map_topic').value, self.on_map, latched)
        self.create_subscription(LaserScan, p('scan_topic').value, self.on_scan,
                                 qos_profile_sensor_data)
        self.create_timer(1.0 / float(p('publish_rate_hz').value), self.publish)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_map(self, msg):
        self.map = msg
        self.grid = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        self.dirty = True

    def on_scan(self, scan):
        now = self.now_s()
        if self.map is None or now - self.last_scan_at < 1.0 / float(
                self.get_parameter('scan_rate_hz').value):
            return
        try:
            t = self.tf.lookup_transform(self.map.header.frame_id or 'map',
                                         scan.header.frame_id, Time.from_msg(scan.header.stamp))
        except TransformException:
            return
        self.last_scan_at = now
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        ox, oy = t.transform.translation.x, t.transform.translation.y
        r = np.asarray(scan.ranges, dtype=np.float64)
        a = scan.angle_min + np.arange(r.size) * scan.angle_increment + yaw
        max_clear = float(self.get_parameter('max_clear_range_m').value)
        margin = float(self.get_parameter('endpoint_margin_m').value)
        valid = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
        no_return = np.isinf(r) & (r > 0)
        hits = valid
        clear_to = np.where(hits, np.minimum(r - margin, max_clear),
                            np.where(no_return, max_clear, 0.0))
        clear_to = np.clip(clear_to, 0.0, None)
        pass_xy = ray_cells(ox, oy, a, clear_to, self.map.info.resolution)
        hit_xy = (ox + r[hits] * np.cos(a[hits]), oy + r[hits] * np.sin(a[hits]))
        self.clearing.update(self.grid, self.map.info, now, pass_xy, hit_xy)
        self.dirty = True

    def publish(self):
        if self.map is None or not self.dirty:
            return
        now = self.now_s()
        out = OccupancyGrid()
        out.header = self.map.header
        out.info = self.map.info
        out.data = self.clearing.apply(self.grid, now).astype(np.int8).ravel().tolist()
        self.pub.publish(out)
        self.dirty = False


def main():
    rclpy.init()
    node = MapNav()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
