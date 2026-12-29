"""Add real-LiDAR artefacts to a simulated scan.

Gazebo already adds Gaussian range noise (see the launch file). This node adds
the artefacts that create phantom obstacles on the real robot:

* speckle: isolated returns at a random short range (dust, sunlight, glass);
* veil ("mixed pixel"): beams next to a depth edge that report a range
  between the foreground and the background object;
* dropout: beams with no return (inf), as on dark or shiny surfaces.

All probabilities are per beam (speckle, dropout) or per depth edge (veil).
Set them to 0 to pass the scan through unchanged.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def add_artefacts(ranges, rng, range_min, range_max, speckle_probability=0.0,
                  speckle_max_range=3.0, veil_probability=0.0, veil_edge_jump=0.3,
                  veil_max_beams=3, dropout_probability=0.0):
    """Return a copy of ``ranges`` with speckle, veil and dropout artefacts."""
    out = np.array(ranges, dtype=np.float32)
    n = out.size
    if n == 0:
        return out
    finite = np.isfinite(out)
    if veil_probability > 0.0:
        jump = np.abs(np.diff(out))
        edges = np.flatnonzero(finite[:-1] & finite[1:] & (jump > veil_edge_jump))
        edges = edges[rng.random(edges.size) < veil_probability]
        for i in edges:
            near, far = (i, i + 1) if out[i] < out[i + 1] else (i + 1, i)
            step = 1 if far > near else -1
            count = int(rng.integers(1, veil_max_beams + 1))
            lo, hi = float(out[near]), float(out[far])
            for k in range(count):
                j = far + k * step
                if not 0 <= j < n or not np.isfinite(out[j]):
                    break
                out[j] = lo + rng.random() * (hi - lo)
    if speckle_probability > 0.0:
        hits = rng.random(n) < speckle_probability
        out[hits] = rng.uniform(range_min, max(range_min, speckle_max_range),
                                int(hits.sum()))
    if dropout_probability > 0.0:
        out[rng.random(n) < dropout_probability] = np.inf
    return out


class ScanNoise(Node):
    def __init__(self):
        super().__init__('scan_noise')
        self.declare_parameter('input_topic', '/sim/front_lidar/scan')
        self.declare_parameter('output_topic', '/front_lidar/scan')
        self.declare_parameter('enabled', True)
        self.declare_parameter('speckle_probability', 0.0005)
        self.declare_parameter('speckle_max_range', 3.0)
        self.declare_parameter('veil_probability', 0.3)
        self.declare_parameter('veil_edge_jump', 0.3)
        self.declare_parameter('veil_max_beams', 3)
        self.declare_parameter('dropout_probability', 0.01)
        self.declare_parameter('seed', 0)
        seed = int(self.get_parameter('seed').value)
        self._rng = np.random.default_rng(seed if seed else None)
        self._pub = self.create_publisher(
            LaserScan, self.get_parameter('output_topic').value, qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, self.get_parameter('input_topic').value, self._on_scan,
            qos_profile_sensor_data)

    def _on_scan(self, msg):
        if self.get_parameter('enabled').value:
            p = self.get_parameter
            msg.ranges = add_artefacts(
                msg.ranges, self._rng, msg.range_min, msg.range_max,
                speckle_probability=float(p('speckle_probability').value),
                speckle_max_range=float(p('speckle_max_range').value),
                veil_probability=float(p('veil_probability').value),
                veil_edge_jump=float(p('veil_edge_jump').value),
                veil_max_beams=int(p('veil_max_beams').value),
                dropout_probability=float(p('dropout_probability').value)).tolist()
        self._pub.publish(msg)


def main():
    rclpy.init()
    node = ScanNoise()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
