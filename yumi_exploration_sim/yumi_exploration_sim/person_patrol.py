"""Spawn a person-sized cylinder in Gazebo and walk it back and forth.

Reproduces people crossing the LiDAR while the robot maps. The model is static
and moved with the world's set_pose service (gz-transport), so it is seen by
the gpu_lidar sensors but cannot be pushed by the robot.

  ros2 run yumi_exploration_sim person_patrol --ros-args \
    -p world:=x5_building -p waypoints:="[6.0, 4.2, 18.0, 4.2]"
"""

import math
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.pose_pb2 import Pose
import gz.transport13 as gz_transport
import rclpy
from rclpy.node import Node

PERSON_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="body">
      <visual name="v"><pose>0 0 0.85 0 0 0</pose>
        <geometry><cylinder><radius>{radius}</radius><length>1.7</length></cylinder></geometry>
        <material><diffuse>0.9 0.4 0.1 1</diffuse><ambient>0.9 0.4 0.1 1</ambient></material>
      </visual>
      <collision name="c"><pose>0 0 0.85 0 0 0</pose>
        <geometry><cylinder><radius>{radius}</radius><length>1.7</length></cylinder></geometry>
      </collision>
    </link>
  </model>
</sdf>"""


def patrol_position(waypoints, speed, pause_s, t):
    """Position at time t walking waypoints in a loop A->B->...->A, pausing at each."""
    pts = [(waypoints[i], waypoints[i + 1]) for i in range(0, len(waypoints), 2)]
    if len(pts) < 2:
        return pts[0] if pts else (0.0, 0.0)
    legs = pts + pts[-2:0:-1]  # ping-pong: A B C B (then A again)
    segments = list(zip(legs, legs[1:] + legs[:1]))
    durations = [math.dist(a, b) / speed + pause_s for a, b in segments]
    t %= sum(durations)
    for (a, b), d in zip(segments, durations):
        if t < d:
            walk = d - pause_s
            f = min(1.0, t / walk) if walk > 0 else 1.0
            return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
        t -= d
    return pts[0]


class PersonPatrol(Node):
    def __init__(self):
        super().__init__('person_patrol')
        self.declare_parameter('world', 'x5_building')
        self.declare_parameter('name', 'walking_person')
        self.declare_parameter('waypoints', [6.0, 4.2, 18.0, 4.2])
        self.declare_parameter('speed', 0.7)
        self.declare_parameter('pause_s', 3.0)
        self.declare_parameter('radius', 0.25)
        self.declare_parameter('start_delay_s', 20.0)
        self.declare_parameter('rate_hz', 20.0)
        p = self.get_parameter
        self.world = p('world').value
        self.name = p('name').value
        self.waypoints = [float(v) for v in p('waypoints').value]
        if len(self.waypoints) < 4 or len(self.waypoints) % 2:
            raise ValueError('waypoints must be [x1, y1, x2, y2, ...]')
        self.gz = gz_transport.Node()
        self.spawned = False
        self.t0 = time.monotonic() + float(p('start_delay_s').value)
        self.create_timer(1.0 / float(p('rate_hz').value), self.tick)

    def call(self, service, msg, req_type):
        ok, rep = self.gz.request(f'/world/{self.world}/{service}', msg, req_type, Boolean, 1000)
        return ok and rep.data

    def tick(self):
        now = time.monotonic()
        if now < self.t0:
            return
        x, y = patrol_position(self.waypoints, float(self.get_parameter('speed').value),
                               float(self.get_parameter('pause_s').value), now - self.t0)
        if not self.spawned:
            req = EntityFactory()
            req.sdf = PERSON_SDF.format(name=self.name,
                                        radius=float(self.get_parameter('radius').value))
            req.pose.position.x, req.pose.position.y = x, y
            self.spawned = self.call('create', req, EntityFactory)
            if self.spawned:
                self.get_logger().info(f'Person "{self.name}" spawned at ({x:.1f}, {y:.1f})')
            return
        pose = Pose()
        pose.name = self.name
        pose.position.x, pose.position.y = x, y
        pose.orientation.w = 1.0
        self.call('set_pose', pose, Pose)


def main():
    rclpy.init()
    node = PersonPatrol()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
