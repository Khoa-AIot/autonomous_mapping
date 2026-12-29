#!/usr/bin/env python3
"""Generate worlds/yumi_exploration_large.sdf (30 x 30 m, origin at the centre).

Layout (robot spawns at (0, 0), facing +x):

  * central hall 8 x 8 m with two columns;
  * east corridor 2.0 m wide, doors (1.4 m) into two north-east rooms and one
    door (2.0 m) into the south-east warehouse;
  * west corridor 2.0 m wide, dead end at the outer wall, one 1.4 m side door;
  * north corridor 2.0 m wide, doors into the north-east and north-west rooms;
  * south warehouses with pallet rows (aisles >= 1.8 m) and columns;
  * furniture-sized boxes in the rooms.

Yumi is 1.04 x 0.88 m (circumradius 0.68 m). As in the real building, every
corridor is >= 2 m and every door <= 1.4 m; the explorer is expected to map
the corridors and skip the rooms behind the doors. Run:  python3 tools/make_large_world.py
"""

from pathlib import Path

WALL_T = 0.15
WALL_H = 1.0
HALF = 15.0

models = []


def box(name, x, y, sx, sy, sz, color='0.6 0.6 0.6 1', yaw=0.0):
    models.append(f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {sz / 2:.3f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material><diffuse>{color}</diffuse><ambient>{color}</ambient></material></visual>
      </link>
    </model>""")


def column(name, x, y, r=0.15, h=1.2):
    models.append(f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {h / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry></collision>
        <visual name="visual"><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
          <material><diffuse>0.4 0.4 0.5 1</diffuse><ambient>0.4 0.4 0.5 1</ambient></material></visual>
      </link>
    </model>""")


_wall_id = [0]


def wall(x1, y1, x2, y2, gaps=()):
    """Axis-aligned wall from (x1, y1) to (x2, y2); gaps = [(centre, width)]."""
    horizontal = y1 == y2
    a, b = (min(x1, x2), max(x1, x2)) if horizontal else (min(y1, y2), max(y1, y2))
    pieces, start = [], a
    for centre, width in sorted(gaps):
        pieces.append((start, centre - width / 2))
        start = centre + width / 2
    pieces.append((start, b))
    for lo, hi in pieces:
        if hi - lo < 0.05:
            continue
        _wall_id[0] += 1
        mid, length = (lo + hi) / 2, hi - lo
        if horizontal:
            box(f'wall_{_wall_id[0]}', mid, y1, length + WALL_T, WALL_T, WALL_H, '0.8 0.8 0.75 1')
        else:
            box(f'wall_{_wall_id[0]}', x1, mid, WALL_T, length + WALL_T, WALL_H, '0.8 0.8 0.75 1')


# Outer boundary.
wall(-HALF, -HALF, HALF, -HALF)
wall(-HALF, HALF, HALF, HALF)
wall(-HALF, -HALF, -HALF, HALF)
wall(HALF, -HALF, HALF, HALF)

# Central hall x, y in [-4, 4].
wall(4, -4, 4, 4, gaps=[(0.0, 2.0)])          # east -> east corridor
wall(-4, -4, -4, 4, gaps=[(0.0, 2.0)])        # west -> west corridor
wall(-4, 4, 4, 4, gaps=[(0.0, 2.0)])          # north -> north corridor
wall(-4, -4, 4, -4, gaps=[(0.0, 3.0)])        # south -> south-west warehouse
column('hall_column_1', 2.5, 2.5, r=0.2)
column('hall_column_2', -2.5, -2.5, r=0.2)
box('hall_cabinet', -3.2, 2.8, 0.6, 1.2, 0.9, '0.5 0.35 0.2 1')

# East corridor y in [-1, 1], x in [4, 15].
wall(4, 1, 15, 1, gaps=[(6.5, 1.4), (12.0, 1.4)])
wall(4, -1, 15, -1, gaps=[(10.0, 2.0)])
box('east_corridor_bin', 14.3, 0.4, 0.5, 0.5, 0.8, '0.2 0.5 0.2 1')

# West corridor y in [-1, 1], x in [-15, -4] (dead end). Was 1.5 m wide; the
# real building's narrowest corridor is 2 m.
wall(-15, 1, -4, 1)
wall(-15, -1, -4, -1, gaps=[(-11.0, 1.4)])

# North corridor x in [-1, 1], y in [4, 15].
wall(-1, 4, -1, 15, gaps=[(10.0, 1.4)])
wall(1, 4, 1, 15, gaps=[(6.0, 1.4), (12.0, 1.4)])

# North-east rooms: A (x 1..8, y 1..8 minus hall), B (x 8..15, y 1..8),
# C (x 1..15, y 8..15).
wall(8, 1, 8, 8, gaps=[(5.0, 1.4)])
wall(1, 8, 15, 8, gaps=[(11.5, 1.4)])
box('room_a_table', 5.5, 6.0, 1.6, 0.9, 0.75, '0.55 0.4 0.25 1')
box('room_a_shelf', 7.6, 3.0, 0.5, 1.8, 1.2, '0.45 0.3 0.2 1')
box('room_b_desk_1', 10.5, 4.0, 1.4, 0.7, 0.75, '0.55 0.4 0.25 1')
box('room_b_desk_2', 13.0, 6.2, 1.4, 0.7, 0.75, '0.55 0.4 0.25 1')
column('room_b_column', 12.5, 3.0)
box('room_c_partition', 6.0, 11.5, 0.15, 4.0, 1.0, '0.8 0.8 0.75 1')
box('room_c_sofa', 3.5, 13.8, 2.0, 0.8, 0.7, '0.3 0.3 0.6 1')
box('room_c_box_1', 10.0, 13.0, 0.8, 0.8, 0.8, '0.7 0.5 0.3 1')
box('room_c_box_2', 13.5, 10.0, 1.0, 1.0, 0.6, '0.7 0.5 0.3 1')

# North-west room x in [-15, -1], y in [1, 15], half split at x = -8.
wall(-8, 6, -8, 15, gaps=[(9.0, 1.6)])
box('nw_table', -5.0, 8.0, 1.8, 1.0, 0.75, '0.55 0.4 0.25 1')
box('nw_shelf_1', -14.4, 5.0, 0.6, 3.0, 1.2, '0.45 0.3 0.2 1')
box('nw_shelf_2', -11.0, 13.0, 3.0, 0.6, 1.2, '0.45 0.3 0.2 1')
column('nw_column_1', -11.0, 3.5)
column('nw_column_2', -6.0, 12.5)
box('nw_box', -3.0, 13.5, 0.7, 0.7, 0.7, '0.7 0.5 0.3 1')

# South-west warehouse x in [-15, 4], y in [-15, -4] (+ x -15..-4, y -4..-1).
wall(4, -15, 4, -4, gaps=[(-10.0, 2.0)])     # to south-east warehouse
for i, x in enumerate((-12.0, -8.0, -4.0)):
    for j, y in enumerate((-7.0, -10.5)):
        box(f'pallet_sw_{i}_{j}', x, y, 2.2, 1.2, 1.0, '0.65 0.5 0.3 1')
box('pallet_sw_loose', 0.5, -13.0, 1.2, 1.0, 0.9, '0.65 0.5 0.3 1', yaw=0.5)
for i, (x, y) in enumerate(((-12.0, -2.5), (-7.5, -2.0), (-1.5, -8.8), (1.5, -6.0))):
    column(f'sw_column_{i}', x, y, r=0.2)

# South-east warehouse x in [4, 15], y in [-15, -1].
for i, x in enumerate((7.0, 10.0, 13.0)):
    column(f'se_column_{i}_a', x, -4.5, r=0.25)
    column(f'se_column_{i}_b', x, -9.5, r=0.25)
box('se_rack_1', 9.5, -12.8, 5.0, 0.8, 1.5, '0.3 0.4 0.6 1')
box('se_rack_2', 13.8, -7.0, 0.8, 4.0, 1.5, '0.3 0.4 0.6 1')
box('se_crate_1', 6.2, -7.0, 0.8, 0.8, 0.8, '0.7 0.5 0.3 1', yaw=0.3)
box('se_crate_2', 11.5, -7.2, 1.0, 0.6, 0.6, '0.7 0.5 0.3 1', yaw=-0.4)

HEADER = """<?xml version='1.0' encoding='utf-8'?>
<!-- Generated by tools/make_large_world.py; edit the script, not this file. -->
<sdf version="1.9">
  <world name="yumi_exploration_large">
    <physics name="default" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics" />
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands" />
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster" />
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <gravity>0 0 -9.8</gravity>
    <scene>
      <ambient>0.7 0.7 0.7 1</ambient>
      <background>0.9 0.9 0.9 1</background>
    </scene>
    <light type="directional" name="sun">
      <pose>0 0 20 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <direction>-0.5 0.2 -1</direction>
    </light>
    <model name="ground">
      <static>true</static>
      <link name="ground_link">
        <collision name="ground_collision"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry></collision>
        <visual name="ground_visual"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><diffuse>0.75 0.75 0.75 1</diffuse><ambient>0.75 0.75 0.75 1</ambient></material></visual>
      </link>
    </model>
"""

if __name__ == '__main__':
    out = Path(__file__).resolve().parent.parent / 'worlds' / 'yumi_exploration_large.sdf'
    out.write_text(HEADER + '\n'.join(models) + '\n  </world>\n</sdf>\n', encoding='utf-8')
    print(f'wrote {out} ({len(models)} models)')
