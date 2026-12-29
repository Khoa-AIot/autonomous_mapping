#pragma once

#include <optional>
#include <utility>
#include <vector>

#include "frontier_exploration_ros2/frontier_types.hpp"

namespace frontier_exploration_ros2
{

// Soft "corridors first, rooms later" ordering.
//
// A frontier is room-like when the widest route from the robot to it, through
// known free space, has to squeeze through an opening narrower than
// entrance_max_width_m AND the known space around the frontier is wide
// (room_min_width_m or more between obstacles), i.e. a door with an open area
// behind it. Corridors are narrow along their whole length and are not
// room-like. Room-like frontiers are only chosen when no other frontier is left.
struct RoomPriorityParams
{
  double entrance_max_width_m{1.6};
  double room_min_width_m{3.0};
  double probe_radius_m{2.5};
  int occ_threshold{OCC_THRESHOLD};
};

struct RoomFrontierInfo
{
  bool room_like{false};
  // Narrowest width (m) on the widest route robot -> frontier; 0 if unreachable.
  double entrance_width_m{0.0};
  // Widest free width (m) within probe_radius_m of the frontier goal point.
  double local_width_m{0.0};
};

std::vector<RoomFrontierInfo> classify_room_frontiers(
  const OccupancyGrid2d & map,
  const std::pair<double, double> & robot_xy,
  const std::vector<std::pair<double, double>> & goal_points,
  const RoomPriorityParams & params);

// Keep goals out of tight or cluttered spots (desk clusters, gaps narrower
// than the robot can turn in). For each goal: if the clearance to the nearest
// occupied cell is below min_clearance_m (or the occupied fraction within
// clutter_radius_m is above clutter_max_density, when > 0), the goal is moved
// toward the robot along the straight line, up to max_shift_m, to the first
// free point that passes; if none passes the result is std::nullopt (drop).
struct GoalClearanceParams
{
  double min_clearance_m{0.6};
  double max_shift_m{1.5};
  double clutter_radius_m{1.0};
  double clutter_max_density{0.0};
  int occ_threshold{OCC_THRESHOLD};
};

std::vector<std::optional<std::pair<double, double>>> adjust_goals_for_clearance(
  const OccupancyGrid2d & map,
  const std::pair<double, double> & robot_xy,
  const std::vector<std::pair<double, double>> & goal_points,
  const GoalClearanceParams & params);

}  // namespace frontier_exploration_ros2
