#include "frontier_exploration_ros2/room_priority.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <cstdlib>
#include <queue>
#include <tuple>

namespace frontier_exploration_ros2
{

namespace
{

constexpr double kSqrt2 = 1.4142135623730951;

// Two-pass chamfer distance (cells) from every cell to the nearest occupied
// cell. Unknown cells are treated as open so a frontier facing unexplored
// space is not mistaken for a narrow spot.
std::vector<float> distance_to_occupied(const std::vector<int8_t> & occupied, int w, int h)
{
  const float inf = std::numeric_limits<float>::max() / 4.0F;
  std::vector<float> d(static_cast<std::size_t>(w) * h, inf);
  for (std::size_t i = 0; i < d.size(); ++i) {
    if (occupied[i]) {
      d[i] = 0.0F;
    }
  }
  auto at = [&](int x, int y) -> float & {return d[static_cast<std::size_t>(y) * w + x];};
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      float v = at(x, y);
      if (x > 0) {v = std::min(v, at(x - 1, y) + 1.0F);}
      if (y > 0) {
        v = std::min(v, at(x, y - 1) + 1.0F);
        if (x > 0) {v = std::min(v, at(x - 1, y - 1) + static_cast<float>(kSqrt2));}
        if (x + 1 < w) {v = std::min(v, at(x + 1, y - 1) + static_cast<float>(kSqrt2));}
      }
      at(x, y) = v;
    }
  }
  for (int y = h - 1; y >= 0; --y) {
    for (int x = w - 1; x >= 0; --x) {
      float v = at(x, y);
      if (x + 1 < w) {v = std::min(v, at(x + 1, y) + 1.0F);}
      if (y + 1 < h) {
        v = std::min(v, at(x, y + 1) + 1.0F);
        if (x + 1 < w) {v = std::min(v, at(x + 1, y + 1) + static_cast<float>(kSqrt2));}
        if (x > 0) {v = std::min(v, at(x - 1, y + 1) + static_cast<float>(kSqrt2));}
      }
      at(x, y) = v;
    }
  }
  return d;
}

}  // namespace

std::vector<RoomFrontierInfo> classify_room_frontiers(
  const OccupancyGrid2d & map,
  const std::pair<double, double> & robot_xy,
  const std::vector<std::pair<double, double>> & goal_points,
  const RoomPriorityParams & params)
{
  std::vector<RoomFrontierInfo> result(goal_points.size());
  if (!map.valid() || goal_points.empty()) {
    return result;
  }
  const int w = map.getSizeX();
  const int h = map.getSizeY();
  const double res = map.map().info.resolution;
  const auto & data = map.map().data;
  const std::size_t n = static_cast<std::size_t>(w) * h;
  std::vector<int8_t> occupied(n, 0);
  std::vector<int8_t> free(n, 0);
  for (std::size_t i = 0; i < n; ++i) {
    const int v = data[i];
    occupied[i] = v >= params.occ_threshold;
    free[i] = v >= 0 && v < params.occ_threshold;
  }
  const auto dist = distance_to_occupied(occupied, w, h);

  // Geodesic step distance from the robot through known free cells (BFS).
  int rx = 0;
  int ry = 0;
  if (!map.worldToMapNoThrow(robot_xy.first, robot_xy.second, rx, ry)) {
    return result;
  }
  std::vector<int> geo(n, -1);
  {
    std::vector<std::pair<int, int>> frontier_cells{{rx, ry}};
    geo[static_cast<std::size_t>(ry) * w + rx] = 0;
    for (std::size_t head = 0; head < frontier_cells.size(); ++head) {
      const auto [x, y] = frontier_cells[head];
      const int g = geo[static_cast<std::size_t>(y) * w + x];
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          const int nx = x + dx;
          const int ny = y + dy;
          if ((dx == 0 && dy == 0) || nx < 0 || ny < 0 || nx >= w || ny >= h) {
            continue;
          }
          const std::size_t ni = static_cast<std::size_t>(ny) * w + nx;
          if (free[ni] && geo[ni] < 0) {
            geo[ni] = g + 1;
            frontier_cells.emplace_back(nx, ny);
          }
        }
      }
    }
  }

  const int probe = std::max(1, static_cast<int>(std::ceil(params.probe_radius_m / res)));
  const int probe_sq = probe * probe;
  const int ring_sq = (probe - 2) * (probe - 2);
  std::vector<float> best;
  for (std::size_t g = 0; g < goal_points.size(); ++g) {
    int gx = 0;
    int gy = 0;
    if (!map.worldToMapNoThrow(goal_points[g].first, goal_points[g].second, gx, gy)) {
      continue;
    }
    // Start at the reachable free cell next to the goal point.
    int sx = -1;
    int sy = -1;
    for (int dy = -3; dy <= 3 && sx < 0; ++dy) {
      for (int dx = -3; dx <= 3; ++dx) {
        const int x = gx + dx;
        const int y = gy + dy;
        if (x >= 0 && y >= 0 && x < w && y < h && geo[static_cast<std::size_t>(y) * w + x] >= 0) {
          sx = x;
          sy = y;
          break;
        }
      }
    }
    if (sx < 0) {
      continue;  // not reachable through known free space: leave it alone
    }
    const int goal_geo = geo[static_cast<std::size_t>(sy) * w + sx];
    // Widest path, inside the probe disk, from the frontier back towards the
    // robot: to ring cells clearly closer to the robot than the frontier.
    const int side = 2 * probe + 1;
    best.assign(static_cast<std::size_t>(side) * side, 0.0F);
    auto local_index = [&](int x, int y) {
        return static_cast<std::size_t>(y - gy + probe) * side + (x - gx + probe);
      };
    using Item = std::tuple<float, int, int>;
    std::priority_queue<Item> queue;
    const std::size_t s0 = static_cast<std::size_t>(sy) * w + sx;
    if (std::abs(sx - gx) > probe || std::abs(sy - gy) > probe) {
      continue;
    }
    best[local_index(sx, sy)] = dist[s0];
    queue.emplace(dist[s0], sx, sy);
    float entrance = 0.0F;
    float local = 0.0F;
    while (!queue.empty()) {
      const auto [value, x, y] = queue.top();
      queue.pop();
      if (value < best[local_index(x, y)]) {
        continue;
      }
      const std::size_t i = static_cast<std::size_t>(y) * w + x;
      local = std::max(local, dist[i]);
      const int ddx = x - gx;
      const int ddy = y - gy;
      if (ddx * ddx + ddy * ddy >= ring_sq && geo[i] >= 0 &&
        geo[i] < goal_geo - probe / 2)
      {
        entrance = std::max(entrance, value);
        continue;  // reached the robot side
      }
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          const int nx = x + dx;
          const int ny = y + dy;
          const int ox = nx - gx;
          const int oy = ny - gy;
          if ((dx == 0 && dy == 0) || nx < 0 || ny < 0 || nx >= w || ny >= h ||
            ox * ox + oy * oy > probe_sq)
          {
            continue;
          }
          const std::size_t ni = static_cast<std::size_t>(ny) * w + nx;
          if (!free[ni]) {
            continue;
          }
          const float candidate = std::min(value, dist[ni]);
          if (candidate > best[local_index(nx, ny)]) {
            best[local_index(nx, ny)] = candidate;
            queue.emplace(candidate, nx, ny);
          }
        }
      }
    }
    auto & info = result[g];
    info.entrance_width_m = 2.0 * entrance * res;
    info.local_width_m = 2.0 * local * res;
    info.room_like = info.entrance_width_m > 0.0 &&
      info.entrance_width_m < params.entrance_max_width_m &&
      info.local_width_m >= params.room_min_width_m;
  }
  return result;
}

std::vector<std::optional<std::pair<double, double>>> adjust_goals_for_clearance(
  const OccupancyGrid2d & map,
  const std::pair<double, double> & robot_xy,
  const std::vector<std::pair<double, double>> & goal_points,
  const GoalClearanceParams & params)
{
  std::vector<std::optional<std::pair<double, double>>> result(goal_points.begin(), goal_points.end());
  if (!map.valid() || goal_points.empty() || params.min_clearance_m <= 0.0) {
    return result;
  }
  const int w = map.getSizeX();
  const int h = map.getSizeY();
  const double res = map.map().info.resolution;
  const auto & data = map.map().data;
  const std::size_t n = static_cast<std::size_t>(w) * h;
  std::vector<int8_t> occupied(n, 0);
  for (std::size_t i = 0; i < n; ++i) {
    occupied[i] = data[i] >= params.occ_threshold;
  }
  const auto dist = distance_to_occupied(occupied, w, h);
  const int clutter_r = std::max(1, static_cast<int>(std::lround(params.clutter_radius_m / res)));

  auto acceptable = [&](double wx, double wy) {
      int x = 0;
      int y = 0;
      if (!map.worldToMapNoThrow(wx, wy, x, y)) {
        return false;
      }
      const std::size_t i = static_cast<std::size_t>(y) * w + x;
      const int v = data[i];
      if (v < 0 || v >= params.occ_threshold) {
        return false;          // goal must be on known free space
      }
      if (dist[i] * res < params.min_clearance_m) {
        return false;
      }
      if (params.clutter_max_density > 0.0) {
        int known = 0;
        int occ = 0;
        for (int dy = -clutter_r; dy <= clutter_r; ++dy) {
          for (int dx = -clutter_r; dx <= clutter_r; ++dx) {
            const int xx = x + dx;
            const int yy = y + dy;
            if (dx * dx + dy * dy > clutter_r * clutter_r || xx < 0 || yy < 0 || xx >= w || yy >= h) {
              continue;
            }
            const int c = data[static_cast<std::size_t>(yy) * w + xx];
            if (c >= 0) {
              ++known;
              occ += c >= params.occ_threshold;
            }
          }
        }
        if (known > 0 && static_cast<double>(occ) / known > params.clutter_max_density) {
          return false;
        }
      }
      return true;
    };

  for (std::size_t g = 0; g < goal_points.size(); ++g) {
    const auto [gx, gy] = goal_points[g];
    const double dx = robot_xy.first - gx;
    const double dy = robot_xy.second - gy;
    const double len = std::hypot(dx, dy);
    result[g].reset();
    const double max_shift = std::min(params.max_shift_m, len);
    for (double s = 0.0; s <= max_shift + 1e-9; s += res) {
      const double px = len > 0.0 ? gx + dx / len * s : gx;
      const double py = len > 0.0 ? gy + dy / len * s : gy;
      if (acceptable(px, py)) {
        result[g] = std::make_pair(px, py);
        break;
      }
    }
  }
  return result;
}

}  // namespace frontier_exploration_ros2
