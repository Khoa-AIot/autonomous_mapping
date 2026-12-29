/*
Copyright 2026 Mert Güler

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
*/

#include "frontier_exploration_ros2/frontier_explorer_core.hpp"

#include "frontier_explorer_core_detail.hpp"
#include "frontier_exploration_ros2/room_priority.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace frontier_exploration_ros2
{

bool FrontierExplorerCore::suppression_enabled() const
{
  return params.frontier_suppression_enabled;
}

bool FrontierExplorerCore::suppression_runtime_active(int64_t now_ns) const
{
  return (
    suppression_enabled() &&
    (!frontier_suppression_activation_ns_.has_value() || now_ns >= *frontier_suppression_activation_ns_));
}

bool FrontierExplorerCore::should_return_to_start_when_all_frontiers_suppressed() const
{
  return params.all_frontiers_suppressed_behavior == "return_to_start";
}

FrontierSuppression * FrontierExplorerCore::ensure_frontier_suppression()
{
  if (!suppression_enabled()) {
    return nullptr;
  }
  if (!frontier_suppression_) {
    frontier_suppression_ = std::make_unique<FrontierSuppression>(FrontierSuppressionConfig{
      params.frontier_suppression_attempt_threshold,
      params.frontier_suppression_base_size_m,
      params.frontier_suppression_expansion_size_m,
      params.frontier_suppression_timeout_s,
      params.frontier_suppression_no_progress_timeout_s,
      params.frontier_suppression_progress_epsilon_m,
      params.frontier_suppression_max_attempt_records,
      params.frontier_suppression_max_regions,
      params.frontier_visit_tolerance,
    });
  }
  return frontier_suppression_.get();
}

FrontierSequence FrontierExplorerCore::filter_frontiers_for_suppression(
  const FrontierSequence & frontiers)
{
  const int64_t now_ns = callbacks.now_ns();
  if (!suppression_runtime_active(now_ns)) {
    return frontiers;
  }
  FrontierSuppression * suppression = ensure_frontier_suppression();
  if (!suppression) {
    return frontiers;
  }
  suppression->prune_expired(now_ns);
  return suppression->filter_frontiers(frontiers);
}

void FrontierExplorerCore::record_failed_frontier_attempt(
  const std::optional<FrontierLike> & frontier)
{
  const int64_t now_ns = callbacks.now_ns();
  if (!suppression_runtime_active(now_ns) || !frontier.has_value()) {
    return;
  }
  FrontierSuppression * suppression = ensure_frontier_suppression();
  if (suppression) {
    suppression->record_failed_attempt(
      *frontier,
      now_ns,
      callbacks.log_warn);
  }
}

void FrontierExplorerCore::clear_active_goal_progress_state()
{
  if (frontier_suppression_) {
    frontier_suppression_->clear_goal_progress_tracking();
  }
}

void FrontierExplorerCore::start_active_goal_progress_tracking()
{
  const int64_t now_ns = callbacks.now_ns();
  FrontierSuppression * suppression = ensure_frontier_suppression();
  if (suppression_runtime_active(now_ns) && suppression && active_goal_kind == "frontier") {
    suppression->start_goal_progress_tracking(current_dispatch_id, now_ns);
    return;
  }
  clear_active_goal_progress_state();
}

void FrontierExplorerCore::note_active_goal_progress(double distance_remaining)
{
  if (frontier_suppression_) {
    frontier_suppression_->note_goal_progress(
      current_dispatch_id,
      distance_remaining,
      callbacks.now_ns());
  }
}

bool FrontierExplorerCore::evaluate_active_goal_progress_timeout()
{
  const int64_t now_ns = callbacks.now_ns();
  if (!suppression_runtime_active(now_ns)) {
    return false;
  }
  FrontierSuppression * suppression = ensure_frontier_suppression();
  if (!suppression ||
    active_goal_kind != "frontier" ||
    goal_state != GoalLifecycleState::ACTIVE ||
    !goal_handle ||
    cancel_request_in_progress)
  {
    return false;
  }
  suppression->prune_expired(now_ns);
  if (!suppression->is_tracking_dispatch(current_dispatch_id)) {
    suppression->start_goal_progress_tracking(current_dispatch_id, now_ns);
    return false;
  }
  if (!suppression->mark_timeout_cancel_if_needed(current_dispatch_id, now_ns)) {
    return false;
  }
  request_active_goal_cancel(
    "Canceling frontier goal after no meaningful progress was observed within suppression timeout.");
  return true;
}

void FrontierExplorerCore::handle_all_frontiers_suppressed(
  const geometry_msgs::msg::Pose & current_pose)
{
  if (
    !should_return_to_start_when_all_frontiers_suppressed() ||
    !start_pose.has_value() ||
    suppressed_return_to_start_started)
  {
    return;
  }

  if (is_pose_within_xy_tolerance(current_pose, start_pose->pose)) {
    callbacks.log_info("All frontiers remain suppressed; staying at the start pose while waiting");
    suppressed_return_to_start_started = true;
    return;
  }

  suppressed_return_to_start_started = true;
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2)
      << "All frontiers are temporarily suppressed, returning to start pose while waiting: ("
      << start_pose->pose.position.x << ", "
      << start_pose->pose.position.y << ")";

  if (!send_pose_goal(
      *start_pose,
      "suppressed_return_to_start",
      std::nullopt,
      {},
      oss.str()))
  {
    suppressed_return_to_start_started = false;
  }
}

void FrontierExplorerCore::consider_cancel_suppressed_return_to_start()
{
  if (
    !goal_in_progress ||
    active_goal_kind != "suppressed_return_to_start" ||
    !map.has_value() ||
    !costmap.has_value())
  {
    return;
  }

  const auto current_pose = callbacks.get_current_pose();
  if (!current_pose.has_value()) {
    return;
  }

  FrontierSnapshot snapshot;
  try {
    snapshot = get_frontier_snapshot(*current_pose, params.frontier_candidate_min_goal_distance_m);
  } catch (const std::out_of_range &) {
    return;
  }

  FrontierSequence filtered_frontiers = filter_frontiers_for_suppression(snapshot.frontiers);
  if (filtered_frontiers.empty()) {
    publish_frontier_markers(filtered_frontiers);
    return;
  }

  const auto selection = select_frontier(filtered_frontiers, *current_pose);
  publish_frontier_markers(filtered_frontiers);
  if (!selection.frontier.has_value()) {
    return;
  }

  const auto frontier_sequence = select_frontier_sequence(
    filtered_frontiers,
    *current_pose,
    selection.frontier);
  if (frontier_sequence.empty()) {
    return;
  }

  pending_frontier_sequence = frontier_sequence;
  pending_frontier_selection_mode = selection.mode;
  pending_frontier_dispatch_context = "suppression_cleared";
  suppressed_return_to_start_started = false;
  callbacks.log_info(
    "Frontiers are available again; preempting temporary return-to-start goal");
  dispatch_pending_frontier_goal(*current_pose);
}

bool FrontierExplorerCore::suppress_frontier_now(
  const std::optional<FrontierLike> & frontier,
  const std::string & reason)
{
  const int64_t now_ns = callbacks.now_ns();
  if (!suppression_runtime_active(now_ns) || !frontier.has_value()) {
    return false;
  }
  FrontierSuppression * suppression = ensure_frontier_suppression();
  if (!suppression) {
    return false;
  }
  const bool created = suppression->suppress_immediately(
    *frontier, params.frontier_suppression_immediate_size_m, now_ns, callbacks.log_warn);
  if (created) {
    callbacks.log_info(
      "Suppressing frontier area immediately (" + reason + "): " + describe_frontier(*frontier));
  }
  return created;
}

bool FrontierExplorerCore::blocked_frontier_observed(
  const FrontierLike & frontier,
  const geometry_msgs::msg::Pose & current_pose) const
{
  if (params.blocked_frontier_observed_radius_m <= 0.0) {
    return false;
  }
  const auto goal_point = frontier_position(frontier);
  const double distance = std::hypot(
    goal_point.first - current_pose.position.x,
    goal_point.second - current_pose.position.y);
  if (distance > params.blocked_frontier_observed_radius_m) {
    return false;
  }
  const auto local_cost = world_point_cost(local_costmap, goal_point);
  const auto global_cost = world_point_cost(costmap, goal_point);
  const int cost = std::max(local_cost.value_or(-1), global_cost.value_or(-1));
  return cost >= params.blocked_frontier_observed_cost;
}

bool FrontierExplorerCore::suppress_if_blocked_frontier_observed(
  const std::optional<FrontierLike> & frontier,
  const std::optional<geometry_msgs::msg::Pose> & current_pose)
{
  if (!frontier.has_value() || !current_pose.has_value() ||
    !blocked_frontier_observed(*frontier, *current_pose))
  {
    return false;
  }
  return suppress_frontier_now(
    frontier,
    "goal point in inscribed/lethal cost within " +
    detail::format_meters(params.blocked_frontier_observed_radius_m) + " of the robot");
}

FrontierSequence FrontierExplorerCore::enforce_goal_clearance(
  const FrontierSequence & frontiers,
  const geometry_msgs::msg::Pose & current_pose)
{
  if (params.frontier_min_clearance_m <= 0.0 || frontiers.empty() || !map.has_value()) {
    return frontiers;
  }
  std::vector<std::pair<double, double>> goals;
  goals.reserve(frontiers.size());
  for (const auto & frontier : frontiers) {
    goals.push_back(frontier_position(frontier));
  }
  GoalClearanceParams clearance;
  clearance.min_clearance_m = params.frontier_min_clearance_m;
  clearance.max_shift_m = params.frontier_goal_max_shift_m;
  clearance.clutter_radius_m = params.frontier_clutter_radius_m;
  clearance.clutter_max_density = params.frontier_clutter_max_density;
  clearance.occ_threshold = params.occ_threshold;
  const auto adjusted = adjust_goals_for_clearance(
    *map, {current_pose.position.x, current_pose.position.y}, goals, clearance);
  FrontierSequence out;
  int moved = 0;
  for (std::size_t i = 0; i < frontiers.size(); ++i) {
    if (!adjusted[i].has_value()) {
      continue;
    }
    FrontierCandidate frontier = frontiers[i];
    if (std::hypot(adjusted[i]->first - goals[i].first, adjusted[i]->second - goals[i].second) > 1e-6) {
      frontier.goal_point = *adjusted[i];
      ++moved;
    }
    out.push_back(frontier);
  }
  const std::size_t dropped = frontiers.size() - out.size();
  if (moved > 0 || dropped > 0) {
    callbacks.log_debug(
      "Goal clearance: moved " + std::to_string(moved) + ", dropped " + std::to_string(dropped) +
      " frontier goal(s) closer than " + detail::format_meters(params.frontier_min_clearance_m) +
      " to obstacles");
  }
  return out;
}

FrontierSequence FrontierExplorerCore::prioritize_corridor_frontiers(
  const FrontierSequence & frontiers,
  const geometry_msgs::msg::Pose & current_pose)
{
  if (!params.room_priority_enabled || frontiers.size() < 2 || !map.has_value()) {
    return frontiers;
  }
  std::vector<std::pair<double, double>> goals;
  goals.reserve(frontiers.size());
  for (const auto & frontier : frontiers) {
    goals.push_back(frontier_position(frontier));
  }
  RoomPriorityParams room_params;
  room_params.entrance_max_width_m = params.room_entrance_max_width_m;
  room_params.room_min_width_m = params.room_min_width_m;
  room_params.probe_radius_m = params.room_probe_radius_m;
  room_params.occ_threshold = params.occ_threshold;
  const auto info = classify_room_frontiers(
    *map, {current_pose.position.x, current_pose.position.y}, goals, room_params);
  FrontierSequence corridor;
  for (std::size_t i = 0; i < frontiers.size(); ++i) {
    if (!info[i].room_like) {
      corridor.push_back(frontiers[i]);
    }
  }
  if (corridor.empty() || corridor.size() == frontiers.size()) {
    if (corridor.empty() && last_room_deferred_count != 0U) {
      callbacks.log_info("Only room-like frontiers are left; exploring rooms now");
    }
    last_room_deferred_count = 0U;
    return frontiers;  // only rooms left (or none): no reordering
  }
  const std::size_t deferred = frontiers.size() - corridor.size();
  if (deferred != last_room_deferred_count) {
    last_room_deferred_count = deferred;
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2) << "Deferring " << deferred
        << " room-like frontier(s) behind openings < " << params.room_entrance_max_width_m
        << " m while " << corridor.size() << " corridor frontier(s) remain";
    callbacks.log_info(oss.str());
  }
  return corridor;
}

}  // namespace frontier_exploration_ros2
