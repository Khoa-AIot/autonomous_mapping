#include <gtest/gtest.h>

#include <nav_msgs/msg/occupancy_grid.hpp>

#include <utility>
#include <vector>

#include "frontier_exploration_ros2/room_priority.hpp"

namespace frontier_exploration_ros2
{
namespace
{

// 0.05 m grid, 16 x 10 m. Layout (x right, y up):
//   corridor y in [2.0, 3.4) (1.4 m wide), x in [0, 16), walls above and below,
//   open (unknown) beyond x = 16;
//   room x in [6, 11), y in [3.4+0.1, 9) behind a 1.0 m door at x in [8, 9).
// Known free: whole corridor + the first 2 m of the room behind the door.
class RoomMap
{
public:
  RoomMap()
  {
    msg.info.resolution = 0.05;
    msg.info.width = 320;
    msg.info.height = 200;
    msg.info.origin.orientation.w = 1.0;
    msg.data.assign(static_cast<std::size_t>(320 * 200), -1);
    fill(0.0, 15.5, 2.0, 3.4, 0);        // corridor free (unknown beyond x = 15.5)
    fill(0.0, 16.0, 1.9, 2.0, 100);      // corridor lower wall
    fill(0.0, 8.0, 3.4, 3.5, 100);       // upper wall, left of the door
    fill(9.0, 16.0, 3.4, 3.5, 100);      // upper wall, right of the door
    fill(8.0, 9.0, 3.4, 3.5, 0);         // door 1.0 m
    fill(6.0, 11.0, 3.5, 5.5, 0);        // first 2 m of the room seen through the door
    fill(5.9, 6.0, 3.5, 9.0, 100);       // room side walls
    fill(11.0, 11.1, 3.5, 9.0, 100);
  }

  void fill(double x0, double x1, double y0, double y1, int value)
  {
    for (int y = static_cast<int>(y0 / 0.05); y < static_cast<int>(y1 / 0.05); ++y) {
      for (int x = static_cast<int>(x0 / 0.05); x < static_cast<int>(x1 / 0.05); ++x) {
        msg.data[static_cast<std::size_t>(y * 320 + x)] = static_cast<int8_t>(value);
      }
    }
  }

  nav_msgs::msg::OccupancyGrid msg;
};

TEST(RoomPriorityTests, RoomBehindDoorIsRoomLikeCorridorEndIsNot)
{
  RoomMap room;
  OccupancyGrid2d map(room.msg);
  const std::vector<std::pair<double, double>> goals = {
    {15.4, 2.7},   // corridor end facing unknown
    {8.5, 5.4},    // inside the room, at the edge of what was seen
  };
  const auto info = classify_room_frontiers(map, {2.0, 2.7}, goals, RoomPriorityParams{});
  ASSERT_EQ(info.size(), 2U);
  EXPECT_FALSE(info[0].room_like);
  EXPECT_NEAR(info[0].local_width_m, 1.4, 0.15);
  EXPECT_TRUE(info[1].room_like);
  EXPECT_NEAR(info[1].entrance_width_m, 1.0, 0.15);
  EXPECT_GE(info[1].local_width_m, 3.0);
}

TEST(RoomPriorityTests, RobotInsideRoomSeesNoNarrowEntrance)
{
  RoomMap room;
  OccupancyGrid2d map(room.msg);
  const auto info = classify_room_frontiers(map, {8.5, 4.5}, {{8.5, 5.4}}, RoomPriorityParams{});
  EXPECT_FALSE(info[0].room_like);   // no door between robot and frontier
}

TEST(RoomPriorityTests, WideOpeningIsNotARoom)
{
  RoomMap room;
  room.fill(6.0, 11.0, 3.4, 3.5, 0);   // remove the wall: 5 m opening, like a hall
  OccupancyGrid2d map(room.msg);
  const auto info = classify_room_frontiers(map, {2.0, 2.7}, {{8.5, 5.4}}, RoomPriorityParams{});
  EXPECT_FALSE(info[0].room_like);
}

TEST(GoalClearanceTests, CentreKeptWallHuggingDroppedTightSpotMoved)
{
  RoomMap room;
  room.fill(8.0, 8.1, 4.5, 4.6, 100);    // desk leg inside the room, 0.1 m blob
  OccupancyGrid2d map(room.msg);
  GoalClearanceParams params;
  params.min_clearance_m = 0.6;
  params.max_shift_m = 1.5;
  const auto out = adjust_goals_for_clearance(
    map, {2.0, 2.7},
    {{15.4, 2.7},     // corridor centre: 0.7 m clearance, kept
     {15.4, 2.1},     // 0.1 m from the corridor wall, nowhere better within 1.5 m
     {8.3, 4.7}},     // next to the desk leg in the room: moved away toward the robot
    params);
  ASSERT_TRUE(out[0].has_value());
  EXPECT_NEAR(out[0]->first, 15.4, 1e-9);
  EXPECT_FALSE(out[1].has_value());
  ASSERT_TRUE(out[2].has_value());
  EXPECT_LT(out[2]->first, 8.3);       // shifted along the line toward the robot
}

TEST(GoalClearanceTests, DisabledReturnsInput)
{
  RoomMap room;
  OccupancyGrid2d map(room.msg);
  GoalClearanceParams params;
  params.min_clearance_m = 0.0;
  const auto out = adjust_goals_for_clearance(map, {2.0, 2.7}, {{15.4, 2.1}}, params);
  ASSERT_TRUE(out[0].has_value());
  EXPECT_NEAR(out[0]->second, 2.1, 1e-9);
}

}  // namespace
}  // namespace frontier_exploration_ros2
