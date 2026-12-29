# Yumi Autonomous Exploration

Robot Yumi tự dò map trong một vùng giới hạn, dùng ROS 2 Jazzy, Nav2 và SLAM Toolbox. Chạy được trên robot thật và trong mô phỏng Gazebo.

Hình minh họa: [world mô phỏng X5 so với map thật](yumi_exploration_sim/docs/x5_building_vs_map.png)

## Các thư mục

| Thư mục | Nội dung |
| --- | --- |
| `frontier_exploration_ros2` | Tìm frontier (ranh giới giữa vùng đã biết và chưa biết) và chọn điểm đến, viết bằng C++ |
| `bounded_exploration_real` | Điều khiển nhiệm vụ dò map trên robot thật: giới hạn vùng, gỡ kẹt, lưu map |
| `yumi_exploration_sim` | Mô phỏng Gazebo dùng cùng code với robot thật |
| `PAPER` | Tài liệu cơ sở toán học |

## Yêu cầu

- Ubuntu 24.04, ROS 2 Jazzy, Nav2, SLAM Toolbox, Gazebo
- Hai package `yumi_robot_pkg` và `yumi_phat_bang` trong cùng workspace (không có trong repo này)

## Build

Đặt repo tại `~/yumi_phat_bang/src/autonomous_mapping`, rồi chạy:

```bash
cd ~/yumi_phat_bang
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to yumi_exploration_sim
source install/setup.bash
```

## Chạy mô phỏng

```bash
ros2 launch yumi_exploration_sim sim_exploration.launch.py \
  world:=$(ros2 pkg prefix yumi_exploration_sim)/share/yumi_exploration_sim/worlds/x5_building.sdf \
  world_name:=x5_building x:=12.58 y:=4.16 yaw:=3.14159 \
  half_length_m:=40.0 half_width_m:=45.0
```

Mở terminal thứ hai để bắt đầu dò:

```bash
cd ~/yumi_phat_bang && source install/setup.bash
export ROS_DOMAIN_ID=79
ros2 service call /bounded_exploration/start std_srvs/srv/Trigger '{}'
```

## Chạy trên robot thật

Không chạy cùng lúc với AMCL hoặc một Nav2 khác. Luôn có người đứng cạnh nút E-stop.

```bash
ros2 launch bounded_exploration_real real.launch.py half_length_m:=3.0 half_width_m:=3.0
ros2 service call /bounded_exploration/start std_srvs/srv/Trigger '{}'   # terminal khác
ros2 service call /bounded_exploration/cancel std_srvs/srv/Trigger '{}'  # dừng
```

`half_length_m` và `half_width_m` là nửa chiều dài và nửa chiều rộng vùng dò, tính bằng mét.

Chi tiết: [robot thật](bounded_exploration_real/README.md), [mô phỏng](yumi_exploration_sim/README.md).

## Nguồn và giấy phép

- `frontier_exploration_ros2`: tác giả gốc Mert Güler ([repo gốc](https://github.com/mertgulerx/frontier_exploration_ros2)), giấy phép Apache-2.0, có chỉnh sửa cho Yumi.
- `bounded_exploration_real`, `yumi_exploration_sim`: BSD-3-Clause.
