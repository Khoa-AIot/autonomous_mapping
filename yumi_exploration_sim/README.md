# Mô phỏng Gazebo cho tự dò map Yumi

Package `yumi_exploration_sim` chạy **đúng stack dò map của robot thật** trong Gazebo:
mission và frontier explorer của `bounded_exploration_real`, file Nav2 `nav2_gostraight.yaml`
(RPP) được chỉnh bởi cùng hàm `nav_config.write_session_config`, SLAM dùng
`mapper_params_online_async.yaml`, filter LiDAR 270° và `velocity_arbiter` của `yumi_robot_pkg`.
Chỉ khác `use_sim_time=true`. Sửa behavior trong sim là sửa luôn code chạy trên robot.

```text
Gazebo (Yumi, 2 gpu_lidar + nhiễu Gauss) -> /sim/{front,rear}_lidar/scan
  -> scan_noise (speckle, veil, dropout) -> /{front,rear}_lidar/scan
  -> laser_filters (front/rear_lidar_filter_270.yaml) -> /scan_{front,rear}_lidar_filter
  -> scan_merger (thay dual_laser_merger) -> /merged
  -> slam_toolbox (/map, map->odom) + Nav2 + mission/explorer
Nav2 -> velocity_smoother -> collision_monitor -> /cmd_vel_sources/navigation
  -> velocity_arbiter -> /cmd_vel -> Gazebo DiffDrive
Gazebo /odom -> /odometry/filtered (thay EKF)
```

## Chạy nhanh trên world X5 (bản hiện tại)

World `x5_building.sdf` dựng lại tòa nhà thật từ map `X5_19102026`. Mỗi terminal mới đều phải
`source ~/yumi_phat_bang/setup_yumi.bash` (vì `.bashrc` tự source `zackon_build_up`).
Kiểm tra không còn sim nào khác đang chạy: `pgrep -af "gz sim"` phải không in gì.

**Terminal 1: mở sim** (Gazebo + RViz + SLAM + Nav2 + mission, map trống)

```bash
source ~/yumi_phat_bang/setup_yumi.bash
ros2 launch yumi_exploration_sim sim_exploration.launch.py \
  world:=$(ros2 pkg prefix yumi_exploration_sim)/share/yumi_exploration_sim/worlds/x5_building.sdf \
  world_name:=x5_building x:=12.58 y:=4.16 yaw:=3.14159 \
  half_length_m:=40.0 half_width_m:=45.0
# thêm người đi qua lại:   person:=true person_waypoints:=1.0,4.2,9.0,4.2
# tắt nhiễu lidar:         lidar_noise:=false
# máy chậm (tắt cửa sổ Gazebo, giữ RViz): headless:=true rviz:=true
# tái hiện kẹt ở cửa:      x:=23.146 y:=-6.873 yaw:=1.828 stuck_spin_after_seconds:=10.0 (thay x/y/yaw ở trên)
```

Chờ khoảng 1 phút cho Gazebo/RViz lên hết.

**Terminal 2: kiểm tra đúng bản mới, rồi bắt đầu dò**

```bash
source ~/yumi_phat_bang/setup_yumi.bash
export ROS_DOMAIN_ID=79
ros2 param get /local_costmap/local_costmap footprint                     # [[0.515, 0.350], ...] (sim 1,03 x 0,70)
ros2 param get /global_costmap/global_costmap inflation_layer.inflation_radius   # 0.62
ros2 param get /scan_front_filter filter1.name                            # min_range (filter riêng của sim)
ros2 param get /bounded_exploration_mission escape_enabled                # True
ros2 param get /controller_server FollowPath.allow_reversing              # True (lùi khi bám path)
ros2 param get /bt_navigator default_nav_to_pose_bt_xml                   # .../navigate_to_pose_backup_first.xml
ros2 param get /bounded_exploration_mission scan_stale_grace_seconds      # 5.0
ros2 param get /frontier_explorer room_priority_enabled                   # True
ros2 param get /slam_toolbox occupancy_threshold                          # 0.25
ros2 service call /bounded_exploration/start std_srvs/srv/Trigger '{}'    # 10–30 s mới in kết quả
```

**Terminal 3: theo dõi trạng thái**

```bash
source ~/yumi_phat_bang/setup_yumi.bash
export ROS_DOMAIN_ID=79
ros2 topic echo /bounded_exploration/status --field data
```

Log quan trọng ở terminal 1:

| Log | Ý nghĩa |
| --- | --- |
| `Sending frontier goal ...` | explorer gửi goal mới |
| `Suppressing frontier area immediately (...)` | frontier không tới được, bỏ qua vùng đó 2 phút |
| `Deferring N room-like frontier(s) ...` | có phòng sau cửa, để sau, đi hành lang trước |
| `Only room-like frontiers are left; exploring rooms now` | hết hành lang, bắt đầu vào phòng |
| `STUCK_SPIN: ...` | robot đứng yên 15 s, quay 360° để SLAM cập nhật map |
| `ESCAPE: <động tác> (gap a -> b m)` | Nav2 không quay/lùi được, bộ thoát kẹt riêng đang chạy |
| `ESCAPE: free ...` | đã thoát, chặn vùng goal gây kẹt 5 phút, explorer chạy lại |
| `STUCK_SPIN: tight spot; skipping the pivot ...` | đang sát vật (< 0,27 m): không quay 360°, vào thẳng thoát kẹt (ưu tiên lùi/tiến) |
| `Running backup` (behavior_server) | recovery của Nav2: lùi trước, `Running spin` chỉ ở cuối |
| `ESCAPE: ... move with the robot ...; ignoring them` | bỏ qua điểm lidar đi theo xe (giá lidar) |
| `Robot stuck ...` | hết cách thoát: dừng mission, map vẫn được lưu |
| `HOLD: ... briefly stale` | lidar/arbiter mất ngắn (Gazebo khựng): robot đứng chờ, chưa fail |

**Dừng:** `ros2 service call /bounded_exploration/finish std_srvs/srv/Trigger '{}'` (về nhà + lưu
map) hoặc `.../cancel`; Ctrl+C terminal 1 để tắt hết. Map lưu ở `src/autonomous_mapping/yumi_exploration_sim/maps/`.

**File thống kê** `yumi_exploration_sim/maps/exploration_<mission_id>_status.json`
(ghi lại mỗi 10 s và khi lưu map): trạng thái cuối, quãng đường, số goal gửi/tới/huỷ/thất bại,
số lần kẹt và từng lần kẹt (thời điểm, vị trí, goal, khe hở, cách gỡ, kết quả, thời gian).
Trong sim gỡ kẹt không giới hạn số lần và không dừng mission vì kẹt; đứng chờ frontier không
tính là kẹt. Xem nhanh: `python3 -m json.tool <file>`.

Theo dõi riêng log explorer (terminal khác):

```bash
tail -f $(ls -t ~/.ros/log/frontier_explorer_*.log | head -1) | grep -E "Sending|Suppress|Deferring|Only room|reached"
```

**So sánh với hành vi cũ** (thêm vào lệnh launch):
`stuck_spin:=false slam_occupancy_threshold:=0.1`; tắt ưu tiên hành lang khi đang chạy:
`ros2 param set /frontier_explorer room_priority_enabled false`.

Muốn world mặc định 30 × 30 m (`yumi_exploration_large`, robot ở giữa sảnh) thì chỉ cần
`ros2 launch yumi_exploration_sim sim_exploration.launch.py`.

### Cần quan sát gì cho từng tính năng

| Tính năng | Quan sát |
| --- | --- |
| Lọc nhiễu lidar (shadow/speckle/box thân xe) | ít chấm đỏ lẻ giữa hành lang; costmap ít đốm tím ảo; ít `collision ahead` trong log controller |
| Backup lùi được | khi kẹt sát vật: log `Running backup`, robot lùi thật khoảng 0,3 m (`/cmd_vel` linear.x ≈ -0,1) |
| Suppression frontier | log `Suppressing frontier area immediately`; không gửi lại goal vào cùng chỗ trong 2 phút |
| Ưu tiên hành lang | log `Deferring ... room-like`; mũi tên magenta ở hành lang tới khi `Only room-like frontiers are left` |
| Stuck spin | robot đứng yên 15 s → status `unsticking`, quay 1 vòng, rồi `arming` → `exploring` |
| Bộ thoát kẹt | sát vật → log `ESCAPE: ...`, ưu tiên `back` > `forward` > cua > quay tại chỗ; bước 1,5 s (3 s khi khe ≥ 0,10 m); khe ≥ 0,15 m → `ESCAPE: free` → `exploring` |
| Lùi khi bám path | path nằm sau xe → robot lùi theo path (`/cmd_vel` linear.x ≈ -0,10) thay vì quay tại chỗ |
| Goal tránh chỗ chật | mũi tên goal không nằm giữa cụm bàn ghế, cách vật ≥ 0,6 m |
| Filter thân xe (sim) | không còn chấm đỏ sát mũi/đuôi xe trong RViz khi đứng chỗ trống |
| Ngưỡng SLAM 0,25 | đặt hộp trong Gazebo rồi xóa: vết đen trên `/map` mờ dần khi robot di chuyển |

### Xử lý sự cố thường gặp

| Hiện tượng | Nguyên nhân / cách xử lý |
| --- | --- |
| Robot nhảy loạn, `TF extrapolation`, `arbiter unhealthy`, mission `failed` | đang có 2 sim cùng domain 79: tắt hết (`pgrep -af "gz sim"` rồi `kill`), chạy lại 1 cái |
| `ros2 service call` đứng 10–30 s | bình thường (đợi discovery); lần gọi thứ 2 báo `A mission is already active` |
| `Timed out waiting for transform ... odom` lúc mới launch | bình thường trong 20–40 s đầu, đợi Gazebo spawn robot |
| `start_ready: false` "Chờ bản đồ SLAM mới" | đợi thêm vài giây cho SLAM ra `/map` |
| Path xanh lá xuyên qua tường đen | đang chạy `map_nav:=true` (lỗi); chạy lại với `map_nav:=false` |
| Gazebo chậm (RTF < 0,8) | thêm `headless:=true rviz:=true` (tắt cửa sổ Gazebo, giữ RViz), đóng bớt ứng dụng |
| Muốn tái hiện kẹt ở cửa | thêm `x:=23.146 y:=-6.873 yaw:=1.828 stuck_spin_after_seconds:=10.0` vào lệnh launch |
| Param in "Parameter not set" | đang chạy bản cũ: `colcon build --symlink-install` rồi launch lại |

### Màu trong RViz (`exploration.rviz`)

| Hiển thị | Màu | Ý nghĩa |
| --- | --- | --- |
| SLAM Map `/map` | xám sáng / đen / xám đậm | trống / có vật / chưa quét |
| Global Costmap | tím đậm | vật cản (lethal) |
| | xanh cyan | inscribed: tâm robot đứng đây là chạm vật (planner cấm) |
| | hồng → đỏ nhạt | inflation, cost giảm dần tới 0,61 m (explorer coi ≥ 50 là bịt) |
| | xám xanh (teal) | costmap chưa biết |
| Merged LiDAR `/merged` | chấm đỏ | điểm lidar hiện tại |
| Footprint | khung cyan | thân xe 1,03 × 0,60 m Nav2 dùng kiểm tra va chạm |
| Global Plan `/plan` | xanh lá đậm | đường planner |
| RPP Lookahead | chấm cam | điểm robot đang nhắm tới |
| Selected Frontier | mũi tên magenta | goal frontier hiện tại |
| Frontiers | ô xanh lá nhỏ | ô frontier ứng viên |
| Goal History | vàng/xanh lá/xám/đỏ + số `nF`/`nM` | đang chạy / tới / hủy / thất bại; 10 goal gần nhất có số |
| | đường xanh dương mảnh | thứ tự các goal (không phải đường robot đi) |
| ROI Boundary | khung xanh dương / khung cam | biên vùng nhiệm vụ / biên tâm robot được tới |
| | chấm tím / chấm xanh lá | điểm quan sát còn lại / đang tới |

## Chạy thử từ đầu (không có map sẵn)

SLAM chạy `mode: mapping`, không có `map_file_name`, nên mỗi lần launch đều bắt đầu từ map
trống; robot tự dò map từ vật cản trong world. **Chỉ chạy một mô phỏng tại một thời điểm**:
hai launch cùng `ROS_DOMAIN_ID=79` và cùng GZ partition sẽ tranh `/clock`, `/tf`, `/cmd_vel`
(lỗi TF extrapolation, arbiter unhealthy, mission failed).

**0. Terminal sạch.** `.bashrc` tự source `zackon_build_up`; chọn lại môi trường Yumi
trong mọi terminal dùng cho sim:

```bash
source ~/yumi_phat_bang/setup_yumi.bash
# chỉ khi đã sửa code:
cd ~/yumi_phat_bang && colcon build --symlink-install --packages-up-to yumi_exploration_sim && source setup_yumi.bash
```

**1. Terminal 1: Gazebo + SLAM + Nav2 + mission**

```bash
ros2 launch yumi_exploration_sim sim_exploration.launch.py
# tùy chọn: lidar_noise:=false | half_length_m:=8.0 half_width_m:=8.0
#           headless:=true rviz:=false | world:=<file.sdf> world_name:=<tên world>
```

Chờ 40–60 s. Log `Timed out waiting for transform ... odom` lúc đầu là bình thường.
Robot chưa chạy cho tới bước 2.

**2. Terminal 2: bắt đầu dò**

```bash
source ~/yumi_phat_bang/setup_yumi.bash
export ROS_DOMAIN_ID=79
ros2 service call /bounded_exploration/get_status std_srvs/srv/Trigger '{}'   # chờ "start_ready": true
ros2 service call /bounded_exploration/start std_srvs/srv/Trigger '{}'
```

`ros2 service call` có thể mất 10–30 s mới in kết quả. Trạng thái: `arming` → `exploring` →
`observing` → `returning` → `saving` → `completed`/`partial`.

**3. Theo dõi.** RViz: `/map`, costmap, `/explore/frontiers`, `/explore/selected_frontier`,
`/bounded_exploration/boundary`. Terminal: `ros2 topic echo /bounded_exploration/status`.

**4. Dừng.** `ros2 service call /bounded_exploration/finish std_srvs/srv/Trigger '{}'` (kết thúc,
quay về, lưu map) hoặc `.../cancel` (dừng ngay). Ctrl+C terminal 1 để tắt hết.

**5. Map.** Mission tự lưu vào `src/autonomous_mapping/yumi_exploration_sim/maps/exploration_<mission_id>.{yaml,pgm}` (đổi bằng `map_output_dir:=...`).
Lưu tay khi launch **còn đang chạy** (terminal 2):

```bash
ros2 run nav2_map_server map_saver_cli -f ~/yumi_phat_bang/src/autonomous_mapping/yumi_exploration_sim/maps/thu_sim --ros-args -p use_sim_time:=true
```

**6. Chạy lại từ đầu:** Ctrl+C terminal 1 rồi lặp lại bước 1.

## Tham số launch hay dùng

| Tham số | Mặc định | Ý nghĩa |
| --- | --- | --- |
| `world`, `world_name` | `worlds/yumi_exploration_large.sdf`, `yumi_exploration_large` | world và tên `<world name>` trong SDF |
| `x`, `y`, `yaw` | 0 | vị trí spawn |
| `half_length_m`, `half_width_m` | 14, 14 | nửa cạnh vùng nhiệm vụ quanh pose lúc `start` |
| `lidar_noise` | true | bật/tắt toàn bộ nhiễu |
| `lidar_noise_stddev` | 0.02 | nhiễu Gauss (m) trong Gazebo |
| `speckle_probability` | 0.0005 | xác suất mỗi tia thành điểm ảo gần (≤ 3 m) |
| `veil_probability` | 0.3 | xác suất mỗi mép vật thể sinh điểm "mixed pixel" |
| `dropout_probability` | 0.01 | xác suất mỗi tia mất (inf) |
| `headless`, `rviz` | false, true | chạy không GUI: `headless:=true rviz:=false` |
| `use_nvidia` | auto | render Gazebo trên GPU NVIDIA (laptop hybrid); `false` để tắt |
| `merger` | python | `dual_laser_merger` nếu đã `sudo apt install ros-jazzy-dual-laser-merger` |
| `slam_occupancy_threshold` | 0.25 | chỉ sim; robot thật dùng 0.1 trong yumi_robot_pkg |
| `stuck_spin`, `stuck_spin_after_seconds` | true, 15 | robot đứng yên quá N s khi đang dò → quay 360° để SLAM cập nhật map |
| `person`, `person_waypoints`, `person_speed` | false, `3.5,-6.0,3.5,-18.0`, 0.7 | người (trụ 1,7 m) đi qua lại giữa các điểm (toạ độ world) |
| `map_nav` | false | thử nghiệm, đang lỗi xóa nhầm tường; giữ `false` |
| `map_cleanup` | false | thử nghiệm, xóa nhầm đồ nhỏ thật; giữ `false` |
| `footprint_width_m` | 0.70 | bề ngang footprint sim (bánh nhô ra ±0,34 m); `0` = dùng 0,60 của robot thật |
| `frontier_min_clearance_m` | 0.6 | dời/bỏ goal cách vật < 0,6 m (khe giữa bàn ghế) |
| `escape` | true | bộ thoát kẹt riêng khi Spin/BackUp của Nav2 bị hủy |
| `rpp_allow_reversing` | true | RPP được lùi khi bám path (tắt quay tại chỗ trước khi đi) |
| `recovery_backup_first` | true | BT recovery riêng: BackUp 2 lần rồi mới Spin |
| `lidar_filter_front`, `lidar_filter_rear` | `config/sim_*_lidar_filter.yaml` | chuỗi filter riêng của sim (bỏ tia ≤ 0,16 m, hộp thân ±0,62 × ±0,40) |
| `max_angular_speed` (0,40), `allow_unknown`, `footprint_margin_m`, `observation_*` | như `real.launch.py` | |

So sánh có/không nhiễu: chạy hai lần với `lidar_noise:=false` và `lidar_noise:=true`.

## World `yumi_exploration_large.sdf`

30 × 30 m, robot xuất phát giữa sảnh 8 × 8 m. Ba hành lang đông, bắc, tây đều rộng 2,0 m
(tây cụt ở tường ngoài), cửa phòng 1,4 m, hai kho phía nam có kệ/pallet (lối đi ≥ 1,8 m) và cột.
Explorer ưu tiên hành lang (`room_priority_enabled`): phòng sau cửa hẹp chỉ được dò khi hết
frontier hành lang.
Sửa world bằng `tools/make_large_world.py` rồi chạy lại script, không sửa tay file SDF.

## Khác với robot thật

- Không có EKF: `/odometry/filtered` là odom Gazebo (không trượt bánh).
- LiDAR mô phỏng nhìn thấy thân xe
  qua cửa sổ 270° (khoảng -117°..+21° trong frame LiDAR trước); filter `self_body` (LaserScanBoxFilter ±0,57 × ±0,49 m, rộng hơn thân 1,03 × 0,60 m; đề xuất ±0,57 × ±0,40) trong chuỗi filter của yumi_robot_pkg bỏ các điểm này. Nên kiểm tra `/merged` trên robot
  thật xem có điểm nằm trong footprint không.
- `/clock` được giảm còn 100 Hz (`clock_rate_hz`) để các node Python không tốn CPU.

## World từ map thật `x5_building.sdf`

Sinh từ map đã quét `yumi_robot_pkg/maps/X5_19102026.{yaml,pgm}` bằng
`tools/map_to_world.py` (ô occupied + biên free/unknown → tường cao 1,5 m, gộp ô 0,1 m thành
1621 hộp, giữ đúng toạ độ frame map). Ảnh so sánh: `docs/x5_building_vs_map.png`
(đỏ = tường trong world, chấm xanh = điểm spawn gợi ý).

```bash
ros2 launch yumi_exploration_sim sim_exploration.launch.py \
  world:=$(ros2 pkg prefix yumi_exploration_sim)/share/yumi_exploration_sim/worlds/x5_building.sdf \
  world_name:=x5_building x:=12.58 y:=4.16 yaw:=0.0 half_length_m:=40.0 half_width_m:=45.0
```

Sinh lại từ map khác: `python3 tools/map_to_world.py <map.yaml> worlds/<ten>.sdf --height 1.5`
rồi `colcon build --packages-select yumi_exploration_sim`.

Lưu ý: bề rộng hành lang trong world bằng bề rộng vùng free trên map (~1,45–1,85 m), có thể hẹp
hơn thực tế vì SLAM làm tường dày thêm.

## Người đi qua: `/map_nav`, dọn map, người đi tuần

**Đang thử nghiệm, mặc định tắt:** `map_nav` hiện xóa nhầm cả tường thật (khoảng 25% ô tường),
`map_cleanup` xóa nhầm đồ nhỏ thật. Chỉ bật khi muốn thử.

- `map_nav:=true`: node `bounded_exploration_real/map_nav` publish
  `/map_nav` = `/map` trừ các ô occupied mà tia `/merged` hiện đang đi xuyên qua (≥ 2 scan,
  giữ 120 s, không xóa ô quanh điểm dội). Static layer của global costmap và mission đọc
  `/map_nav`; map lưu vẫn là `/map` gốc.
- `map_cleanup:=true`: khi lưu, mission ghi thêm `<map>_clean.{yaml,pgm}` bỏ cụm occupied
  < 0,3 m² nằm lọt giữa vùng trống. Dọn tay: `ros2 run bounded_exploration_real map_cleanup <map.yaml> [0.3]`.
- `person:=true person_waypoints:=x1,y1,x2,y2 person_speed:=0.7`: hình trụ cao 1,7 m đi qua lại
  (toạ độ world). Mặc định là hành lang trái của world x5.
