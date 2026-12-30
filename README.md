<a id="readme-top"></a>

<div align="center">

# Yumi Autonomous Mapping

**Robot Yumi tự đi, tự dò và tự lưu bản đồ trong một vùng giới hạn.**<br>
Cùng một bộ code chạy trên robot thật và trong mô phỏng Gazebo.

[![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?style=for-the-badge&logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420?style=for-the-badge&logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/24.04/)
[![Nav2](https://img.shields.io/badge/Nav2-RPP_%2B_Smac_2D-0969DA?style=for-the-badge)](https://docs.nav2.org/)
[![C++](https://img.shields.io/badge/C%2B%2B-explorer-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)](frontier_exploration_ros2)
[![Python](https://img.shields.io/badge/Python-mission-3776AB?style=for-the-badge&logo=python&logoColor=white)](bounded_exploration_real)

[![License](https://img.shields.io/badge/License-BSD--3--Clause_%7C_Apache--2.0-1A7F37?style=flat-square)](#giấy-phép-và-ghi-nguồn)
[![Last commit](https://img.shields.io/github/last-commit/Khoa-AIot/autonomous_mapping?style=flat-square)](https://github.com/Khoa-AIot/autonomous_mapping/commits/main)
[![Issues](https://img.shields.io/github/issues/Khoa-AIot/autonomous_mapping?style=flat-square)](https://github.com/Khoa-AIot/autonomous_mapping/issues)
[![Stars](https://img.shields.io/github/stars/Khoa-AIot/autonomous_mapping?style=flat-square)](https://github.com/Khoa-AIot/autonomous_mapping/stargazers)

<img src="docs/images/kham_pha_x5.gif" alt="Minh họa robot Yumi dò hết hành lang rồi mới vào phòng trong world X5" width="860">

<sub>Ảnh minh họa nguyên lý, vẽ bằng <a href="docs/tools/make_hero_gif.py">make_hero_gif.py</a> trên tường của <code>x5_building.sdf</code>. Đây không phải bản ghi Gazebo hay robot thật.</sub>

[Chạy thử ngay](#chạy-mô-phỏng) · [Chạy trên robot thật](#chạy-trên-robot-thật) · [Cách hoạt động](#cách-hoạt-động) · [Tài liệu toán (PDF)](PAPER/Yumi_Exploration_Co_so_toan_hoc.pdf)

</div>

## Mục lục

- [Tổng quan](#tổng-quan)
- [Các package](#các-package)
- [Kiến trúc](#kiến-trúc)
- [Cài đặt và build](#cài-đặt-và-build)
- [Chạy mô phỏng](#chạy-mô-phỏng)
- [Chạy trên robot thật](#chạy-trên-robot-thật)
- [Điều khiển nhiệm vụ](#điều-khiển-nhiệm-vụ)
- [Cách hoạt động](#cách-hoạt-động)
  - [Giới hạn vùng dò](#1-giới-hạn-vùng-dò)
  - [Tìm frontier](#2-tìm-frontier)
  - [Hành lang trước, phòng sau](#3-hành-lang-trước-phòng-sau)
  - [Chọn frontier đi tiếp](#4-chọn-frontier-đi-tiếp)
  - [Inflation và lối hẹp](#5-inflation-và-lối-hẹp)
  - [Phát hiện kẹt và thoát kẹt](#6-phát-hiện-kẹt-và-thoát-kẹt)
- [Kết quả mô phỏng](#kết-quả-mô-phỏng)
- [Tham số](#tham-số)
- [Topic và service](#topic-và-service)
- [Khác gì so với bản gốc](#khác-gì-so-với-bản-gốc)
- [Kiểm thử](#kiểm-thử)
- [Xử lý sự cố](#xử-lý-sự-cố)
- [Giới hạn hiện tại](#giới-hạn-hiện-tại)
- [Giấy phép và ghi nguồn](#giấy-phép-và-ghi-nguồn)

## Tổng quan

Đặt robot vào một nơi chưa có bản đồ, gọi một service, và robot tự làm phần còn lại: tìm chỗ chưa biết, đi tới đó, lặp lại cho đến khi hết, rồi quay về chỗ xuất phát và lưu bản đồ.

Chỗ robot tìm đến gọi là **frontier**: ranh giới giữa vùng đã biết là trống và vùng chưa biết. Mỗi lần tới một frontier, LiDAR nhìn thấy thêm một phần mới và bản đồ lớn lên.

| Tính năng | Robot làm gì |
| --- | --- |
| **Giới hạn vùng** | Chỉ dò trong hình chữ nhật quanh điểm xuất phát, kích thước do bạn đặt |
| **Hành lang trước** | Quét hết hành lang rồi mới vào các phòng sau cửa hẹp |
| **Không lặp goal hỏng** | Bỏ qua 2 phút những chỗ Nav2 không tới được |
| **Goal có khoảng trống** | Dời hoặc bỏ goal cách vật cản dưới 0,6 m |
| **Tự thoát kẹt** | Lùi, tiến hoặc cua từng bước nhỏ, kiểm tra bằng LiDAR trước mỗi bước |
| **Dừng an toàn** | Giữ robot đứng yên khi LiDAR, TF hoặc vị trí bị trễ, và dừng khẩn nếu kéo dài |
| **Tự lưu** | Lưu bản đồ, kèm file thống kê quãng đường, goal và số lần kẹt |

> [!NOTE]
> Bộ thoát kẹt và chế độ lùi theo đường mặc định **bật trong mô phỏng** và **tắt trên robot thật**. Xem [bảng so sánh](#mô-phỏng-và-robot-thật-khác-nhau-ở-đâu).

<p align="right"><a href="#readme-top">về đầu trang</a></p>

## Các package

| Package | Ngôn ngữ | Vai trò |
| --- | --- | --- |
| [`frontier_exploration_ros2`](frontier_exploration_ros2) | C++ | Tìm frontier và chọn điểm đến. Dựa trên [bản gốc của Mert Güler](https://github.com/mertgulerx/frontier_exploration_ros2), có [chỉnh sửa cho Yumi](#khác-gì-so-với-bản-gốc) |
| [`bounded_exploration_real`](bounded_exploration_real) | Python | Nhiệm vụ dò map: giới hạn vùng, canh an toàn, gỡ kẹt, quay về, lưu map |
| [`yumi_exploration_sim`](yumi_exploration_sim) | Python | Gazebo với LiDAR có nhiễu, hai world, dùng lại toàn bộ nhiệm vụ của robot thật |
| [`PAPER`](PAPER) | PDF | Cơ sở toán học đầy đủ, 16 trang |

<details>
<summary><b>Cây thư mục</b></summary>

```text
autonomous_mapping/
├── frontier_exploration_ros2/      # explorer C++ (Apache-2.0)
│   ├── src/room_priority.cpp       # hành lang trước, goal có khoảng trống
│   └── test/                       # gtest
├── bounded_exploration_real/
│   ├── bounded_exploration_real/
│   │   ├── mission.py              # máy trạng thái của nhiệm vụ
│   │   ├── nav_config.py           # chỉnh cấu hình Nav2 cho phiên dò map
│   │   ├── geometry.py             # vùng dò, mặt nạ cấm
│   │   ├── stuck_detector.py       # phát hiện đứng yên
│   │   └── escape_planner.py       # chọn động tác thoát kẹt
│   ├── config/explorer.yaml        # tham số explorer
│   └── launch/real.launch.py       # chạy trên robot thật
├── yumi_exploration_sim/
│   ├── launch/sim_exploration.launch.py
│   ├── worlds/                     # x5_building, yumi_exploration_large
│   └── tools/map_to_world.py       # biến map đã quét thành world Gazebo
├── docs/                           # hình và script vẽ hình của README
└── PAPER/
```

</details>

## Kiến trúc

```mermaid
flowchart TB
    subgraph S["Cảm biến"]
        direction LR
        L["2 LiDAR<br/>trước và sau"] --> F["Lọc và gộp scan"]
        O["Odometry"]
    end
    F -- "/merged" --> SLAM["SLAM Toolbox"]
    SLAM -- "/map" --> M["mission<br/>giới hạn vùng, canh an toàn"]
    M -- "/bounded_exploration/map" --> E["frontier_explorer<br/>chọn điểm đến"]
    E -- "NavigateToPose" --> N["Nav2<br/>Smac 2D + RPP"]
    M -- "vùng cấm" --> N
    F -- "/merged" --> N
    O --> N
    N --> VS["velocity_smoother"] --> CM["collision_monitor"] --> VA["velocity_arbiter"]
    M -- "giữ xe, dừng khẩn" --> VA
    VA -- "/cmd_vel" --> R(["Yumi"])

    classDef own fill:#ddf4ff,stroke:#0969da,color:#1f2328;
    classDef safe fill:#ffebe9,stroke:#cf222e,color:#1f2328;
    class M,E own;
    class VS,CM,VA safe;
```

Khối xanh là phần tự dò trong repo này. Việc lập đường, bám đường và tránh va chạm do [Nav2](https://github.com/ros-navigation/navigation2) đảm nhiệm, xem [nguồn và giấy phép](#nguồn-bên-ngoài). Khối đỏ là chuỗi an toàn vận tốc: mọi lệnh đều phải đi qua, và chỉ `velocity_arbiter` được phát `/cmd_vel`.

Một nhiệm vụ đi qua các trạng thái sau:

```mermaid
stateDiagram-v2
    direction LR
    [*] --> idle
    idle --> arming: start
    arming --> exploring: mọi điều kiện đã sẵn sàng
    exploring --> unsticking: đứng yên quá lâu
    unsticking --> arming: đã thoát
    exploring --> observing: hết frontier
    exploring --> returning: finish hoặc hết giờ
    observing --> returning: xem xong tối đa 6 điểm
    returning --> saving: về tới nhà, hoặc thử 3 lần không được
    saving --> [*]: completed, partial hoặc return_failed
```

<sub>Sơ đồ lược bớt trạng thái trung gian <code>stopping</code> (chờ Nav2 dừng hẳn) cùng <code>paused</code>, <code>cancelled</code> và <code>failed</code>.</sub>

<p align="right"><a href="#readme-top">về đầu trang</a></p>

## Cài đặt và build

**Cần có**

- Ubuntu 24.04, ROS 2 Jazzy, Nav2, SLAM Toolbox
- Gazebo và `ros_gz` nếu chạy mô phỏng
- **Trên branch `feat/standalone-sim`:** `yumi_exploration_sim` đã tích hợp sẵn URDF, mesh `.STL`, các file cấu hình Nav2/SLAM/geometry, `velocity_arbiter` và `clock_throttle`, nên **không cần** `yumi_robot_pkg`, `yumi_phat_bang` hay `topic_tools` để build và chạy mô phỏng Gazebo.

> [!IMPORTANT]
> Khi chạy trên **robot thật** (`bounded_exploration_real/launch/real.launch.py`), vẫn cần `yumi_robot_pkg` (driver phần cứng, EKF, LiDAR, `MAP_GENERATING.launch.py`).

**1. Clone (hoặc dùng trực tiếp repo này)**

```bash
git clone https://github.com/Khoa-AIot/autonomous_mapping.git
cd autonomous_mapping
git checkout feat/standalone-sim
```

**2. Cài các gói phụ thuộc**

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths . --ignore-src -r -y
```

**3. Build**

```bash
colcon build --symlink-install
source install/setup.bash
```

<p align="right"><a href="#readme-top">về đầu trang</a></p>

## Chạy mô phỏng

**Terminal 1: mở Gazebo, RViz, SLAM, Nav2 và nhiệm vụ**

```bash
cd autonomous_mapping && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch yumi_exploration_sim sim_exploration.launch.py \
  world:=$(ros2 pkg prefix yumi_exploration_sim)/share/yumi_exploration_sim/worlds/x5_building.sdf \
  world_name:=x5_building x:=12.58 y:=4.16 yaw:=3.14159 \
  half_length_m:=40.0 half_width_m:=45.0
```

Chờ khoảng 1 phút cho mọi thứ lên hết. Robot đứng yên cho tới khi bạn gọi `start`.

**Terminal 2: bắt đầu dò**

```bash
cd autonomous_mapping && source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=79
ros2 service call /bounded_exploration/start std_srvs/srv/Trigger '{}'
```

> [!TIP]
> Mô phỏng chạy ở `ROS_DOMAIN_ID=79`, tách khỏi robot thật. Quên dòng `export` thì terminal 2 sẽ không thấy service nào.

> [!WARNING]
> Chỉ chạy **một** mô phỏng tại một thời điểm. Hai mô phỏng cùng domain sẽ tranh `/clock`, `/tf` và `/cmd_vel`.

<details>
<summary><b>Các biến thể hay dùng</b></summary>

| Muốn | Thêm vào lệnh launch |
| --- | --- |
| World kho hàng 30 × 30 m | bỏ hết tham số, chỉ gọi `ros2 launch yumi_exploration_sim sim_exploration.launch.py` |
| Tắt nhiễu LiDAR | `lidar_noise:=false` |
| Có người đi qua lại | `person:=true person_waypoints:=1.0,4.2,9.0,4.2` |
| Máy chậm, giữ RViz nhưng tắt cửa sổ Gazebo | `headless:=true rviz:=true` |
| Tái hiện cảnh kẹt ở cửa | `x:=23.146 y:=-6.873 yaw:=1.828 stuck_spin_after_seconds:=10.0` (thay x, y, yaw cũ) |

Danh sách đầy đủ và ý nghĩa từng màu trong RViz nằm ở [README của mô phỏng](yumi_exploration_sim/README.md).

</details>

<p align="right"><a href="#readme-top">về đầu trang</a></p>

## Chạy trên robot thật

> [!CAUTION]
> - Luôn có người đứng cạnh nút E-stop vật lý và cầm tay điều khiển.
> - Không chạy cùng lúc với AMCL, `map_server` hoặc một Nav2 khác: chúng sẽ tranh TF `map → odom` và action `/navigate_to_pose`.
> - Lần đầu nên dùng vùng nhỏ, ví dụ 6 × 6 m như lệnh dưới.

**Terminal 1**

```bash
cd ~/yumi_phat_bang && source install/setup.bash
ros2 launch bounded_exploration_real real.launch.py half_length_m:=3.0 half_width_m:=3.0
```

**Terminal 2:** xem đã sẵn sàng chưa, rồi mới cho chạy

```bash
cd ~/yumi_phat_bang && source install/setup.bash
ros2 service call /bounded_exploration/get_status std_srvs/srv/Trigger '{}'   # chờ "start_ready": true
ros2 service call /bounded_exploration/start std_srvs/srv/Trigger '{}'
```

`half_length_m` và `half_width_m` là **nửa** chiều dài và **nửa** chiều rộng của vùng dò, tính từ chỗ robot đứng lúc gọi `start`.

Nếu phần cứng và SLAM đã chạy sẵn, thêm `start_hardware:=false start_slam:=false`.

### Mô phỏng và robot thật khác nhau ở đâu

| Mục | Mô phỏng | Robot thật |
| --- | --- | --- |
| Footprint Nav2 | 1,03 × 0,70 m (bánh nhô ra trong mô hình) | 1,03 × 0,60 m |
| Vùng dò mặc định | 28 × 28 m | 10 × 10 m |
| Phát hiện kẹt và quay 360° | bật | tắt |
| Bộ thoát kẹt riêng | bật | tắt |
| RPP được lùi theo đường | bật | tắt (`rpp_allow_reversing:=true` để bật) |
| Recovery lùi trước, quay sau | bật | tắt (`recovery_backup_first:=true` để bật) |
| Giới hạn thời gian | 60 phút | 30 phút |
| Nơi lưu map | `yumi_exploration_sim/maps/` | `~/yumi_maps/bounded_exploration/` |

<p align="right"><a href="#readme-top">về đầu trang</a></p>

## Điều khiển nhiệm vụ

Mọi service dưới đây đều có kiểu `std_srvs/srv/Trigger`:

```bash
ros2 service call /bounded_exploration/<lệnh> std_srvs/srv/Trigger '{}'
```

| Lệnh | Tác dụng | Có lưu map không |
| --- | --- | :---: |
| `start` | Bắt đầu dò | |
| `get_status` | Trạng thái hiện tại và lý do đang chờ | |
| `pause` / `resume` | Tạm dừng / chạy tiếp | |
| `finish` | Kết thúc sớm, quay về chỗ xuất phát | có |
| `cancel` | Dừng tại chỗ | **không** |

Theo dõi liên tục:

```bash
ros2 topic echo /bounded_exploration/status --field data
```

Sau mỗi lần chạy, thư mục lưu map có ba file:

| File | Nội dung |
| --- | --- |
| `exploration_<id>.yaml`, `exploration_<id>.pgm` | Bản đồ, dùng được ngay với `nav2_map_server` |
| `exploration_<id>_status.json` | Thời gian, quãng đường, số goal gửi / tới / hủy / hỏng, và từng lần kẹt |

<p align="right"><a href="#readme-top">về đầu trang</a></p>

## Cách hoạt động

```mermaid
flowchart TD
    A["Bản đồ mới từ SLAM"] --> B["Che phần ngoài vùng dò"]
    B --> C["Tìm các cụm frontier"]
    C --> D["Bỏ cụm quá ngắn và chỗ vừa thất bại"]
    D --> E{"Còn frontier?"}
    E -- "không, 3 lần liên tiếp" --> Z["Xong: xem lại vài điểm,<br/>về nhà, lưu map"]
    E -- "có" --> G["Dời goal ra chỗ thoáng"]
    G --> H{"Có frontier hành lang?"}
    H -- "có" --> I["Tạm gác các phòng"]
    H -- "không" --> J["Xét các phòng"]
    I --> K["Tính chi phí, chọn thứ tự đi tốt nhất"]
    J --> K
    K --> N["Gửi goal đầu tiên cho Nav2"]
    N --> A
```

Phần này giải thích từng bước theo thứ tự: ý tưởng trước, công thức sau, rồi tới hình. Mỗi mục có bảng ký hiệu riêng. Phần toán đầy đủ nằm trong [PAPER](PAPER/Yumi_Exploration_Co_so_toan_hoc.pdf).

### 1. Giới hạn vùng dò

**Ý tưởng.** Lúc gọi `start`, robot vẽ một hình chữ nhật quanh mình, xoay theo hướng đang nhìn. Để biết một điểm có nằm trong không, ta xoay điểm đó về hệ trục của robot rồi so với hai nửa cạnh.

```math
\left|\cos\psi_s\,\Delta x+\sin\psi_s\,\Delta y\right|\le a-\mu
\qquad\text{và}\qquad
\left|-\sin\psi_s\,\Delta x+\cos\psi_s\,\Delta y\right|\le b-\mu
```

<div align="center"><img src="docs/images/hinh_roi.png" alt="Vùng dò hình chữ nhật xoay theo hướng xuất phát, với lề mu" width="620"></div>

| Ký hiệu | Ý nghĩa | Giá trị |
| :---: | --- | --- |
| $a,\ b$ | nửa chiều dài, nửa chiều rộng vùng dò | `half_length_m`, `half_width_m` |
| $\mu$ | lề để thân xe không chạm biên | 0,80 m (`footprint_margin_m`) |
| $\psi_s$ | hướng robot lúc xuất phát | đo lúc `start` |
| $\Delta x,\ \Delta y$ | tọa độ điểm đang xét trừ tọa độ xuất phát | m |
| $x',\ y'$ | hai trục của vùng dò | |

Trong hình, chỉ $p_1$ hợp lệ. $p_2$ nằm trong biên nhiệm vụ nhưng phạm vào lề, còn $p_3$ ở hẳn bên ngoài. Vùng cấm được dùng ở ba nơi độc lập: explorer coi là tường, Nav2 coi là vùng cấm, và nhiệm vụ dừng khẩn nếu tâm robot vượt biên.

### 2. Tìm frontier

**Ý tưởng.** Đổ nước từ chỗ robot đứng, cho nước chảy qua các ô trống. Nơi nước chạm vùng chưa biết chính là frontier. Cách loang này là tìm kiếm theo chiều rộng (BFS), nên vùng trống mà robot không đi tới được sẽ tự bị bỏ qua.

Một ô $c$ là frontier khi ô đó chưa biết, có ô trống kề bên, và không kề ô bị chặn:

```math
m(c)=-1
\ \wedge\ \exists\,u\in N_8(c):\ m(u)=0
\ \wedge\ \nexists\,u\in N_8(c):\ \hat c(u)\ge\tau
```

<div align="center">

| | | | | | |
| :---: | :---: | :---: | :---: | :---: | :---: |
| ⬛ | ⬛ | ⬛ | ⬛ | ⬛ | ⬛ |
| ⬜ | ⬜ | ⬜ | ⬜ | 🌫️ | 🌫️ |
| 🤖 | ⬜ | ⬜ | ⬜ | 🟩 | 🌫️ |
| ⬜ | ⬜ | ⬜ | ⬜ | 🌫️ | 🌫️ |
| ⬛ | ⬛ | ⬛ | ⬛ | ⬛ | ⬛ |

<sub>🤖 robot · ⬜ trống · ⬛ tường · 🌫️ chưa biết · 🟩 frontier. Hai ô chưa biết sát tường bị loại vì kề ô bị chặn.</sub>

</div>

| Ký hiệu | Ý nghĩa | Giá trị |
| :---: | --- | --- |
| $m(c)$ | giá trị bản đồ tại ô $c$: −1 là chưa biết, 0 là trống, 100 là có vật | |
| $\hat c(u)$ | giá trị costmap toàn cục tại ô $u$, thang 0 đến 100 | |
| $N_8(c)$ | 8 ô bao quanh ô $c$ | |
| $\tau$ | ngưỡng coi là bị chặn | 50 (`occ_threshold`) |

Các ô frontier dính nhau được gom thành một cụm. Cụm dưới 15 ô, tức khoảng 0,75 m với lưới 0,05 m, bị coi là nhiễu.

### 3. Hành lang trước, phòng sau

**Ý tưởng.** Phòng là nơi rộng nhưng phải chui qua cửa hẹp mới vào được. Vậy với mỗi frontier, ta hỏi hai câu: *lối rộng nhất từ đó về phía robot, chỗ hẹp nhất rộng bao nhiêu?* và *xung quanh đó rộng bao nhiêu?*

```math
W_e = 2\rho\,\max_{P}\ \min_{c\in P} D(c),
\qquad
W_l = 2\rho\,\max_{c} D(c)
```

```math
\text{là phòng}\iff 0<W_e<1{,}6\ \text{m}\ \ \wedge\ \ W_l\ge 3{,}0\ \text{m}
```

<div align="center"><img src="docs/images/hinh_hanh_lang_phong.png" alt="Frontier phòng sau cửa 1,4 m bị gác lại, frontier hành lang 2 m được đi trước" width="720"></div>

| Ký hiệu | Ý nghĩa | Giá trị |
| :---: | --- | --- |
| $W_e$ | độ rộng của chỗ hẹp nhất trên lối đi tốt nhất | m |
| $W_l$ | độ rộng lớn nhất quanh frontier | m |
| $P$ | một lối đi qua các ô trống, từ frontier về phía robot | |
| $D(c)$ | khoảng cách từ ô $c$ tới tường gần nhất, đếm bằng ô | |
| $\rho$ | cạnh một ô bản đồ | 0,05 m |
| $R_p$ | bán kính vùng xét quanh frontier | 2,5 m (`room_probe_radius_m`) |

Ngưỡng 1,6 m nằm giữa cửa rộng nhất (1,4 m) và hành lang hẹp nhất (2 m) của tòa nhà. Dùng ở nơi khác thì đo lại hai số này trước. Phòng không bị cấm, chỉ bị để đến khi hết hành lang.

### 4. Chọn frontier đi tiếp

**Ý tưởng.** Đi chỗ nào lời nhất: frontier càng dài thì càng lộ ra nhiều, còn càng xa hoặc càng phải quay đầu thì càng tốn. Chi phí là phần tốn chia cho phần lời:

```math
C_{0j}=\frac{D_{0j}}{n_j}+\frac{T_{0j}}{\sqrt{n_j}},
\qquad
T_{0j}=\frac{d_j}{v_{\max}}+\frac{|\Delta\theta_j|}{\omega_{\max}}
```

<div align="center"><img src="docs/images/hinh_chi_phi.png" alt="So sánh chi phí của hai frontier A và B" width="820"></div>

| Ký hiệu | Ý nghĩa | Giá trị |
| :---: | --- | --- |
| $C_{0j}$ | chi phí đi từ robot tới frontier $j$, thấp hơn thì tốt hơn | |
| $n_j$ | số ô của cụm frontier $j$ | |
| $D_{0j}$ | chi phí quãng đường, đã trừ tầm quét 1,5 m | m |
| $T_{0j}$ | thời gian tối thiểu để đi và quay tới đó | s |
| $d_j$ | quãng đường robot tới frontier, đo theo BFS | m |
| $\Delta\theta_j$ | góc phải quay để nhìn về frontier | rad |
| $v_{\max},\ \omega_{\max}$ | vận tốc tối đa khi dò | 0,20 m/s và 0,40 rad/s |

**Ví dụ trong hình.** A có 40 ô, cách 4 m, lệch 0,5 rad. B có 100 ô, cách 8,5 m, lệch 2 rad.

```math
C_{0A}=\frac{6{,}3}{40}+\frac{21{,}25}{\sqrt{40}}\approx 3{,}52
\qquad
C_{0B}=\frac{15{,}0}{100}+\frac{47{,}5}{\sqrt{100}}=4{,}90
```

Xét riêng hai con số này, A rẻ hơn dù B dài gấp 2,5 lần. Explorer không chỉ nhìn một bước: nó giữ 15 ứng viên rẻ nhất, dùng quy hoạch động để tìm thứ tự ghé tối đa 10 điểm có tổng chi phí nhỏ nhất, rồi chỉ gửi điểm đầu tiên và tính lại khi bản đồ đổi.

### 5. Inflation và lối hẹp

**Ý tưởng.** Nav2 bọc quanh mỗi vật cản một lớp đệm có giá giảm dần, để tâm robot tránh xa tường. Explorer coi mọi ô có giá từ 50 trở lên là bị chặn.

```math
c(d)=\left\lfloor 252\,e^{-k\,(d-r_{in})}\right\rfloor,
\qquad r_{in}<d\le R_{inf}
```

<div align="center"><img src="docs/images/hinh_inflation.png" alt="Cost theo khoảng cách tới vật cản, và lối 2 m so với lối 1,2 m" width="820"></div>

| Ký hiệu | Ý nghĩa | Giá trị |
| :---: | --- | --- |
| $c(d)$ | giá costmap, thang 0 đến 254 | |
| $\hat c$ | cùng giá đó, quy về thang 0 đến 100 (trục đứng trong hình) | |
| $d$ | khoảng cách tới vật cản gần nhất | m |
| $r_{in}$ | nửa bề ngang thân xe | 0,30 m |
| $R_{inf}$ | bán kính lớp đệm | 0,61 m |
| $k$ | tốc độ giảm giá | 1,0 |

Hệ quả: cả lớp đệm 0,61 m đều vượt ngưỡng 50, nên về lý thuyết lối đi phải rộng hơn $2R_{inf}=1{,}22$ m mới còn chỗ đặt goal. Trong mô phỏng có nhiễu, các lối dưới khoảng 1,6 m thường đã bị bỏ qua, vì nhiễu làm tường dày thêm.

### 6. Phát hiện kẹt và thoát kẹt

**Ý tưởng.** Cắm một cái cọc ở chỗ robot đang đứng. Nếu đang có goal mà 15 giây sau robot vẫn quanh quẩn bên cọc thì coi là kẹt.

```math
\text{kẹt}\iff t-t_a\ge 15\ \text{s}\ \wedge\ \lVert p-p_a\rVert\le 0{,}15\ \text{m}\ \wedge\ |\theta-\theta_a|\le 0{,}3\ \text{rad}
```

Khi còn chỗ, robot quay 360° để SLAM cập nhật bản đồ. Khi đã sát vật, robot thử trong đầu 8 động tác ngắn trên các điểm LiDAR hiện tại và đo khe hở nhỏ nhất quanh thân xe:

```math
g=\min_i\sqrt{\max(|x_i|-h_x,\,0)^2+\max(|y_i|-h_y,\,0)^2}
```

<div align="center"><img src="docs/images/hinh_thoat_ket.png" alt="Phát hiện kẹt, đo khe hở và chọn động tác lùi" width="860"></div>

| Ký hiệu | Ý nghĩa | Giá trị |
| :---: | --- | --- |
| $t,\ p,\ \theta$ | thời gian, vị trí, hướng hiện tại | |
| $t_a,\ p_a,\ \theta_a$ | thời gian, vị trí, hướng lúc cắm cọc | |
| $g$ | khe hở từ thân xe tới điểm LiDAR gần nhất ($g_{now}$ là lúc này) | m |
| $x_i,\ y_i$ | điểm LiDAR thứ $i$ trong hệ tọa độ robot | m |
| $h_x,\ h_y$ | nửa dài, nửa rộng thân xe | 0,515 m và 0,30 m (mô phỏng 0,35 m) |

Động tác nào làm khe hở hẹp lại đều bị loại. Trong số còn lại, thứ tự ưu tiên là lùi, tiến, lùi cua, tiến cua, cuối cùng mới quay tại chỗ, vì thân xe dài 1,03 m quay trong chỗ hẹp dễ quẹt góc. Robot lặp lại từng bước nhỏ tới khi khe hở đạt 0,15 m, rồi tránh khu vực gây kẹt trong 5 phút.

<p align="right"><a href="#readme-top">về đầu trang</a></p>

## Kết quả mô phỏng

Bản đồ robot tự quét trong world `yumi_exploration_large` (30 × 30 m, có sảnh, ba hành lang và hai kho):

<table>
  <tr>
    <td width="50%" align="center"><img src="yumi_exploration_sim/docs/run_no_noise_8min_map.png" alt="Bản đồ sau 8 phút, không nhiễu LiDAR" width="100%"></td>
    <td width="50%" align="center"><img src="yumi_exploration_sim/docs/dae_run_1015.png" alt="Bản đồ từ một lần chạy khác" width="100%"></td>
  </tr>
  <tr>
    <td align="center"><b>Sau 8 phút, tắt nhiễu LiDAR</b></td>
    <td align="center"><b>Một lần chạy khác</b></td>
  </tr>
</table>

World `x5_building` được dựng từ bản đồ thật của tòa nhà X5. Đỏ là tường trong Gazebo, vòng xanh là điểm xuất phát gợi ý:

<div align="center"><img src="yumi_exploration_sim/docs/x5_building_vs_map.png" alt="World X5 chồng lên bản đồ thật" width="520"></div>

Muốn dựng world từ bản đồ của bạn:

```bash
cd ~/yumi_phat_bang/src/autonomous_mapping/yumi_exploration_sim
python3 tools/map_to_world.py <map.yaml> worlds/<tên>.sdf --height 1.5
cd ~/yumi_phat_bang && colcon build --symlink-install --packages-select yumi_exploration_sim
```

<p align="right"><a href="#readme-top">về đầu trang</a></p>

## Tham số

**Khi launch** (dùng được cho cả mô phỏng và robot thật)

| Tham số | Ý nghĩa | Mô phỏng | Robot thật |
| --- | --- | :---: | :---: |
| `half_length_m`, `half_width_m` | nửa cạnh vùng dò (m) | 14 | 5 |
| `footprint_margin_m` | lề từ biên tới tâm robot (m) | 0,80 | 0,80 |
| `max_angular_speed` | tốc độ quay tối đa (rad/s) | 0,40 | 0,40 |
| `observation_max_points` | số điểm xem lại sau khi hết frontier | 6 | 6 |
| `allow_unknown` | cho đường đi qua ô chưa biết | true | true |
| `auto_save` | tự lưu map khi xong | true | true |
| `rviz` | mở RViz | true | true |

<details>
<summary><b>Explorer:</b> <code>bounded_exploration_real/config/explorer.yaml</code></summary>

| Tham số | Giá trị | Ý nghĩa |
| --- | :---: | --- |
| `min_frontier_size_cells` | 15 | bỏ cụm frontier ngắn hơn khoảng 0,75 m |
| `stable_no_frontier_map_updates` | 3 | số lần liên tiếp không còn frontier thì coi là xong |
| `frontier_suppression_timeout_s` | 120 | thời gian bỏ qua một chỗ không tới được (s) |
| `frontier_suppression_max_recoveries` | 2 | Nav2 phải gỡ lỗi chừng này lần thì bỏ goal ngay |
| `frontier_suppression_immediate_size_m` | 1,5 | cạnh vùng vuông bị bỏ qua (m) |
| `blocked_frontier_observed_cost` | 99 | goal có cost từ mức này trở lên và ở gần thì coi như đã xem |
| `blocked_frontier_observed_radius_m` | 3,0 | "ở gần" nghĩa là trong bán kính này (m) |
| `room_priority_enabled` | true | hành lang trước, phòng sau |
| `room_entrance_max_width_m` | 1,6 | lối vào hẹp hơn mức này được coi là cửa (m) |
| `room_min_width_m` | 3,0 | bên trong rộng từ mức này được coi là phòng (m) |
| `frontier_min_clearance_m` | 0,6 | khoảng trống tối thiểu quanh goal (m) |
| `frontier_goal_max_shift_m` | 1,5 | dời goal về phía robot tối đa chừng này (m) |

</details>

<details>
<summary><b>Nav2 khi dò map:</b> <code>bounded_exploration_real/nav_config.py</code></summary>

Mỗi lần launch, code đọc `nav2_gostraight.yaml` của `yumi_robot_pkg`, đổi các giá trị dưới đây rồi ghi ra một file tạm trong `/tmp`. File gốc không bị sửa.

| Hằng số | Giá trị | Ý nghĩa |
| --- | :---: | --- |
| `MAPPING_MAX_LINEAR_SPEED` | 0,20 m/s | tốc độ tiến tối đa |
| `MAPPING_MAX_REVERSE_SPEED` | 0,10 m/s | tốc độ lùi tối đa |
| `MAPPING_MAX_ANGULAR_SPEED` | 0,40 rad/s | tốc độ quay tối đa |
| `CONTROLLER_FREQUENCY` | 10 Hz | tần số bộ điều khiển |
| `INFLATION_RADIUS` | 0,61 m | bán kính lớp đệm quanh vật cản |
| `INFLATION_COST_SCALING` | 1,0 | tốc độ giảm giá của lớp đệm |
| `OBSTACLE_MAX_RANGE` | 3,5 m | tầm đánh dấu vật cản |
| `RAYTRACE_MAX_RANGE` | 5,0 m | tầm xóa vật cản, xa hơn tầm đánh dấu để xóa được điểm ảo |

</details>

<p align="right"><a href="#readme-top">về đầu trang</a></p>

## Topic và service

<details>
<summary><b>Topic chính</b></summary>

| Topic | Kiểu | Chiều | Nội dung |
| --- | --- | :---: | --- |
| `/merged` | `sensor_msgs/LaserScan` | vào | hai LiDAR đã lọc và gộp |
| `/map` | `nav_msgs/OccupancyGrid` | vào | bản đồ từ SLAM |
| `/velocity_arbiter/state` | `std_msgs/String` (JSON) | vào | tình trạng bộ phân xử vận tốc |
| `/bounded_exploration/map` | `nav_msgs/OccupancyGrid` | ra | bản đồ đã che phần ngoài vùng dò |
| `/bounded_exploration/keepout_mask` | `nav_msgs/OccupancyGrid` | ra | vùng cấm cho costmap Nav2 |
| `/bounded_exploration/status` | `std_msgs/String` (JSON) | ra | trạng thái nhiệm vụ |
| `/bounded_exploration/boundary` | `visualization_msgs/Marker` | ra | khung vùng dò trong RViz |
| `/bounded_exploration/goal_history` | `visualization_msgs/MarkerArray` | ra | lịch sử goal trong RViz |
| `/explore/selected_frontier` | `geometry_msgs/PoseStamped` | ra | goal frontier đang chọn |
| `/velocity_arbiter/mapping_hold` | `std_msgs/Bool` | ra | giữ robot đứng yên |
| `/velocity_arbiter/emergency_stop` | `std_msgs/Bool` | ra | dừng khẩn bằng phần mềm |

</details>

<details>
<summary><b>Service và action</b></summary>

| Tên | Kiểu | Dùng để |
| --- | --- | --- |
| `/bounded_exploration/{start,pause,resume,finish,cancel,get_status}` | `std_srvs/srv/Trigger` | điều khiển nhiệm vụ |
| `/bounded_exploration/start_session` | `frontier_exploration_ros2/srv/StartMission` | bắt đầu với mã yêu cầu, gọi lặp không tạo nhiệm vụ mới |
| `/control_exploration` | `frontier_exploration_ros2/srv/ControlExploration` | nhiệm vụ bật và tắt explorer |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | gửi goal cho Nav2 |
| `/spin`, `/backup` | `nav2_msgs/action/Spin`, `BackUp` | quay và lùi khi gỡ kẹt |

</details>

## Khác gì so với bản gốc

`frontier_exploration_ros2` trong repo này dựa trên [bản gốc của Mert Güler](https://github.com/mertgulerx/frontier_exploration_ros2). Phần tìm frontier, chi phí MRTSP và quy hoạch động là của bản gốc. Các thay đổi cho Yumi:

| Thay đổi | Lý do |
| --- | --- |
| Hành lang trước, phòng sau (`room_priority.cpp`) | quét hành lang là ưu tiên của tòa nhà này |
| Dời hoặc bỏ goal ở chỗ chật | tránh gửi robot vào giữa cụm bàn ghế |
| Bỏ goal ngay khi Nav2 phải gỡ lỗi nhiều lần | không phải chờ thất bại 3 lần, mỗi lần 20 giây |
| Coi goal sát tường ở gần là đã quan sát | cuối hành lang cụt không còn bị chọn đi chọn lại |
| Cần nhiều lần liên tiếp hết frontier mới kết thúc | tránh dừng sớm do bản đồ chớp tắt |
| Luôn phát `/explore/selected_frontier` | nhiệm vụ cần theo dõi goal cả khi tắt debug |
| Thêm service `StartMission` | giao diện có thể gọi lại an toàn |

## Kiểm thử

```bash
cd ~/yumi_phat_bang && source install/setup.bash
colcon test --packages-select frontier_exploration_ros2 bounded_exploration_real yumi_exploration_sim
colcon test-result --verbose
```

| Package | Kiểm tra |
| --- | --- |
| `frontier_exploration_ros2` | tìm frontier, chi phí và thứ tự, bỏ qua goal hỏng, phân loại phòng, QoS |
| `bounded_exploration_real` | cấu hình Nav2, phát hiện kẹt, thoát kẹt, thống kê, dữ liệu trễ |
| `yumi_exploration_sim` | nhiễu và gộp scan |

## Xử lý sự cố

| Hiện tượng | Nguyên nhân và cách xử lý |
| --- | --- |
| Terminal 2 không thấy service | chưa `export ROS_DOMAIN_ID=79` (chỉ với mô phỏng) |
| `ros2 service call` đứng 10 đến 30 giây | bình thường, ROS 2 đang tìm node |
| `state` mãi là `arming` | còn thiếu điều kiện, đọc trường `detail` trong `get_status` |
| `Timed out waiting for transform ... odom` | bình thường trong 20 đến 40 giây đầu |
| Robot nhảy loạn, `TF extrapolation` | đang có hai mô phỏng cùng chạy, kiểm tra bằng `pgrep -af "gz sim"` |
| Gazebo chậm | thêm `headless:=true rviz:=true` |

Thêm nhiều trường hợp và ý nghĩa từng dòng log ở [README của mô phỏng](yumi_exploration_sim/README.md).

## Giới hạn hiện tại

- Bộ thoát kẹt và lùi theo đường mới mặc định bật trong mô phỏng, chưa bật trên robot thật.
- Lối đi hẹp hơn khoảng 1,6 m thường bị bỏ qua, xem [mục 5](#5-inflation-và-lối-hẹp).
- Chỉ dùng LiDAR 2D. Vật nằm trên hoặc dưới mặt phẳng quét sẽ không được thấy. Camera độ sâu chưa được hỗ trợ.
- `map_nav` và `map_cleanup` còn thử nghiệm và đang xóa nhầm vật thật, nên giữ `false`.

<p align="right"><a href="#readme-top">về đầu trang</a></p>

## Giấy phép và ghi nguồn

### Code trong repo này

| Phần | Tác giả | Giấy phép |
| --- | --- | --- |
| `frontier_exploration_ros2` | [Mert Güler](https://github.com/mertgulerx/frontier_exploration_ros2), có chỉnh sửa cho Yumi | [Apache-2.0](frontier_exploration_ros2/LICENSE) |
| [`navigate_to_pose_backup_first.xml`](bounded_exploration_real/behavior_trees/navigate_to_pose_backup_first.xml) | [Nav2](https://github.com/ros-navigation/navigation2), sửa lại từ [`navigate_to_pose_w_replanning_and_recovery.xml`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml) để lùi trước, quay sau | Apache-2.0 |
| Phần còn lại | [Khoa-AIot](https://github.com/Khoa-AIot) | [BSD-3-Clause](LICENSE) |

### Nguồn bên ngoài

Các phần mềm dưới đây được cài riêng, không nằm trong repo:

| Phần mềm | Dùng để | Giấy phép |
| --- | --- | --- |
| [Nav2](https://github.com/ros-navigation/navigation2) ([tài liệu](https://docs.nav2.org/)) | điều hướng: đi từ chỗ đang đứng tới goal | tùy package, xem bảng dưới |
| [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) | dựng bản đồ và định vị từ LiDAR | LGPL |
| [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/) | nền tảng giao tiếp giữa các node | tùy package |
| [Gazebo](https://gazebosim.org/) | mô phỏng robot, LiDAR và môi trường | Apache-2.0 |

Những package Nav2 mà dự án dùng:

| Package | Vai trò với Yumi | Giấy phép |
| --- | --- | --- |
| [`nav2_smac_planner`](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_smac_planner) | lập đường đi (Smac 2D) | Apache-2.0 |
| [`nav2_regulated_pure_pursuit_controller`](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_regulated_pure_pursuit_controller) | bám theo đường (RPP) | Apache-2.0 |
| [`nav2_costmap_2d`](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_costmap_2d) | bản đồ chi phí, lớp inflation và vùng cấm | BSD-3-Clause, Apache-2.0 |
| [`nav2_bt_navigator`](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_bt_navigator) | điều phối bằng cây hành vi | Apache-2.0 |
| [`nav2_behaviors`](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_behaviors) | động tác quay và lùi | Apache-2.0 |
| [`nav2_velocity_smoother`](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_velocity_smoother) | làm mượt vận tốc | Apache-2.0 |
| [`nav2_collision_monitor`](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_collision_monitor) | giảm tốc hoặc dừng khi sắp va chạm | Apache-2.0 |

### Trích dẫn

Nếu dùng repo này trong nghiên cứu, hãy trích dẫn các công trình gốc:

- **Tìm frontier:** M. Güler, [frontier_exploration_ros2](https://doi.org/10.5281/zenodo.22964253), 2026.
- **Nav2:** S. Macenski và cộng sự, [The Marathon 2: A Navigation System](https://arxiv.org/abs/2003.00368), IROS 2020.
- **Smac Planner:** S. Macenski và cộng sự, [Open-Source, Cost-Aware Kinematically Feasible Planning for Mobile and Surface Robotics](https://arxiv.org/abs/2401.13078), 2024.
- **Regulated Pure Pursuit:** S. Macenski và cộng sự, [Regulated Pure Pursuit for Robot Path Tracking](https://arxiv.org/abs/2305.20026), Autonomous Robots, 2023.
- **SLAM Toolbox:** S. Macenski, I. Jambrecic, [SLAM Toolbox: SLAM for the dynamic world](https://joss.theoj.org/papers/10.21105/joss.02783), JOSS, 2021.

<details>
<summary><b>BibTeX</b></summary>

```bibtex
@software{guler2026frontier,
  author    = {G{\"u}ler, Mert},
  title     = {frontier\_exploration\_ros2: An Integrated Framework for Efficient Autonomous Exploration in Unknown Environments},
  year      = {2026},
  publisher = {Zenodo},
  doi       = {10.5281/zenodo.22964253},
  url       = {https://doi.org/10.5281/zenodo.22964253}
}

@InProceedings{macenski2020marathon2,
  title     = {The Marathon 2: A Navigation System},
  author    = {Macenski, Steve and Martín, Francisco and White, Ruffin and Ginés Clavero, Jonatan},
  year      = {2020},
  booktitle = {2020 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  url       = {https://github.com/ros-planning/navigation2},
  pdf       = {https://arxiv.org/abs/2003.00368}
}

@article{macenski2024smac,
  title   = {Open-Source, Cost-Aware Kinematically Feasible Planning for Mobile and Surface Robotics},
  author  = {Steve Macenski and Matthew Booker and Josh Wallace},
  year    = {2024},
  journal = {Arxiv}
}

@article{macenski2023regulated,
  title   = {Regulated Pure Pursuit for Robot Path Tracking},
  author  = {Steve Macenski and Shrijit Singh and Francisco Martin and Jonatan Gines},
  year    = {2023},
  journal = {Autonomous Robots}
}

@article{macenski2021slam,
  title   = {SLAM Toolbox: SLAM for the dynamic world},
  author  = {Macenski, Steve and Jambrecic, Ivona},
  year    = {2021},
  journal = {Journal of Open Source Software},
  volume  = {6},
  number  = {61},
  pages   = {2783},
  doi     = {10.21105/joss.02783}
}
```

</details>

<div align="center">

<a href="https://github.com/Khoa-AIot"><img src="https://github.com/Khoa-AIot.png" width="56" alt="Khoa-AIot"></a><br>
<b><a href="https://github.com/Khoa-AIot">Khoa-AIot</a></b>

<a href="#readme-top">về đầu trang</a>

</div>
