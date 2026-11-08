# ros2_control trên mô phỏng hiorobot

Phần này áp dụng cho ROS 2 Jazzy và Gazebo Harmonic trên laptop Ubuntu WSL.
Mục tiêu là điều khiển bốn bánh qua ros2_control, đồng thời quan sát được phản
hồi bánh xe, odometry, TF và LiDAR. Đây là bước mô phỏng trước khi làm giao
diện phần cứng Motion 2350 Pro của xe thật.

## 1. Luồng hoạt động

```mermaid
flowchart LR
    K["Bàn phím: vận tốc tiến và quay"] -->|"/cmd_vel: TwistStamped"| D["diff_cont"]
    D -->|"4 tốc độ bánh: rad/s"| H["GazeboSimSystem"]
    H --> W["4 khớp bánh trong Gazebo"]
    W -->|"Góc và tốc độ thực trong mô phỏng"| H
    H -->|"position, velocity"| D
    H -->|"position, velocity"| J["joint_broad"]
    D --> O["/odom và TF odom → base_link"]
    J --> S["/joint_states"]
    S --> R["robot_state_publisher → TF các bánh"]
```

Controller manager quản lý việc nạp và kích hoạt các controller, cùng vòng lặp:
đọc trạng thái phần cứng → cập nhật controller → ghi lệnh ra phần cứng.
Trong mô phỏng, plugin `gz_ros2_control` tạo manager ngay trong Gazebo.
`diff_cont` và `joint_broad` là các plugin do manager nạp.

## 2. Khai báo phần cứng: description/ros2_control.xacro

File này khai báo giao diện điều khiển của các khớp đã có trong
`robot_core.xacro`. Ví dụ sau khi Xacro được mở rộng:

```xml
<joint name="front_left_wheel_joint">
    <command_interface name="velocity"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
</joint>
```

- `command_interface/velocity`: nhận tốc độ quay mong muốn, đơn vị rad/s.
- `state_interface/position`: cung cấp góc quay tích lũy của bánh, đơn vị rad.
  Đây là góc của bánh quanh trục, không phải tọa độ X/Y của xe.
- `state_interface/velocity`: cung cấp tốc độ quay đo được, đơn vị rad/s.

Xe có bốn bánh, do đó có **4 command interfaces và 8 state interfaces**.
Macro `controlled_wheel` tạo cùng một khai báo cho từng bánh, tránh chép lại
ba dòng giao diện bốn lần. Tên joint phải trùng với tên trong mô hình.

`<ros2_control name="GazeboSimSystem" type="system">` gom giao diện các bánh
thành một hệ thống. Bên trong, `gz_ros2_control/GazeboSimSystem` là plugin đọc
và ghi trạng thái khớp Gazebo. Phần `<gazebo><plugin ...>` nạp hệ thống kết
nối Gazebo với ros2_control và chỉ tới `config/my_controllers.yaml`.
`$(find hiorobot)` tìm thư mục share của package đã build và source.

`robot.urdf.xacro` hiện include file mới. File `gazebo_control.xacro` cũ được
giữ làm tham khảo; hai cách điều khiển không được cùng điều khiển các bánh.

## 3. Cấu hình bộ điều khiển: config/my_controllers.yaml

Phần `controller_manager.ros__parameters` khai báo:

- `update_rate: 100`: vòng đọc–cập nhật–ghi chạy 100 lần mỗi giây mô phỏng.
- `use_sim_time: true`: dùng thời gian Gazebo từ `/clock`.
- `diff_cont.type`: lớp `diff_drive_controller/DiffDriveController`.
- `joint_broad.type`: lớp `joint_state_broadcaster/JointStateBroadcaster`.

`diff_cont` là tên mình đặt cho instance của controller, không phải tên package.
Tương tự, `joint_broad` là tên instance của bộ phát trạng thái khớp.

Trong phần `diff_cont`, hai bánh trước/sau bên trái thuộc `left_wheel_names`,
hai bánh trước/sau bên phải thuộc `right_wheel_names`. Xe được điều khiển như
mô hình vi sai tương đương; khi quay, bốn bánh vẫn có thể trượt trên mặt đất.

| Tham số | Giá trị | Ý nghĩa |
| --- | --- | --- |
| `wheel_separation` | 0.243 m | Khoảng cách giữa hai bên bánh |
| `wheel_radius` | 0.0325 m | Bán kính bánh |
| `open_loop` | false | Tính odometry bằng phản hồi bánh |
| `position_feedback` | true | Dùng góc quay bánh cho phản hồi odometry |
| `odom_frame_id` | odom | Hệ tọa độ gốc của odometry |
| `base_frame_id` | base_link | Hệ tọa độ gắn với thân xe |
| `enable_odom_tf` | true | Controller phát TF odom → base_link |
| `publish_rate` | 50 Hz | Tần số xuất odometry và TF |
| `cmd_vel_timeout` | 0.5 s | Dừng bánh nếu lệnh đã quá cũ |

Hai thông số kích thước phải khớp `wheel_track` và `wheel_radius` trong
`robot_core.xacro`. Tần số manager và tần số xuất odometry là hai thiết lập
khác nhau. Phản hồi trong bước này đến từ Gazebo; xe thật sẽ lấy từ encoder.

`joint_broad` lấy trạng thái bốn bánh và phát `/joint_states`.
`robot_state_publisher` dùng góc khớp này cùng URDF để tính TF của các bánh.

## 4. Đổi vận tốc xe thành tốc độ quay bánh

Trong `/cmd_vel`, `linear.x` là vận tốc tiến, đơn vị m/s; `angular.z` là vận
tốc quay thân xe, đơn vị rad/s. Bỏ qua trượt bánh để xét mô hình lý tưởng:

```text
v_trái = v - ω × L / 2
v_phải = v + ω × L / 2
tốc_độ_quay_bánh_trái = v_trái / r
tốc_độ_quay_bánh_phải = v_phải / r
```

Với r = 0.0325 m, L = 0.243 m:

- Đi thẳng 0.1 m/s, không quay: cả bốn bánh được yêu cầu quay 3.077 rad/s.
- Quay tại chỗ +0.5 rad/s: nhóm trái khoảng -1.869 rad/s, nhóm phải khoảng
  +1.869 rad/s. Dấu dương của góc quay thân xe là quay sang trái, nhìn từ trên.

Controller chuyển đổi vận tốc thân xe thành lệnh tốc độ bánh. Khi lên xe thật,
firmware Motion còn đảm nhận vòng PI/PID điều chỉnh motor theo encoder.

## 5. Khởi động tự động và các topic

`launch_sim.launch.py` thực hiện thứ tự:

1. Chạy robot_state_publisher, Gazebo và cầu nối clock/LiDAR.
2. Spawn mô hình robot. Plugin trong mô hình tạo `/controller_manager`.
3. Khi tiến trình spawn kết thúc, chạy `spawner joint_broad`.
4. Khi spawner đó kết thúc, chạy `spawner diff_cont`.

`spawner` yêu cầu manager nạp, cấu hình và kích hoạt controller. Nó chờ dịch
vụ của manager tối đa 120 s; không dùng một khoảng ngủ cố định để đoán lúc
Gazebo đã sẵn sàng. Nếu spawner báo lỗi, xem log và trạng thái controllers.

Spawner của `diff_cont` đổi tên topic:

```text
/diff_cont/cmd_vel → /cmd_vel
/diff_cont/odom    → /odom
```

Do đó vẫn dùng `/cmd_vel`, `/odom` và cấu hình RViz hiện có.
`gz_bridge.yaml` chỉ còn chuyển `/clock` và `/scan` từ Gazebo sang ROS.
Các topic điều khiển bánh và phản hồi đã do ros2_control cung cấp trực tiếp.

## 6. Chạy và kiểm tra trên laptop

Cài các gói được nêu ở README, đóng mô phỏng cũ rồi chạy trong Ubuntu WSL:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/dev_ws
colcon build --symlink-install --packages-select hiorobot
source install/setup.bash
ros2 launch hiorobot launch_sim.launch.py rviz:=true
```

Terminal thứ hai:

```bash
source ~/dev_ws/install/setup.bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

Kỳ vọng `joint_broad` và `diff_cont` đều `active`. Bốn giao diện command
velocity đều được `claimed`: controller đã nhận quyền ghi lệnh lên chúng.
Tám giao diện state position/velocity được cung cấp để đọc phản hồi.

Sau đó điều khiển:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p use_sim_time:=true \
  -p speed:=0.1 -p turn:=0.5
```

`stamped` chọn TwistStamped mà controller Jazzy nhận. Bản teleop 2.4.1 đang
cài phát bản tin khi nhận phím, không có tham số `repeat_rate`. Giữ focus ở
terminal và giữ phím `i` để tiến, hoặc `j/l` để quay, để tính năng lặp phím
của bàn phím liên tục làm mới lệnh. Bấm `k` để dừng. Khi nhả phím, xe dừng
sau khi lệnh cuối quá 0.5 s; bấm rồi nhả một lần chỉ làm xe chạy một đoạn ngắn.

Kiểm tra thêm khi xe đang chạy:

```bash
ros2 topic info /cmd_vel -v
ros2 topic echo /joint_states --once
ros2 topic echo /odom --once
ros2 run tf2_ros tf2_echo odom base_link
```

Subscriber của `/cmd_vel` phải có `diff_cont`. Góc bánh và odometry phải thay
đổi khi điều khiển. Xe và LiDAR mô phỏng vẫn được quan sát trong RViz.

## 7. Kết quả kiểm tra cấu hình

Package đã build thành công. Một lượt kiểm thử tự động dùng đúng launch,
world `obstacles.sdf` và Gazebo không giao diện cho kết quả:

| Phép kiểm tra | Kết quả |
| --- | --- |
| Trạng thái controller | `diff_cont` và `joint_broad` đều `active` |
| Quyền gửi lệnh bánh | Cả 4 giao diện velocity đều `claimed` |
| Bàn phím thật qua terminal kiểm thử | Các phím `i` lặp lại tạo độ dịch odometry khoảng 0.187 m; `k` dừng bánh |
| Lệnh tiến 0.1 m/s trong 2 s mô phỏng | Độ dịch odometry khoảng 0.198 m |
| Lệnh quay 0.5 rad/s trong 2 s mô phỏng | Thay đổi góc odometry khoảng 0.985 rad |
| Lệnh quá thời hạn 0.5 s | Tốc độ bánh trở về 0 rad/s |
| LiDAR | `laser_frame`, 360 mẫu, có kết quả đo hữu hạn từ vật cản |
| TF | Có phép biến đổi `odom → base_link` |

Bảng trên ghi lại phép thử ban đầu với bán kính bánh 0.032 m. Cấu hình hiện
tại dùng bánh D65, bán kính 0.0325 m. Các độ dịch và góc trong bảng được lấy
từ odometry trong mô phỏng. Đánh giá
sai số định vị cần một phép thử riêng với vị trí tham chiếu. Dùng các lệnh
ở mục 6 để quan sát Gazebo và RViz trên màn hình của bạn.

## Tài liệu đối chiếu

- https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/ros2_control-concepts/
- https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html
- https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html
