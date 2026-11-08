# SLAM bước 1: tạo bản đồ trong Gazebo

Mục tiêu hiện tại: lái xe bằng bàn phím để quét bản đồ, lưu lại, rồi học
định vị trên bản đồ đã lưu. Tự tìm đường đến đích sẽ học sau. Bài tập này
chạy hoàn toàn trên laptop WSL, chưa điều khiển motor trên Pi.

## 1. Bánh D65

Đường kính 65 mm tương ứng bán kính 0.0325 m. `robot_core.xacro` và
`my_controllers.yaml` đều dùng giá trị này; quán tính bánh được tính lại
tự động bằng biểu thức Xacro. Khoảng cách trục bánh đến sàn dưới là kích
thước lắp cơ khí riêng, nên không đổi theo bán kính bánh.

Chênh lệch với đường kính 64 mm trước đây khoảng 1.5%. Sai số nhỏ nhưng có
thể tích lũy khi tính quãng đường bằng góc quay bánh. Mô hình hiện dùng
kích thước danh định; bánh thật chịu tải vẫn cần kiểm tra và hiệu chỉnh.

## 2. Những file mới làm gì?

| File | Công dụng |
| --- | --- |
| `worlds/mapping_room.sdf` | Phòng có tường bao khoảng 6 × 5 m và ba hộp đặt bất đối xứng; vùng xuất phát quanh (0, 0) trống |
| `config/mapper_params_online_async.yaml` | Tham số của SLAM Toolbox cho xe này |
| `config/slam.rviz` | Hiển thị bản đồ, robot, LiDAR và TF từ trên xuống; Fixed Frame là `map` |
| `launch/launch_slam.launch.py` | Gọi launch mô phỏng hiện có, launch SLAM chính thức và một RViz |

Các tường có cả visual và collision, cao 1 m để mặt phẳng quét LiDAR nhìn
thấy được. Không cần tải mô hình bên ngoài. Thế giới Gazebo là môi trường
thử nghiệm; bản đồ ROS vẫn được tính từ dữ liệu cảm biến, không chép từ SDF.

Trong launch, `simulation` gọi `launch_sim.launch.py` với RViz tắt để tránh
mở hai cửa sổ. `mapping` gọi `slam_toolbox/online_async_launch.py`, truyền
`slam_params_file` và `use_sim_time=true`. Tên tham số được đối chiếu với
phiên bản Jazzy đã cài, khác lệnh `params_file` trong một số hướng dẫn cũ.
`rviz` mở cấu hình riêng cho bài tập bản đồ.

## 3. Luồng dữ liệu cần hiểu

```text
Gazebo LiDAR → bridge → /scan ───────────────┐
                                           ├→ SLAM Toolbox → /map
Phản hồi bánh → diff_cont → odom→base_link ──┘              → TF map→odom
URDF → robot_state_publisher → base_link→…→laser_frame
```

`/scan` mô tả khoảng cách tới các bề mặt trong hệ tọa độ LiDAR. TF cho biết
LiDAR gắn ở đâu và xe di chuyển thế nào. SLAM kết hợp chuyển động ước lượng
từ bánh với việc so khớp các lần quét để tạo bản đồ và ước lượng vị trí.

Chuỗi TF đầy đủ là `map → odom → base_link → … → laser_frame`. Controller
vẫn sở hữu `odom → base_link`; SLAM bổ sung `map → odom`. Tọa độ xe trong
bản đồ lấy từ phép biến đổi `map → base_link`, không lấy trực tiếp vị trí
trong `/odom` để gọi là tọa độ map.

## 4. Những tham số đã chỉnh

File dựa trên ví dụ online async được cài cùng SLAM Toolbox Jazzy; giữ
nguyên các lựa chọn solver và phần lớn tham số so khớp.

| Tham số | Giá trị | Ý nghĩa |
| --- | --- | --- |
| `mode` | `mapping` | Tạo và cập nhật bản đồ |
| `odom_frame`, `map_frame`, `base_frame` | `odom`, `map`, `base_link` | Khớp các frame hiện có; không cần thêm base_footprint chỉ để khớp file mẫu |
| `scan_topic` | `/scan` | Dữ liệu LiDAR sau bridge |
| `min_laser_range`, `max_laser_range` | 0.15, 12.0 m | Khớp giới hạn cảm biến mô phỏng |
| `resolution` | 0.025 m | Mỗi ô bản đồ rộng 2.5 cm; không phải cam kết độ chính xác định vị |
| `map_update_interval` | 1.0 s | Chu kỳ cập nhật lưới bản đồ; không phải tốc độ LiDAR |
| `minimum_travel_distance` | 0.1 m | Ngưỡng dịch chuyển để xét thêm lần quét vào đồ thị |
| `minimum_travel_heading` | 0.1 rad | Ngưỡng đổi hướng, khoảng 5.7 độ |
| `minimum_time_interval` | 0.1 s | Khoảng thời gian tối thiểu giữa các lần quét được xét |
| `transform_publish_period` | 0.02 s | Chu kỳ phát TF map → odom |

Online nghĩa là dùng dữ liệu đang chạy. Async nghĩa là xử lý bất đồng bộ,
không bắt buộc xử lý toàn bộ các bản quét khi máy theo không kịp. Các ngưỡng
trên là cấu hình khởi đầu cho bài tập, sẽ điều chỉnh nếu quan sát thấy vấn đề.

## 5. Chạy bài tập

Dừng launch mô phỏng cũ bằng Ctrl+C trước. Các lệnh sau chạy trong Ubuntu
WSL trên laptop; không cần bật Pi cho bài tập này.

Terminal 1:

```bash
cd ~/dev_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch hiorobot launch_slam.launch.py
```

Nếu mới thêm file mà chưa build, chạy `colcon build --symlink-install
--packages-select hiorobot` ở thư mục workspace rồi source lại trước khi launch.
Gói SLAM đã có trên máy lúc chuẩn bị bài; máy mới cần `ros-jazzy-slam-toolbox`.

Terminal 2:

```bash
source ~/dev_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p use_sim_time:=true -p speed:=0.1 -p turn:=0.3
```

Giữ focus ở terminal bàn phím. Giữ `i` để tiến, `j`/`l` để quay, `k` để
dừng. Đi chậm quanh các hộp, tránh va tường và quay lại gần vùng xuất phát.
Không cần đi sát tường vì LiDAR nhìn được từ xa. Hệ thống chưa tự tránh vật cản.

RViz có thể báo chưa có frame `map` lúc vừa khởi động; chờ Gazebo chạy và
SLAM nhận lần quét đầu tiên. Khi hoạt động, thường thấy vật cản màu đen,
vùng trống màu trắng, vùng chưa biết màu xám; các điểm quét có màu cam.
Vùng phía sau hộp có thể chưa được quan sát vì bị che khuất.

Khi lái, xe phải di chuyển trên bản đồ. Bản đồ cập nhật theo vùng quan sát;
quay lại chỗ cũ giúp thuật toán nhận ra khu vực đã đi qua. Khi hiệu chỉnh
sai số, vị trí xe so với `map` có thể thay đổi nhẹ.

## 6. Kiểm tra và bước học tiếp

Chạy lần lượt trong terminal khác khi cần, Ctrl+C để dừng lệnh đang theo dõi:

```bash
ros2 lifecycle get /slam_toolbox
ros2 topic hz /scan
ros2 topic echo /map --field info --once --qos-durability transient_local
ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true
```

Node SLAM cần `active`. `/map` có width/height khác 0. Trong `tf2_echo`, X/Y
là vị trí xe trên bản đồ, RPY có yaw là góc hướng; đơn vị m và rad.
Đây là vị trí ước lượng, cần thử nghiệm riêng để đánh giá sai số.

Mốc đầu tiên là nhìn thấy bản đồ và xe chuyển động trên đó. Sau khi xác
nhận hình ảnh đúng, học tiếp cách lưu lưới bản đồ (`.pgm`, `.yaml`) và đồ
thị SLAM (`.data`, `.posegraph`), rồi nạp lại để định vị trong phiên mới.
Việc thấy xe trên map khi đang mapping chưa kiểm chứng bước định vị lại.

Kiểm thử không giao diện trên laptop đã xác nhận: cả hai controller active,
`/map` có kích thước 236 × 196 ô với độ phân giải 0.025 m, có vùng trống và
ô vật cản, bản đồ cập nhật sau khi xe tiến/quay, TF nối được từ `map` tới
`base_link` và `laser_frame`. Lệnh tiến 0.1 m/s trong 4 giây mô phỏng cho
độ dịch odometry khoảng 0.399 m. Đây là kiểm tra luồng hoạt động, chưa phải
đánh giá sai số bản đồ hoặc định vị so với vị trí chuẩn.

## Nguồn đối chiếu

- https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/slam/
- https://github.com/SteveMacenski/slam_toolbox/tree/jazzy
- Launch và cấu hình gốc đã cài: `/opt/ros/jazzy/share/slam_toolbox/`.
