# SLAM trên Gazebo: tạo bản đồ và định vị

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

## 7. Lưu bản đồ đang quét

Trước khi lưu, lái sang các phía khác của hộp để quan sát vùng bị che.
Nhấn `k` cho xe dừng và chờ bản đồ cập nhật. Giữ launch SLAM đang chạy.
Lưu trong terminal WSL mới, không dùng terminal đang nhận phím teleop.

```bash
source ~/dev_ws/install/setup.bash
mkdir -p ~/dev_ws/src/hiorobot/maps
ros2 run nav2_map_server map_saver_cli \
  -f "$HOME/dev_ws/src/hiorobot/maps/room_demo" --ros-args \
  -p map_subscribe_transient_local:=true -p save_map_timeout:=10.0
```

Đợi lệnh trả kết quả rồi chạy:

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$HOME/dev_ws/src/hiorobot/maps/room_demo'}"
```

Lệnh đầu cần báo lưu map thành công (`Map saved successfully`); lệnh
`serialize_map` cần phản hồi `result=0`. Kiểm tra:

```bash
ls -lh ~/dev_ws/src/hiorobot/maps/room_demo.*
```

| File | Nội dung |
| --- | --- |
| `room_demo.pgm` | Ảnh lưới bản đồ: vật cản, vùng trống và chưa biết |
| `room_demo.yaml` | Thông tin đọc ảnh: đường dẫn, độ phân giải, tọa độ gốc, ngưỡng ô |
| `room_demo.data` | Dữ liệu cảm biến được SLAM Toolbox lưu |
| `room_demo.posegraph` | Đồ thị các vị trí quét và quan hệ giữa chúng |

Ở bước định vị bằng SLAM Toolbox, dùng cả `.data` và `.posegraph`.
Chỉ có ảnh `.pgm` và mô tả `.yaml` thì chưa đủ cho cách nạp này. Hai file
lưới vẫn hữu ích để xem bản đồ hoặc dùng với hệ thống định vị khác sau này.

`map_saver_cli` nhận bản đồ từ `/map`; `-f` chỉ đường dẫn/tên gốc của file.
`map_subscribe_transient_local=true` giúp nhận được map đã phát sẵn;
`save_map_timeout=10.0` tăng thời gian chờ nhận map lên 10 giây. Dùng trực
tiếp công cụ này vì dịch vụ `save_map` của bản SLAM đang cài đã gặp timeout
trong kiểm thử. `serialize_map` nhận trường chuỗi `filename`. `$HOME` được
shell mở rộng thành đường dẫn đầy đủ trước khi gửi yêu cầu.

`map_saver_cli` ghi ảnh/lưới trên máy chạy lệnh CLI; dịch vụ serialize ghi
đồ thị trên máy chạy node SLAM. Bài này cả hai ở WSL, nên file cùng nằm
trong project. Khi làm trên Pi, phải lưu ý sự khác biệt này. Lưu lại cùng
tên sẽ thay thế bản trước; đổi cả hai lệnh sang
`room_demo_v2` nếu muốn giữ phiên cũ.

Nút **Save** ở phần Views của RViz chỉ lưu góc nhìn; File → Save Config lưu
cấu hình hiển thị `.rviz`. Các thao tác đó không thay thế lưu bản đồ.

Chỉ dừng phiên mapping sau khi hai lệnh thành công và đủ bốn file.

## 8. Mở phiên mới để định vị trên bản đồ đã lưu

File mới `mapper_params_localization.yaml` dùng `mode: localization`,
giữ nguyên frame, độ phân giải và giới hạn LiDAR. Dùng buffer 3 lần quét
theo cấu hình localization mẫu của Jazzy. Launch mới gọi executable
localization chính thức, thay vì chỉ sửa chữ mode của node mapping.

`launch_localization.launch.py` làm ba việc:

1. Đọc `map_file`, kiểm tra có cặp `.data` và `.posegraph` trước khi mở Gazebo.
2. Truyền đường dẫn đó thành `map_file_name` cho node localization trong
   một group riêng, để tham số này không truyền sang các node mô phỏng.
3. Mở lại cùng căn phòng và RViz, với công cụ **2D Pose Estimate**.

`map_start_pose: [0.0, 0.0, 0.0]` là ước lượng ban đầu `[x, y, yaw]`, đơn vị
m, m, rad. Cấu hình này phù hợp bài thử khởi động lại cùng phòng, xe xuất
phát gần điểm ban đầu khi tạo bản đồ. Đây là cung cấp gợi ý vị trí; chưa
phải tự tìm vị trí bất kỳ trên toàn bộ bản đồ.

Sau khi lưu thành công, Ctrl+C terminal bàn phím và terminal launch mapping,
chờ các tiến trình dừng. Chỉ chạy một node `/slam_toolbox` tại một thời điểm.
Trong terminal 1:

```bash
cd ~/dev_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch hiorobot launch_localization.launch.py \
  map_file:="$HOME/dev_ws/src/hiorobot/maps/room_demo"
```

Không thêm đuôi `.yaml`, `.data` hoặc `.posegraph` vào `map_file`. Nếu mới
thêm launch mà chưa build, build package và source lại workspace trước.
Trong terminal 2, chạy lại teleop ở mục 5 và lái chậm. Map cũ phải hiện ra;
điểm quét LiDAR cần khớp các mặt tường/hộp, xe di chuyển đúng vùng trên map.
Định vị dùng các lần quét mới đối chiếu đồ thị cũ và cập nhật vị trí xe,
không nhằm mở rộng bản đồ như lúc mapping. Lưới hiển thị vẫn có thể được
tính/phát lại; điều đó không tự chứng minh node đang tạo bản đồ mới.

Nếu vị trí khởi đầu lệch, dùng **2D Pose Estimate**: nhấn tại vị trí xe
ước lượng trên bản đồ, kéo mũi tên theo hướng đầu xe rồi thả. Công cụ gửi
`/initialpose` để gợi ý thuật toán tìm khớp quanh vị trí đó; không di chuyển
xe thật hay robot Gazebo. Sau đó tiến/quay nhẹ để có thêm quan sát.

Lệnh đọc tọa độ:

```bash
ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true
```

Ví dụ Translation X=1.2, Y=-0.4 nghĩa là vị trí ước lượng của `base_link`
trong hệ map ở (1.2, -0.4) m. Đây là tọa độ theo gốc của bản đồ đã lưu,
không mặc định là tọa độ tuyệt đối của Gazebo.

Kiểm tra chế độ và file đã nạp:

```bash
ros2 lifecycle get /slam_toolbox
ros2 param get /slam_toolbox mode
ros2 param get /slam_toolbox map_file_name
```

Kết quả cần lần lượt là `active`, `localization`, đường dẫn đúng của
`room_demo`. Kết hợp các kiểm tra đó với việc map cũ xuất hiện, LiDAR khớp
tường và xe theo đúng chuyển động để xác nhận bài thực hành. Đây chưa phải
phép đo độ chính xác định vị. Đánh giá sai số sẽ cần vị trí tham chiếu.

## 9. Kiểm thử lưu và nạp lại

Đã kiểm thử riêng, không dùng bản đồ trong phiên của bạn: tạo map, lưu đủ
bốn file, dừng mô phỏng, mở phiên mới bằng `launch_localization.launch.py`.
Node báo `mode=localization`, nạp đúng đường dẫn đồ thị, hai controller
active, map cũ xuất hiện và TF `map → base_link` cập nhật khi xe chạy.
Gợi ý `/initialpose` cũng được node nhận. Đây là kiểm tra chức năng; chưa
đánh giá khả năng tự tìm vị trí ban đầu bất kỳ hay sai số định vị thực tế.

## Nguồn đối chiếu

- https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/slam/
- https://github.com/SteveMacenski/slam_toolbox/tree/jazzy
- https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_map_server/src/map_saver/map_saver.cpp
- Launch và cấu hình gốc đã cài: `/opt/ros/jazzy/share/slam_toolbox/`.
