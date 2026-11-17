# Bài 21 — LiDAR: từ cổng USB đến một vòng tia quét `/scan`

[← Bài 20](23_bai_20_cau_hinh_va_nguyen_ly_ekf.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 22 →](25_bai_22_slam_va_ban_do.md)

**Câu hỏi:** Encoder và gyro giúp đo chuyển động; vậy xe nhìn thấy tường bằng gì? Một message `/scan` có phải một bức ảnh bản đồ không?

Bài 20 khép tuyến ước lượng chuyển động cục bộ. Bây giờ mở nhánh quan sát môi trường: **LiDAR → driver → `/scan`**. Bài sau mới ghép các vòng quét với chuyển động để làm SLAM.

## 1. Những file liên quan trên xe thật

| File/phần mềm | Phần cần đọc |
| --- | --- |
| [launch_real.launch.py](../launch/launch_real.launch.py) | `lidar_driver(port)`, `lidar_port`, `compose()` |
| [lidar.xacro](../description/lidar.xacro) | Các khớp cố định đến `laser_frame` |
| [robot_core.xacro](../description/robot_core.xacro) | Kích thước thân/khung để hiểu vị trí gắn cảm biến |
| [mapper_params_online_async.yaml](../config/mapper_params_online_async.yaml) | `scan_topic: /scan`; bài sau đọc các cấu hình SLAM |
| Package `sllidar_ros2` | Driver thư viện đọc dữ liệu LiDAR thật và xuất `LaserScan` |

Source driver nằm trong package phụ thuộc, không phải một hàm đọc LiDAR được viết trong `firmware/motion2350/code.py`. Có thể đối chiếu [sllidar_node.cpp của Slamtec](https://github.com/Slamtec/sllidar_ros2/blob/main/src/sllidar_node.cpp), đặc biệt `publish_scan()`.

```text
Motion USB ─→ Motion2350System ─→ bánh, IMU, siêu âm

LiDAR USB ──→ sllidar_node ─────→ /scan ──→ SLAM
                                              ↑
                            TF chuyển động và vị trí gắn LiDAR
```

Đây là hai đường USB riêng, cùng đi vào Pi. LiDAR không phải đi vòng qua Motion hay qua ứng dụng Windows mới đến được ROS.

## 2. LiDAR đo gì, khác siêu âm ở đâu?

**LiDAR** dùng ánh sáng laser để đo khoảng cách. Với loại quét 2D dùng trên xe này, đầu quét quay tạo nhiều phép đo theo các hướng trong một mặt phẳng.

Một phép đo có thể hình dung là:

```text
theo hướng θ tính từ cảm biến, gặp phản xạ ở khoảng cách r
```

Gom nhiều hướng thành một vòng quét tạo ra hình dạng cắt ngang của môi trường ở độ cao mặt quét. Tường thường tạo một dải điểm; bàn/chân ghế chỉ xuất hiện nếu tia ở mặt quét chạm vào chúng.

So với [HC-SR04 ở bài 17](20_bai_17_cam_bien_vao_ros.md): siêu âm xuất một khoảng cách trong một vùng nhìn danh định; LiDAR xuất nhiều khoảng cách gắn với nhiều góc. Không thể thay message `LaserScan` bằng một giá trị siêu âm duy nhất rồi giữ nguyên toàn bộ ý nghĩa.

Một vòng LiDAR chưa phải ảnh camera, bản đồ hoàn chỉnh hay phép đo trực tiếp vị trí xe. Nó là **quan sát khoảng cách quanh cảm biến ở thời điểm quét**.

## 3. `lidar_driver(port)` khởi động chương trình nào?

Đây là đoạn launch thực, lược chú thích:

```python
return Node(
    package='sllidar_ros2', executable='sllidar_node', name='sllidar_node',
    output='screen', respawn=True, respawn_delay=5.0,
    parameters=[{
        'channel_type': 'serial', 'serial_port': port, 'serial_baudrate': 115200,
        'frame_id': 'laser_frame', 'inverted': False, 'angle_compensate': True,
        'use_sim_time': False,
    }],
)
```

Nhắc [bài 04](07_bai_04_khoi_dong_he_thong.md): `Node(...)` trong launch mô tả chương trình cần mở, không tự chứa thuật toán giải mã cảm biến.

| Tham số | Đọc theo nghĩa cụ thể |
| --- | --- |
| `channel_type: serial` | Giao tiếp qua cổng nối tiếp |
| `serial_port: port` | Đường thiết bị LiDAR được truyền từ `lidar_port` |
| `serial_baudrate: 115200` | Tốc độ truyền bit của đường serial; không phải số tia/s |
| `frame_id: laser_frame` | Các góc và khoảng cách xuất ra được diễn tả trong frame này |
| `inverted: false` | Cờ cấu hình hướng xử lý scan của driver |
| `angle_compensate: true` | Bật xử lý bù/phân bố theo góc của driver; không phải sửa mọi sai số khoảng cách |
| `use_sim_time: false` | Dùng thời gian thật của hệ thống, không lấy thời gian mô phỏng |

`output='screen'` đưa log ra terminal. `respawn=True`, trễ 5 s, cho launch mở lại tiến trình sau khi nó thoát theo cơ chế respawn. Nó không chứng minh một tiến trình còn sống nhưng không xuất scan sẽ tự được phát hiện và chữa.

Source bọc các nhánh launch bằng `GroupAction` để giữ phạm vi cấu hình. Điều cần nhớ là **cổng Motion và cổng LiDAR phải được truyền về đúng driver**; cùng tên khái niệm serial không làm hai thiết bị dùng chung kết nối.

## 4. Vì sao dùng `/dev/serial/by-id/...`?

`/dev/ttyUSB0` là tên thiết bị do hệ điều hành gán; thứ tự có thể thay đổi khi cắm lại nhiều bộ chuyển USB–serial. Đường `by-id` giúp gọi thiết bị theo định danh thay vì chỉ dựa vào thứ tự xuất hiện.

Launch đang có hai argument khác nhau:

- `serial_port`: thiết bị Motion 2350.
- `lidar_port`: bộ chuyển USB–UART CP2102 cho LiDAR.

Đường mặc định trong repository mô tả bộ thiết bị đã cấu hình; trên một bộ phần cứng khác cần khớp với định danh thật. Đây là cấu hình tìm thiết bị trên Pi, không phải địa chỉ mạng của Windows.

## 5. Một `LaserScan` chứa những gì?

**Message** là khuôn dữ liệu, nhắc bài 02. `/scan` dùng `sensor_msgs/msg/LaserScan`. Các trường góc dùng radian; `ranges` dùng mét; thời gian trong header là mốc thu tia đầu theo quy ước message. Các góc quanh +Z, góc 0 theo +X của frame. Xem [định nghĩa LaserScan của ROS](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/LaserScan.msg).

| Trường | Cách đọc khi lần theo dữ liệu |
| --- | --- |
| `header.frame_id` | Hệ trục diễn giải vòng tia quét, ở đây `laser_frame` |
| `header.stamp` | Mốc thời gian của scan; cần khi tra TF |
| `angle_min`, `angle_max` | Góc đầu và góc cuối |
| `angle_increment` | Khoảng góc giữa hai phần tử kế nhau |
| `ranges[i]` | Khoảng cách ở phần tử i |
| `range_min`, `range_max` | Giới hạn khoảng cách của message |
| `time_increment` | Khoảng thời gian giữa các phép đo tia theo mô tả của driver |
| `scan_time` | Thời gian giữa các vòng scan |
| `intensities` | Thông tin cường độ/chất lượng theo thiết bị nếu có |

**Mảng** là danh sách nhiều phần tử; chỉ số `i` thường bắt đầu từ 0. Từ metadata góc, suy được hướng tương ứng:

```text
θ_i = angle_min + i × angle_increment
r_i = ranges[i]
```

Driver phải đặt thứ tự mảng và metadata tương ứng nhau. Không được lấy mảng range mà bỏ các trường góc rồi đoán phần tử nào là phía trước.

## 6. Đổi một tia thành điểm trong frame LiDAR

Với một range hữu hạn và trong giới hạn cần dùng:

```text
x_laser = r_i × cos(θ_i)
y_laser = r_i × sin(θ_i)
```

Nhắc [bài 15](18_bai_15_he_toa_do_va_tf.md): tọa độ luôn phải đi cùng frame. Điểm `(2,0)` ở đây nghĩa là vật nằm cách **gốc LiDAR** 2 m theo X LiDAR, chưa phải tọa độ `(2,0)` trong bản đồ.

Ví dụ **giả định để tính tay**, không phải cấu hình bắt buộc của LiDAR thật:

```text
angle_min = −π
angle_increment = π/180       tương đương 1°
i = 180
ranges[180] = 2.0 m

θ_180 = −π + 180×π/180 = 0
điểm trong laser_frame = (2.0, 0.0)
```

Nếu một phần tử khác có `θ=π/2`, `r=1 m`, điểm là `(0,1)` — phía trái của frame cảm biến theo quy ước đó.

Đừng suy ra LiDAR thật luôn có 360 phần tử. `lidar_samples=360` trong phần Gazebo của Xacro phục vụ mô phỏng; driver thật tạo mảng dựa trên dữ liệu và chế độ xử lý thực tế. Khi đọc message thật phải dùng `len(ranges)` và metadata của message đó.

## 7. Khoảng cách không hợp lệ không phải vật cản ở 0 m

Không phải hướng nào cũng có phản xạ dùng được. Trong source driver Slamtec được đối chiếu, giá trị khoảng cách không có số đo được mã hóa ra `infinity` trong `ranges`; ứng dụng cũng cần xử lý các giá trị không hữu hạn và ngoài dải.

Vì thế, trước khi dùng công thức tọa độ, phải hỏi: **range này có phải số hữu hạn và nằm trong giới hạn thuật toán cần dùng không?** Không biến một giá trị lỗi thành điểm tại gốc cảm biến.

Giới hạn driver quảng bá trong message, giới hạn lọc của SLAM và khả năng phản xạ thực của một vật là ba điều có liên quan nhưng không giống hệt nhau. Trong YAML SLAM, `min_laser_range=0.15`, `max_laser_range=12.0` là giá trị cấu hình xử lý bản đồ; chúng không tự chứng minh mọi bề mặt trong khoảng đó đều được đo chính xác.

## 8. Từ điểm LiDAR đến điểm quanh thân xe

Vị trí gắn cảm biến trong mô hình được phát thành TF qua `robot_state_publisher`, nhắc bài 15:

```text
base_link → chassis → upper_chassis → lidar_link → laser_frame
```

Với mô hình hiện tại, vị trí `laser_frame` so với `base_link` khoảng `(-0.080, 0, 0.167) m`, và các khớp của nhánh này không đặt góc quay tương đối. Đây là giá trị **theo mô hình**, trong đó độ cao mặt quét có phần giả định; không nên gọi là kết quả hiệu chuẩn quang học đã đo.

Với điểm tia trước `(2,0)` ở mục 6, bỏ qua Z trong ví dụ 2D:

```text
x_base = 2.0 − 0.08 = 1.92 m
y_base = 0
```

Giả sử cùng lúc thân xe có pose trong odom `(x=1, y=2, yaw=π/2)`. Đổi điểm sang odom:

```text
x_odom = 1 + cos(π/2)×1.92 − sin(π/2)×0 = 1
y_odom = 2 + sin(π/2)×1.92 + cos(π/2)×0 = 3.92
```

Cùng một phản xạ có tọa độ khác nhau trong `laser_frame`, `base_link`, `odom`. Đó là đổi cách biểu diễn, không phải ba vật khác nhau.

## 9. Tại sao phải tra TF theo timestamp scan?

Xe có thể quay trong lúc các message đi qua driver và bộ xử lý. Nếu ghép scan cũ với pose mới nhất một cách tùy tiện, điểm tường có thể bị xoay/dịch sai.

SLAM cần quan hệ frame ở thời điểm của scan. TF có lưu lịch sử và phục vụ phép tra theo thời gian; vì vậy không chỉ cần “đang có TF nào đó” mà cần **TF phù hợp về frame và thời gian**.

Một vòng quét cũng được thu trong một khoảng thời gian, không phải mọi tia đều xuất hiện đồng thời. `time_increment` mô tả phần thông tin đó. Không nên suy ra chỉ cần có trường này thì toàn hệ thống đã tự bù hoàn hảo biến dạng scan khi xe chuyển động nhanh; khả năng xử lý còn phụ thuộc thuật toán và dữ liệu chuyển động.

Để hiểu bài sau, giữ hai đầu vào: **LiDAR cho hình học khoảng cách; TF cho quan hệ giữa cảm biến, thân xe và chuyển động cục bộ**.

## 10. Khép bài: đo được môi trường nhưng chưa dựng map

```text
LiDAR thật
  ↓ USB–serial riêng
sllidar_node
  ↓ /scan: metadata góc/thời gian + mảng ranges
SLAM nhận scan
  ↑ TF: odom → base_link → ... → laser_frame
  ↓
Bài 22: ghép quét, sửa ước lượng pose, dựng /map
```

Khi báo cáo, có thể nói: **“Driver LiDAR chuyển dữ liệu thiết bị thành LaserScan. Mỗi range được gắn với một hướng trong frame cảm biến. Mô hình gắn cảm biến và TF chuyển động giúp SLAM đặt các quan sát vào quan hệ với thân xe và môi trường.”**

## 11. Tự kiểm tra

1. LiDAR có gửi scan qua `code.py` trên Motion không?
2. `ranges[180]=2.0` có luôn có nghĩa là vật cách phía trước xe 2 m không?
3. Vì sao không dùng `lidar_samples=360` trong phần mô phỏng để kết luận độ dài scan thật?
4. Điểm `(2,0)` trong laser frame có nhất thiết là `(2,0)` trong map không?
5. Có TF mới nhất nhưng thiếu TF ở timestamp scan thì đã đủ cho xử lý đúng chưa?

<details>
<summary>Đối chiếu</summary>

1. Không; Pi có driver `sllidar_ros2` và cổng serial LiDAR riêng.
2. Không; phải biết góc phần tử, frame, tính hợp lệ và vị trí gắn cảm biến.
3. Đó là tham số cảm biến mô phỏng; scan thật do driver thiết bị tạo.
4. Không; phải dùng các phép đổi frame, trong đó có pose thân xe.
5. Chưa; xe chuyển động khiến quan hệ tại hai thời điểm có thể khác nhau.

</details>

[Tiếp bài 22 — Từ nhiều vòng quét đến SLAM và bản đồ](25_bai_22_slam_va_ban_do.md)
