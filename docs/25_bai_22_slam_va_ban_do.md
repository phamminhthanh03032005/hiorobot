# Bài 22 — SLAM: vừa ước lượng vị trí, vừa dựng bản đồ

[← Bài 21](24_bai_21_lidar_va_laserscan.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 23 →](26_bai_23_ban_do_va_pose_tren_giao_dien.md)

**Câu hỏi:** Vì sao xe cần odometry mà vẫn cần LiDAR? Làm sao nhiều vòng tia quét trở thành tường trên bản đồ? Ai tạo quan hệ `map → odom`?

Đây là bài nối ba tuyến đã học: **bánh/gyro → chuyển động**, **LiDAR → quan sát**, **TF → quan hệ tọa độ**. Có thể chia ba lượt: **mục 1–4: đầu vào và khởi động**, **mục 5–9: scan matching, đồ thị và bản đồ**, **mục 10–13: TF và cấu hình**.

## 1. Các file cần mở

| File | Phần cần hiểu trong bài này |
| --- | --- |
| [launch_real.launch.py](../launch/launch_real.launch.py) | Chọn launch SLAM theo mode; nhánh dashboard quản lý SLAM |
| [dashboard_server.py](../scripts/dashboard_server.py) | `start_session()`: chọn YAML, mở tiến trình SLAM, theo dõi phiên |
| [mapper_params_online_async.yaml](../config/mapper_params_online_async.yaml) | Input, frame, matching, loop closing, độ phân giải map |
| [mapper_params_localization.yaml](../config/mapper_params_localization.yaml) | Biết đây là cấu hình mode khác; sẽ đọc sâu ở bài 25 |
| Package `slam_toolbox` | Thuật toán ghép scan, đồ thị pose, tối ưu và xuất map |

Dự án sử dụng `slam_toolbox`, không tự viết toàn bộ thuật toán SLAM trong `dashboard_server.py`. Gateway quản lý phiên và giao tiếp; thư viện xử lý bài toán định vị/lập bản đồ. Tổng quan thuật toán thư viện có tại [repository slam_toolbox](https://github.com/SteveMacenski/slam_toolbox/tree/jazzy).

## 2. SLAM là bài toán hai việc liên quan nhau

**SLAM** là Simultaneous Localization and Mapping: đồng thời ước lượng vị trí/hướng của robot và dựng bản đồ môi trường.

- **Localization**, định vị: xe đang ở đâu, quay hướng nào so với môi trường/bản đồ?
- **Mapping**, lập bản đồ: các vùng trống và vật cản nằm ở đâu trong hệ tọa độ chung?

Hai việc liên quan nhau: muốn đặt một điểm tường vào bản đồ phải biết cảm biến đang ở đâu; muốn biết cảm biến ở đâu có thể so những gì vừa nhìn thấy với cấu trúc đã quan sát.

Ở đây, pose phẳng của thân xe được hình dung là `(x, y, yaw)`. Không cần thêm Z/roll/pitch vào mọi ví dụ, vì cấu hình hướng tới xe chạy trên mặt phẳng.

Nhắc [bài 16](19_bai_16_encoder_thanh_odometry.md) và [bài 20](23_bai_20_cau_hinh_va_nguyen_ly_ekf.md): odometry tích lũy từ bánh/gyro có thể trôi. Quan sát tường, góc phòng và các cấu trúc môi trường là nguồn thông tin giúp SLAM tìm sự phù hợp với vị trí trên map.

## 3. Sơ đồ đầu vào và đầu ra đúng với tuyến xe thật

```mermaid
flowchart TD
    A["Encoder"] --> B["diff_cont: /odom"]
    C["Gyro"] --> D["imu_yaw_input: /imu/ekf"]
    B --> E["EKF"]
    D --> E
    E --> F["TF odom đến base_link"]
    G["Mô hình URDF và robot_state_publisher"] --> H["TF base_link đến laser_frame"]
    I["LiDAR và sllidar_node"] --> J["/scan"]
    F --> K["slam_toolbox"]
    H --> K
    J --> K
    K --> L["/map: OccupancyGrid"]
    K --> M["TF map đến odom"]
    L --> N["Bài 23: gateway và giao diện"]
    M --> N
```

Điểm cần nói chính xác: SLAM dùng scan cùng chuyển động **tra được qua TF theo timestamp scan**. Nó không bắt buộc nhận `/odometry/filtered` như một input topic chỉ vì EKF xuất topic đó; trong luồng được đối chiếu, callback scan gọi lấy odom pose qua bộ trợ giúp TF. Xem [callback của online async SLAM](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/src/slam_toolbox_async.cpp).

IMU có tác dụng **gián tiếp**: giúp EKF tạo chuyển động cục bộ tốt hơn, rồi SLAM dùng TF đó. Source này không cấu hình SLAM nhận trực tiếp `/imu/data_raw`, và siêu âm cũng không phải nguồn dựng map của nhánh này.

## 4. Ai khởi động SLAM trong chế độ dashboard?

Ở [bài 04](07_bai_04_khoi_dong_he_thong.md), ta đã thấy `launch_real` mở nhiều chương trình. Với `dashboard=true`, launch mở `dashboard_server.py`; gateway này quản lý tiến trình SLAM con. Nếu không dùng dashboard, nhánh launch có thể include SLAM trực tiếp.

Trong `start_session()`, trình tự quan trọng là:

```text
Khóa quyền chạy, đưa mục tiêu vận tốc về 0
        ↓
Dừng tiến trình SLAM của phiên trước
        ↓
Xóa cache TF cục bộ của gateway và dữ liệu map của phiên
        ↓
Đọc YAML mapping hoặc localization, ghi cấu hình phiên ra file tạm
        ↓
Mở ros2 launch slam_toolbox ... với cấu hình đó
        ↓
Chờ trạng thái SLAM active, hoặc báo lỗi/timeout
```

`self.tf.clear()` ở đây xóa buffer TF **trong gateway**. Nó không xóa mọi TF trên ROS hay reset toàn bộ odometry bánh/EKF.

Đoạn chọn và mở chương trình thực:

```python
executable = 'online_async_launch.py' if mode == 'mapping' else 'localization_launch.py'
if self.get_parameter('start_slam').value:
    self.child = subprocess.Popen(['ros2', 'launch', 'slam_toolbox', executable,
        'use_sim_time:=false', 'autostart:=true', 'use_lifecycle_manager:=false',
        'slam_params_file:=' + self.param_path], start_new_session=True)
```

**Tiến trình con** là chương trình được chương trình khác mở và theo dõi. `Popen` mở tiến trình rồi trả quyền xử lý cho Python; thuật toán SLAM chạy trong chương trình được mở, không biến thành một hàm tính map bên trong gateway.

Mapping mới loại các gợi ý nạp graph cũ trong bộ parameter phiên. Localization thì bổ sung graph và pose ban đầu. Phần lưu/nạp sẽ học ở bài 24–25; hiện chỉ cần biết **mode quyết định cách mở và dữ liệu khởi đầu của SLAM**.

Trạng thái lifecycle `active` nghĩa node đã được kích hoạt theo vòng đời của nó; vẫn phải kiểm độ mới scan/TF/map để biết dữ liệu đang sử dụng có đáp ứng nhu cầu không. Nhắc lifecycle ở [bài 09](12_bai_09_driver_va_usb.md).

## 5. Theo một lần xe tiến tới trước

Giả sử ở lần quét đầu, tường trước mặt cách LiDAR khoảng 3 m. Xe tiến 0.2 m, cùng tường đó trong lần quét sau còn khoảng 2.8 m. Nếu có ước lượng chuyển động phù hợp, hai nhóm phản xạ được đặt lên gần cùng vị trí tường trong map.

Nếu odometry nhầm xe chỉ tiến 0.15 m, việc đặt hai scan chỉ theo odometry có thể làm tường bị thành hai lớp. **Scan matching**, hay đối sánh các vòng quét, tìm một hiệu chỉnh pose để các quan sát môi trường phù hợp hơn.

Ví dụ trên chỉ giữ một chiều để hình dung. Trong thực tế, thuật toán dùng nhiều điểm và cấu trúc quanh xe; một bức tường thẳng đơn độc không đủ ràng buộc tốt mọi hướng dịch chuyển. Đi dọc một hành lang ít đặc trưng cũng có thể khó hơn đi qua góc phòng rõ ràng.

SLAM dùng odometry như ước lượng ban đầu cho việc tìm pose, rồi dùng hình học scan để kiểm/sửa. Nó không đơn thuần vẽ nguyên tất cả tia theo vị trí encoder và cũng không mặc định phủ nhận odometry.

## 6. Scan matching đang tìm điều gì?

Với một pose ứng viên `(x,y,yaw)`, có thể đổi các điểm quét sang cùng hệ tọa độ để đánh giá mức phù hợp với quan sát trước. Thay đổi pose một ít, tính mức phù hợp, rồi tìm ứng viên tốt theo cách của thuật toán.

Cấu hình dự án có:

```yaml
use_scan_matching: true
correlation_search_space_dimension: 0.5
correlation_search_space_resolution: 0.01
fine_search_angle_offset: 0.00349
```

Các tham số này liên quan vùng/bước tìm kiếm và phần tinh chỉnh góc của scan matcher. `0.01` ở đây là độ chia tìm kiếm tương quan theo vị trí, không phải độ phân giải của ảnh map. `0.00349 rad` khoảng `0.2°` là một giá trị cấu hình tinh chỉnh, không phải cam kết sai số hướng của xe chỉ có 0.2°.

Thư viện có thuật toán đối sánh dựa trên tương quan trong nhánh này. Khi báo cáo, nên gọi đúng vai trò **scan matching**; không tự nói dự án dùng một bản ICP do mình viết nếu source không thể hiện điều đó.

## 7. Pose graph: “node” ở đây khác node ROS

**Pose graph** là đồ thị biểu diễn những pose cùng các ràng buộc chuyển động/quan sát giữa chúng:

```text
Pose A ── ràng buộc AB ── Pose B ── ràng buộc BC ── Pose C
```

- Một **nút đồ thị** lưu một pose gắn với quan sát được giữ trong bài toán.
- Một **cạnh đồ thị** biểu diễn quan hệ tương đối ước lượng giữa các pose, cùng độ tin cậy.

Ở bài 02, node ROS là thành phần phần mềm có publisher/subscriber. Ở đây, node đồ thị là **một phần tử dữ liệu toán học**. Thêm 100 pose vào graph không đồng nghĩa mở thêm 100 node ROS hoặc 100 chương trình.

Các ràng buộc có sai số và có thể chưa hoàn toàn nhất quán. Tối ưu đồ thị tìm một tập pose phù hợp hơn với toàn bộ ràng buộc có trọng số. Nó không chỉ sửa tọa độ của riêng vòng quét cuối.

Trong cấu hình:

```yaml
solver_plugin: solver_plugins::CeresSolver
ceres_trust_strategy: LEVENBERG_MARQUARDT
```

**Solver** là bộ giải bài toán tối ưu. Ceres giúp tìm các pose làm giảm sai lệch tổng thể của ràng buộc. Những tham số như `SPARSE_NORMAL_CHOLESKY` thuộc cách giải số bên trong; để hiểu tích hợp xe, cần nắm **Ceres giải tối ưu pose graph**, chưa cần tự triển khai bộ giải.

## 8. Loop closure: nhận ra đã quay về nơi cũ

**Loop closure**, khép vòng, xảy ra khi các quan sát cho thấy xe quay lại một vùng từng đi qua và có thể tạo thêm ràng buộc giữa pose hiện tại với phần graph cũ.

Ví dụ đi một vòng quanh phòng. Do trôi, chuỗi pose tích lũy đưa điểm cuối lệch điểm xuất phát. Nếu scan cuối khớp hợp lý với vùng đầu, ràng buộc khép vòng giúp tối ưu lại cả chuỗi, làm bản đồ nhất quán hơn.

Trong YAML:

```yaml
do_loop_closing: true
loop_search_maximum_distance: 3.0
loop_match_minimum_chain_size: 10
loop_match_minimum_response_coarse: 0.35
loop_match_minimum_response_fine: 0.45
```

Đây là các điều kiện tìm và chấp nhận ứng viên; `do_loop_closing=true` không có nghĩa mọi lần quay lại đều được nhận ra đúng. Môi trường lặp giống nhau, thay đổi vật thể hoặc scan kém có thể làm khép vòng khó hoặc tạo liên kết sai.

Phân biệt **matching gần** giữa quan sát lân cận và **khép vòng** nối về vùng graph cũ. Cả hai dùng sự phù hợp môi trường, nhưng không phải cùng một tình huống.

## 9. `/map`: từ hình học thành lưới ô

Để hiển thị vùng trống/vật cản, SLAM xuất `nav_msgs/msg/OccupancyGrid`. **Occupancy grid** là lưới chia mặt phẳng thành các ô, mỗi ô biểu diễn trạng thái chiếm chỗ.

Trong nhánh xuất map của `slam_toolbox` được đối chiếu:

| Giá trị ô | Ý nghĩa |
| --- | --- |
| `−1` | Chưa biết |
| `0` | Trống theo quan sát đã tích lũy |
| `100` | Có vật cản theo bản đồ |

Các giá trị này được chuyển từ trạng thái lưới của thư viện sang message trong [hàm `toNavMap()`](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/include/slam_toolbox/visualization_utils.hpp). Chưa biết khác với đã quan sát là trống: vùng sau bức tường có thể chưa được thấy, không phải khoảng trống cho xe chạy.

Khi lập lưới, có thể hình dung các tia hợp lệ cung cấp bằng chứng vùng đi xuyên qua là trống và vùng phản xạ là bề mặt vật. Bản đồ tích lũy qua nhiều quan sát và các quy tắc cập nhật; không phải cứ một tia lỗi là tô nguyên một bức tường chắc chắn.

Message còn có `width`, `height`, `resolution`, `origin` và mảng `data`. `origin` liên hệ gốc lưới với frame map; vì vậy góc ảnh trên màn hình không tự nhiên chính là tọa độ `(0,0)` của map. Bài 23 sẽ theo việc đổi lưới/tọa độ để vẽ.

## 10. Độ phân giải map không phải độ chính xác định vị

Source đặt:

```yaml
resolution: 0.025
map_update_interval: 1.0
transform_publish_period: 0.02
```

`resolution=0.025` nghĩa là mỗi ô có cạnh 2.5 cm. Nó không chứng minh xe biết vị trí chính xác đến 2.5 cm, cũng không bảo đảm tường thật được đặt đúng trong phạm vi một ô.

Ví dụ vùng 10×10 m, nếu chia đúng theo kích thước này:

```text
ô cạnh 0.05 m  → 200×200 = 40,000 ô
ô cạnh 0.025 m → 400×400 = 160,000 ô
```

Giảm nửa cạnh ô làm số ô tăng khoảng bốn lần cho cùng diện tích. Đây là so sánh số ô, không phải đo dung lượng RAM thực của toàn SLAM. Ô nhỏ hơn tăng chi tiết biểu diễn nhưng không tự sửa được sai extrinsic, sai thời gian hoặc trượt bánh.

`map_update_interval=1.0` là nhịp cấu hình cập nhật/xuất lưới map. `transform_publish_period=0.02` là chu kỳ cấu hình phát TF `map → odom`. Một map cập nhật khoảng 1 s/lần không đồng nghĩa pose thân xe chỉ có thể được tra 1 Hz.

## 11. Vì sao SLAM phát `map → odom`?

Nhắc [bài 15](18_bai_15_he_toa_do_va_tf.md): ta muốn chuyển động cục bộ liên tục trong odom, trong khi map có thể cần hiệu chỉnh khi nhận ra vị trí tốt hơn.

Chuỗi chính khi bật EKF:

```text
map ── SLAM ──→ odom ── EKF ──→ base_link ── mô hình ──→ laser_frame
```

SLAM có pose thân xe theo map sau matching/tối ưu. Nó cũng có pose thân xe theo odom ở cùng thời điểm. Từ hai pose đó, tính được quan hệ giữa map và odom.

Nếu ký hiệu `T_A_B` là phép đổi tọa độ từ B sang A:

```text
T_map_base = T_map_odom × T_odom_base
T_map_odom = T_map_base × inverse(T_odom_base)
```

`inverse` là phép biến đổi ngược, bao gồm cả phần quay và tịnh tiến. Với trường hợp minh họa một chiều, các trục cùng hướng:

```text
odom nói thân xe tại x=5.2 m
SLAM ước lượng thân xe tại x=5.0 m trong map
→ độ dịch map→odom tương ứng là −0.2 m
→ −0.2 + 5.2 = 5.0
```

Trong trường hợp có góc quay, phải ghép phép biến đổi đầy đủ, không chỉ trừ riêng x/y theo cùng cách bất kể trục.

Hiệu chỉnh `map → odom` không yêu cầu sửa lại count encoder trên Motion hay reset EKF mỗi lần khép vòng. Các khối giữ nhiệm vụ riêng nhưng nối được qua TF. Cách tính cạnh này được thấy trong [source `setTransformFromPoses()`](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/src/slam_toolbox_common.cpp).

## 12. Các ngưỡng scan: đừng đổi tất cả thành “tần số SLAM”

| Giá trị cấu hình | Cách hiểu cần giữ |
| --- | --- |
| `throttle_scans: 1` | Không đặt bỏ bớt theo hệ số lớn hơn 1 ở bước throttle |
| `minimum_time_interval: 0.1` | Ngưỡng thời gian giữa scan được chấp nhận ở bước kiểm; không tạo dữ liệu mới 10 Hz |
| `minimum_travel_distance: 0.1` | Ngưỡng chuyển động cấu hình phục vụ chọn/xử lý scan |
| `minimum_travel_heading: 0.1` | Ngưỡng góc cấu hình khoảng 5.73° |
| `check_min_dist_and_heading_precisely: false` | Không được diễn giải thành luật cứng “đủ đúng 10 cm hoặc 5.73° là thêm một nút” |
| `transform_timeout: 0.2` | Tham số chờ TF; không phải timeout dừng motor |
| `tf_buffer_duration: 30.0` | Độ dài lịch sử TF cấu hình cho xử lý, không phải chu kỳ phát TF |

Trong source Jazzy đối chiếu, `shouldProcessScan()` có kiểm thời gian, throttle, giai đoạn đầu và chuyển động; nhánh `check_min_dist_and_heading_precisely=false` dùng kiểm khoảng dịch với hệ số riêng, còn mapper có thêm kiểm bên trong. Một scan tới topic không chắc trở thành một nút graph. Đối chiếu [hàm chọn scan của thư viện](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/src/slam_toolbox_common.cpp).

Những giá trị trên là đọc cấu hình/source, chưa phải kết quả đo nhịp và chất lượng trên xe thật. Nếu phiên bản package cài trên Pi khác nhánh đối chiếu, cần tra source của bản cài khi đánh giá chi tiết thuật toán.

## 13. Những việc đã có và những việc còn ở các bài sau

Đến đây ta có hai đầu ra nền tảng cho giao diện: **bản đồ `/map`** và **chuỗi TF để biết pose thân xe theo map**. Gateway và Windows sẽ đọc/vẽ chúng ở bài 23.

`use_map_saver=true` không có nghĩa mọi phiên tự được lưu thành bộ file hoàn chỉnh. Bài 24 sẽ phân biệt lưu ảnh/lưới map với lưu pose graph; bài 25 dùng dữ liệu đã lưu để localization. Mapping đang kể ở đây cũng chưa phải thuật toán tự lập đường và tự lái xe tới một mục tiêu.

Khi báo cáo, có thể nối toàn tuyến: **“Encoder và gyro tạo ước lượng chuyển động cục bộ qua EKF. SLAM dùng scan LiDAR và TF tại thời điểm quét để đối sánh quan sát, xây và tối ưu đồ thị pose. Nó xuất lưới bản đồ cùng phép biến đổi map–odom, để pose cục bộ của xe được liên hệ với môi trường.”**

## 14. Tự kiểm tra

1. SLAM có cần subscribe trực tiếp `/imu/data_raw` trong luồng này không? Gyro hỗ trợ nó bằng đường nào?
2. Vì sao cần scan matching nếu đã có odometry?
3. Một node trong pose graph có phải một node ROS mới không?
4. `resolution=0.025` có chứng minh độ chính xác định vị là 2.5 cm không?
5. Tại sao SLAM sửa `map → odom` thay vì ghi lại count encoder?

<details>
<summary>Đối chiếu</summary>

1. Không; gyro qua `imu_yaw_input`, EKF rồi TF chuyển động cục bộ mà SLAM sử dụng.
2. Odometry có thể trôi; hình học môi trường cung cấp ràng buộc để hiệu chỉnh pose.
3. Không; đó là phần tử dữ liệu biểu diễn pose/quan sát trong bài toán đồ thị.
4. Không; đó là kích thước ô lưới, còn độ chính xác phụ thuộc nhiều nguồn sai số.
5. Cạnh TF liên hệ pose theo map với pose cục bộ; nhờ đó hiệu chỉnh theo môi trường mà các khối đo/ước lượng cục bộ vẫn giữ vai trò riêng.

</details>

[Tiếp bài 23 — Đưa bản đồ và pose từ Pi lên giao diện Windows](26_bai_23_ban_do_va_pose_tren_giao_dien.md).
