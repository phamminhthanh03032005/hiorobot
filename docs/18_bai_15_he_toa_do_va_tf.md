# Bài 15 — “Vị trí” là so với đâu? Frame, pose, URDF và TF

[← Bài 14](17_bai_14_json_phan_hoi_vao_ros.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 16 →](19_bai_16_encoder_thanh_odometry.md)

**Câu hỏi:** Góc bánh `p`, tọa độ x/y của thân xe và vị trí LiDAR có liên hệ gì? Khi nói “xe ở x=1, y=2” thì cần biết thêm điều gì?

Bài này là bước nối phản hồi bánh với odometry. Đọc mô hình trong `description/`, `rsp.launch.py` và mốc `origin_` của driver; chưa cần thuật toán EKF hoặc SLAM.

## 1. Một con số vị trí cần có mốc và hướng trục

Ví dụ “đồ vật ở trước 1 m” chưa đủ nếu chưa biết **trước của ai**. Với xe, ta đặt một **hệ tọa độ — frame**, gồm gốc và các trục có hướng.

Quy ước thân xe đang dùng:

```text
Nhìn từ trên:
               +X: đầu xe
                 ↑
                 │
    +Y: trái  ←──O──  phải

+Z hướng lên khỏi mặt phẳng hình
```

Đơn vị chiều dài là mét, góc là radian. Góc yaw dương quay từ X sang Y, tức quay trái khi nhìn từ trên xuống. Đây là quy ước phù hợp [REP-103 về trục và đơn vị ROS](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst).

Nếu xe đổi hướng trong phòng, các trục gắn trên xe cũng đổi hướng. “+1 m theo X thân xe” không luôn là “+1 m theo X của căn phòng”.

## 2. Pose gồm vị trí và hướng

**Position** là vị trí; **orientation** là hướng; **pose** gồm cả hai.

Với chuyển động phẳng, thường mô tả pose bằng `(x, y, ψ)`, trong đó ψ là yaw. Ví dụ thân xe ở `(1 m, 2 m)` và quay trái 90° so với trục X của mốc tham chiếu.

Message ROS vẫn thường chứa vị trí XYZ và orientation dạng **quaternion** `(qx,qy,qz,qw)`, không phải ba góc được nhét tùy ý vào bốn trường.

Nếu chỉ có quay yaw ψ, có thể biểu diễn:

```text
qx=0, qy=0, qz=sin(ψ/2), qw=cos(ψ/2)
```

Chưa cần học toàn bộ đại số quaternion. Cần nhớ `orientation.z` không trực tiếp là yaw tính bằng độ hoặc rad; phần hiển thị phải đổi đúng từ quaternion.

Và **yaw khác yaw rate**: một cái là hướng hiện tại, một cái là tốc độ đổi hướng. Nó giống góc bánh rad khác vận tốc bánh rad/s ở bài 12.

## 3. Các frame dùng trong xe

| Frame | Vai trò |
| --- | --- |
| `base_link` | Mốc gắn với thân xe |
| `odom` | Mốc dùng tích lũy chuyển động cục bộ |
| `map` | Mốc gắn với bản đồ môi trường |
| `laser_frame` | Hệ trục diễn giải tia quét LiDAR |
| `ultrasonic_frame` | Hệ trục của cảm biến siêu âm theo mô hình |
| Các link bánh, chassis | Các mốc thành phần trong mô hình robot |

Ở xe này, `base_link` được mô hình đặt giữa cụm bốn bánh, ngang cao độ trục bánh, không phải gốc trên mặt sàn. Các vị trí cảm biến khai báo tương đối phải tính theo mốc đó.

Theo vai trò chuẩn của [REP-105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst), odom là mốc chuyển động cục bộ liên tục nhưng có thể trôi; map cho phép hiệu chỉnh vị trí toàn cục theo môi trường. Tên frame không tự tạo ra phép đo hoặc thuật toán định vị.

## 4. TF mô tả quan hệ giữa các frame

**Transform** là phép biến đổi vị trí/hướng giữa hai frame. **TF/tf2** là hệ thống ROS lưu, truyền và tra các quan hệ ấy theo thời gian.

Ví dụ:

```text
odom → base_link
```

Đọc là quan hệ pose của thân xe trong mốc odom theo cấu trúc parent–child. Nó không phải topic riêng tên `/odom/base_link`, cũng không phải chiều xe bắt buộc chạy.

Từ quan hệ đó, có thể đổi tọa độ một điểm biết trong thân xe sang odom. Khi xe di chuyển, transform này thay đổi theo thời gian.

Còn `base_link → ultrasonic_frame` là quan hệ gắn cảm biến trên thân. Khi cảm biến lắp cố định, quan hệ đó không đổi theo chuyển động của xe trong phòng.

```text
Quan hệ động: odom → base_link
Quan hệ cố định: base_link → cảm biến gắn cứng
```

## 5. Ví dụ đổi tọa độ trên mặt phẳng

Giả sử pose thân xe trong odom là `(x_b,y_b,ψ)`. Một điểm có tọa độ `(x_local,y_local)` trong thân xe sẽ có:

```text
x_odom = x_b + cos(ψ)×x_local − sin(ψ)×y_local
y_odom = y_b + sin(ψ)×x_local + cos(ψ)×y_local
```

Hai phần trong phép tính là **xoay theo hướng thân xe**, rồi **dịch tới vị trí thân xe**. Chỉ cộng tọa độ bỏ qua xoay sẽ sai khi xe đổi hướng.

Trong mô hình, LF nằm ở `(0.09, 0.1215, 0)` so với `base_link`: nửa wheelbase 0,180 m và nửa track 0,243 m.

Nếu thân xe ở `(1,2)` trong odom, yaw +90°:

```text
x_LF = 1 − 0.1215 = 0.8785 m
y_LF = 2 + 0.09   = 2.0900 m
```

Điểm LF vẫn ở vị trí cố định trên thân, nhưng tọa độ trong odom thay đổi theo pose thân xe. TF giúp thực hiện việc ghép quan hệ đó; số ví dụ là từ mô hình, không phải phép đo vị trí độc lập.

## 6. URDF/Xacro khai báo link và joint

Nhắc bài 04: Xacro sinh mô tả robot URDF. Mở [robot_core.xacro](../description/robot_core.xacro), macro bánh:

```xml
<joint name="${name}_joint" type="continuous">
    <parent link="base_link"/>
    <child link="${name}"/>
    <origin xyz="${x} ${y} 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
</joint>
```

Đây là macro có biến Xacro, chưa phải XML với mọi giá trị đã tính xong.

- **Link** biểu diễn bộ phận/mốc hình học.
- **Joint** biểu diễn quan hệ nối giữa parent và child.
- `continuous`: khớp có thể quay liên tục.
- `origin`: pose lắp khớp so với parent ở cấu hình gốc.
- `axis`: trục quay trong hệ của joint; ở đây +Y.
- `rpy`: roll/pitch/yaw, tức góc xoay quanh các trục theo quy ước của mô hình, đơn vị radian.

Macro được gọi với tên và vị trí khác nhau cho bốn bánh. Phần visual của hình trụ có phép xoay để vẽ đúng; không được thấy `visual rpy` rồi coi nó tự đổi luôn trục joint hoặc dấu encoder.

Trong [motion_control.xacro](../description/motion_control.xacro), cùng tên joint được dùng để khai báo command/state. Mô hình hình học và giao diện điều khiển phải khớp tên để nối đúng phần cứng.

## 7. LiDAR và siêu âm có nhánh cố định riêng

Trong [lidar.xacro](../description/lidar.xacro), nhánh LiDAR đi qua nhiều khớp cố định:

```text
base_link → chassis → upper_chassis → lidar_link → laser_frame
```

Không cần vẽ tất cả ở mọi sơ đồ tổng quan; nhưng khi tra source phải biết quan hệ thực có các mốc trung gian.

`laser_frame_joint` khai báo:

```xml
<parent link="lidar_link"/>
<child link="laser_frame"/>
<origin xyz="0 0 ${lidar_scan_height}" rpy="0 0 0"/>
```

`lidar_scan_height` trong mô hình là giả định về vị trí mặt quét, không được gọi là độ cao quang học vừa đo chỉ vì có trong file.

Với cấu hình mô hình hiện tại, cộng các nhánh cố định cho vị trí `laser_frame` so với `base_link` khoảng `(-0.080, 0, 0.167) m`. Số Z này là **so với base_link**, không phải trực tiếp độ cao so với sàn.

Trong [real_sensors.xacro](../description/real_sensors.xacro), siêu âm đặt Z bằng `0.045 - wheel_radius`: từ độ cao theo sàn quy về mốc thân ngang trục bánh. Đây là ví dụ cần biết gốc frame trước khi đọc con số.

## 8. `robot_state_publisher` lấy dữ liệu và phát gì?

Trong [rsp.launch.py](../launch/rsp.launch.py):

```python
description = xacro.process_file(
    os.path.join(get_package_share_directory('hiorobot'), 'description', 'robot.urdf.xacro'),
    mappings={
        'sim_mode': LaunchConfiguration('sim_mode').perform(context),
        'serial_port': LaunchConfiguration('serial_port').perform(context),
    },
).toxml()
```

Nó mở mô hình, áp lựa chọn nhánh thật/mô phỏng rồi sinh XML. Sau đó đưa chuỗi này vào parameter `robot_description` của `robot_state_publisher`.

Node dùng cây mô hình và `/joint_states` để cập nhật các khớp chuyển động. Các nhánh cố định thường đi qua `/tf_static`, nhánh chuyển động đi qua `/tf`. Vai trò này được mô tả trong [Robot State Publisher](https://github.com/ros/robot_state_publisher/tree/ros2).

RSP biết bánh nằm ở đâu tương đối với thân và quay góc nào; nó không tự lấy tổng quay bánh để tính thân xe đang ở x/y nào trong odom. Công việc odometry thuộc `diff_cont`.

## 9. Hai chữ `origin` không cùng loại mốc

| Chỗ xuất hiện | Mốc của đại lượng nào? |
| --- | --- |
| `<origin xyz=... rpy=...>` trong mô hình | Pose lắp giữa các bộ phận/frame |
| `origin_[i]` trong driver | Góc bánh tại đầu phiên để trừ khỏi góc tích lũy |

Driver có `state_position=p−origin`. Nếu p=100,2 rad và origin=100 rad thì state=0,2 rad. Đây không phải dịch vị trí thân xe 100 m, cũng không phải đổi vị trí lắp bánh trong URDF.

`map` còn có origin của lưới ảnh, sẽ gặp ở bài 23–24; không được gộp các mốc đó vì trùng từ “origin”.

## 10. Một cây TF đầy đủ cần ai phát?

```text
map ──SLAM──→ odom ──EKF hoặc controller──→ base_link
                                                ├─ nhánh chassis/LiDAR cố định
                                                ├─ ultrasonic_frame cố định
                                                └─ bốn link bánh quay theo joint state
```

Khi full launch bật EKF, launch ghi đè `enable_odom_tf=false` cho `diff_cont`, để EKF phát `odom → base_link`. Nếu chạy không EKF, controller có thể phát cạnh đó.

Mỗi cạnh cần một nguồn chịu trách nhiệm phù hợp. Không yêu cầu cả EKF và controller cùng phát hai đáp án cho cùng quan hệ rồi mong TF tự chọn đáp án chính xác hơn.

TF có yếu tố thời gian: LiDAR phải được diễn giải với pose phù hợp thời điểm quét, không chỉ một phép đổi mới nhất bất kể lúc nào. Chi tiết tra TF và SLAM sẽ quay lại ở bài 21–23.

## 11. Tự kiểm tra

1. “Xe ở x=1, y=2” còn thiếu thông tin nào để diễn giải chính xác?
2. Bánh quay góc 2 rad có nghĩa thân xe yaw=2 rad không?
3. Ai cung cấp quan hệ cố định giữa thân và cảm biến? Ai tính chuyển động thân từ bánh?
4. Z của laser so với base có phải trực tiếp chiều cao từ sàn không?

<details>
<summary>Đối chiếu</summary>

1. Hệ tọa độ tham chiếu, đơn vị, thời điểm; để có pose đầy đủ còn cần hướng.
2. Không; góc bánh và hướng thân xe là hai đại lượng khác nhau.
3. Mô hình qua robot_state_publisher; controller odometry xử lý chuyển động bánh thành chuyển động thân.
4. Không; còn phải xét mốc base đang ở đâu so với sàn và độ đúng mô hình.

</details>

[Tiếp bài 16: Từ góc bốn bánh tích lũy thành odometry →](19_bai_16_encoder_thanh_odometry.md)
