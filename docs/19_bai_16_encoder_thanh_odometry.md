# Bài 16 — Từ góc bốn bánh đến x, y, yaw và odometry

[← Bài 15](18_bai_15_he_toa_do_va_tf.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 17 →](20_bai_17_cam_bien_vao_ros.md)

**Câu hỏi:** Motion chỉ gửi góc/vận tốc bánh; làm sao ROS suy ra thân xe đã tiến hoặc quay bao nhiêu? Tại sao odometry vẫn có thể lệch dù encoder hoạt động?

Đây là cuối chặng 4. Có thể chia thành **mục 1–6: từ bánh đến dịch chuyển**, **mục 7–11: tích lũy pose, message và giới hạn**. Chưa fuse gyro trong bài này.

## 1. Nối ba bài cũ thành đầu vào của controller

```text
Bài 12: encoder → p tích lũy, v đo của bốn bánh
Bài 14: JSON USB → driver → state position/velocity
Bài 15: pose thân xe cần xác định trong một frame
                         ↓
Bài này: diff_cont dùng góc bánh để ước lượng pose trong odom
```

**Odometry** là ước lượng chuyển động tích lũy từ những thay đổi đo được. Trong tuyến này nó dựa vào chuyển động quay bánh và mô hình hình học, không có phép đo trực tiếp tọa độ xe từ bên ngoài.

Phần thuật toán nằm trong package `diff_drive_controller` có sẵn của ROS. Source dự án nối driver, joint và tham số vào package đó.

## 2. Hai dòng quyết định loại phản hồi

Trong [real_controllers.yaml](../config/real_controllers.yaml):

```yaml
open_loop: false
position_feedback: true
```

Đọc đúng phạm vi của hai tham số:

- `open_loop=false`: odometry dùng phản hồi phần cứng, không chỉ tích phân vận tốc đã ra lệnh.
- `position_feedback=true`: controller lấy góc bánh trong state position rồi tính thay đổi giữa các lần cập nhật.

Ở cấu hình này, odometry dùng **p**, dù driver còn cung cấp **v**. Nếu chọn phản hồi vận tốc thì đường tính có khác; không được nói cả p và v luôn được fuse như hai phép đo độc lập.

Tên `open_loop` ở đây nói về cách tính odometry trong controller. Nó không tự tắt/bật vòng PI trên Motion. Xem [giao diện phản hồi diff_drive_controller](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html#feedback).

## 3. Tại sao lấy trung bình hai bánh mỗi bên?

Source controller đọc state của những joint đã khai báo trong `left_wheel_names` và `right_wheel_names`. Với hai bánh mỗi bên, có thể viết phép tính tương đương:

```text
θ_L = (θ_LF + θ_LB) / 2
θ_R = (θ_RF + θ_RB) / 2
```

Hai bánh cùng bên là hai quan sát cho chuyển động bên đó theo mô hình vi sai tương đương. Trung bình không chứng minh bánh nào cũng bám sàn tốt; một bánh quay bất thường vẫn có thể làm lệch ước lượng.

Trong `DiffDriveController::update_and_write_commands()`, nhánh dùng position feedback truyền hai giá trị trung bình vào `odometry_.update(...)`. Cách đọc/ghép interface được thấy ở [source controller Jazzy](https://github.com/ros-controls/ros2_controllers/blob/jazzy/diff_drive_controller/src/diff_drive_controller.cpp).

Không có bước bắt buộc nhận `/joint_states` để tính trung bình ở đây. `joint_broad` chỉ xuất cùng nguồn state ra topic cho RSP và node IMU sử dụng.

## 4. Góc bánh đổi thành quãng đường mỗi bên

Giữa hai lần cập nhật:

```text
Δθ_L = θ_L_now − θ_L_before
Δθ_R = θ_R_now − θ_R_before

Δs_L = r × Δθ_L
Δs_R = r × Δθ_R
```

Nhắc bài 08: quan hệ cung tròn `s=rθ`. Lúc đó dùng nó đổi vận tốc yêu cầu; ở đây dùng nó diễn giải góc đã đo.

Ví dụ mỗi bên quay thêm 1 rad, `r=0.0325 m`:

```text
Δs_L = Δs_R = 0.0325 m
```

Đây là quãng đường lăn **ước lượng theo mô hình**, chưa phải chứng minh thân xe thực dịch 3,25 cm trên sàn. Giả định liên hệ quay bánh với lăn trên đất là chỗ trượt bánh gây sai số.

## 5. Hai quãng đường suy ra tâm xe và đổi hướng

```text
Δs = (Δs_R + Δs_L) / 2
Δψ = (Δs_R − Δs_L) / b
```

`b=0.243 m`, vẫn là khoảng cách trái–phải. Ý nghĩa:

- Hai bên đi bằng nhau → không có đổi hướng theo mô hình.
- Phải đi nhiều hơn trái → yaw tăng, xe rẽ trái.
- Hai bên đối dấu cùng độ lớn → tâm không tiến, thân quay tại chỗ.

Đây là chiều ngược của phép biến đổi bài 08. Bài 08: từ mục tiêu thân xe tính mục tiêu bánh. Bài này: từ thay đổi góc bánh đo được suy ra chuyển động thân xe.

## 6. Hai ví dụ theo count đã học

**Ví dụ A — cả bốn bánh thêm +40 count trong 0,033 s.**

Từ bài 12, mỗi bánh thêm khoảng 0,101241 rad:

```text
Δs_L = Δs_R ≈ 0.0325 × 0.101241 ≈ 0.0032903 m
Δs ≈ 0.0032903 m
Δψ = 0
```

Trong một mẫu giả định, tâm tiến khoảng 3,29 mm theo hướng hiện tại. Vận tốc chưa lọc tương ứng khoảng `0.0032903/0.033 = 0.099707 m/s`, gần yêu cầu 0,10 m/s trước đó.

**Ví dụ B — mỗi bánh trái giảm 30 count, mỗi bánh phải tăng 30 count.**

```text
Δθ_L ≈ −0.075931 rad
Δθ_R ≈ +0.075931 rad
Δs_L ≈ −0.00246775 m
Δs_R ≈ +0.00246775 m
Δs = 0
Δψ ≈ 0.0203107 rad ≈ 1.1637°
```

Nếu mẫu kéo dài 0,033 s, tốc độ quay chưa lọc khoảng 0,6155 rad/s. Không được đổi nó thành lời khẳng định rằng lệnh quay 0,60 luôn tạo chính xác số count này: đây là ví dụ số đo giả định.

## 7. Cộng dồn theo hướng xe để có x/y/yaw

Có Δs và Δψ vẫn chưa được cộng thẳng Δs vào x trong mọi trường hợp. Cần biết hướng cũ ψ như bài 15.

Công thức gần đúng theo hướng giữa bước:

```text
x_new ≈ x_old + Δs × cos(ψ_old + Δψ/2)
y_new ≈ y_old + Δs × sin(ψ_old + Δψ/2)
ψ_new = ψ_old + Δψ
```

Nếu đi thẳng 0,10 m:

- Hướng cũ 0° → x tăng 0,10 m, y không đổi.
- Hướng cũ 90° → y tăng 0,10 m, x gần như không đổi.

**Tích phân** ở đây có thể hiểu là cộng dồn những bước chuyển động nhỏ theo thời gian. Không cần bắt đầu bằng giải tích liên tục để hiểu vòng cập nhật.

Thư viện có `Odometry::integrateExact()` để tích phân theo cung tròn; khi độ đổi góc rất nhỏ, nó dùng nhánh Runge–Kutta bậc hai. Tên biến nội bộ có chữ `vel` không thay cho việc kiểm đơn vị: trong đường từ vị trí bánh, các hiệu vị trí đã nhân bán kính đang là độ dịch chuyển của bước. Xem [source Odometry](https://github.com/ros-controls/ros2_controllers/blob/jazzy/diff_drive_controller/src/odometry.cpp).

Công thức giữa bước ở trên là cách hiểu hình học, không phải một hàm mới được dự án tự chèn vào driver.

## 8. `/odom` chứa cả pose và vận tốc

Controller được remap đầu ra từ `/diff_cont/odom` sang `/odom`. Kiểu bản tin là `nav_msgs/msg/Odometry`:

```text
header
  stamp
  frame_id: odom
child_frame_id: base_link
pose
  pose: vị trí XYZ và orientation quaternion
  covariance
twist
  twist: vận tốc dài và vận tốc góc
  covariance
```

Pose được diễn giải trong `header.frame_id`; twist được diễn giải trong `child_frame_id`. Quy ước này được ghi trong [định nghĩa Odometry.msg](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg).

Với bài toán phẳng, ta thường quan tâm x/y/yaw, vận tốc tiến và tốc độ yaw. Thư viện tính vận tốc từ thay đổi/quãng thời gian và làm trung bình trượt. Vì vậy twist xuất ra không nhất thiết bằng một phép chia thô của duy nhất mẫu vừa nhận.

**Covariance** là cách mô tả độ bất định và liên hệ giữa các đại lượng. Trước mắt chỉ cần nhớ nó đi cùng ước lượng để các khối sau biết mức tin cậy được khai báo; không phải một cảm biến đo sai số thực tế tự động. Các giá trị đặt ban đầu trong cấu hình chưa thay số liệu đánh giá trên xe.

## 9. Có `/odom` khác với có TF `odom → base_link`

Topic `/odom` chứa bản tin pose/twist/covariance. TF chứa quan hệ frame theo thời gian để các khối tra đổi tọa độ. Controller có thể xuất cả hai, nhưng cấu hình hiện tại khi bật EKF tách trách nhiệm:

```text
diff_cont → /odom ───────────┐
                            ▼
gyro đã xử lý → /imu/ekf → EKF → /odometry/filtered
                            └→ TF odom → base_link
```

Launch đặt `enable_odom_tf=false` cho controller khi dùng EKF. Nó không tắt `/odom`, vì EKF còn cần phép đo từ bánh. Kiến thức này đã giới thiệu ở bài 15 và sẽ đọc đầy đủ cấu hình ở bài 20.

Khi không dùng EKF, controller có thể phát TF đó trực tiếp. Không được chỉ đọc `enable_odom_tf: true` trong YAML rồi bỏ qua giá trị ghi đè ở launch.

## 10. Vì sao odometry trôi hoặc không khớp sàn?

Những nguyên nhân gắn với các bước vừa tính:

| Thành phần | Cơ chế gây sai số |
| --- | --- |
| N count/vòng | Sai N làm góc bánh quy đổi sai tỷ lệ |
| Bán kính r | Sai r làm quãng đường ước lượng sai |
| Khoảng cách hiệu dụng b | Sai b làm đổi hướng ước lượng sai, nhất là skid-steer |
| Trượt/nhấc bánh | Trục quay không còn tương ứng thân lăn trên sàn |
| Dấu/thứ tự joint | Có thể suy sai tiến/lùi hoặc bên trái/phải |
| Mốc phiên/thời gian | Restart và thời gian không đúng có thể làm gián đoạn diễn giải |

Sai số nhỏ được cộng qua nhiều bước có thể thành trôi lớn. Bốn encoder không tự biến thành định vị toàn cục.

Khi đã ra lệnh zero mà bánh còn quay do quán tính, encoder vẫn có thể làm odometry thay đổi. Điều đó phù hợp mục tiêu phản hồi: đo chuyển động thay vì chỉ phát lại điều người dùng muốn.

PI giúp bánh bám tốc độ mục tiêu; nó không bảo đảm bánh không trượt. Gyro bổ sung phép đo quay, còn LiDAR/SLAM quan sát môi trường để hiệu chỉnh quan hệ với map ở các chặng sau.

## 11. Kết nối lại toàn bộ chặng điều khiển–phản hồi

```mermaid
flowchart TD
    A["UI yêu cầu tiến/quay"] --> B["Gateway kiểm lệnh"]
    B --> C["diff_cont: vận tốc thân → vận tốc bánh"]
    C --> D["Driver: CMD qua USB"]
    D --> E["Motion: Guard → PI → PWM"]
    E --> F["Motor và encoder"]
    F --> G["Motion: count → góc/tốc độ"]
    G -->|"RPM đo phản hồi cho PI"| E
    G --> H["JSON USB → driver → state"]
    H --> I["diff_cont: góc bánh → odometry"]
    I --> J["/odom: phép đo chuyển động cục bộ"]
```

Sau bài này, bạn đã đi từ một thao tác lái đến motor, rồi theo số đo quay lại ước lượng chuyển động. Chặng sau bổ sung cảm biến và EKF vào tuyến phản hồi đó.

## 12. Tự kiểm tra

1. Ở cấu hình hiện tại, controller dùng góc p hay chỉ lấy vận tốc đặt để tính odometry?
2. Nếu trái và phải cùng thêm 1 rad, tâm xe đổi hướng bao nhiêu theo mô hình?
3. Vì sao đang hướng 90° thì đi tiến không được cộng toàn bộ quãng đường vào x?
4. Có `/odom` mới có đồng nghĩa x/y tuyệt đối trên bản đồ đã chính xác không?
5. Tắt TF của controller khi bật EKF có làm mất luôn phép đo `/odom` không?

<details>
<summary>Đối chiếu</summary>

1. Dùng góc bánh thực đo trong state position vì open_loop=false, position_feedback=true.
2. Không đổi hướng, hai bên có quãng đường bằng nhau.
3. Quãng đường phải được chiếu theo hướng hiện tại trong frame odom; khi 90° chủ yếu làm y tăng.
4. Không; đó là ước lượng cục bộ có thể trôi, chưa phải kiểm chứng vị trí trên map.
5. Không; topic tiếp tục làm đầu vào EKF, còn một bên chịu trách nhiệm phát TF.

</details>

[Tiếp bài 17 — MPU6050 và HC-SR04 đi vào ROS thế nào?](20_bai_17_cam_bien_vao_ros.md) Phần đó đọc tiếp nhánh cảm biến đã tách ra ở bài 14.
