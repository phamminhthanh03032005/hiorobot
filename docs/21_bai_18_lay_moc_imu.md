# Bài 18 — Đứng yên lấy mốc: gyro bias và phương thẳng đứng

[← Bài 17](20_bai_17_cam_bien_vao_ros.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 19 →](22_bai_19_chieu_gyro_va_phuong_sai.md)

**Câu hỏi:** Motion đã trừ offset gyro rồi, tại sao Pi còn yêu cầu đứng yên khoảng 5 giây? Nó đang học điều gì từ bánh xe và IMU?

Bài này đọc **nửa đầu tuyến `imu_yaw_input`**, từ nhận dữ liệu đến lấy mốc. Bài 19 dùng kết quả đó để tính vận tốc góc yaw và độ bất định. Nếu thấy nhiều điều kiện, đọc mục 1–5 trước để hiểu ai đưa dữ liệu cho ai, rồi mới đọc các công thức mục 6–9.

## 1. Các file cần đọc

| File | Phần quan trọng |
| --- | --- |
| [imu_yaw_input_main.cpp](../src/imu_yaw_input_main.cpp) | Khởi tạo ROS, tạo node, `spin()` để xử lý callback |
| [imu_yaw_input.cpp](../src/imu_yaw_input.cpp) | Constructor, callback `/joint_states`, `receive_imu()` |
| [imu_yaw_input.hpp](../include/hiorobot/imu_yaw_input.hpp) | Các biến giữ trạng thái và đối tượng `projection_` |
| [yaw_projection.hpp](../include/hiorobot/yaw_projection.hpp) | `calibrate()`, `reset()`; bài sau đọc `yaw_rate()` |

**Node** là thành phần tham gia giao tiếp ROS. **Callback** là hàm được gọi khi có sự kiện, chẳng hạn message đến; nhắc [bài 02](05_bai_02_node_topic_message.md). Trong chương trình này, `ImuYawInput` tổ chức giao tiếp ROS, còn `YawProjection` giữ phần tính toán thuần C++.

```text
/joint_states ─────→ bánh đang đứng yên? ──────────────┐
                                                     │
/imu/data_raw ─────→ kiểm thời gian/frame/số liệu ─────┤
                                                     ↓
                                      YawProjection.calibrate()
                                      học up, bias, variance
                                                     ↓
                                      Bài 19: tính /imu/ekf
```

Chưa có LiDAR hay SLAM tham gia bước này.

## 2. Một đối tượng giao tiếp, một đối tượng tính toán

Đầu constructor có đoạn:

```cpp
ImuYawInput::ImuYawInput(const rclcpp::NodeOptions & options)
: Node("imu_yaw_input", options),
  projection_(static_cast<size_t>(declare_parameter("calibration_samples", 150)),
    declare_parameter("variance_floor", 0.0004))
```

**Constructor** là hàm thiết lập đối tượng khi nó được tạo. Phần sau dấu `:` khởi tạo lớp node với tên `imu_yaw_input`, rồi khởi tạo thành viên `projection_`.

`declare_parameter()` khai báo tham số ROS, nhắc [bài 03](06_bai_03_service_parameter_json_yaml.md). Giá trị mặc định ở đây là:

- `calibration_samples=150`: cần 150 mẫu được bộ lấy mốc chấp nhận.
- `variance_floor=0.0004`: mức sàn của phương sai, sẽ học ở bài 19.

`static_cast<size_t>(...)` chuyển sang kiểu số nguyên dùng cho số lượng phần tử. Điều cần hiểu là **giá trị tham số được chuyển vào thuật toán**, chưa cần thuộc hết cú pháp kiểu C++.

`main()` gọi `rclcpp::spin(...)` để node có thể xử lý các callback. Nó không tự tạo vòng lặp Python như Motion; công việc đến từ subscription và timer.

## 3. Vì sao cần `/joint_states` để lấy mốc IMU?

Ở [bài 14](17_bai_14_json_phan_hoi_vao_ros.md), state bánh từ driver được `joint_state_broadcaster` xuất ra `/joint_states`. Message có danh sách tên joint cùng position/velocity.

Callback trong `ImuYawInput` tìm đủ bốn joint:

```text
front_left_wheel_joint, front_right_wheel_joint,
rear_left_wheel_joint, rear_right_wheel_joint
```

Nó không giả định phần tử đầu luôn là bánh trái trước. Nó **tìm theo tên**, sau đó lấy velocity tại cùng vị trí.

Các điều kiện để `wheels_stopped_` còn là `true`:

- Mảng tên và velocity có kích thước phù hợp.
- Tìm được cả bốn tên bánh cần dùng.
- Velocity tương ứng là số hữu hạn.
- Mọi bánh đều có `abs(velocity) ≤ 0.05 rad/s`.

Với bán kính bánh 0.0325 m, `0.05 rad/s` tương ứng tốc độ vành khoảng `0.001625 m/s`. Đây là ngưỡng nhỏ để nhận biết bánh gần đứng yên theo số đo, không phải tốc độ thân xe được đo trực tiếp.

Một đoạn kiểm tra thực:

```cpp
if (index >= msg->velocity.size() || !std::isfinite(msg->velocity[index]) ||
  std::abs(msg->velocity[index]) > 0.05)
{wheels_stopped_ = false; break;}
```

`||` nghĩa là “hoặc”: chỉ cần một lý do không đạt thì loại điều kiện đứng yên. `break` dừng vòng tìm/kiểm bánh còn lại vì kết quả đã không đạt.

Encoder yên vẫn chưa chứng minh thân xe yên tuyệt đối: xe có thể bị nhấc hoặc đẩy trượt. Vì vậy thuật toán còn kiểm chính độ lớn gyro và gia tốc.

## 4. `receive_imu()`: kiểm message trước khi tính

Node nhận `/imu/data_raw` từ bài 17. Đầu callback có:

```cpp
if (stamp_ns <= imu_stamp_ns_ || time_ns - stamp_ns > 500000000 ||
  stamp_ns - time_ns > 50000000 || msg->header.frame_id != "imu_sensor_frame")
{return;}
```

`return` rời callback, bỏ message này. Các con số ở đơn vị **nanosecond**:

| Điều kiện | Lý do bỏ |
| --- | --- |
| Timestamp không tăng | Mẫu trùng hoặc đi lùi thời gian |
| Cũ hơn giờ node trên 0.5 s | Dữ liệu quá trễ |
| Đi trước giờ node trên 0.05 s | Timestamp tương lai quá mức chấp nhận |
| Frame không đúng | Thuật toán đang trông đợi các thành phần theo trục cảm biến |

Nhắc [bài 15](18_bai_15_he_toa_do_va_tf.md): frame cho biết các trục dùng để diễn tả số liệu. Sai frame có thể cho ra con số “đúng kiểu” nhưng sai nghĩa vật lý.

Node tiếp tục kiểm sáu thành phần gyro/gia tốc phải hữu hạn và hai phần dữ liệu không bị đánh dấu không có ước lượng bằng covariance âm. Trong source có `std::all_of(...)`: nó hỏi **mọi phần tử có qua phép kiểm không**. Đoạn `[](double v) {return std::isfinite(v);}` là hàm nhỏ dùng để kiểm một phần tử.

Sau khi kiểm đạt, `imu_stamp_ns_` được cập nhật. Đó là mốc theo dõi IMU có tiếp tục gửi dữ liệu hợp lệ hay không, kể cả khi chưa lấy đủ mẫu hiệu chuẩn.

## 5. “Đứng yên” còn phải là thông tin mới

Khi chưa lấy mốc xong:

```cpp
const bool stationary = wheels_stopped_ && joint_stamp_ns_ > 0 &&
  std::abs(time_ns - joint_stamp_ns_) < 500000000;
if (!projection_.calibrate(gyro, acc, stationary)) {return;}
```

`&&` nghĩa là “và”: tất cả điều kiện phải đúng. Bánh phải gần đứng yên **và** dữ liệu joint có timestamp hợp lệ **và** cách giờ hiện tại dưới 0.5 s. Một message từ rất lâu nói “bánh đứng yên” không đủ để lấy mốc lúc này.

`calibrate()` trả `false` có thể nghĩa là đang tích lũy chưa đủ mẫu, hoặc điều kiện vừa bị loại/reset. Không thể thấy `false` rồi kết luận ngay thiết bị hỏng.

## 6. Vector và độ lớn: học đủ dùng cho ba trục

**Vector ba thành phần** ở đây chỉ là bộ ba số có hướng theo ba trục:

```text
gyro = (gx, gy, gz)             đơn vị rad/s
acc  = (ax, ay, az)             đơn vị m/s²
```

Độ lớn vector tính bằng:

```text
|acc| = √(ax² + ay² + az²)
```

Ví dụ `(0, 0, 9.80665)` có độ lớn `9.80665`. Vector `(5.88399, 0, 7.84532)` cũng có độ lớn gần `9.80665`, nhưng hướng của nó khác vì cảm biến đặt nghiêng.

Trong `YawProjection`, hàm `dot(a,b)` nhân hai thành phần tương ứng rồi cộng lại. Vì `dot(acc,acc)=ax²+ay²+az²`, source viết:

```cpp
const double gravity = std::sqrt(dot(acceleration, acceleration));
```

Tên biến `gravity` trong hàm đang chứa **độ lớn gia tốc đo được**. Khi xe đứng yên trên mặt bằng, nó được kỳ vọng gần `g`; không phải máy đã tách được riêng mọi thành phần chuyển động/trọng lực trong mọi tình huống.

Bộ lấy mốc loại và reset khi bánh không đứng yên, độ lớn gia tốc ngoài `[7.5, 12] m/s²`, hoặc độ lớn gyro lớn hơn `0.05 rad/s`; các giá trị không hữu hạn cũng bị loại. Những điều kiện này là kiểm tra tính hợp lý, không phải bằng chứng tuyệt đối xe không rung/trượt.

## 7. Vì sao cần 150 mẫu thay vì một mẫu?

Một mẫu có nhiễu. Lấy **trung bình** nhiều mẫu giúp ước lượng phần ổn định tốt hơn, nếu điều kiện đo phù hợp. Với gyro:

```text
bias_x = (gx_1 + gx_2 + ... + gx_N) / N
bias_y = (gy_1 + gy_2 + ... + gy_N) / N
bias_z = (gz_1 + gz_2 + ... + gz_N) / N
```

Ví dụ xe đứng yên nhưng các số gyro tập trung quanh `(0.01, −0.02, 0.005) rad/s`. Bộ ba đó được xem là **bias còn lại**, để trừ khỏi các mẫu sau.

Firmware đã trừ offset khi boot; Pi đang học **độ lệch còn dư trong dữ liệu nó thật sự nhận được**, đồng thời học hướng thẳng đứng và phương sai. Hai bước dùng hai nhóm mẫu, ở hai giai đoạn khác nhau; không có phép trừ hai lần cùng một con số offset cố định do code tự động sao chép sang Pi.

Ở khoảng 30 mẫu/s, 150 mẫu thường mất khoảng 5 s. Đây là ước lượng, không phải timer hết đúng 5 s là chắc chắn sẵn sàng. Thiếu mẫu, dữ liệu bị bỏ hoặc điều kiện bị reset thì lâu hơn.

Một phân biệt nhỏ nhưng đúng với code: mẫu tới được `calibrate()` mà không đạt điều kiện sẽ **reset tích lũy**. Mẫu bị `receive_imu()` bỏ từ trước vì frame/timestamp sai thì chỉ bị bỏ; nhánh đó không tự gọi reset. Vì vậy nói chính xác là “150 mẫu được chấp nhận trong đợt tích lũy chưa bị reset”.

## 8. Học `up_`: phương thẳng đứng trong trục cảm biến

Trong lúc yên trên mặt bằng, gia tốc đo được cung cấp hướng để xác định phương thẳng đứng. Source cộng các mẫu rồi chuẩn hóa:

```cpp
for (size_t i = 0; i < 3; ++i) {sum_acc_[i] += acceleration[i];}
// ... sau khi đủ mẫu và kiểm độ lớn tổng khác 0 ...
for (size_t i = 0; i < 3; ++i) {up_[i] = sum_acc_[i] / norm;}
```

**Chuẩn hóa** là chia vector cho độ lớn của nó để chỉ giữ hướng, với độ lớn mới bằng 1:

```text
up = tổng acc / |tổng acc|
```

Chuẩn hóa tổng hoặc trung bình cho cùng hướng ở đây, vì mọi thành phần cùng được chia cho một số mẫu dương.

Ví dụ trung bình gia tốc là `(5.88399, 0, 7.84532)`:

```text
up ≈ (0.6, 0, 0.8)
|up| = √(0.6² + 0.8²) = 1
```

Ý nghĩa: phương thẳng đứng của môi trường được diễn tả trong hệ trục bo IMU bằng 60% thành phần X và 80% thành phần Z. Vì vậy lấy riêng gyro Z sẽ bỏ mất phần quay theo phương thẳng đứng nằm trong gyro X.

`up` **không phải hướng Bắc**, cũng không phải tọa độ xe. Nó chỉ giải bài toán “phương nào là thẳng đứng khi diễn tả bằng trục của cảm biến đang lắp trên xe?”. Bài 19 sẽ chiếu gyro lên phương đó.

## 9. Kết thúc lấy mốc và trạng thái sẵn sàng

Sau khi đủ mẫu, thuật toán có `up_`, `bias_`, `variance_`, đặt `ready_=true` trong `YawProjection` và giải phóng mảng mẫu tạm. Node bắt đầu xuất `/imu/ekf`, đồng thời báo `/imu/ready=true`.

Có hai trạng thái dễ lẫn:

| Trạng thái | Nó nói điều gì? |
| --- | --- |
| `projection_.ready()` | Thuật toán đã có bộ tham số lấy mốc |
| `/imu/ready` của node | Tuyến IMU đã sẵn sàng và chưa bị timer báo mất dữ liệu |

Timer kiểm mỗi 100 ms; nếu không có mẫu IMU hợp lệ mới trong hơn 0.5 s, node hạ `/imu/ready=false`. Nhánh timer **không reset `projection_`**. Khi dữ liệu hợp lệ trở lại, node có thể dùng bộ lấy mốc cũ rồi báo sẵn sàng trở lại.

Sau khi đã hiệu chuẩn, xe được phép chuyển động để xuất yaw rate; node không yêu cầu bánh đứng yên ở mọi callback vận hành. Điều kiện đứng yên phục vụ giai đoạn lấy mốc.

Publisher ready dùng `transient_local`, giữ trạng thái gần nhất để subscriber mới kết nối với QoS phù hợp có thể nhận lại. `set_ready()` chỉ phát khi trạng thái đổi; vì thế không được dùng nhịp message ready như nhịp đo IMU. Kiểm dữ liệu còn mới là một việc riêng.

## 10. Phạm vi của cách lấy mốc này

Source hướng đến xe chạy gần mặt phẳng, bo IMU được giữ cố định sau lấy mốc. Nếu thay cách lắp hoặc phương thẳng đứng tương đối với xe thay đổi nhiều khi lên dốc/nghiêng, một vector `up_` cố định không thay thế được bộ ước lượng orientation 3D liên tục.

Đứng yên lấy bias cũng không tạo ra la bàn hay bảo đảm loại mọi trôi theo nhiệt độ. Nó giúp giảm một nguyên nhân sai số trước khi đưa vận tốc góc vào EKF.

Khi báo cáo có thể kể: **“Node dùng phản hồi bốn bánh và kiểm độ lớn IMU để chọn giai đoạn lấy mốc. Nó học độ lệch gyro còn dư và phương thẳng đứng trong trục cảm biến, rồi chuyển sang xuất tốc độ quay đã xử lý.”**

## 11. Tự kiểm tra

1. `/joint_states` được dùng làm phép đo yaw hay để hỗ trợ chọn điều kiện lấy mốc?
2. Vì sao 150 mẫu không đồng nghĩa đúng 5 giây trong mọi lần chạy?
3. Nếu `up=(0.6,0,0.8)`, vì sao lấy riêng gyro Z có thể thiếu thông tin?
4. `up` có giúp biết xe đang hướng Bắc không?
5. Mất IMU hơn 0.5 s có tự buộc thuật toán lấy lại 150 mẫu không?

<details>
<summary>Đối chiếu</summary>

1. Hỗ trợ xác định bốn bánh gần đứng yên, kèm kiểm độ mới của phản hồi.
2. Cần đủ mẫu đạt điều kiện; mất mẫu hoặc reset làm tăng thời gian.
3. Phương thẳng đứng còn có thành phần theo trục X cảm biến.
4. Không; nó chỉ là phương thẳng đứng, không cung cấp hướng tuyệt đối trên mặt phẳng.
5. Không theo nhánh timer hiện tại; ready của node bị hạ nhưng bộ lấy mốc vẫn được giữ.

</details>

[Tiếp bài 19 — Phép chiếu gyro, `z` và `yaw_rate()`, phương sai](22_bai_19_chieu_gyro_va_phuong_sai.md)
