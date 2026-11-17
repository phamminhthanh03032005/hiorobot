# Bài 19 — Chiếu gyro thành yaw rate và gắn phương sai

[← Bài 18](21_bai_18_lay_moc_imu.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 20 →](23_bai_20_cau_hinh_va_nguyen_ly_ekf.md)

**Câu hỏi:** Khi bo IMU lắp nghiêng, vì sao không chỉ lấy `gyro.z`? Hai chỗ tính `z` và `yaw_rate()` có cùng công thức thì khác nhau ở đâu? EKF biết nên tin số đo đó bao nhiêu bằng cách nào?

Bài 18 đã học được `bias`, `up` từ lúc đứng yên. Bài này dùng đúng hai kết quả ấy. Có thể đọc **mục 1–6 để hiểu phép chiếu**, rồi **mục 7–10 để hiểu phương sai và message đầu ra**.

## 1. Đầu vào, đầu ra và source

| Thành phần | Cần đọc gì? |
| --- | --- |
| [yaw_projection.hpp](../include/hiorobot/yaw_projection.hpp) | `dot()`, đoạn tính `variance` trong `calibrate()`, `yaw_rate()` |
| [imu_yaw_input.cpp](../src/imu_yaw_input.cpp) | Đoạn dựng `out` sau lấy mốc và publish `/imu/ekf` |
| [ekf.yaml](../config/ekf.yaml) | `imu0: /imu/ekf`; bài sau giải mã các cờ chọn |

```text
gyro XYZ theo trục cảm biến, rad/s
        ↓ trừ bias XYZ
gyro đã bù độ lệch
        ↓ chiếu lên up đã học
một số: tốc độ quay quanh phương thẳng đứng
        ↓ gắn phương sai, timestamp và frame
/imu/ekf → EKF
```

Đầu ra chính vẫn là **tốc độ quay**, chưa phải tọa độ hay góc yaw tuyệt đối.

## 2. Nhắc lại yaw và yaw rate

**Yaw**, ký hiệu `ψ`, là góc hướng quay trong mặt phẳng, tính bằng radian. **Yaw rate**, ký hiệu `ω` hoặc `dψ/dt`, là tốc độ thay đổi góc đó, tính bằng rad/s.

Ví dụ quay đều `0.5 rad/s` trong 2 s thì thay đổi góc khoảng `1 rad ≈ 57.3°`. Phép nhân `ω × Δt` cho phần góc đổi thêm; nó không cho biết hướng ban đầu là bao nhiêu.

Theo quy ước đã học ở [bài 15](18_bai_15_he_toa_do_va_tf.md), với trục thân xe X tiến, Y trái, Z lên, quay trái có yaw rate dương. Gyro phải được diễn giải đúng trục/dấu trước khi đưa vào tuyến đó.

## 3. Vì sao trừ bias trước?

Hàm thực:

```cpp
double yaw_rate(const Vector & gyro) const
{
  if (!ready_) {throw std::logic_error("IMU not calibrated");}
  Vector centered{};
  for (size_t i = 0; i < 3; ++i) {centered[i] = gyro[i] - bias_[i];}
  return dot(centered, up_);
}
```

`Vector` ở đây là mảng ba số. `centered` giữ vector sau khi bỏ độ lệch, từng trục một. `const` cuối khai báo hàm cho biết phép gọi này không thay đổi trạng thái của đối tượng.

Nhắc bài 18: khi đứng yên, gyro có thể có trung bình khác 0. Nếu giữ nguyên một bias yaw `0.01 rad/s`, chỉ riêng việc tích phân sai số đó trong 60 s đã tạo khoảng `0.6 rad ≈ 34.4°` sai lệch hướng. Đây là ví dụ về ảnh hưởng của bias không đổi, không phải dự đoán độ trôi thực tế của xe.

`throw` báo lỗi khi cố dùng thuật toán trước lấy mốc. Trong luồng node bình thường, `receive_imu()` chỉ gọi hàm này sau khi `projection_` đã sẵn sàng.

## 4. Tích vô hướng là gì trong bài này?

**Tích vô hướng**, hay dot product, của hai vector ba thành phần:

```text
dot(a,b) = ax×bx + ay×by + az×bz
```

Trong source:

```cpp
static double dot(const Vector & a, const Vector & b)
{return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];}
```

Khi `b` là vector đơn vị chỉ một hướng, kết quả cho biết **thành phần có dấu của `a` dọc theo hướng đó**. Ta gọi thao tác này là phép chiếu. Các thành phần vuông góc với hướng đang xét không góp vào kết quả.

Trong xe:

```text
ω_yaw = (gyro − bias) · up
      = (gx−bx)×ux + (gy−by)×uy + (gz−bz)×uz
```

`up` không có đơn vị, còn gyro có đơn vị rad/s, nên kết quả vẫn là rad/s. Nếu bo đặt đúng phương và `up=(0,0,1)`, biểu thức trở thành `gz−bz`. Cách lấy Z là trường hợp riêng của công thức tổng quát này.

## 5. Theo số cụ thể khi cảm biến lắp nghiêng

Dùng phương thẳng đứng đã gặp ở bài 18:

```text
up   = (0.6, 0, 0.8)
bias = (0.01, −0.02, 0.005) rad/s
```

Giả sử trong lúc vận hành, gyro nhận được:

```text
gyro = (0.31, −0.02, 0.405) rad/s
```

Đi qua hai bước:

```text
centered = gyro − bias = (0.30, 0, 0.40)
ω_yaw = 0.30×0.6 + 0×0 + 0.40×0.8 = 0.50 rad/s
```

Nếu chỉ lấy `gz−bz`, ta được `0.40 rad/s`, thiếu phần đóng góp theo X của bo. Không phải xe đồng thời được ra lệnh quay theo X và Z thân xe: **cùng một chuyển động quay quanh phương thẳng đứng được diễn tả bằng nhiều thành phần trong hệ trục cảm biến nghiêng**.

Phép chiếu này cung cấp một đại lượng cho xe phẳng. Nó không dựng đầy đủ phép quay 3D cho mọi vector, và không liên tục ước lượng lại `up` khi xe chạy trên dốc; nhớ giới hạn ở cuối bài 18.

## 6. `z` trong lấy mốc và `yaw_rate()` khác gì nhau?

Trong `calibrate()` có:

```cpp
const double z = dot(centered, up_);
variance += z * z / (samples_ - 1);
```

Trong `yaw_rate()` có:

```cpp
return dot(centered, up_);
```

Bạn nhận xét hai chỗ dùng chung công thức là đúng. Chúng đều tính thành phần gyro đã bỏ bias theo `up`, cùng đơn vị rad/s. Khác nhau ở **tập mẫu đưa vào và mục đích dùng kết quả**:

| Chỗ tính | Mẫu nào? | Dùng làm gì? |
| --- | --- | --- |
| `z` trong `calibrate()` | Các mẫu đã lưu lúc đứng yên | Đo mức dao động của số đọc sau bù bias, để tính phương sai |
| Giá trị trả bởi `yaw_rate()` | Mẫu gyro mới trong lúc vận hành | Xuất tốc độ quay hiện tại cho EKF |

`z` chỉ là tên biến cục bộ của một **kết quả chiếu**, không có nghĩa nó luôn bằng thành phần Z thô của cảm biến. Tên này cũng không làm nó trở thành một góc.

## 7. Phương sai: số đo dao động nhiều hay ít?

**Phương sai**, tiếng Anh là variance, mô tả mức phân tán của các giá trị quanh trung bình. Cùng đứng yên nhưng một bộ số dao động nhẹ quanh 0 và bộ khác nhảy mạnh quanh 0 thì có phương sai khác nhau.

Công thức phương sai mẫu thường gặp:

```text
s² = Σ(value_i − trung_bình)² / (N−1)
```

`Σ` nghĩa là cộng qua các mẫu. Bình phương làm lệch âm và dương đều góp dương, tránh triệt tiêu nhau khi cộng.

Ở đây, `bias` được tính từ chính các mẫu gyro đứng yên; chiếu sau khi trừ bias làm trung bình các `z_i` gần 0. Vì vậy code cộng `z_i²/(N−1)` cho mỗi mẫu. `N−1` là mẫu số của ước lượng phương sai mẫu sau khi đã ước lượng trung bình từ N mẫu.

Đơn vị của phương sai là **`(rad/s)²`**. Nó khác `rad/s²`, là đơn vị gia tốc góc. **Độ lệch chuẩn** là căn bậc hai của phương sai nên trở về đơn vị rad/s, dễ hình dung hơn.

Source đặt một sàn:

```cpp
variance_ = std::max(variance, variance_floor_);
```

`std::max` chọn số lớn hơn. Với sàn `0.0004`, một đợt đo quá yên không làm phương sai đưa ra nhỏ tùy ý, khiến bộ lọc coi số đo gần như hoàn hảo.

Ví dụ minh họa với N=150, các mẫu chiếu sau bù bias luân phiên dương/âm cân bằng:

| Các giá trị `z_i` | Phương sai mẫu | Sau đặt sàn |
| --- | --- | --- |
| `+0.01, −0.01, ...` | `150×0.01²/149 ≈ 0.00010067` | `0.0004` |
| `+0.03, −0.03, ...` | `150×0.03²/149 ≈ 0.00090604` | `0.00090604` |

Căn của sàn là `0.02 rad/s`. Đây là mức bất định tối thiểu **được khai báo cho bộ lọc**, không phải giấy chứng nhận độ chính xác gyro là `±0.02 rad/s` trong mọi tình huống. Bộ mẫu đứng yên cũng không đo hết các ảnh hưởng khi xe rung, nóng lên hay đổi mặt sàn.

## 8. Từ phương sai đến covariance 3×3

**Covariance**, hay hiệp phương sai, tổ chức cả độ bất định từng thành phần và mức liên hệ giữa các thành phần. Ma trận covariance cho vector tốc độ góc XYZ có dạng:

```text
         X      Y      Z
X      VarX   CovXY  CovXZ
Y      CovYX  VarY   CovYZ
Z      CovZX  CovZY  VarZ
```

Trong message, ma trận được trải thành mảng theo từng hàng:

```text
[0] [1] [2]
[3] [4] [5]
[6] [7] [8]
```

Vì vậy các phần tử đường chéo là **0, 4, 8**; bất định của thành phần Z nằm ở phần tử 8. Quy ước mảng của message được ghi trong [định nghĩa Imu của ROS](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/Imu.msg).

Đầu ra node đặt:

```cpp
out.angular_velocity.z = projection_.yaw_rate(gyro);
out.angular_velocity_covariance[0] = 1e6;
out.angular_velocity_covariance[4] = 1e6;
out.angular_velocity_covariance[8] = projection_.variance();
```

`1e6` là một triệu: node gán độ bất định rất lớn cho X/Y vì không cung cấp ước lượng đáng dùng cho hai thành phần đó. Điều này không có nghĩa nhiễu vật lý của hai trục cảm biến đã được đo đúng bằng một triệu. Cấu hình EKF còn chủ động không chọn X/Y, sẽ xem ở bài 20.

## 9. `/imu/ekf` thực sự cung cấp và bỏ qua gì?

Một phần khác trong đoạn tạo message:

```cpp
out.header = msg->header;
out.header.frame_id = "base_link";
out.orientation.w = 1.0;
out.orientation_covariance[0] = -1;
out.linear_acceleration_covariance[0] = -1;
```

Timestamp đầu vào được giữ. Frame đầu ra là `base_link` vì số yaw rate đã được tính cho trục thẳng đứng dùng trong mô hình xe phẳng. Đây không phải chỉ đổi tên frame cho nguyên vector XYZ thô: số chính được xuất là **kết quả phép chiếu**.

Orientation và linear acceleration bị đánh dấu không cung cấp. `/imu/ekf` có kiểu `Imu` nhưng trong cấu hình này chỉ mang phép đo đáng dùng là **yaw rate cùng phương sai**.

Sau `pub_->publish(out)`, node gọi `set_ready(true)`. Xem lại bài 18 để phân biệt việc đã có bộ hiệu chuẩn với việc dòng IMU hiện còn mới. Node này không tự điều khiển motor và cũng chưa xuất `odom → base_link`.

## 10. Đặt kết quả vào chuỗi đã học

```text
MPU6050 gyro XYZ + gia tốc XYZ
        ↓ Motion đổi đơn vị, trừ offset boot
JSON USB → MotionTelemetry → /imu/data_raw
        ↓ ImuYawInput kiểm mẫu và bánh đứng yên
YawProjection học bias dư + up + variance
        ↓ mỗi mẫu mới: (gyro−bias)·up
/imu/ekf: tốc độ quay yaw, rad/s, kèm covariance
        ↓
Bài 20: EKF kết hợp với vận tốc từ /odom
```

Nếu cần trình bày ngắn: **“Em dùng gia tốc lúc đứng yên để học phương thẳng đứng trong trục bo, trừ bias gyro rồi chiếu vector gyro lên phương đó. Các mẫu đứng yên cũng cung cấp phương sai cho phép đo tốc độ quay đưa vào EKF.”**

## 11. Tự kiểm tra

1. Với `up=(0,0,1)`, công thức yaw rate rút gọn thành gì?
2. Trong ví dụ bo nghiêng, vì sao kết quả 0.5 rad/s khác gyro Z đã bù là 0.4 rad/s?
3. `z` trong `calibrate()` có phải góc yaw không?
4. Vì sao `variance_floor` ngăn bộ lọc quá tin vào một đợt mẫu rất yên?
5. `/imu/ekf` có cung cấp góc yaw tuyệt đối để xe biết hướng Bắc không?

<details>
<summary>Đối chiếu</summary>

1. `gz−bias_z`.
2. Phương thẳng đứng còn có thành phần X trong trục bo; tích vô hướng cộng cả phần đó.
3. Không; nó là một mẫu tốc độ quay đã chiếu, dùng để tính phương sai lúc lấy mốc.
4. Phương sai khai báo không được thấp hơn mức sàn dù phương sai đo được nhỏ hơn.
5. Không; nó cung cấp tốc độ quay. Orientation được đánh dấu không có ước lượng.

</details>

[Tiếp bài 20 — EKF dùng `/odom` và `/imu/ekf` như thế nào?](23_bai_20_cau_hinh_va_nguyen_ly_ekf.md)
