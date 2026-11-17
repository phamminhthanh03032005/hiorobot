# Bài 17 — Từ MPU6050 và HC-SR04 đến các topic cảm biến

[← Bài 16](19_bai_16_encoder_thanh_odometry.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 18 →](21_bai_18_lay_moc_imu.md)

**Câu hỏi:** Ngoài encoder, Motion còn đọc gì? Từ vài byte trong cảm biến, làm sao Pi nhận được vận tốc góc, gia tốc và khoảng cách có đơn vị đúng?

Đến bài 16, ta đã đi hết nhánh **encoder → odometry**. Bây giờ quay lại Motion để theo nhánh cảm biến chạy song song. Có thể đọc hai lượt: **mục 1–5: cảm biến và đổi đơn vị**, **mục 6–10: kiểm dữ liệu rồi xuất ra ROS**.

## 1. Các file cần mở và vị trí của bài này

| File | Phần cần đọc | Vai trò |
| --- | --- | --- |
| [code.py](../firmware/motion2350/code.py) | `signed_word()`, `read_mpu6050_rads()`, `read_hcsr04_fast()`, khối tạo packet | Đọc thiết bị, đổi đơn vị, gắn trạng thái hợp lệ |
| [motion_telemetry.cpp](../src/motion_telemetry.cpp) | `update()`, `publish()` | Kiểm phần cảm biến của packet, xuất message ROS |
| [motion_telemetry.hpp](../include/hiorobot/motion_telemetry.hpp) | `Sample` | Các trường được giữ giữa lúc nhận USB và lúc publish |

Nhánh đọc USB trong `motion2350_system.cpp` đã học ở [bài 14](17_bai_14_json_phan_hoi_vao_ros.md). Ở đây chỉ cần nhớ: **một packet có thể mang cả bánh lẫn cảm biến**; `MotionTelemetry` tận dụng packet driver nhận được, không mở thêm một cổng USB khác đến Motion.

```mermaid
flowchart TD
    A["MPU6050: thanh ghi qua I2C"] --> C["Motion: code.py"]
    B["HC-SR04: trigger và echo"] --> C
    C --> D["JSON: gyro, accel, gz, d và cờ hợp lệ"]
    D -->|USB| E["Pi: Motion2350System"]
    E --> F["MotionTelemetry.update"]
    F --> G["MotionTelemetry.publish"]
    G --> H["/imu/data_raw"]
    G --> I["/imu/data"]
    G --> J["/ultrasonic/range"]
    H --> K["Bài 18-19: xử lý yaw cho EKF"]
```

MPU6050 và HC-SR04 là **thiết bị vật lý**. `MotionTelemetry` là **lớp phần mềm**. Topic là **kênh trao đổi message trong ROS**, nhắc [bài 02](05_bai_02_node_topic_message.md). Đừng gọi cả ba loại này chung là node.

## 2. MPU6050 đo hai loại đại lượng khác nhau

**Gyroscope, gọi ngắn là gyro**, đo tốc độ quay quanh ba trục của cảm biến. Ví dụ `0.5 rad/s` nghĩa là mỗi giây hướng đang đổi khoảng `28.65°` nếu tốc độ đó được giữ nguyên. Nó chưa phải góc xe đã quay.

**Accelerometer**, hay cảm biến gia tốc, cung cấp ba thành phần gia tốc đo trên các trục cảm biến. Khi nằm yên trên bàn, độ lớn số đọc thường gần `9.81 m/s²`, không gần 0: số đo có thành phần liên quan đến trọng lực/phản lực đỡ. Bài 18 dùng hướng này để xác định phương thẳng đứng.

MPU6050 không trực tiếp đưa ra `x, y` trên bản đồ. Source cũng chưa dùng các số gia tốc ở đây để tích phân hai lần thành vị trí.

Trong firmware, I2C dùng SCL `GP27`, SDA `GP26`. **I2C** là đường giao tiếp cho vi điều khiển truy cập thiết bị qua địa chỉ. Ví dụ `0x68` là một địa chỉ MPU có thể dùng; `0x3B` là địa chỉ **thanh ghi bên trong MPU** nơi bắt đầu đọc dữ liệu. Hai địa chỉ làm hai nhiệm vụ khác nhau. Tiền tố `0x` biểu diễn số hệ 16.

`read_register(0x3B, 14)` xin 14 byte liên tiếp. `lock_i2c()` chờ lấy quyền sử dụng bus, `finally` trong hàm đọc/ghi bảo đảm nhả quyền sau lần truy cập. Giới hạn 10 ms trong `lock_i2c()` là giới hạn **chờ khóa bus**, không phải cam kết mọi thao tác truyền I2C đều hoàn tất trong 10 ms.

## 3. Hai byte biến thành số có dấu như thế nào?

Một **byte** chứa 8 bit. Hai byte ghép thành 16 bit, đủ biểu diễn số nguyên có dấu từ `−32768` đến `32767` theo cách mã hóa dùng tại đây.

Đây là hàm thực trong firmware:

```python
def signed_word(data, offset):
    value = (data[offset] << 8) | data[offset + 1]
    return value - 65536 if value >= 32768 else value
```

Đọc từng thao tác:

- `offset`: vị trí byte đầu của một cặp trong mảng dữ liệu.
- `<< 8`: đưa byte đầu lên phần 8 bit cao, tương đương nhân 256.
- `|`: ghép phần bit cao và thấp thành một số 16 bit.
- Nếu bit dấu bật, tức giá trị ghép chưa diễn giải dấu từ `32768` trở lên, trừ `65536` để nhận số âm.

Ví dụ hai byte `0xFF, 0x7D` ghép thành `65405`, rồi `65405 − 65536 = −131`. Nhờ bước này, một tốc độ quay âm không bị hiểu thành số dương rất lớn.

14 byte được tách như sau:

| Vị trí byte | Nội dung |
| --- | --- |
| 0–1, 2–3, 4–5 | Gia tốc X, Y, Z |
| 6–7 | Nhiệt độ; hàm này bỏ qua |
| 8–9, 10–11, 12–13 | Gyro X, Y, Z |

Cách sắp xếp thanh ghi và hệ số theo dải đo được đối chiếu trong [register map MPU-6000/6050 của InvenSense, bản lưu tại SparkFun](https://cdn.sparkfun.com/datasheets/Sensors/Accelerometers/RM-MPU-6000A.pdf). Các giá trị cụ thể dưới đây phải đọc cùng cấu hình dải đo của firmware.

## 4. `read_mpu6050_rads()` đổi ra đại lượng dùng được

Firmware cấu hình gia tốc ở dải `±2 g`, gyro ở dải `±250°/s`. Với cấu hình đó, các phép tính chính là:

```text
gia tốc theo g = signed_word / 16384
gyro theo độ/s = signed_word / 131 − offset lúc khởi động
gyro theo rad/s = math.radians(gyro theo độ/s)
gia tốc theo m/s² = gia tốc theo g × 9.80665
```

Ví dụ gia tốc Z có số nguyên `16384`: kết quả là `1 g`, sau đó packet chứa khoảng `9.80665 m/s²`. Nếu gyro có số nguyên `131`, offset trục đó là `0.2°/s`, kết quả là `0.8°/s ≈ 0.013963 rad/s`.

**Offset/bias** là độ lệch của số đọc khi giá trị thực mong đợi bằng 0. Đầu chương trình, firmware lấy trung bình 500 lần đọc gyro để làm offset ba trục. Xe cần đứng yên trong bước này; nếu đang quay, một phần chuyển động thật có thể bị học nhầm thành độ lệch. Đây là 500 lần đọc trong vòng lặp, không nên khẳng định 500 mẫu độc lập vì nhịp đọc và nhịp cập nhật cảm biến có thể khác nhau.

Hàm trả 7 số theo thứ tự:

```text
(ax_g, ay_g, az_g, yaw_rads, gx_rads, gy_rads, gz_rads)
```

Ba số đầu còn ở đơn vị `g`; bước tạo packet mới nhân `9.80665`. Ba số cuối là gyro ba trục, đã trừ offset và đổi sang rad/s.

`yaw_rads` là kênh yaw cũ, chọn theo `YAW_GYRO_AXIS`. Biến mang chữ `rads` nhưng trong ngữ cảnh này chứa **rad/s**. Firmware áp vùng chết `0.15°/s` lên kênh yaw đã chọn. Nó **không** áp vùng chết này lên cả vector gyro ba trục gửi trong `gyro`.

Điều đó giải thích vì sao dự án giữ cả hai:

- `gz`: kênh yaw đã chọn sẵn trong firmware, phục vụ `/imu/data`.
- `gyro`: đủ ba trục, phục vụ phép chiếu theo phương thẳng đứng ở bài 18–19.

Tên `/imu/data_raw` cũng cần hiểu theo source: dữ liệu vẫn theo trục cảm biến nhưng **đã đổi đơn vị và đã trừ offset khởi động**, không còn là các số đếm nguyên chưa xử lý.

## 5. HC-SR04: từ thời gian echo đến khoảng cách

HC-SR04 phát sóng siêu âm rồi nhận phản xạ từ vật. Chân **trigger** yêu cầu đo; **echo** mang một xung có độ dài liên quan đến thời gian sóng đi tới vật rồi quay về. Thời gian này có cả lượt đi và về, nên công thức vật lý có phép chia 2:

```text
d ≈ vận tốc âm thanh × thời gian / 2
```

Trong `read_hcsr04_fast()`, firmware dùng cách đổi gần đúng thông dụng và bù lắp đặt:

```python
dist_cm = pulse_us / 58.0 + HCSR04_OFFSET_CM
```

`pulse_us` là độ dài xung tính bằng microsecond; `1 µs = 0.000001 s`. Offset hiện tại là `1.5 cm`.

Ví dụ `pulse_us=5800`:

```text
d = 5800 / 58 + 1.5 = 101.5 cm
Pi đổi tiếp: 101.5 / 100 = 1.015 m
```

Hàm xóa xung cũ, cho bộ thu `PulseIn` chạy, phát trigger khoảng 20 µs, rồi đợi xung. Nếu chưa có xung sau 15 ms thì trả `None`, nghĩa là **không có số đo hợp lệ cho lần này**. Khối `finally` vẫn hạ trigger và dừng bộ thu trước khi rời hàm.

Firmware kiểm khoảng 2–400 cm, nhưng với thời gian chờ 15 ms, không thể coi toàn bộ 4 m là tầm hữu dụng đã được bảo đảm. Phía ROS dùng giới hạn bảo thủ 2.5 m. Tần suất gọi đo khoảng 100 ms/lần; phép đo siêu âm vẫn có thể chiếm một phần thời gian vòng lặp Motion trong lúc chờ echo.

## 6. Vì sao packet cần cả số đo lẫn cờ hợp lệ?

Ví dụ **phần cảm biến** của một packet, đã lược các trường bánh:

```json
{
  "sensor_version": 1,
  "gyro": [0.001, -0.002, 0.01],
  "accel": [0.0, 0.0, 9.80665],
  "gz": 0.01,
  "imu_ok": true,
  "d": 101.5,
  "d_ok": true,
  "d_age": 0.02,
  "d_seq": 42
}
```

`true/false` là kiểu **boolean**, đã gặp ở bài 03. Với IMU, không tìm được MPU hoặc đọc lỗi thì firmware có thể điền các số 0, nhưng `imu_ok=false`. Chỉ nhìn các số 0 sẽ không phân biệt được “đang đứng yên” với “không đọc được thiết bị”.

Với siêu âm:

| Trường | Ý nghĩa trong source |
| --- | --- |
| `d` | Khoảng cách hợp lệ được giữ gần nhất, cm |
| `d_ok` | Lần thử đo gần nhất có thành công không |
| `d_seq` | Số thứ tự lần thử đo, tăng cả khi thất bại |
| `d_age` | Thời gian từ lần thử đo gần nhất đến lúc tạo packet, giây |

Chi tiết dễ đọc nhầm: khi đo thất bại, code vẫn cập nhật mốc thời gian và sequence nhưng giữ `d` cũ. Vì vậy **`d_age` nhỏ không đủ chứng minh `d` vừa đo thành công**; bắt buộc xem `d_ok` cùng nó.

## 7. `MotionTelemetry.update()`: nhận được chưa có nghĩa là xuất ngay

**Telemetry** nghĩa là dữ liệu quan sát gửi về từ thiết bị. Hàm `update()` dựng một `Sample`, ghi thời điểm Pi nhận dữ liệu rồi kiểm tra:

- Phiên bản phần cảm biến phải là `sensor_version=1`.
- IMU cần `imu_ok=true`, hai mảng `gyro`/`accel` đúng 3 số hữu hạn, và `gz` là số hữu hạn.
- Siêu âm cần `d_ok=true`, tuổi từ 0 đến 0.3 s, khoảng cách từ 2 đến 250 cm và sequence đúng kiểu số nguyên không âm mà code chấp nhận.

**Số hữu hạn** là số bình thường có thể tính toán, không phải `NaN` hay vô cực. `vector3()` kiểm từng phần tử để tránh đưa dữ liệu lỗi vào phần ước lượng chuyển động.

Hai nhánh IMU và range có cờ hợp lệ riêng. Siêu âm lỗi không bắt buộc làm mất một mẫu gyro đang hợp lệ.

Sau đó, hàm thử lấy **mutex**, tức khóa bảo vệ vùng dữ liệu dùng chung với timer publish. `std::try_to_lock` nghĩa là thử lấy ngay: nếu đang bận thì có thể bỏ mẫu cảm biến này. Mục đích là tránh giữ đường đọc phản hồi bánh chờ lâu vì thao tác chia sẻ mẫu cảm biến.

Nhắc bài 14: đừng đánh đồng “truyền được JSON” với “mọi trường bên trong đủ điều kiện sử dụng”.

## 8. `publish()`: mỗi topic chứa gì?

Timer được đặt mỗi 20 ms, nhưng hàm chỉ xuất khi có mẫu packet mới và mẫu chưa quá tuổi cho phép. **Timer 50 Hz không tự biến IMU thành cảm biến phát 50 mẫu mới mỗi giây**; nhịp đầu vào vẫn quyết định số mẫu mới có thể xuất.

| Topic | Message | Frame | Nội dung chính |
| --- | --- | --- | --- |
| `/imu/data_raw` | `sensor_msgs/Imu` | `imu_sensor_frame` | Gyro XYZ, gia tốc XYZ theo trục cảm biến |
| `/imu/data` | `sensor_msgs/Imu` | `base_link` | Kênh yaw `gz` đã chọn trong firmware |
| `/ultrasonic/range` | `sensor_msgs/Range` | `ultrasonic_frame` | Một khoảng cách theo m, với giới hạn và góc nhìn danh định |

Hai tên đầu cùng dùng kiểu message `Imu`, nhưng không chứa thông tin có chất lượng/vai trò giống hệt nhau. Luồng EKF sẽ đi qua **`/imu/data_raw → imu_yaw_input → /imu/ekf`**; cấu hình EKF hiện tại không chọn `/imu/data`.

Đoạn tạo raw IMU:

```cpp
raw.orientation.w = 1.0;
raw.orientation_covariance[0] = -1.0;
raw.angular_velocity.x = sample.gyro[0];
raw.angular_velocity.y = sample.gyro[1];
raw.angular_velocity.z = sample.gyro[2];
```

`orientation.w=1` ở đây chỉ là giá trị điền cho trường quaternion. `orientation_covariance[0]=-1` báo rằng **không cung cấp ước lượng orientation**. Vì vậy không được kết luận IMU đã biết góc yaw bằng 0. Theo [định nghĩa message Imu](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/Imu.msg), covariance toàn 0 biểu thị chưa biết covariance; phần tử đầu bằng −1 báo không có ước lượng tương ứng. Bài 19 sẽ giải thích covariance.

## 9. Thời gian và chống xuất lặp

`sample.stamp_ns` là giờ ROS của **Pi khi tiếp nhận packet**, không phải timestamp do MPU đóng dấu ngay lúc đo. Đây là xấp xỉ thời điểm mẫu về Pi; USB và xử lý vẫn có độ trễ.

Với siêu âm, source lùi timestamp thêm `d_age` để phản ánh số đo đã cũ bao lâu trong packet:

```cpp
range.header.stamp = rclcpp::Time(
  sample.stamp_ns - static_cast<int64_t>(sample.range_age * 1e9));
```

`1e9` là một tỷ, dùng để đổi giây sang nanosecond. Cách này chưa phải đồng bộ đồng hồ chính xác giữa Pi và Motion.

Một phép đo siêu âm có thể xuất hiện trong nhiều packet liên tiếp vì đọc IMU nhanh hơn đo range. `published_range_sequence_` bảo đảm cùng một `d_seq` không bị xuất lặp như nhiều phép đo độc lập.

Ví dụ lần 42 thành công đo 101.5 cm → xuất `1.015 m` một lần. Lần 43 thất bại, `d` vẫn 101.5 nhưng `d_ok=false` → không xuất lại thành một số đo mới. Lần 44 thành công → có sequence mới, được xét xuất tiếp.

## 10. Ba điều cần giữ trước khi sang bài 18

1. Motion biến byte/xung thành số có đơn vị; Pi kiểm và đóng gói thành message ROS.
2. Giá trị số, cờ hợp lệ, tuổi và sequence phải được đọc cùng nhau.
3. `/imu/data_raw` mới là đầu vào ba trục cho bước học phương thẳng đứng; nó chưa phải orientation hoàn chỉnh của xe.

## 11. Tự kiểm tra

1. `0xFF, 0x7D` đi qua `signed_word()` thành bao nhiêu? Vì sao phải trừ 65536?
2. `gyro.z=0.5` trong packet là góc hay tốc độ quay? Đơn vị gì?
3. `d=101.5`, `d_ok=false`, `d_age=0.01` có được coi là số đo mới hợp lệ không?
4. Timer publish 20 ms có bảo đảm 50 mẫu IMU mới mỗi giây không?
5. Vì sao `orientation.w=1` không đủ chứng minh xe đang quay về hướng 0°?

<details>
<summary>Đối chiếu</summary>

1. `−131`; phép trừ diễn giải mẫu bit 16 bit thành số có dấu.
2. Tốc độ quay quanh trục Z cảm biến, `rad/s`.
3. Không; lần thử gần nhất thất bại, `d` có thể là giá trị cũ được giữ lại.
4. Không; còn phụ thuộc mẫu mới từ Motion và điều kiện kiểm dữ liệu.
5. Source đánh dấu không có ước lượng orientation bằng covariance phần tử đầu bằng −1.

</details>

[Tiếp bài 18 — Vì sao phải đứng yên lấy mốc IMU?](21_bai_18_lay_moc_imu.md)
