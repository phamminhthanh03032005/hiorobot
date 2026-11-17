# Bài 14 — Từ JSON phản hồi của Motion đến state bánh và topic cảm biến

[← Bài 13](16_bai_13_pi_va_bu_truoc.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 15 →](18_bai_15_he_toa_do_va_tf.md)

**Câu hỏi:** Motion đã tính được góc/vận tốc bánh. Dữ liệu về Pi thế nào, và vì sao bánh đi vào state interfaces còn IMU/siêu âm lại đi ra topic?

Các file: [code.py](../firmware/motion2350/code.py), lớp `TelemetryWriter` trong [motor_guard.py](../firmware/motion2350/motor_guard.py), [motion2350_system.cpp](../src/motion2350_system.cpp), [motion_telemetry.cpp](../src/motion_telemetry.cpp). Tình trạng lỗi cú pháp bản workspace của `motor_guard.py` và nguồn tham chiếu đúng đã giải thích ở bài 10; ở đây đọc thuật toán writer, không xác nhận toàn bộ firmware hiện tại đã chạy.

## 1. Gói phản hồi không chỉ là một câu “OK”

```text
Motion
  encoder → p/v ──────┐
  IMU, siêu âm ───────┼→ packet → JSON → USB
  trạng thái guard ───┘                    │
                                          ▼
Pi: receive() kiểm tra và phân nhánh
       ├─ p/v → state interfaces cho controller
       └─ cảm biến → MotionTelemetry → topic ROS
```

`packet` là dictionary Python. `json.dumps()` chuyển thành chuỗi; `.encode('utf-8')` chuyển chuỗi thành byte để ghi USB, như chiều chuyển đối tượng → JSON ở bài 03.

## 2. Các trường và đơn vị cần nhận diện

| Nhóm | Trường | Ý nghĩa |
| --- | --- | --- |
| Bánh | `p` | Bốn góc tích lũy, rad |
| Bánh | `v` | Bốn vận tốc đo, rad/s |
| IMU | `gyro`, `accel`, `gz` | Gyro XYZ rad/s, gia tốc XYZ m/s², tốc độ yaw tương thích rad/s |
| Siêu âm | `d` | Giá trị khoảng cách đang giữ, cm |
| Hợp lệ | `imu_ok`, `d_ok`, `d_seq`, `d_age` | Cờ IMU, kết quả đo khoảng cách, số thứ tự và tuổi lần đo |
| Hợp đồng | `sensor_version`, `safety_version` | Phiên bản dữ liệu cảm biến và an toàn |
| Trạng thái | `cmd_armed`, `cmd_fault`, `wheel_speed_limit`, `hw_watchdog` | Trạng thái/khả năng firmware báo về |

`v` ở đây là mảng vận tốc **bánh**, khác `v` m/s của thân xe trong công thức bài 08. Bốn phần tử luôn theo LF, RF, LB, RB.

Trong code có làm tròn, ví dụ:

```python
"p": [round(x, 4) for x in pos_rad],
"v": [round(x, 4) for x in vel_rads],
```

Đây là hai trường trích từ dictionary, không phải chương trình Python độc lập. Làm tròn giảm độ dài biểu diễn; không chứng minh số đo thật có độ chính xác tương ứng bốn chữ số thập phân.

Ví dụ rút gọn chỉ nhóm bánh/an toàn, chưa phải toàn bộ packet cảm biến:

```json
{
  "safety_version": 2,
  "hw_watchdog": true,
  "cmd_armed": true,
  "wheel_speed_limit": 12.0,
  "p": [0.1012, 0.1012, 0.1012, 0.1012],
  "v": [3.0679, 3.0679, 3.0679, 3.0679]
}
```

Các số bánh là ví dụ +40 count trong 33 ms ở bài 12, lấy mốc bộ đếm zero cho góc minh họa.

## 3. Tạo một dòng JSON rồi đưa vào writer

```python
writer.queue((json.dumps(packet) + "\n").encode("utf-8"), time.monotonic())
```

Một dòng JSON, một ký tự xuống dòng kết thúc, rồi byte UTF-8. Gói cảm biến không được phát bằng `print()` tùy ý trong vòng motor mà được chuyển cho writer.

Phần `queue()`:

```python
if not self.pending:
    self.pending = payload
    self.started = now
```

Chỉ khi không có gói đang chờ mới nhận gói mới. Nếu gói cũ chưa xong, gói vừa tạo không được xếp thêm. Nhờ vậy không hình thành hàng đợi tăng vô hạn.

Điều này **không có nghĩa gói chờ luôn được thay bằng mẫu mới nhất**. Source giữ gói đã nhận đến khi gửi xong hoặc quá hạn. Giới hạn số gói và ưu tiên mẫu mới là hai chính sách khác nhau.

## 4. `service()` gửi tiếp phần chưa ghi

Ở đầu những lượt vòng lặp, code gọi writer; bên trong:

```python
written = serial.write(self.pending) or 0
self.pending = self.pending[written:]
return True
```

Ví dụ một gói có 200 byte, hệ thống nhận ghi được 80 byte thì slice `[80:]` giữ 120 byte còn lại để lượt sau gửi tiếp. Nếu ghi zero byte/không có số đếm thì giữ nguyên phần chờ.

Đây khác `send()` CMD bên C++ ở bài 09: writer này có cơ chế giữ phần chưa gửi, còn CMD thiếu trong một lần ghi thì báo lỗi.

`write_timeout=0` được cấu hình cho console để không chờ host đọc. Nếu vượt tuổi gói 0,2 giây:

```python
self.pending = b'\n'
self.started = now
return False
```

Writer bỏ phần JSON đang dở, chuẩn bị xuống dòng để hỗ trợ bên nhận lấy lại ranh giới dòng, rồi báo lỗi. `code.py` nhận False và gọi `guard.trip('usb_tx_timeout')`.

`True` chỉ nghĩa là chưa phát hiện timeout ở lần gọi, không phải toàn bộ gói đã tới Pi. Khi gói xong thì `pending` mới rỗng.

## 5. `receive()` C++ ghép byte thành dòng

```cpp
buffer_.append(chunk, static_cast<size_t>(size));
while ((end = buffer_.find('\n')) != std::string::npos) {
    const auto line = buffer_.substr(0, end);
    buffer_.erase(0, end + 1);
```

Đây là phần đầu vòng tách dòng, phần thân còn tiếp trong source. `append` nối byte; `find` tìm xuống dòng; `substr` lấy dòng; `erase` bỏ dòng đã lấy và dấu kết thúc.

Nếu chưa có xuống dòng, dữ liệu còn trong buffer cho lần đọc tiếp. Nếu có nhiều dòng thì vòng xử lý lần lượt. Source cũng giới hạn kích thước buffer 16.384 byte và tối đa 16 lượt đọc chunk trong một lần `receive()`.

Nhắc bài 10: đây là cùng vấn đề ghép dòng, nhưng chiều đi lên nhận JSON, không phân tích `CMD`.

## 6. Phân tích JSON và kiểm dữ liệu trước khi ghi state

```cpp
const auto packet = nlohmann::json::parse(line, nullptr, false);
if (packet.is_discarded() || !packet.is_object()) {continue;}
```

Source dùng thư viện `nlohmann::json`; không tự viết parser JSON. Cấu hình parse ở đây cho phép phát hiện lỗi để bỏ dòng không phải object JSON. Ví dụ dòng log/REPL thường bị bỏ qua ở bước này.

Sau đó có hai cách xử lý khác nhau:

- Metadata an toàn không phù hợp: báo lỗi, không coi firmware đó tương thích.
- Mảng `p/v` không đúng bốn số hữu hạn: bỏ mẫu, chờ phản hồi đủ thay vì cập nhật một nửa trạng thái.

Nếu driver active mà firmware báo `cmd_armed=false`, nó cũng báo lỗi. Vì vậy MotorGuard có thể được mở lại bằng zero ở tầng Motion, nhưng phiên controller phía Pi không mặc định tự tiếp tục chuyển động cũ sau khi USB trở lại.

Chỉ sau khi cả `p` và `v` đủ hợp lệ:

```cpp
position_ = p;
velocity_ = v;
last_feedback_ = Clock::now();
++sequence_;
if (telemetry_) {telemetry_->update(packet);}
```

`sequence_` là số cập nhật hợp lệ mà driver đếm tại Pi, khác `d_seq` của phép đo siêu âm. `Clock::now()` đánh dấu lúc xử lý phản hồi tại Pi; packet này không mang đồng hồ encoder độc lập đã đồng bộ tới từng cạnh.

## 7. `read()` kiểm tuổi rồi `update_states()` cung cấp state

Trong `read()`:

1. Kiểm cổng đã mở.
2. Gọi `receive()`.
3. Nếu chưa có phản hồi hoặc quá 0,5 giây không được cập nhật thì báo lỗi/cố gửi zero.
4. Nếu đủ mới, gọi `update_states()`.

Phần cập nhật:

```cpp
set_state(joints_[i] + "/position", position_[i] - origin_[i]);
set_state(joints_[i] + "/velocity", velocity_[i]);
```

Ví dụ lúc activate một bánh có `p=100 rad`, `origin_=100`. Sau đó nhận `p=100.2`, state position là `0.2 rad`; state velocity lấy số vận tốc đo, không trừ origin.

State này được `diff_cont` đọc để tính odometry và `joint_broad` đọc để xuất `/joint_states`. Không có topic JSON riêng bắt buộc đứng giữa `update_states()` và controller.

## 8. Cảm biến đi sang MotionTelemetry

`telemetry_->update(packet)` kiểm phiên bản/cờ hợp lệ và lưu một mẫu cảm biến. Timer khoảng 20 ms gọi `publish()` để tạo message ROS.

Để không bắt đường đọc motor chờ khóa dữ liệu, helper dùng `try_to_lock`: nếu dữ liệu đang bận thì bỏ một lượt lưu/đọc đó. Điều này có thể bỏ mẫu, không phải cơ chế bảo đảm xuất đủ mọi packet.

| Dữ liệu sau kiểm tra | Đầu ra |
| --- | --- |
| Gyro/gia tốc XYZ | `/imu/data_raw` |
| Tốc độ yaw tương thích | `/imu/data` |
| Siêu âm hợp lệ, mới theo số thứ tự | `/ultrasonic/range` |

Timer 20 ms không làm IMU có 50 mẫu mới/giây khi firmware chỉ cấp khoảng 30; helper tránh xuất lại cùng sequence và bỏ mẫu quá cũ. Chi tiết xử lý IMU/siêu âm sẽ đọc ở bài 17.

## 9. Sơ đồ nối đủ chiều phản hồi

```mermaid
flowchart TD
    E["Motion: encoder → p/v"] --> P["code.py tạo packet"]
    P --> W["TelemetryWriter<br/>giữ phần chưa gửi"]
    W -->|"USB: JSON + xuống dòng"| R["Driver.receive()<br/>ghép, kiểm, lưu"]
    R --> S["read → update_states<br/>state position/velocity"]
    S --> C["diff_cont<br/>tính odometry"]
    S --> J["joint_broad<br/>/joint_states"]
    R --> T["MotionTelemetry.update"]
    T --> U["Timer publish<br/>topic cảm biến"]
```

Điều quan trọng ở bài này là sự phân nhánh: cùng một đường USB, nhưng **bánh phục vụ giao diện phần cứng**, còn **cảm biến được chuẩn bị thành topic**.

## 10. Tự kiểm tra

1. `queue()` có giữ mọi packet đang sinh ra khi USB chậm không?
2. `service()` trả True có nghĩa cả JSON đã gửi hết không?
3. Một `p` thiếu bánh nhưng `v` đủ có được cập nhật riêng `v` trong driver không?
4. Tại sao state position trừ origin còn state velocity không trừ?

<details>
<summary>Đối chiếu</summary>

1. Không; tối đa một gói chờ, gói mới bị bỏ qua khi đang có pending.
2. Không; còn phải xem phần pending có rỗng hay không.
3. Không; source chỉ cập nhật hai mảng sau khi cả bộ đủ hợp lệ.
4. Origin là mốc góc tích lũy. Vận tốc là thay đổi theo thời gian, không mang độ lệch góc cố định đó.

</details>

[Tiếp bài 15: Góc bánh, vị trí thân xe và các hệ tọa độ →](18_bai_15_he_toa_do_va_tf.md)
