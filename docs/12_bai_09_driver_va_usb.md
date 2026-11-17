# Bài 09 — Driver đưa bốn vận tốc bánh xuống Motion qua USB

[← Bài 08](11_bai_08_van_toc_than_xe_va_banh.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 10 →](13_bai_10_motor_guard.md)

**Câu hỏi:** Controller đã tính ra bốn vận tốc bánh. Thành phần nào chuyển chúng thành dữ liệu USB, và vì sao phải khởi tạo/configure/activate trước khi gửi lệnh chạy?

Bài này đọc [motion2350_system.cpp](../src/motion2350_system.cpp), [header tương ứng](../include/hiorobot/motion2350_system.hpp), [motion_control.xacro](../description/motion_control.xacro) và [plugin XML](../motion2350_plugin.xml). Các đoạn mã có thể bỏ comment hoặc xuống dòng lại để đọc; nhiệm vụ và điều kiện được đối chiếu source.

## 1. Nối với bài 08: ranh giới giữa ROS và Motion

```text
/cmd_vel: vận tốc thân xe, m/s và rad/s
            ↓ diff_cont
Command interfaces: bốn vận tốc bánh, rad/s
            ↓ Motion2350System::write()
Dòng CMD qua USB
            ↓
Motion: kiểm lệnh → điều khiển tốc độ → PWM
```

Driver là lớp nối giao diện phần cứng của ROS với giao thức thiết bị. Trong xe này, `Motion2350System` là plugin được manager nạp; nó không tự có vòng `while True` giống firmware.

**Plugin** đã gặp ở bài 04: một lớp trong thư viện có thể được framework nạp theo tên. XML nối tên `hiorobot/Motion2350System` với lớp `hiorobot::Motion2350System` và thư viện `hiorobot_motion2350`.

Ký hiệu `::` trong C++ chỉ phạm vi. `Motion2350System::send()` nghĩa là hàm `send` thuộc lớp đó. Còn `::write(...)` trong thân hàm là lời gọi ghi của hệ điều hành, khác với hàm thành viên `Motion2350System::write()`.

## 2. `write()` lấy lệnh và quyết định gửi gì

```cpp
std::array<double, 4> commands{};
double largest = 0;
```

`std::array<double, 4>` là mảng cố định bốn số thực. Dấu `{}` khởi tạo các phần tử bằng zero. Vì vậy nếu `active_` chưa bật, nhánh lấy lệnh chạy bị bỏ qua và mảng vẫn là bốn số zero.

Khi đang active, driver kiểm phản hồi còn mới rồi lấy từng mục tiêu:

```cpp
commands[i] = get_command(joints_[i] + "/velocity");
if (!std::isfinite(commands[i])) {return fail("Non-finite wheel command");}
largest = std::max(largest, std::abs(commands[i]));
```

Nhắc bài 08: đây là **command velocity**, không phải vận tốc đo. Thứ tự mảng `joints_` là LF, RF, LB, RB. Số hữu hạn không bao gồm `NaN` hoặc vô cực.

Nếu lớn nhất vượt trần bánh, cả bốn số được giảm cùng tỷ lệ như ví dụ cuối bài 08. Cuối cùng:

```cpp
return send(commands) ? return_type::OK : fail("Serial write: " + error_);
```

Cú pháp `điều_kiện ? a : b` đã gặp trong C#: gửi thành công thì trả OK; thất bại thì gọi đường báo lỗi.

## 3. `send()` tạo dòng CMD thế nào?

```cpp
std::ostringstream message;
message.imbue(std::locale::classic());
message << std::fixed << std::setprecision(3) << "CMD";
for (double value : commands) {message << ',' << value;}
message << '\n';
const auto line = message.str();
```

`ostringstream` là nơi ghép chuỗi trong bộ nhớ. Toán tử `<<` ở đây chèn nội dung vào chuỗi, không phải dịch bit như một số đoạn firmware khác.

- `fixed` và `setprecision(3)`: ghi ba chữ số sau dấu thập phân.
- `locale::classic()`: giữ dấu chấm thập phân, tránh xung đột dấu phẩy đang dùng phân cách trường.
- Vòng `for`: thêm bốn vận tốc theo thứ tự mảng.
- `\n`: thêm ký tự xuống dòng kết thúc lệnh.

Với yêu cầu tiến 0,10 m/s ở bài 08, dòng gửi là:

```text
CMD,3.077,3.077,3.077,3.077\n
```

Trong khối minh họa, `\n` biểu diễn **một byte xuống dòng**, không phải gửi hai ký tự dấu gạch chéo và chữ n. Bốn số vẫn có đơn vị rad/s của bánh, chưa phải RPM hoặc phần trăm PWM.

**Byte** là đơn vị dữ liệu 8 bit. Các chữ số/dấu phẩy trong dòng này được truyền thành các byte văn bản; không gửi trực tiếp dạng nhị phân của bốn biến `double` trong RAM.

## 4. Ghi USB khác gửi WebSocket ở bài 06

```cpp
if (::write(fd_, line.data(), line.size()) != static_cast<ssize_t>(line.size())) {
    error_ = "Incomplete or failed command write";
    return false;
}
```

`fd_` là file descriptor: số đại diện cho cổng đã mở trên Linux. `line.data()` trỏ tới các byte; `line.size()` là số byte muốn ghi. `ssize_t` là kiểu trả về có thể chứa số âm khi lỗi.

Source yêu cầu ghi đủ cả dòng trong lần gọi này. Nếu thiếu, nó báo thất bại; không có vòng tự gửi tiếp phần thiếu của CMD tại đây.

Việc hệ điều hành nhận đủ byte không phải xác nhận motor đã đạt tốc độ. Tình trạng thiết bị được theo dõi qua luồng JSON phản hồi, học ở bài 14.

```text
Windows ↔ Pi: WebSocket + giao thức rosbridge
Pi ↔ Motion: USB CDC serial + dòng CMD/JSON
```

Hai đường có giao thức, bộ đệm và kiểu kết thúc bản tin khác nhau. Chưa được đồng nhất một lần ghi với một lần đọc: Motion có thể nhận một dòng qua nhiều chunk hoặc nhiều dòng trong một chunk.

## 5. Lifecycle: vì sao có nhiều hàm bắt đầu bằng `on_`?

**Lifecycle** là cách framework tổ chức các giai đoạn chuẩn bị, hoạt động và thu dọn thành phần. Đây là lifecycle phần cứng, khác cờ `armed` trong bộ kiểm lệnh. Xem [tài liệu hardware components của ros2_control](https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/hardware_components_userdoc.html).

| Hàm trong driver | Nhiệm vụ cụ thể của dự án |
| --- | --- |
| `on_init()` | Kiểm cấu hình joint/interface, đọc cổng và giới hạn |
| `on_configure()` | Mở cổng, đặt serial/DTR, gửi zero và chờ phản hồi phù hợp |
| `on_activate()` | Kiểm phản hồi/armed, lấy mốc góc, khởi tạo command/state |
| `read()` / `write()` | Giao tiếp trong các chu kỳ do manager tổ chức |
| `on_deactivate()` | Hạ active và cố gửi zero |
| Cleanup/shutdown/error | Gọi đường thu dọn, đóng cổng |

Không cần thuộc toàn bộ kiểu đối số C++ ở lượt đầu. Cần hiểu điều kiện để được chuyển từ “đã nạp lớp” sang “có thể dùng phần cứng”.

## 6. `on_init()`: kiểm đúng hợp đồng trước khi mở cổng

Driver yêu cầu đúng bốn joint có tên đã định, mỗi bánh có một command `velocity` và hai state `position`, `velocity`.

Ví dụ phần đọc tham số:

```cpp
device_ = info.hardware_parameters.at("serial_port");
feedback_timeout_ = positive("feedback_timeout", 0.5);
startup_timeout_ = positive("startup_timeout", 8.0);
wheel_speed_limit_ = positive("wheel_speed_limit", 3.0);
```

`positive` là hàm lambda cục bộ: lấy chuỗi tham số, đổi sang số, kiểm hữu hạn và lớn hơn zero; không có thì dùng fallback. Cấu hình xe thật trong Xacro cung cấp trần bánh **12 rad/s**, nên không nhầm fallback 3.0 là mức đang dùng.

`on_init()` còn tạo helper `MotionTelemetry` để sau này xuất cảm biến; nó chưa mở thêm một cổng serial thứ hai.

## 7. `on_configure()`: mở cổng và bắt tay với firmware

```cpp
fd_ = ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
```

Đọc/ghi cổng ở chế độ không chặn; các thao tác cấu hình tiếp theo đặt dạng raw, tốc độ khai báo 115200, bỏ flow control phần cứng, không đợi đủ byte bằng VMIN/VTIME.

Driver còn dùng `flock`/`TIOCEXCL` để giành quyền dùng cổng. Mở terminal serial khác cùng lúc có thể làm configure thất bại; một cổng không phải đường để hai chương trình tùy ý chia nhau dòng dữ liệu.

Nó bật **DTR**, tín hiệu báo phía host sẵn sàng. Với CircuitPython, `console.connected` dựa vào DTR của host; vì vậy chỉ cắm dây chưa chắc đã có cùng trạng thái connected mà guard cần. Xem [USB CDC của CircuitPython](https://docs.circuitpython.org/en/latest/shared-bindings/usb_cdc/index.html#usb_cdc.Serial.connected).

Trong khoảng chờ khởi động tối đa 8 giây, driver:

1. Gửi bốn số zero khoảng mỗi 100 ms.
2. Gọi `receive()` để đọc phản hồi.
3. Mỗi lần quan sát có cập nhật phản hồi mới, kiểm cả bốn độ lớn vận tốc dưới 0,15 rad/s.
4. Cần ba lượt cập nhật liên tiếp thỏa điều kiện trước khi báo thành công.

Lệnh zero giúp MotorGuard trên Motion mở trạng thái nhận lệnh; chi tiết ở bài 10. Gửi zero không “boot lại” vi điều khiển: `code.py` phải đang chạy để phân tích nó.

Driver kiểm `safety_version=2`, `hw_watchdog`, kiểu cờ `cmd_armed` và giới hạn firmware qua `receive()`. Đây là hợp đồng phiên bản mà driver hiện yêu cầu, không phải khẳng định số 2 luôn là phiên bản mới nhất của mọi firmware. Metadata cũng không thay phép kiểm điện/PWM trên xe.

## 8. `on_activate()` và `origin_`

Hàm từ chối kích hoạt nếu chưa có phản hồi mới, chưa có packet hợp lệ hoặc firmware chưa armed. Khi đủ điều kiện:

```cpp
origin_ = position_;
for (const auto & name : joints_) {set_command(name + "/velocity", 0.0);}
update_states();
active_ = true;
```

`origin_` giữ góc bánh hiện tại làm mốc đầu phiên. Bánh từng quay trước khi ROS khởi động không phải làm robot vừa vào phiên đã có góc tích lũy rất lớn trong state. Đây là trừ mốc phần mềm, không reset bộ đếm encoder vật lý; bài 14–15 sẽ nối rõ hai mốc.

## 9. Khi không gửi được hoặc cần dừng

`fail(reason)` hạ active, cố gửi zero và trả ERROR. `stop()` cố gửi ba lần chuỗi:

```text
\nCMD,0.000,0.000,0.000,0.000\n
```

Xuống dòng đầu giúp kết thúc dữ liệu lệnh có thể còn dở trước khi gửi dòng zero hoàn chỉnh. Dữ liệu dở có thể bị guard coi là lỗi; dòng zero sau đó là một lệnh riêng.

`stop()` là cố gắng truyền lệnh, không phải bảo đảm dây USB hỏng vẫn gửi được. Khi không còn lệnh tới Motion, timeout của guard là lớp khác; khi vòng firmware kẹt, watchdog là lớp tiếp theo.

## 10. Tự kiểm tra

1. Dòng `CMD,3.077,...` chứa PWM hay vận tốc bánh? Đơn vị gì?
2. `::write()` và `Motion2350System::write()` có cùng chức năng không?
3. `on_init()` thành công đã chứng minh USB mở và motor sẵn sàng chưa?
4. Vì sao `origin_ = position_` không đồng nghĩa encoder bị xóa?

<details>
<summary>Đối chiếu</summary>

1. Vận tốc mục tiêu của bốn bánh, rad/s.
2. Một cái là ghi byte của hệ điều hành; một cái là callback driver lấy/kiểm lệnh rồi yêu cầu gửi.
3. Chưa; configure và activate còn phải kiểm cổng, phản hồi và trạng thái.
4. Chỉ sao chép số đo làm mốc để trừ khi cung cấp state; không ghi zero xuống bộ đếm.

</details>

[Tiếp bài 10: Motion ghép và chấp nhận dòng CMD thế nào? →](13_bai_10_motor_guard.md)
