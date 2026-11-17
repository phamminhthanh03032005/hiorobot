# Bài 10 — Motion ghép CMD và quyết định nhận lệnh bằng MotorGuard

[← Bài 09](12_bai_09_driver_va_usb.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 11 →](14_bai_11_pwm_va_chieu_motor.md)

**Câu hỏi:** USB mang các byte đến không đều; làm sao nhận đủ một lệnh, kiểm đúng bốn vận tốc và không tự chạy lại chỉ vì gói cũ xuất hiện sau lỗi?

**Lưu ý đối chiếu source:** trong workspace lúc soạn bài, `motor_guard.py` vẫn có lỗi thụt dòng ở `receive()`, đã ghi trong lộ trình. Riêng thân hàm `receive()` dưới đây được đối chiếu [bản đã commit 92cd609 trên GitHub](https://github.com/phamminhthanh03032005/hiorobot/blob/92cd609598d2e1a4aa2cdd4d0d0483af49cb1b20/firmware/motion2350/motor_guard.py). Bài học không sửa file chương trình và không xác nhận bản đang nằm trên Motion. Cần phân biệt mã đang học với trạng thái chạy được của bản workspace.

## 1. MotorGuard thuộc chương trình nào?

Trong [code.py](../firmware/motion2350/code.py):

```python
from motor_guard import MotorGuard, TelemetryWriter
guard = MotorGuard(timeout=0.35, limit=12.0)
```

`motor_guard.py` cung cấp các lớp, còn `code.py` tạo đối tượng và gọi hàm. Chúng chạy cùng chương trình CircuitPython trên Motion, không trao đổi bằng ROS topic.

Nhắc bài 07: `DriveLease` kiểm lệnh mạng trên Pi. **MotorGuard kiểm lệnh bánh ở tầng USB trên Motion**, có trạng thái và đồng hồ riêng. Mã lease C# không được gửi xuống trong CMD.

## 2. Các biến mô tả trạng thái

| Biến | Vai trò |
| --- | --- |
| `timeout` | Quá lâu không có lệnh được chấp nhận: 0,35 giây |
| `limit` | Trần độ lớn vận tốc từng bánh: 12 rad/s ở lần tạo thực tế |
| `armed` | Đã mở trạng thái nhận lệnh chạy hay chưa |
| `target` | Mảng mục tiêu LF, RF, LB, RB |
| `last` | Thời điểm cập nhật mục tiêu hợp lệ gần nhất |
| `reason` | Lý do khóa, ban đầu `'boot'` |
| `line` | Vùng byte đang ghép thành dòng |

`[0.0] * 4` tạo bốn phần tử zero. `bytearray()` tạo vùng chứa byte có thể nối thêm. `self` chỉ đối tượng đang giữ các biến đó, như đã học ở bài 02.

Constructor mặc định `limit=6.0`, nhưng `code.py` truyền `12.0`; đọc thông số đang dùng phải xem cả nơi tạo đối tượng.

## 3. `code.py` lấy một chunk rồi giao cho guard

```python
chunk = console.read(min(console.in_waiting, 256)) if console.in_waiting else None
if chunk:
    guard.receive(chunk, time.monotonic())
```

`in_waiting` là số byte đang chờ đọc. `min(...,256)` giới hạn việc nhận mỗi lượt để luồng byte lớn không chiếm hết vòng lặp. `None` nghĩa là không có chunk mới ở nhánh đó.

`console.timeout=0` đã được đặt trước: chương trình không dùng một lần đọc chặn để đợi đủ một lệnh. Nó ghép những gì đã có rồi quay lại các công việc khác.

Ví dụ dữ liệu có thể đến như sau:

```text
Chunk 1: CMD,3.077,3.
Chunk 2: 077,3.077,3.077\n
```

Hoặc một chunk chứa cả zero và lệnh chạy kế tiếp. Vì vậy ranh giới chunk không phải ranh giới CMD.

## 4. `receive()` chỉ lo ghép byte thành dòng

Thân hàm tham chiếu từ bản Git đã nêu ở đầu bài:

```python
def receive(self, chunk, now):
    for byte in chunk:
        if byte == 10:
            if self.line:
                try: self.accept(self.line.decode('ascii'), now)
                except UnicodeError: self.trip('invalid_command')
            self.line = bytearray()
        elif len(self.line) < 96:
            self.line.append(byte)
        else:
            self.line = bytearray()
            self.trip('rx_overflow')
```

Mỗi phần tử khi duyệt một chuỗi byte là một số nguyên. `10` là mã byte xuống dòng, còn các chữ số như ký tự `3` có mã byte riêng; không được nhầm giá trị chữ số với mã byte.

- Chưa gặp xuống dòng: nối byte vào `line`.
- Gặp xuống dòng và dòng có nội dung: giải mã ASCII thành chuỗi, gọi `accept()`.
- Sau đó xóa vùng ghép để nhận dòng tiếp.
- Vượt giới hạn 96 byte trước khi kết thúc: xóa vùng ghép và trip.

`if self.line` bỏ qua dòng rỗng. Nó hữu ích vì `stop()` phía driver có thể gửi xuống dòng trước một lệnh zero.

Nhánh overflow hiện xóa buffer rồi tiếp tục duyệt các byte còn lại trong chunk; không phải một thuật toán loại bỏ mọi byte đến xuống dòng kế tiếp. Cần đọc đúng hành vi này khi giải thích, thay vì chỉ nói chung “lọc hết gói dài”.

## 5. `accept()` kiểm nội dung cả dòng

```python
parts = line.strip().split(',')
if len(parts) != 5 or parts[0] != 'CMD': raise ValueError()
values = [float(value) for value in parts[1:]]
if not all(math.isfinite(v) and abs(v) <= self.limit for v in values):
    raise ValueError()
```

`strip()` bỏ khoảng trắng hai đầu. `split(',')` tạo danh sách trường. `parts[1:]` lấy phần từ chỉ số 1 tới hết, bỏ chữ CMD.

Cú pháp `[float(value) for value in ...]` là tạo danh sách mới bằng cách đổi từng phần tử sang số thực. `all(...)` chỉ đúng khi mọi giá trị đều thỏa điều kiện.

Ví dụ:

| Dòng nhận | Kết quả kiểm nội dung |
| --- | --- |
| `CMD,3.077,3.077,3.077,3.077` | Đúng cấu trúc, số hữu hạn trong giới hạn |
| `CMD,3,3,3` | Thiếu bánh |
| `CMD,3,nan,3,3` | Có số không hữu hạn |
| `CMD,13,0,0,0` | Có bánh vượt trần 12 |
| `ABC,1,1,1,1` | Sai tiền tố |

Guard từ chối cả dòng khi một trường sai, không giữ riêng ba bánh còn lại. Khác driver giảm cùng tỷ lệ ở bài 08, MotorGuard **không cắt giá trị vượt giới hạn xuống 12**, mà trip.

`raise ValueError()` chuyển sang nhánh `except`, gọi `trip('invalid_command')` và kết thúc lượt nhận dòng đó.

## 6. Hợp lệ về số chưa đủ: còn kiểm armed

```python
zero = all(v == 0 for v in values)
if zero:
    self.armed = True
    self.reason = ''
if self.armed:
    self.target = values
    self.last = now
```

Sau boot/lỗi, cần một dòng **cả bốn số bằng zero** để armed lại. Một dòng nonzero đúng cấu trúc vẫn bị bỏ qua nếu chưa armed; nó không cập nhật `last`.

```text
Khởi động: armed=False, target=zero
CMD,3,3,3,3 → chưa nhận mục tiêu chạy
CMD,0,0,0,0 → armed=True, mục tiêu vẫn zero
CMD,3,3,3,3 → target=[3,3,3,3], cập nhật thời điểm
```

Đây là lý do `on_configure()` của driver chủ động gửi zero ở bài 09. Ở tầng này zero không có lease/client/held như trên Pi: đó là một hợp đồng khác, chỉ gồm bốn vận tốc bánh.

## 7. `trip()` và `check()` xử lý lỗi thế nào?

```python
def trip(self, reason):
    self.armed = False
    self.target = [0.0] * 4
    self.reason = reason
```

Hàm thay trạng thái phần mềm. Nó không tự gọi `set_motor_pwm()`.

`check()` được vòng firmware gọi để phát hiện:

```python
if not connected:
    self.line = bytearray()
    self.trip('usb_disconnected')
elif self.armed and now - self.last > self.timeout:
    self.trip('command_timeout')
return self.target
```

Mất kết nối thì xóa cả dòng đang ghép. Có USB nhưng không nhận lệnh hợp lệ đủ lâu cũng trip. Việc cáp còn cắm không chứng minh phần mềm phía Pi đang gửi CMD.

Ví dụ thời gian trên Motion: zero lúc 1,00 s, lệnh chạy lúc 1,10 s. Đến 1,46 s không có lệnh hợp lệ mới, tuổi lệnh 0,36 s vượt 0,35 s nên mục tiêu về zero. Dòng nonzero tới ngay sau đó không tự mở lại; cần zero.

Mốc dừng vật lý còn phụ thuộc lần `check()` được chạy, việc xuất PWM và quán tính, không chỉ phép trừ thời gian.

## 8. Ai thực sự đưa PWM về zero?

Trong `code.py`, sau kiểm tra:

```python
target = guard.check(time.monotonic(), console.connected)
target_rpm = [v * 60.0 / (2.0 * math.pi) for v in target]
if not guard.armed:
    stop_all_motors()
    i_term = [0.0] * 4
```

`target` vẫn là rad/s; đổi sang RPM để bộ PI sử dụng. Khi bị khóa, vòng firmware đưa các đầu PWM về zero và xóa tích phân I.

Vì `receive()` có thể xử lý nhiều dòng trước lần cập nhật phần cứng tiếp theo, không diễn giải `trip()` là một ngắt điện tức thời ngay giữa mọi byte. Phần xuất thực nằm trong vòng điều phối của `code.py`.

## 9. Vì sao vẫn cần watchdog?

MotorGuard hoạt động khi chương trình còn chạy đến `check()`. Nếu một thao tác bị kẹt quá lâu, nó không thể tự kiểm thời gian bằng Python đang đứng yên.

`code.py` cấu hình watchdog reset 0,8 giây và chỉ `feed()` sau khi hoàn tất lượt điều khiển/cảm biến. **Watchdog** là cơ chế giám sát phần cứng: không được phục vụ đúng hạn thì yêu cầu reset vi điều khiển.

Không nhầm `timeout=0.35` của MotorGuard với `0.8` của watchdog, hoặc với lease mạng 0,8 giây ở bài 07. Chúng dùng cho các lỗi ở những tầng khác nhau.

## 10. Tự kiểm tra

1. Vì sao không gọi `float()` ngay trên từng chunk và coi đó là một lệnh?
2. Bốn số đều hợp lệ nhưng chưa có zero từ sau boot thì có chạy không?
3. Nếu một bánh yêu cầu 13 rad/s, guard có tự giảm xuống 12 không?
4. `trip()` tự ngắt PWM hay thay trạng thái để `code.py` xử lý?

<details>
<summary>Đối chiếu</summary>

1. Chunk có thể là một phần dòng hoặc chứa nhiều dòng; phải ghép theo ký tự kết thúc.
2. Chưa; chưa armed nên nonzero không cập nhật mục tiêu.
3. Không; cả dòng bị coi là không hợp lệ và guard trip.
4. Thay trạng thái/mục tiêu; vòng firmware mới xuất zero.

</details>

[Tiếp bài 11: PWM và hai đầu A/B điều khiển motor →](14_bai_11_pwm_va_chieu_motor.md)
