# Bài 01 — Ba máy cùng làm việc trên xe thật

Thuộc [lộ trình học xe thật](03_lo_trinh_hoc_xe_that.md). Đối chiếu **trang 1** của [PDF sơ đồ luồng](HIOROBOT_So_do_luong_xu_ly.pdf).

**Câu hỏi của bài:** Khi mình bấm nút trên laptop, vì sao xe chạy được và vì sao vị trí của xe xuất hiện trên bản đồ?

Bài này chỉ xác định nhiệm vụ và nơi chạy chương trình. Chưa cần tính PI, đọc ma trận EKF hay hiểu thuật toán SLAM.

## 1. Hệ thống đang làm gì?

HIOROBOT hiện phục vụ hai công việc chính:

- Người dùng điều khiển xe đi trong môi trường để tạo bản đồ 2D.
- Nạp bản đồ đã lưu, tiếp tục điều khiển xe và xác định vị trí xe trên bản đồ đó.

“Điều khiển” nghĩa là người dùng yêu cầu tiến, lùi, quay trái hoặc quay phải. “Định vị” nghĩa là ước lượng xe đang ở đâu, hướng nào. Một xe có thể định vị mà vẫn do người lái; định vị không tự đồng nghĩa có bộ điều hướng đến đích.

Trong phần mềm hiện tại, HC-SR04 phục vụ đọc/hiển thị khoảng cách. Chưa có chức năng tự tránh vật cản hay tự dừng chính xác tại một góc quay đặt trước.

## 2. Ba nơi chạy phần mềm

| Thiết bị | Phần mềm tiêu biểu | Nhiệm vụ dễ nhớ |
| --- | --- | --- |
| Laptop Windows | Giao diện C# WPF trong `dashboard/HiorobotDashboard/` | Nhận thao tác người lái và hiển thị dữ liệu từ xe |
| Raspberry Pi 5 | Các chương trình ROS, gateway, driver, EKF, SLAM | Điều phối, chuyển lệnh, xử lý cảm biến và ước lượng chuyển động/bản đồ |
| Motion 2350 Pro | CircuitPython chạy `code.py`, dùng `motor_guard.py` | Đọc encoder/cảm biến mức thấp, tính điều khiển tốc độ và xuất PWM cho motor |

**ROS 2** là hệ sinh thái thư viện và công cụ để xây dựng, kết nối và vận hành các thành phần phần mềm robot. Trong xe này, các thành phần ROS chạy trên Pi. Những tên như gateway, driver, EKF và SLAM trong bảng mới chỉ là nhãn nhiệm vụ; từng bài sau sẽ giải thích chúng bằng công việc cụ thể.

**Firmware** là chương trình chạy trên bộ điều khiển phần cứng; trong dự án này là chương trình CircuitPython trên Motion. Bản source lưu trong repository chỉ được Motion thực thi sau khi chép đúng sang ổ CIRCUITPY của bo.

Pi giữ bản source, còn lúc vận hành sẽ nạp chương trình/thư viện đã cài trong workspace ROS. Vì vậy nhìn thấy file trên laptop chưa đủ kết luận xe đang chạy đúng bản đó. Cách build và triển khai sẽ học ở bài 27.

Các chữ A–I trên PDF là nhãn **khối chức năng**, không phải chín máy và cũng không tương ứng mỗi chữ là một file hoặc một node. Riêng C, D, E xuất hiện ở cả đường lệnh và đường phản hồi vì cùng thành phần có cả hai nhiệm vụ.

## 3. Hai đường kết nối vật lý cần nhớ

```text
Laptop Windows
      │ mạng IP, thường qua Wi-Fi
      ▼
Raspberry Pi
      ├─ USB riêng → Motion → các motor, encoder, MPU6050, HC-SR04
      └─ USB riêng → LiDAR
```

Sơ đồ này thể hiện đường giao tiếp dữ liệu, không thay thế sơ đồ cấp nguồn và đấu dây.

- Laptop giao tiếp với Pi qua kết nối WebSocket mà rosbridge hỗ trợ. Hiểu tạm: đây là đường gửi/nhận dữ liệu mạng hai chiều; bài 06 sẽ mở gói dữ liệu ra xem.
- Pi và Motion truyền các byte qua USB. Phần mềm quy ước dòng CMD cho lệnh và dòng JSON cho phản hồi. Byte, JSON và cách ghép dòng sẽ được giải thích ở bài 06 và 09–10.
- LiDAR nối riêng vào Pi. Dữ liệu LiDAR không đi qua `code.py` của Motion.

## 4. Theo một lần bấm tiến, chưa cần đọc hết code

Giả sử người lái yêu cầu xe tiến với tốc độ `0.10 m/s`, tức khoảng 10 cm mỗi giây theo yêu cầu.

```text
1. Windows: nhận người dùng giữ nút/phím tiến
2. Windows: tạo và gửi lệnh đến Pi
3. Pi: kiểm tra quyền điều khiển và độ mới của lệnh
4. Pi: đổi vận tốc tiến của thân xe thành vận tốc quay các bánh
5. Pi: gửi bốn vận tốc mục tiêu xuống Motion qua USB
6. Motion: so sánh mục tiêu với tốc độ đo từ encoder
7. Motion: điều chỉnh tín hiệu PWM cho motor
8. Bánh quay, encoder tiếp tục cung cấp số đo
```

**Mục tiêu** là giá trị muốn đạt. **Số đo** là giá trị thu được từ cảm biến. Hai giá trị này có thể khác nhau do tải, ma sát, nguồn hoặc quá trình tăng tốc.

PWM là cách điều chỉnh tỷ lệ thời gian tín hiệu bật trong mỗi chu kỳ để điều khiển đầu ra motor. Mức PWM không phải cùng đại lượng với vận tốc. Bài 11 sẽ giải thích bằng một chu kỳ xung cụ thể.

Encoder là cảm biến đo chuyển động quay của trục/bánh. Nó cho số đếm; chương trình mới đổi số đếm thành góc và vận tốc. Encoder không trực tiếp trả về tọa độ xe trong phòng.

**Chưa cần tính bốn vận tốc bánh ở bài này.** Chỉ giữ ý: laptop đưa ý định lái, Pi chuyển thành yêu cầu bánh, Motion thực hiện và liên tục kiểm tra số đo.

## 5. Vì sao màn hình còn vẽ được xe trên map?

Đường phản hồi gồm hai loại thông tin bổ sung nhau:

```text
Chuyển động bánh + thông tin quay từ gyro
                  ↓
       Ước lượng chuyển động cục bộ trên Pi
                  │
                  ├── Kết hợp các quan sát LiDAR
                  ↓
       Bản đồ và vị trí xe trong bản đồ
                  ↓
       Pi gửi dữ liệu về Windows để vẽ
```

Gyro là phần cảm biến đo tốc độ quay. LiDAR đo khoảng cách đến các điểm phản hồi trong mặt phẳng quét. Chúng quan sát những thứ khác nhau.

Ở bài 16–22, ta mới lần lượt gọi tên đầy đủ các bước: odometry, EKF, TF, SLAM. Hiện chỉ cần hiểu rằng C# nhận kết quả đã xử lý trên Pi để hiển thị; việc vẽ hình xe không tự tạo ra phép đo vị trí.

Đường lệnh và đường phản hồi chạy đồng thời, lặp theo các chu kỳ khác nhau. Xe không chạy xong rồi mới bắt đầu đo vị trí.

## 6. Nhận diện ba file, mỗi file chỉ một đoạn

### 6.1. Windows ghi nhận hướng lái

Mở [MainWindow.xaml.cs](../dashboard/HiorobotDashboard/MainWindow.xaml.cs), tìm `Direction()`:

```csharp
int lin=(keys.Contains(Key.W)?1:0)-(keys.Contains(Key.S)?1:0);
int ang=(keys.Contains(Key.A)?1:0)-(keys.Contains(Key.D)?1:0);
```

Nếu chỉ có W trong tập phím đang giữ, `lin = 1`; nếu chỉ có S thì `lin = -1`. Hai dòng này xác định ý định tiến/lùi và trái/phải. Những dòng sau mới nhân với tốc độ được chọn.

Ở đây chưa cần học cú pháp `?:`. Có thể đọc là: có giữ phím thì đóng góp 1, không giữ thì đóng góp 0.

### 6.2. Pi chuẩn bị nơi phát lệnh ROS

Mở [dashboard_server.py](../scripts/dashboard_server.py), tìm dòng:

```python
self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 1)
```

Đọc ở mức nhiệm vụ: Pi tạo một đầu phát lệnh vận tốc, đặt tên đường dữ liệu là `/cmd_vel`, dùng kiểu bản tin `TwistStamped`. Dòng này chuẩn bị đầu phát; việc phát diễn ra khi gọi `publish()` trong `tick()`.

**Node** là một thành phần tham gia hệ thống ROS và đảm nhận nhiệm vụ xử lý/giao tiếp. Nó có thể cùng process với thành phần khác; không đồng nhất node với một file source. `DashboardServer` là ví dụ cụ thể vì lớp kế thừa `Node`. Xem [khái niệm node của ROS 2](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Basic/About-Nodes.rst).

**Topic** là một kênh ROS có tên để truyền các bản tin theo kiểu phát/nhận. Publisher là đầu phát, subscriber là đầu đăng ký nhận. `/cmd_vel` là tên topic; `TwistStamped` là kiểu message, không phải tên node. Bài 02 sẽ đi từng khái niệm bằng đoạn mã phát và nhận thật. Xem [khái niệm topic của ROS 2](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Basic/About-Topics.rst).

Chưa cần giải thích số `1` ở cuối hay toàn bộ cấu trúc message ở bài này.

### 6.3. Motion cập nhật đầu ra motor

Mở [code.py](../firmware/motion2350/code.py), tìm trong vòng điều khiển:

```python
pwm_out = base_pwm + p_term + i_term[i]
set_motor_pwm(i, pwm_out)
```

Chỉ cần đọc ý nghĩa: chương trình tổng hợp mức điều khiển cho bánh `i`, rồi giao cho hàm xuất PWM. Ba thành phần của tổng sẽ được giải thích ở bài 13 sau khi hiểu encoder.

Ba đoạn trên không gọi trực tiếp nhau như ba dòng liên tiếp trong cùng chương trình. Chúng nằm trên ba thiết bị và còn các bước truyền/kiểm tra ở giữa.

## 7. Tự kể lại bằng lời của mình

Có thể dùng đoạn này làm mẫu rồi đóng tài liệu và kể lại:

> Windows nhận thao tác lái và hiển thị. Pi kiểm tra lệnh, chạy các phần ROS và xử lý dữ liệu. Motion điều khiển motor dựa trên phản hồi encoder và đọc một số cảm biến. LiDAR nối riêng vào Pi. Số đo được xử lý thành chuyển động và bản đồ, rồi gửi về Windows để vẽ.

Tự kiểm tra:

1. Khi yêu cầu tiến `0.10 m/s`, ai đổi sang vận tốc bánh và ai xuất PWM?
2. Encoder biết bánh quay hay biết sẵn xe đang ở tọa độ nào trên map?
3. Dữ liệu LiDAR có đi qua Motion không?

Đối chiếu sau khi tự trả lời: Pi/controller đổi sang vận tốc bánh, Motion xuất PWM; encoder đo chuyển động quay; LiDAR đi USB riêng vào Pi.

Bài tiếp theo là [**02 — Node, topic, message, publisher và subscriber**](05_bai_02_node_topic_message.md). Khi đó chỉ mở một đường `/cmd_vel` để học cách ROS nối hai khối, chưa quay lại toàn bộ sơ đồ A–I.
