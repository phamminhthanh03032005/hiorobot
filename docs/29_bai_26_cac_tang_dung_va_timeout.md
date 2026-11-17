# Bài 26 — Thả nút, mất Wi-Fi, mất USB và treo firmware: tầng nào dừng xe?

[← Bài 25](28_bai_25_nap_map_va_dinh_vi_lai.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 27 →](30_bai_27_build_trien_khai_va_phien_chay.md)

**Câu hỏi:** Vì sao cần nhiều lớp dừng? Timeout 0.3 s, 0.35 s, 0.5 s và watchdog 0.8 s khác nhau ở đâu? Nối mạng lại có được chạy tiếp lệnh cũ không?

Đây là bài ôn liên kết các phần điều khiển, không thêm thuật toán lái mới. Đọc **mục 1–6 để phân biệt các tầng**, **mục 7–10 để theo lỗi cụ thể**, rồi dùng bảng mục 11 làm trang tra cứu.

## 1. Những file cần nhìn cùng nhau

| Tầng | Source chính | Nó quan sát gì? |
| --- | --- | --- |
| Windows | [MainWindow.xaml.cs](../dashboard/HiorobotDashboard/MainWindow.xaml.cs) | Phím/nút, cửa sổ, status mới, trạng thái kết nối |
| Mạng | [RosbridgeClient.cs](../dashboard/HiorobotDashboard/RosbridgeClient.cs) | Socket gửi/nhận, timeout thao tác |
| Gateway | [dashboard_server.py](../scripts/dashboard_server.py), [drive_lease.py](../scripts/drive_lease.py) | Quyền lái, token, owner, lệnh còn hạn, dữ liệu base/sensor |
| Controller | [real_controllers.yaml](../config/real_controllers.yaml) | Tuổi lệnh `TwistStamped` và giới hạn vận tốc |
| Driver USB | [motion2350_system.cpp](../src/motion2350_system.cpp) | Phản hồi Motion, ghi đủ dòng CMD, lỗi serial |
| Motion | [code.py](../firmware/motion2350/code.py), [motor_guard.py](../firmware/motion2350/motor_guard.py) | Lệnh CMD hợp lệ, USB, thời gian vòng lặp, watchdog |

**Lưu ý trạng thái source:** `motor_guard.py` trong workspace lúc soạn bài còn lỗi thụt dòng ở `receive()` dòng 45, đã ghi trong [lộ trình](03_lo_trinh_hoc_xe_that.md) và [bài 10](13_bai_10_motor_guard.md). Phân tích MotorGuard dùng thuật toán tham chiếu ở bài 10; các giá trị thiết lập như 0.35 s đọc từ `code.py`. Không coi bản firmware đang có lỗi cú pháp là bản đã chạy được trên Motion.

## 2. Ba nghĩa khác nhau của chữ “dừng”

1. **Lệnh vận tốc về 0:** yêu cầu phần mềm không chạy tiếp.
2. **PWM về 0:** firmware bỏ tác động điều khiển tại đầu ra motor.
3. **Bánh/thân xe đứng yên:** kết quả vật lý, còn chịu quán tính, tải và kiểu mạch công suất.

Ba mốc không nhất thiết trùng thời điểm. Một response UI hoặc một số target bằng 0 chưa trực tiếp đo được thời điểm thân xe ngừng chuyển động.

```text
Người dùng thả / dữ liệu hết hạn
       ↓
Gateway xuất vận tốc 0 hoặc nguồn lệnh phía dưới hết hạn
       ↓
Controller / driver → mục tiêu bánh 0
       ↓
Motion xóa I, đưa PWM về 0
       ↓
Phản ứng bánh/thân xe phải quan sát hoặc đo thực
```

## 3. Tầng Windows: thả nút và yêu cầu thả lại

Nhắc [bài 05](08_bai_05_tu_phim_den_van_toc.md): UI giữ tập phím và hướng chuột; timer khoảng 100 ms đọc chúng để gửi lệnh. Nhả W làm W rời tập phím; nhả nút chuột gọi `Stop()` để xóa hướng.

`Stop()` bản thân chỉ xóa trạng thái điều khiển trong C#. Timer sau đó gửi 0; nút dừng còn chủ động gọi `SendVelocity(0,0)`. Space/Esc, mất focus cửa sổ, mất status mới hoặc lỗi gửi đều có nhánh xóa hướng/khóa lại phù hợp.

`requireRelease` buộc người dùng thả phím/nút sau những trạng thái khóa. Nếu vừa nối lại mà tay vẫn giữ W, UI không lập tức coi đó là một ý định chạy mới hợp lệ.

Tuy vậy, nếu ứng dụng bị đóng cưỡng bức hoặc máy Windows treo, code C# có thể không chạy được đoạn gửi 0. Đây là lý do phía Pi và Motion không chỉ chờ một message “tôi đã dừng” từ UI.

## 4. Gateway: quyền lái, armed và lease là các trạng thái riêng

Nhắc [bài 07](10_bai_07_quyen_dieu_khien_lease.md):

| Thành phần | Ý nghĩa |
| --- | --- |
| `motion_enabled` | Gateway đã cho phép điều khiển sau kiểm điều kiện |
| `drive.armed` | Bộ nhận lease đã nhận chuỗi mở lại phù hợp, có thể nhận lệnh giữ nút |
| `owner` | Client đang nắm lượt điều khiển |
| Token lease | Quyền ngắn hạn do Pi phát, có thời điểm hết hạn trên Pi |
| `last` | Thời điểm Pi nhận lệnh được chấp nhận gần nhất |

`DriveLease.receive()` kiểm token, client, kiểu số/hữu hạn và `held`. Lệnh `held=false` phải có linear/angular bằng 0 để mở armed; lệnh giữ nút phải đúng owner và đã armed.

Phần kiểm thời hạn:

```python
if (not healthy or now-self.last > self.timeout or
        self.tokens.get(self.active_token, -math.inf) <= now):
    self.trip()
```

Mặc định `timeout=0.3 s`, token sống `0.8 s`. Một cái đo khoảng im lặng từ lệnh nhận gần nhất; cái kia kiểm hạn token đã được Pi phát. Gói bị giữ lâu trong hàng đợi không được hợp thức hóa chỉ vì vừa tới nơi.

`trip()` xóa armed, owner và target. Gateway còn hạ `motion_enabled` khi đang armed mà bị trip. Kết nối mạng trở lại chưa đủ để phát lại mục tiêu trước lỗi.

## 5. Đồng hồ nào đo tuổi lệnh?

**Đồng hồ monotonic** tăng theo thời gian trôi qua, phù hợp đo khoảng chờ; không dùng ngày/giờ lịch để tính lease. Pi dùng monotonic cho lease, freshness sau nhận và các deadline nội bộ; Windows dùng `Stopwatch` cho độ mới UI.

**ROS time** đi vào header message và TF để các node so thời điểm dữ liệu theo cùng miền thời gian. Trên xe thật đặt `use_sim_time=false`. Gateway đóng dấu `TwistStamped` bằng giờ **Pi**, không lấy timestamp từ Windows.

Một gói đến Pi có thể đã nằm lâu trong mạng. Vì vậy đóng dấu Pi lúc nhận/xuất chưa đủ chứng minh ý định lái còn mới; token lease giải thêm bài toán đó. QoS/queue cũng không thay phép kiểm tuổi.

## 6. Controller, driver và Motion bổ sung gì?

Controller có `cmd_vel_timeout=0.5 s`: nếu nguồn `/cmd_vel` không cập nhật nữa, controller xử lý lệnh quá hạn về dừng theo cơ chế của nó. Nó nhìn lệnh từ gateway, không đọc trực tiếp phím Windows.

Driver kiểm phản hồi USB mới trong `read()` và trước `write()`, mặc định `feedback_timeout=0.5 s`. Ghi serial phải đủ cả dòng; lệnh không hữu hạn hoặc đọc/ghi lỗi làm `fail()` bỏ trạng thái active, thử gửi zero và trả lỗi.

```cpp
return_type Motion2350System::fail(const std::string & reason)
{
  active_ = false;
  stop();
  RCLCPP_ERROR(get_logger(), "%s", reason.c_str());
  return return_type::ERROR;
}
```

`stop()` thử ghi zero ba lần, thêm newline đầu để bỏ một dòng dang dở. Khi USB đã hỏng, lời gọi ghi không bảo đảm zero tới được Motion; MotorGuard phải tự xử lý mất USB/hết lệnh ở bên thiết bị.

Trên Motion, `guard.check()` đưa target về 0 khi USB mất hoặc lệnh hợp lệ quá hạn 0.35 s. Khi guard bị khóa, firmware xóa tích phân I và tắt PWM. Lệnh target gần 0 trong vòng PI cũng có nhánh xóa I/tắt PWM, nhắc [bài 13](16_bai_13_pi_va_bu_truoc.md).

## 7. Tình huống A: mất Wi-Fi hoặc đóng C#

Giả sử lệnh có lease cuối cùng được chấp nhận tại `t=0`, các tiến trình trên Pi và USB vẫn chạy bình thường:

```text
t=0: lệnh cuối được chấp nhận
       ↓ không còn lệnh UI hợp lệ
Khi tick gateway thấy tuổi >0.3 s, hoặc token/health mất trước:
       drive.trip → target 0 → /cmd_vel 0
       ↓
Controller vẫn nhận message mới, nhưng đó là lệnh 0
       ↓
Driver có thể tiếp tục gửi CMD zero qua USB
```

`tick()` gateway chạy khoảng 100 ms/lần, nên không được kết luận PWM chắc chắn về 0 đúng tại mốc 0.300 s. Còn nhịp callback, controller, USB và Motion sau đó.

Trong đường bình thường này, timeout controller hoặc MotorGuard **có thể không kích hoạt**, vì chúng vẫn nhận lệnh zero mới. Các tầng không phải chuỗi bắt buộc lần lượt chờ 0.3 rồi 0.5 rồi 0.35 s.

## 8. Tình huống B: gateway/Pi không còn gửi được lệnh

Nếu gateway dừng trong khi controller còn chạy, tuổi `/cmd_vel` tăng và timeout controller là một đường phản ứng. Nếu cả Pi ngừng hoạt động hoặc không còn truyền CMD, MotorGuard bên Motion tự kiểm khoảng im lặng/mất USB.

Nếu chỉ phản hồi Motion → Pi bị mất, driver cũng có kiểm `feedback_timeout`; Pi không tiếp tục coi trạng thái bánh cũ là phản hồi mới. Đây là đường khác với chỉ mất lệnh Windows → Pi.

Sau lỗi driver, việc cắm lại USB không có nghĩa toàn bộ lifecycle/quyền lái tự phục hồi. Driver báo cần khởi động lại controller sau reconnect; phiên vận hành cần được kiểm lại và mở quyền theo luồng bình thường.

Mất SSH là trường hợp khác: [RobotSession ở bài 27](30_bai_27_build_trien_khai_va_phien_chay.md) cố ý cho launch chạy độc lập cửa sổ SSH. Nếu C# và các dòng dữ liệu vẫn khỏe, chỉ ngắt SSH không phải tín hiệu dừng điều khiển.

## 9. Tình huống C: Python trên Motion bị kẹt

`guard.check()` là code Python. Nếu một lời gọi native bị kẹt và vòng lặp không quay lại, timeout bằng Python không tự được thực thi. Firmware cấu hình thêm:

```python
wdt.timeout = 0.8
wdt.mode = WatchDogMode.RESET
```

**Watchdog** là bộ định thời yêu cầu chương trình báo còn hoạt động bằng `feed()`. Hết hạn ở mode RESET thì hệ thống vi điều khiển reset, theo [API watchdog CircuitPython](https://docs.circuitpython.org/en/latest/shared-bindings/watchdog/index.html).

Source chỉ feed sau một lượt cập nhật điều khiển/cảm biến hoàn thành. Nếu mắc ở một thao tác trước đó, code không tiếp tục feed như thể mọi việc vẫn tốt. Watchdog được bật sau hiệu chuẩn boot, lúc PWM vẫn bằng 0; không nên mô tả nó đã giám sát mọi bước khởi tạo trước đó.

`TelemetryWriter(timeout=0.2)` xử lý kiểu gửi không tiến triển nhưng vẫn quay lại Python. Watchdog 0.8 s bổ sung cho trường hợp không quay lại được. Hai cơ chế không cùng một công việc.

`hw_watchdog=true` trong JSON là metadata firmware tự báo. Việc chân/mạch motor về trạng thái nào và bánh phản ứng khi reset cần kiểm trên phần cứng; không suy ra thời gian dừng cơ học từ duy nhất con số 0.8 s.

## 10. Mất cảm biến nào làm khóa lái?

`drive_reason()` kiểm busy/error, hai controller active, IMU ready và `/imu/ekf` còn mới, `/odom` và `/odometry/filtered` mới, `/scan` mới, SLAM active, rồi quyền chạy.

Siêu âm được theo dõi để hiển thị nhưng không nằm trong danh sách điều kiện bắt buộc của `drive_reason()`. Một khoảng cách nhỏ cũng chưa được dùng thành thuật toán tự tránh vật cản. Không nói “có siêu âm nên xe tự dừng trước vật” khi source chưa làm điều đó.

TF pose theo map và chất lượng matching cũng không có một phép đánh giá độ chính xác độc lập trong điều kiện ready này. **Ready cho phép điều khiển theo các cổng kiểm đã viết**, không phải giấy xác nhận định vị chính xác.

## 11. Bảng nhịp và timeout để tra cứu

| Nơi | Giá trị hiện tại | Loại/ý nghĩa |
| --- | --- | --- |
| Timer lái C# | 0.1 s | Nhịp gửi lệnh mục tiêu |
| UI status mới | Dưới 1 s | Một điều kiện healthy của UI |
| UI pose mới | Dưới 2 s | Điều kiện hiển thị pose còn mới |
| Gateway tick/report | 0.1 / 0.5 s | Nhịp lệnh / trạng thái và pose |
| Lease im lặng / sống token | 0.3 / 0.8 s | Hai kiểu hết hạn khác nhau |
| Gateway IMU / odom, scan | 0.5 / 1.0 s | Khoảng freshness cần cho cổng lái |
| Controller command | 0.5 s | Tuổi lệnh `/cmd_vel` |
| Driver feedback | 0.5 s mặc định | Tuổi phản hồi Motion |
| Motion command | 0.35 s | Tuổi CMD hợp lệ |
| Motion pending telemetry | 0.2 s | Gửi không tiến triển qua nhiều lượt |
| Watchdog Motion | 0.8 s | Không được feed thì reset |
| Chu kỳ PI Motion | Khoảng 0.033 s | Nhịp mục tiêu điều khiển, dùng dt thực |

QoS `best_effort` thường dùng cho sensor, `transient_local` giữ trạng thái/map gần nhất, `depth=1` hạn chế mẫu xếp hàng tại chỗ cấu hình. Không điều nào tự bảo đảm cả đường mạng không trễ. Tăng queue hoặc kéo dài timeout không phải cách chứng minh cơ chế dừng vẫn đáp ứng yêu cầu.

## 12. Tự kiểm tra

1. Tại sao Windows có gửi 0 lúc ngắt kết nối mà vẫn cần timeout trên Pi/Motion?
2. Có phải thời gian dừng thiết kế bằng `0.3+0.5+0.35+0.8` không?
3. Nếu gateway đang phát zero mới liên tục, timeout controller có cần kích hoạt để dừng không?
4. Vì sao watchdog cần tồn tại dù đã có `guard.check()`?
5. Mất SSH có cùng nghĩa với mất luồng lệnh C# không?

<details>
<summary>Đối chiếu</summary>

1. C# có thể treo/đóng cưỡng bức hoặc mạng mất trước khi zero đến Pi.
2. Không; mỗi tầng quan sát điều kiện riêng, có thể phản ứng thay nhau hoặc đồng thời; còn phải đo phản ứng vật lý.
3. Không; controller có thể dừng bằng chính các lệnh zero đang nhận.
4. Python bị kẹt thì hàm kiểm bằng Python không chạy; watchdog cung cấp đường reset độc lập với việc vòng lặp tiếp tục được thực thi.
5. Không; phiên launch tách nền vẫn có thể chạy khi SSH mất, còn lease theo dõi luồng lệnh lái.

</details>

[Tiếp bài 27 — Build, triển khai và quản lý phiên chạy](30_bai_27_build_trien_khai_va_phien_chay.md)
