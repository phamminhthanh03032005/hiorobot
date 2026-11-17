# Bài 07 — Vì sao nối mạng rồi vẫn chưa được chạy?

[← Bài 06](09_bai_06_websocket_rosbridge.md) · [Lộ trình học](03_lo_trinh_hoc_xe_that.md) · [Bài 08 →](11_bai_08_van_toc_than_xe_va_banh.md)

**Câu hỏi của bài:** Một lệnh đã tới gateway thì dựa vào đâu chương trình cho chạy, dừng hoặc yêu cầu thả nút để mở lại?

Đây là bài nhiều điều kiện nhất trong đợt này. Có thể đọc **phần A (mục 1–4)** trước, rồi **phần B (mục 5–9)**. Tất cả đoạn mã thuộc tuyến xe thật; không cần kết nối robot để theo ví dụ.

## 1. Nhắc lại đường lệnh và ba loại trạng thái

Bài 06 dừng ở `leased_command()`: gateway nhận `String`, giải mã JSON rồi gọi `self.drive.receive(...)`. `self.drive` là đối tượng `DriveLease`, được định nghĩa trong [scripts/drive_lease.py](../scripts/drive_lease.py).

Trong [dashboard_server.py](../scripts/dashboard_server.py), đối tượng được tạo bằng:

```python
self.drive = DriveLease(self.max_linear, self.max_angular)
```

Giá trị source hiện tại là tối đa 0,35 m/s và 2 rad/s cho thân xe. Constructor `DriveLease` có mặc định khác, nhưng đối số cụ thể ở lần tạo này ghi đè hai mặc định đó.

Cần tách ba điều kiện:

| Điều kiện | Đại diện trong source | Câu hỏi nó trả lời |
| --- | --- | --- |
| Hệ thống đủ điều kiện | Các kiểm tra trong `drive_reason()` | Base/cảm biến/SLAM còn hoạt động và dữ liệu mới không? |
| Người dùng đã mở cổng điều khiển | `motion_enabled` | Gateway có đang cho đường lệnh lái hoạt động không? |
| Nguồn lệnh đã được xác lập và còn hợp lệ | `drive.armed`, `owner`, lease, thời gian | Có chấp nhận lệnh đang giữ của nguồn này không? |

`armed` ở đây là cờ của **DriveLease trên Pi**. Nó khác `MotorGuard.armed` trên Motion, dù có ý tưởng tương tự về việc mở lại bằng lệnh zero.

## 2. Phần A: `drive_reason()` kiểm điều kiện gì?

Hàm trả **chuỗi lý do đầu tiên khiến chưa thể chạy**. Nếu không có lý do thì trả chuỗi rỗng `''`.

Theo thứ tự source:

| Kiểm tra | Khi chưa đạt |
| --- | --- |
| `busy` | Đang chuyển/lưu map |
| `error` | Có lỗi phiên đang được lưu |
| `base_active` | Chưa xác nhận `diff_cont` và `joint_broad` active |
| `imu_ready` và `/imu/ekf` mới | Chưa lấy mốc xong hoặc dữ liệu gyro đã cũ |
| `/odom` và `/odometry/filtered` mới | Thiếu phản hồi chuyển động |
| `/scan` mới | Thiếu scan LiDAR |
| `slam_active` | Chưa xác nhận SLAM active |
| `motion_enabled` nếu được yêu cầu kiểm | Người dùng chưa mở cổng hoặc đã bị khóa |

Một đoạn tiêu biểu:

```python
if not self.imu_ready or not self.fresh('/imu/ekf', 0.5):
    return 'Cho IMU ready'
```

`or` nghĩa là chỉ một trong hai điều kiện lỗi cũng đủ trả lý do. Có cờ ready từ trước chưa đủ; còn phải có dữ liệu mới.

`fresh()` dùng:

```python
return time.monotonic() - self.seen.get(topic, -math.inf) < seconds
```

`self.seen` lưu lần gần nhất nguồn được ghi nhận mới. Nếu chưa có key trong dictionary, `.get(..., -math.inf)` cho mốc âm vô cực, khiến nguồn không được xem là mới. **Monotonic** là đồng hồ thích hợp tính khoảng thời gian, không bị nhảy lùi theo việc chỉnh giờ hệ thống. Xem [Python time.monotonic](https://docs.python.org/3/library/time.html#time.monotonic).

Trước khi cập nhật `seen`, `mark()` còn kiểm timestamp ROS của bản tin để loại mẫu quá cũ hoặc quá xa về tương lai. Có hai việc khác nhau: kiểm tuổi timestamp của mẫu và kiểm đã bao lâu kể từ nguồn hợp lệ gần nhất.

Giới hạn `fresh()` mặc định là 1 giây; IMU gọi rõ 0,5 giây. Đây là điều kiện cho phép của ứng dụng, chưa phải đánh giá độ chính xác của phép đo.

## 3. Bấm “Cho phép điều khiển” mở điều gì?

Bài 03 đã học service. C# gọi `Action("drive_enable")`; server nhận nhánh:

```python
reason = self.drive_reason(include_inhibit=False)
if reason: raise ValueError(reason)
if self.drive.target != (0.0, 0.0):
    raise ValueError('Tha phim/nut de xe dung truoc khi mo dieu khien.')
resp.message = 'Da cho phep dieu khien. Tha het phim/nut roi giu de chay.'
self.motion_enabled = True
self.drive.trip()
```

`include_inhibit=False` chỉ bỏ qua điều kiện “chưa mở cổng” đang muốn thay đổi. Nó vẫn kiểm base, IMU, odom, scan, SLAM, busy và lỗi. Nếu kiểm luôn `motion_enabled` trước khi cho mở nó thì sẽ tự chặn thao tác mở.

`self.drive.trip()` đưa trạng thái nguồn lệnh về chưa armed và mục tiêu zero. **Service thành công chưa tự tạo lệnh chạy.** Sau đó phải có gói thả/zero hợp lệ xác lập nguồn.

Phần `finally` của callback service cũng trip nguồn lệnh. Cả hai chỗ đều hướng tới việc không tiếp tục dùng ý định lái cũ sau thao tác quản lý.

## 4. Lease, client và held có nhiệm vụ khác nhau

| Trường | Cách hiểu |
| --- | --- |
| `lease` | Mã do Pi phát, có hạn dùng tính trên đồng hồ Pi |
| `client` | ID của cửa sổ C# đang gửi lệnh |
| `held` | Người dùng đang giữ thao tác hay đang gửi trạng thái thả |
| `linear/angular` | Vận tốc muốn yêu cầu |

Pi cấp mã trong `DriveLease.issue(now)`:

```python
self.tokens = {key: end for key, end in self.tokens.items() if end > now}
token = secrets.token_hex(12)
self.tokens[token] = now + self.lifetime
return token
```

`tokens` là dictionary ánh xạ mã → thời điểm hết hạn. Dòng đầu chỉ giữ mã chưa hết hạn. Dòng sau tạo mã mới và ghi hạn dùng; `lifetime` mặc định là 0,8 giây.

`state()` của gateway gọi `issue()`, đưa mã vào `drive_lease`. `report()` phát trạng thái khoảng mỗi 0,5 giây; `ApplyStatus()` ở C# lưu mã mới nhận để dùng trong các lần gửi tiếp.

Các gói chạy không tự làm mã của chúng sống thêm. Khi status đến, C# chuyển sang dùng mã mới; mã cũ vẫn chỉ có hạn ban đầu.

Đây là cơ chế quyền/độ mới lệnh của ứng dụng. Trong source này nó không phải đăng nhập tài khoản hay phân quyền chống một người trong mạng cố tình giành điều khiển.

## 5. Phần B: `receive()` kiểm nội dung trước khi sửa mục tiêu

Mỗi lần nhận, hàm gọi `self.tick(now, healthy)` trước để loại trạng thái đã quá hạn. Sau đó đọc các trường và kiểm:

```python
token, client = data['lease'], data['client']
lin, ang, held = data['linear'], data['angular'], data['held']
```

Các điều kiện quan trọng trong `valid`:

- Lease là chuỗi, tồn tại trong bảng mã của Pi và chưa hết hạn.
- Client là chuỗi dài từ 1 đến 64 ký tự.
- `held` đúng kiểu boolean.
- Hai vận tốc là số hữu hạn; không nhận `NaN` hay vô cực.
- Không nhận `True`/`False` như vận tốc, dù Python coi bool là một dạng int.
- `healthy` phải đúng.

Ở chỗ gọi, `healthy` được tính bằng:

```python
not bool(self.drive_reason())
```

Chuỗi rỗng → `bool` là False → `not` thành True. Chuỗi lý do có nội dung → False ở kết quả cuối. Đây là điều kiện từ gateway, không phải một cờ C# tùy ý gửi lên.

## 6. Zero để xác lập nguồn, held để tiếp tục điều khiển

Đoạn quyết định:

```python
if not held:
    if lin != 0 or ang != 0: raise ValueError()
    self.armed, self.owner = True, client
elif not self.armed or self.owner != client:
    raise ValueError()
```

Đọc hai trường hợp:

1. `held=false`: bắt buộc hai vận tốc zero. Nếu các kiểm tra trước hợp lệ, ghi nguồn điều khiển và armed.
2. `held=true`: nguồn đã phải armed và client phải trùng owner đang ghi.

`held=true` với vận tốc zero vẫn là đang giữ; ví dụ bấm hai phím đối nhau ở bài 05. Nó không thay thế bước thả để mở lại.

Source cho phép một gói zero hợp lệ ghi lại owner. Vì vậy đừng diễn giải owner thành khóa tài khoản tuyệt đối trước nhiều client; nó được dùng cụ thể để kiểm nguồn của lệnh đang giữ.

Sau khi chấp nhận:

```python
self.target = (float(max(-self.linear, min(self.linear, lin))),
               float(max(-self.angular, min(self.angular, ang))))
self.last, self.active_token = now, token
```

`min/max` cắt vận tốc vào khoảng cho phép. Ví dụ nếu gửi tiến `0.50` khi trần `0.35`, mục tiêu lưu là `0.35 m/s`. `last` ghi thời điểm chấp nhận, `active_token` ghi mã đang dùng.

`float(...)` bảo đảm dữ liệu sang trường ROS float64 đúng kiểu. JSON có thể biểu diễn zero là `0`, Python đọc thành int; source chuyển rõ về float để không phụ thuộc cách serializer C# in zero.

Nếu lỗi, `trip()` đặt `armed=False`, `owner=None`, mục tiêu `(0.0,0.0)` và xóa active token. Nó không trực tiếp xuất PWM; đây là dữ liệu để gateway phát zero ở `/cmd_vel`.

## 7. Kiểm định kỳ: vì sao cần cả timeout và hạn lease?

Trong `tick()` của DriveLease:

```python
if (not healthy or now-self.last > self.timeout or
        self.tokens.get(self.active_token, -math.inf) <= now):
    self.trip()
return self.target
```

Hai mốc khác nhau:

| Cơ chế | Câu hỏi | Giá trị mặc định |
| --- | --- | --- |
| Command timeout | Quá lâu không nhận lệnh được chấp nhận? | 0,3 giây |
| Lease lifetime | Mã mà lệnh đang dùng còn hạn không? | 0,8 giây từ lúc Pi cấp |

Nếu mạng ngừng gửi, timeout giải quyết. Nếu nhiều gói cũ vẫn lần lượt tới từ hàng đợi, lease giúp chúng không trông như lệnh mới vô hạn chỉ vì vừa tới Pi.

Gateway gọi phép kiểm trong callback nhận và trong timer 0,1 giây của nó. Do đó ngưỡng 0,3 giây không phải cam kết xe vật lý đứng yên đúng ở mili giây 300; còn lịch chạy, chu kỳ các lớp sau và quán tính.

Ví dụ số chỉ cho DriveLease, dùng cùng đơn vị giây trên Pi:

| Lúc | Sự kiện | Kết quả |
| ---: | --- | --- |
| 10.00 | Pi cấp mã A | Mã A hết hạn 10.80 |
| 10.05 | Gói zero, `held=false`, nguồn một | Armed, owner được ghi |
| 10.10 | Gói W hợp lệ, `held=true` | Mục tiêu `(0.10, 0)` |
| 10.45 | Không có gói mới, kiểm lại | Tuổi lệnh 0,35 s → trip, mục tiêu zero |
| 10.46 | Nguồn gửi ngay gói `held=true` | Chưa armed lại → bị từ chối |

Nếu thay ví dụ bằng nhiều gói tới đều trước 10.80 nhưng cứ dùng mã A, từ 10.80 mã vẫn hết hạn. Gửi thường xuyên không gia hạn A.

## 8. Ghép đủ trình tự mở và chạy trên UI

```text
1. C# nối Pi, nhận status kèm lease
2. Base/IMU/odom/scan/SLAM đã đạt điều kiện
3. Người dùng thả thao tác, bấm Cho phép điều khiển
4. Service mở motion_enabled, nhưng trip nguồn lệnh cũ
5. Timer C# gửi zero với held=false và lease hợp lệ
6. DriveLease ghi owner, đặt armed=True
7. Status tiếp theo cho UI biết ready
8. Người dùng giữ W → held=true cùng client → lưu mục tiêu tiến
9. Timer Pi lấy mục tiêu và phát TwistStamped trên /cmd_vel
```

Ở bước 5, UI vẫn có thể gửi gói zero khi các control lái chưa bật; source không yêu cầu `Direction()` phải tạo nonzero mới gọi gửi. Vì vậy trạng thái chưa ready không làm bế tắc việc xác lập zero.

Khi đã armed mà callback hoặc timer thấy chuyển về chưa armed, gateway còn gọi `inhibit_motion()`, hạ `motion_enabled` và trip. Với các lỗi như mất lệnh khi đang lái, đường UI hiện tại yêu cầu thả/mở điều khiển lại; gói đang giữ cũ không tự chạy lại sau khi mạng về.

Đừng trộn `self.target` cũ còn có ở gateway với `self.drive.target`: trong đường lệnh hiện tại, `gateway.tick()` lấy hai số từ `self.drive.tick(...)`. Muốn tìm mục tiêu đang dùng phải theo lời gọi thực tế, không chỉ tìm tên biến `target`.

## 9. Liên hệ với các tầng thấp hơn

```text
Gateway: điều kiện khỏe + motion_enabled + DriveLease
                      │ /cmd_vel có timestamp
                      ▼
Controller: kiểm tuổi lệnh thân xe
                      │ vận tốc từng bánh
                      ▼
Driver: kiểm phản hồi USB và gửi CMD
                      │ USB
                      ▼
Motion: MotorGuard + vòng điều khiển + watchdog
```

Lease không thay MotorGuard. Pi còn sống nhưng C# mất lệnh cần một lớp; chính Pi/USB/firmware lỗi cần những lớp khác. Chi tiết từng tầng sẽ được tổng hợp ở bài 26 sau khi đã học driver và Motion.

## 10. Tự kiểm tra

1. `drive_enable` thành công có làm motor tự chạy không?
2. Có `held=true`, vận tốc zero, lease mới sau lỗi thì đã thay bước thả chưa?
3. Gửi mã A liên tục có làm thời điểm hết hạn A tăng lên không?
4. `DriveLease.trip()` có trực tiếp ghi duty GPIO xuống motor không?

<details>
<summary>Đối chiếu</summary>

1. Không; còn bước gói zero hợp lệ và lệnh đang giữ, các lớp thấp hơn cũng phải hoạt động.
2. Chưa; bước xác lập yêu cầu `held=false` và hai vận tốc zero.
3. Không; cần mã Pi cấp còn hạn, không gia hạn mã cũ bằng gói chạy.
4. Không; nó xóa trạng thái/mục tiêu trên Pi. Gateway phát zero, các lớp dưới thực hiện điều khiển.

</details>

Giữ ba ý: **khỏe hệ thống, mở cổng và xác lập nguồn là các điều kiện riêng; thời gian kiểm bằng đồng hồ Pi; sau trip không nhận lại lệnh đang giữ như thể chưa có lỗi**.

[Tiếp bài 08: /cmd_vel đổi thành bốn vận tốc bánh thế nào? →](11_bai_08_van_toc_than_xe_va_banh.md)
