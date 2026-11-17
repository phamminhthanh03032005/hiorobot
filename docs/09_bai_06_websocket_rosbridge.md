# Bài 06 — Hai số vận tốc đi từ Windows vào ROS trên Pi thế nào?

[← Bài 05](08_bai_05_tu_phim_den_van_toc.md) · [Lộ trình học](03_lo_trinh_hoc_xe_that.md) · [Bài 07 →](10_bai_07_quyen_dieu_khien_lease.md)

**Câu hỏi của bài:** C# không đọc GPIO và không chạy `rclpy`, vậy nó đưa ý định lái vào ROS bằng cách nào?

Bài 05 đã tạo được yêu cầu `lin=0.10`, `ang=0.0`. Bây giờ theo đường dữ liệu đến hàm Python nhận yêu cầu. Việc chấp nhận hoặc từ chối về quyền điều khiển nằm ở bài 07.

## 1. Năm thứ thuộc những tầng khác nhau

| Thành phần | Là gì trong tuyến đang học? |
| --- | --- |
| Wi-Fi/mạng IP | Kết nối mạng giữa Windows và Pi |
| WebSocket | Kết nối ứng dụng gửi/nhận message hai chiều qua mạng |
| JSON | Cách ghi đối tượng dữ liệu thành văn bản |
| rosbridge | Chương trình trên Pi nhận thao tác như publish/subscribe/call_service và nối chúng với ROS |
| Topic ROS | Kênh dữ liệu bên ROS, ví dụ `/dashboard/drive` |

`ws://IP-Pi:9090` chỉ nơi mở kết nối WebSocket. `9090` là cổng mạng của dịch vụ rosbridge trong cấu hình dùng ở đây; nó không phải tên topic hay cổng USB.

Trong thiết kế này, C# dùng `ClientWebSocket` để làm client và rosbridge làm server. Khả năng kết nối WebSocket của lớp được mô tả trong [tài liệu Microsoft](https://learn.microsoft.com/en-us/dotnet/api/system.net.websockets.clientwebsocket?view=net-10.0).

## 2. Đọc đường kết nối trước đường gửi

Mở [RosbridgeClient.cs](../dashboard/HiorobotDashboard/RosbridgeClient.cs), trong `ConnectAsync()`:

```csharp
await socket.ConnectAsync(uri, timeout.Token);
_ = ReceiveAsync();
```

Dòng đầu mở kết nối tới địa chỉ đã kiểm tra. Dòng sau bắt đầu vòng nhận của lớp; `_ =` biểu diễn không đợi toàn bộ vòng nhận kết thúc ngay tại chỗ này.

Sau khi kết nối, `MainWindow.Connect_Click()` yêu cầu subscribe các dữ liệu trả về và advertise đường phát lệnh:

```csharp
await next.SendAsync(new{op="advertise",topic="/dashboard/drive",type="std_msgs/msg/String"});
```

**Advertise** khai báo đầu phát theo giao thức rosbridge. **Subscribe** đăng ký nhận dữ liệu. Khác với `rclpy.create_publisher()` ở bài 02, đây là C# gửi một yêu cầu cho cầu nối để làm việc bên ROS.

`std_msgs/msg/String` có một trường `data` dạng chuỗi. Dự án dùng chuỗi đó chứa thêm JSON của lệnh lái.

## 3. `SendVelocity()` đóng gói nội dung lệnh

Trong [MainWindow.xaml.cs](../dashboard/HiorobotDashboard/MainWindow.xaml.cs):

```csharp
var current=client;if(current?.IsOpen!=true)return;
if(driveLease=="")return;
string data=JsonSerializer.Serialize(new{lease=driveLease,client=clientId,
    linear=lin,angular=ang,held});
await current.SendAsync(new{op="publish",topic="/dashboard/drive",msg=new{data}});
```

Hai điều kiện đầu bỏ qua gửi nếu chưa có socket mở hoặc chưa có lease. `?.` truy cập thuộc tính khi đối tượng khác null; ở đây giúp kiểm tra cả trường hợp chưa có `client`.

`JsonSerializer.Serialize()` biến đối tượng có các thuộc tính sau thành chuỗi:

| Trường | Ý nghĩa |
| --- | --- |
| `lease` | Mã còn hạn do Pi cấp; bài 07 giải thích |
| `client` | ID của cửa sổ điều khiển |
| `linear`, `angular` | Hai vận tốc thân xe yêu cầu |
| `held` | Trạng thái đang giữ thao tác |

ID và lease là hai loại thông tin khác nhau: một cái phân biệt nguồn điều khiển, một cái giúp kiểm độ mới/quyền sử dụng lệnh.

## 4. Tại sao thấy hai lớp JSON?

Đây là nội dung chuỗi `data` minh họa; mã lease chỉ là tên ví dụ:

```json
{"lease":"token_minh_hoa","client":"cua_so_01","linear":0.1,"angular":0,"held":true}
```

Khi đóng vào yêu cầu publish của rosbridge, gói bên ngoài có dạng:

```json
{
  "op": "publish",
  "topic": "/dashboard/drive",
  "msg": {
    "data": "{\"lease\":\"token_minh_hoa\",\"client\":\"cua_so_01\",\"linear\":0.1,\"angular\":0,\"held\":true}"
  }
}
```

Đọc từ ngoài vào:

1. `op` nói với rosbridge phải làm gì: publish.
2. `topic` cho biết phát lên đâu.
3. `msg` là nội dung bản tin ROS.
4. `msg.data` là chuỗi của message `String`, bên trong chứa JSON của ứng dụng.

Các dấu `\"` là dấu nháy được escape để chuỗi JSON bên trong nằm hợp lệ trong JSON bên ngoài. Khi giải mã đúng từng lớp, dữ liệu trở lại bình thường; không phải có thêm ký tự lạ trong vận tốc.

Tên thao tác và lớp bao có thể đối chiếu với [đặc tả giao thức rosbridge](https://github.com/RobotWebTools/rosbridge_suite/blob/ros2/ROSBRIDGE_PROTOCOL.md). Những trường `lease/client/held` là hợp đồng của HIOROBOT, không phải yêu cầu chung của mọi chương trình rosbridge.

## 5. `SendAsync()` mới ghi dữ liệu lên socket

Trong lớp networking:

```csharp
await writer.WaitAsync(timeout.Token);
try
{
    if (!IsOpen) throw new IOException("Đã mất kết nối tới Pi.");
    var bytes = JsonSerializer.SerializeToUtf8Bytes(payload);
    await socket.SendAsync(bytes.AsMemory(), WebSocketMessageType.Text, true, timeout.Token);
}
finally { writer.Release(); }
```

`writer` là `SemaphoreSlim(1, 1)`, một cơ chế cho một lượt ghi giữ quyền tại một thời điểm. Một timer gửi lệnh và một thao tác gọi service có thể cùng muốn gửi; lớp này tuần tự hóa việc ghi lên socket.

`SerializeToUtf8Bytes` chuyển lớp bao thành byte UTF-8 để truyền. `Text` cho biết loại message WebSocket; đối số `true` đánh dấu kết thúc message trong lần gửi này.

`finally` trả quyền ghi dù thành công hay gặp lỗi. Microsoft quy định không thực hiện đồng thời nhiều send trên cùng `ClientWebSocket`; có thể có một send và một receive song song. Cách dùng một writer ở source phù hợp với [mô tả đồng thời của ClientWebSocket](https://learn.microsoft.com/en-us/dotnet/api/system.net.websockets.clientwebsocket?view=net-10.0#remarks).

Hoàn tất gửi lên socket chưa phải xác nhận motor đã nhận hoặc quay. Đường lệnh topic này không có response ứng với từng lệnh như service bài 03.

## 6. Gateway Python bóc chuỗi và chuyển cho phần kiểm tra

Trong [dashboard_server.py](../scripts/dashboard_server.py), node tạo subscription:

```python
self.create_subscription(String, '/dashboard/drive', self.leased_command, 1)
```

Nhắc bài 02: kiểu `String`, tên topic, callback `leased_command`. Khi ROS xử lý message, nó gọi callback với `msg`.

Đoạn nhận:

```python
if len(msg.data) > 1024: raise ValueError()
data = json.loads(msg.data)
if not isinstance(data, dict): raise ValueError()
self.drive.receive(data, time.monotonic(), not bool(self.drive_reason()))
```

`msg.data` đã là chuỗi bên trong, không còn nguyên lớp bao `op/topic/msg`. Rosbridge xử lý lớp bao trước khi gateway nhận message ROS.

`json.loads` biến chuỗi thành dictionary Python. `isinstance(data, dict)` kiểm cấu trúc đúng kiểu bảng tên–giá trị. Hạn chế chiều dài và xử lý lỗi giúp gateway không nhận tùy ý một chuỗi không đúng hợp đồng.

Cuối cùng, callback giao dictionary cho `DriveLease.receive()`, kèm thời gian Pi và tình trạng hệ thống. **Nhận được dữ liệu không có nghĩa chấp nhận mục tiêu.** Bước kiểm lease/client/held được đọc ở bài 07.

## 7. Hai topic giống tên một phần nhưng khác nhiệm vụ

```text
C#
 │ WebSocket, JSON lớp bao rosbridge
 ▼
rosbridge trên Pi
 │ /dashboard/drive, kiểu String chứa JSON ứng dụng
 ▼
dashboard_server.leased_command()
 │ Kiểm tra và lưu mục tiêu qua DriveLease
 ▼
dashboard_server.tick(), timer riêng
 │ /cmd_vel, kiểu TwistStamped
 ▼
diff_cont
```

`/dashboard/drive` là đầu vào yêu cầu lái của gateway; `/cmd_vel` là đầu ra vận tốc thân xe cho controller. C# hiện không bỏ qua gateway để phát trực tiếp `/cmd_vel`.

Topic cũ `/dashboard/cmd_vel` vẫn có subscriber trong source, nhưng callback `command()` hiện trip và khóa chạy; không phải đường phát lệnh chạy chính của giao diện này. Đừng chọn topic chỉ dựa trên chữ `cmd_vel` trông quen.

## 8. Dữ liệu về C# đi trên cùng kết nối

`ReceiveAsync()` đọc đến khi message WebSocket hoàn chỉnh, phân tích JSON, rồi xét `op`:

- `publish`: lấy tên topic và `msg`, phát sự kiện `Published` cho phần UI.
- `service_response`: dùng `id` tìm công việc `CallAsync()` đang chờ.
- `status` mức lỗi: chuyển thông báo cho phần giao diện.

Buffer đọc 65.536 byte không có nghĩa mọi message chỉ được tối đa 65.536 byte. Vòng nhận ghép các phần bằng `MemoryStream`; source giới hạn một message tổng cộng ở 32 MB.

`MainWindow` đăng ký `Published` rồi đưa xử lý về Dispatcher của UI trước khi `Receive(topic,msg)` cập nhật control. **Luồng nhận mạng** và **việc vẽ giao diện** được tổ chức riêng, còn nội dung vẽ map học ở bài 23.

Trong `SubscribeAsync()`, `throttle_rate` đặt mức giãn nhịp dữ liệu về giao diện tính bằng ms. Ví dụ `/map` dùng 2000 ms trong source. Điều đó không tự hạ nhịp chạy SLAM hay PI xuống 0,5 Hz; nó giảm tải phía hiển thị/truyền về client.

## 9. Theo dấu và tự kiểm tra

```text
Ví dụ W: (0.10, 0.0, held=true)
  → Serialize nội dung có lease/client
  → Bọc op=publish, topic=/dashboard/drive
  → SendAsync ghi WebSocket
  → rosbridge tạo String trên topic ROS
  → leased_command giải mã msg.data
  → DriveLease kiểm tra trước khi đổi mục tiêu
```

1. `/dashboard/drive` truyền `TwistStamped` hay `String` trong source hiện tại?
2. Vì sao Python chỉ `json.loads(msg.data)` mà không cần tự bóc `op/topic` nữa?
3. WebSocket còn mở có chứng minh gateway sẽ nhận lệnh chạy không?
4. Gửi thành công lên socket có chứng minh encoder đã đo được tốc độ đích không?

<details>
<summary>Đối chiếu</summary>

1. `String`, trường `data` chứa JSON ứng dụng. `/cmd_vel` phía sau mới dùng `TwistStamped`.
2. Rosbridge đã xử lý lớp giao thức ngoài và đưa phần `msg` thành bản tin ROS.
3. Không; còn kiểm lease, owner, trạng thái held và tình trạng hệ thống.
4. Không; số đo thật phải về qua đường encoder/phản hồi.

</details>

Giữ ba ý: **WebSocket là kết nối mạng; rosbridge chuyển thao tác vào ROS; gateway mới quyết định có sử dụng nội dung lệnh hay không**.

[Tiếp bài 07: Vì sao nối mạng rồi vẫn chưa được chạy? →](10_bai_07_quyen_dieu_khien_lease.md)
