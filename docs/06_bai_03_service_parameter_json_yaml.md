# Bài 03 — Service, parameter, JSON và YAML trong chương trình xe

[← Bài 02](05_bai_02_node_topic_message.md) · [Lộ trình học](03_lo_trinh_hoc_xe_that.md) · [Bài 04 →](07_bai_04_khoi_dong_he_thong.md)

**Câu hỏi của bài:** Vì sao chương trình gửi vận tốc bằng topic nhưng bấm lưu map lại gọi service? Tham số trong YAML liên quan gì đến các hàm Python?

Bài này đọc trực tiếp source xe thật. PDF là sơ đồ tham khảo thêm; không thay cho việc theo lời gọi hàm và dữ liệu. Chưa cần hiểu thuật toán lưu graph của SLAM.

## 1. Nhắc lại bài 02: gửi dữ liệu liên tục

Trong [dashboard_server.py](../scripts/dashboard_server.py), `tick()` liên tục tạo `TwistStamped` rồi phát `/cmd_vel`. Controller nhận yêu cầu tiến/quay và cập nhật điều khiển.

Với thao tác “lưu map tên `phong_01`”, người dùng lại cần biết: yêu cầu có được xử lý không, có thành công không, nếu lỗi thì lý do gì. Vì vậy chương trình có thêm đường **yêu cầu–phản hồi**.

| Việc | Cách dự án đang dùng | Nội dung |
| --- | --- | --- |
| Cập nhật vận tốc thân xe | Topic `/cmd_vel` | Các message `TwistStamped` mới theo thời gian |
| Yêu cầu lưu/nạp map hoặc mở quyền lái | Service `/dashboard/command` | Một request và một response ứng với lần gọi |
| Chọn nơi lưu map, giới hạn vận tốc | Parameter của node | Giá trị cấu hình được chương trình đọc |

Đây là cách thiết kế của dự án. Topic vẫn có thể được dùng xây dựng giao thức phản hồi riêng, nhưng service đã cung cấp sẵn cấu trúc gọi và trả kết quả. Xem định nghĩa [service của ROS 2](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Basic/About-Services.rst).

## 2. Service có client, server, request và response

- **Client** là bên yêu cầu thực hiện công việc.
- **Server** là bên cung cấp và xử lý dịch vụ.
- **Request** là dữ liệu gửi trong một lần yêu cầu.
- **Response** là kết quả trả về cho lần đó.

Trong xe này, C# phát yêu cầu theo giao thức rosbridge; phía rosbridge tạo lời gọi ROS. Node gateway trên Pi là bên xử lý `/dashboard/command`.

```mermaid
sequenceDiagram
    participant C as Windows C#
    participant R as rosbridge trên Pi
    participant G as dashboard_server
    C->>R: call_service + tên service + args
    R->>G: request kiểu DashboardCommand
    G->>G: request(req, resp) chọn nhánh xử lý
    G-->>R: response: success, message, state_json
    R-->>C: service_response + ID lần gọi
```

`request(req, resp)` ở đây là tên hàm Python được tác giả chọn. Bên trong, `req` chứa yêu cầu nhận được; `resp` là đối tượng phản hồi mà hàm điền rồi trả lại.

## 3. Đọc hợp đồng dữ liệu `.srv`

Mở [srv/DashboardCommand.srv](../srv/DashboardCommand.srv). Bỏ các comment, nội dung là:

```text
string action
string map_name
float64 x
float64 y
float64 yaw
---
bool success
string message
string state_json
```

Dấu `---` phân cách request ở trên và response ở dưới. File này **định nghĩa kiểu**, không tự thực hiện lưu file. Khi build, công cụ ROS tạo các lớp dữ liệu cho những ngôn ngữ sử dụng.

| Trường | Cách hiểu |
| --- | --- |
| `action` | Tên thao tác, ví dụ `list`, `save`, `mapping`, `localization`, `drive_enable` |
| `map_name` | Tên map/prefix không kèm đuôi file |
| `x, y, yaw` | Gợi ý tư thế ban đầu khi nạp localization; mét và radian |
| `success` | Kết quả thao tác ở mức ứng dụng: đúng/sai |
| `message` | Chuỗi mô tả kết quả hoặc lỗi cho người dùng |
| `state_json` | Chuỗi JSON chứa trạng thái để C# cập nhật giao diện |

`string` là chuỗi ký tự; `float64` là số thực 64 bit; `bool` có hai giá trị đúng/sai. Có trường trong request không có nghĩa mọi nhánh đều dùng nó: nhánh `list` không dùng `x,y,yaw`.

## 4. Dòng nào tạo server, dòng nào xử lý yêu cầu?

Trong phần khởi tạo của gateway:

```python
self.create_service(DashboardCommand, '/dashboard/command', self.request,
                    callback_group=self.group)
```

Ba thông tin đầu là **kiểu service**, **tên service**, **hàm callback**. Nhắc bài 02: callback là hàm được framework gọi khi có sự kiện phù hợp. `callback_group` phục vụ điều phối callback; chưa cần phân tích cơ chế nhiều luồng trong bài này.

Khi có request, ROS gọi:

```python
def request(self, req, resp):
```

Phần đầu hàm dùng một khóa thao tác:

```python
if not self.operation.acquire(blocking=False):
    resp.success, resp.message = False, 'Dang xu ly lenh truoc; vui long cho.'
    resp.state_json = json.dumps(self.state())
    return resp
```

`acquire()` thử lấy khóa; `blocking=False` nghĩa là không đứng chờ khóa. Nếu một thao tác khác đang xử lý, server trả lỗi bận cho lần gọi mới. Việc này giúp tránh hai yêu cầu cùng lúc đổi phiên hoặc ghi map.

Các nhánh bên trong đọc `req.action`. Ví dụ nhánh ngắn:

```python
elif req.action == 'list':
    resp.message = 'Da doc danh sach map tren Pi.'
```

Sau nhánh hợp lệ, hàm đặt `resp.success = True`. Nếu xảy ra lỗi được bắt trong `except`, nó đặt `False` cùng mô tả lỗi.

Đặc biệt, hàm có `finally`: phần này vẫn chạy sau `try`/`except`, thu dọn trạng thái, gọi `self.drive.trip()`, điền `state_json` và trả khóa. Vì vậy không được chỉ đọc nhánh `list` rồi kết luận lần gọi đó hoàn toàn không tác động trạng thái quyền lái. Cơ chế `trip()` sẽ giải thích ở bài 07.

## 5. C# tạo request và nhận response thế nào?

Trong [MainWindow.xaml.cs](../dashboard/HiorobotDashboard/MainWindow.xaml.cs), nút lưu gọi:

```csharp
private async void Save_Click(object sender,RoutedEventArgs e)
    => await Action("save");
```

`=>` ở đây là cách viết gọn thân hàm. `Action("save")` là **hàm C# của ứng dụng**, không phải một ROS Action. Hàm `Action()` chuẩn bị dữ liệu rồi gọi `client.CallAsync(...)`.

Trong [RosbridgeClient.cs](../dashboard/HiorobotDashboard/RosbridgeClient.cs), đoạn gửi yêu cầu:

```csharp
await SendAsync(new { op = "call_service", id, service = "/dashboard/command",
    type = "hiorobot/srv/DashboardCommand", timeout = 60.0,
    args = new { action, map_name = name, x, y, yaw } });
```

`new { ... }` tạo đối tượng chứa các thuộc tính để chuyển thành JSON. `args` khớp các trường request trong `.srv`. `id` là mã lần gọi, dùng ghép đúng response với công việc đang chờ.

`async`/`await` cho phép chờ một công việc hoàn tất mà không cần viết một vòng lặp chờ liên tục trong hàm UI. Nó không tự chứng minh server đã thành công. `CallAsync()` chỉ hoàn tất khi nhận kết quả hoặc lỗi/quá hạn được xử lý.

Sau đó `Action()` đọc:

```csharp
bool success=result.GetProperty("success").GetBoolean();
```

Đây là cờ của ứng dụng trong `.srv`. Nó khác trạng thái WebSocket đã kết nối, và khác cờ `result` ở lớp bao giao thức rosbridge. Kết nối thành công chỉ chứng minh đường truyền mở; response thành công mới là kết quả thao tác mà chương trình báo về.

Service được ROS định hướng cho yêu cầu có kết quả hữu hạn; công việc dài cần tiến độ/hủy có cơ chế Action riêng. Dự án hiện dùng service cho quản lý phiên/map với thời gian chờ có giới hạn. Nếu client hết hạn chờ, không suy ra mọi thao tác trên Pi tự rollback; khi học lưu map sẽ kiểm các file thực tế.

## 6. Parameter: giá trị cấu hình gắn với node

Nhắc bài 02: node là thành phần xử lý. **Parameter** là giá trị cấu hình gắn với node đó, ví dụ thư mục map hoặc trần vận tốc. Cơ chế này được mô tả trong [ROS 2 Parameters](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Basic/About-Parameters.rst).

Gateway khai báo rồi đọc:

```python
self.declare_parameter('max_linear', 0.35)
self.max_linear = float(self.get_parameter('max_linear').value)
```

Đọc từng bước:

1. `declare_parameter` khai báo tên `max_linear` và giá trị mặc định `0.35`.
2. Cấu hình khi khởi động có thể cung cấp giá trị khác.
3. `get_parameter(...).value` đọc giá trị có hiệu lực.
4. Chương trình đổi sang `float` và lưu vào biến `self.max_linear`.

Biến Python và parameter không phải cùng một đối tượng tự đồng bộ mãi. Đoạn hiện tại đọc vào biến lúc khởi tạo, rồi tạo `DriveLease` bằng giá trị đó. Chỉ sửa parameter lúc đang chạy không bảo đảm những biến/đối tượng đã tạo được cập nhật theo; phải xem code có xử lý thay đổi hay không.

Một tên `mode` cũng có hai vai trò trong source: parameter chọn chế độ ban đầu, còn `self.mode` là trạng thái chương trình được cập nhật khi chuyển phiên. Đừng mặc định chúng luôn cùng đổi chỉ vì tên giống nhau.

## 7. JSON và YAML là cách biểu diễn dữ liệu

JSON/YAML không phải node, topic hay service. Chúng là các định dạng ghi dữ liệu thành văn bản.

Ví dụ JSON minh họa phần request lưu map:

```json
{"action":"save","map_name":"phong_01","x":0.0,"y":0.0,"yaw":0.0}
```

JSON dùng cặp tên–giá trị, dấu ngoặc và kiểu như số/chuỗi/boolean. Trong Python, dữ liệu tương ứng thường là dictionary, gần giống bảng tra theo tên:

```python
data = json.loads(msg.data)
```

`loads` chuyển **chuỗi JSON → đối tượng Python**. Chiều ngược lại:

```python
resp.state_json = json.dumps(self.state(), ensure_ascii=False)
```

`dumps` chuyển **đối tượng Python → chuỗi JSON**. `ensure_ascii=False` giúp giữ các ký tự tiếng Việt trong chuỗi kết quả.

YAML thường xuất hiện trong file cấu hình. Ví dụ có thật trong [real_controllers.yaml](../config/real_controllers.yaml):

```yaml
controller_manager:
  ros__parameters:
    update_rate: 30
    use_sim_time: false
```

Thụt dòng thể hiện lồng nhau. Đọc là: phần của node `controller_manager`, trong đó có các parameter `update_rate` và `use_sim_time`.

Trong `start_session()`, gateway gọi `yaml.safe_load(...)` để đọc cấu hình SLAM thành đối tượng Python, chỉnh các giá trị cần cho phiên rồi `yaml.safe_dump(...)` ra YAML tạm. YAML chỉ có tác dụng khi chương trình thực sự nạp nó; tạo file không tự khởi động node.

## 8. Gắn ba khái niệm vào cùng tình huống

```text
Parameter maps_dir: nơi Pi sẽ lưu map
                   │
C# bấm Lưu ── service request: save, phong_01
                   │
Gateway đọc req.action, dùng cấu hình và trạng thái đang có
                   │
Xử lý lưu map (chi tiết ở bài 24)
                   │
Service response: success + message + state_json
                   │
C# nhận phản hồi và cập nhật UI
```

Trong thời gian đó, đường topic `/cmd_vel` vẫn có timer riêng; quản lý trạng thái bận/quyền chạy quyết định nó phát mục tiêu nào. Không coi request lưu map là một message vận tốc nữa.

## 9. Tự kiểm tra

1. Dấu `---` trong `.srv` phân cách hai phần nào? Nó có tự gọi hàm lưu file không?
2. `/dashboard/command`, `DashboardCommand` và `request()` khác vai trò thế nào?
3. `declare_parameter('max_linear', 0.35)` có phát lệnh chạy 0,35 m/s không?
4. `json.loads` và `json.dumps` đi theo hai chiều nào?

<details>
<summary>Đối chiếu sau khi tự trả lời</summary>

1. Request và response; `.srv` chỉ định nghĩa hợp đồng dữ liệu.
2. Tên service, kiểu service, callback Python xử lý yêu cầu.
3. Không; đó là khai báo giá trị cấu hình mặc định, còn chạy cần qua luồng lệnh.
4. Chuỗi JSON → đối tượng Python; đối tượng Python → chuỗi JSON.

</details>

Ba ý giữ lại: **topic mang luồng bản tin; service mang yêu cầu–phản hồi; parameter cung cấp cấu hình**. JSON/YAML là cách biểu diễn dữ liệu được dùng trong các luồng đó.

[Tiếp bài 04: Một lần start mở những chương trình nào? →](07_bai_04_khoi_dong_he_thong.md)
