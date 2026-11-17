# Bài 24 — Lưu bản đồ: service, ảnh PGM/YAML và pose graph

[← Bài 23](26_bai_23_ban_do_va_pose_tren_giao_dien.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 25 →](28_bai_25_nap_map_va_dinh_vi_lai.md)

**Câu hỏi:** Bấm “Lưu map” trên Windows thì file nằm ở đâu? Vì sao một map có bốn file? Có ảnh bản đồ rồi thì đã đủ nạp định vị lại chưa?

Bài 23 đã có bản đồ đang hiển thị. Bài này chuyển từ dữ liệu trong RAM thành dữ liệu lưu trên Pi. Chia hai lượt nếu cần: **mục 1–6: lệnh lưu và graph**, **mục 7–11: ảnh lưới, metadata và kết quả**.

## 1. Các file và toàn bộ đường đi

| File | Hàm/phần cần đọc |
| --- | --- |
| [MainWindow.xaml.cs](../dashboard/HiorobotDashboard/MainWindow.xaml.cs) | `Save_Click()`, `Action()` |
| [RosbridgeClient.cs](../dashboard/HiorobotDashboard/RosbridgeClient.cs) | `CallAsync()`, nhánh `service_response` |
| [DashboardCommand.srv](../srv/DashboardCommand.srv) | Request và response của lệnh dashboard |
| [dashboard_server.py](../scripts/dashboard_server.py) | `request()` nhánh save, `await_service()`, `map_prefix()`, `write_grid()` |

```mermaid
flowchart TD
    A["C#: Save_Click / Action(save)"] --> B["RosbridgeClient.CallAsync"]
    B -->|"WebSocket: call_service"| C["rosbridge"]
    C --> D["Pi: /dashboard/command"]
    D --> E["DashboardServer.request: kiểm điều kiện, giữ grid, dừng lệnh"]
    E --> F["SLAM serialize_map: .posegraph và .data"]
    F --> G["validate_graph: kiểm cặp file"]
    G --> H["write_grid: .pgm và .yaml"]
    H --> I["Response success/message/state_json về C#"]
```

**Service** là trao đổi yêu cầu–kết quả, nhắc [bài 03](06_bai_03_service_parameter_json_yaml.md). Topic phù hợp dòng đo liên tục; lưu map cần biết thao tác có hoàn tất nên dùng service.

## 2. Bốn file có cùng prefix nhưng khác nhiệm vụ

**Prefix** là phần đường dẫn chung chưa gắn đuôi. Ví dụ giả sử chọn tên `phong_A`, thư mục map trên Pi là `~/hiorobot_ws/maps`:

```text
.../maps/phong_A.posegraph
.../maps/phong_A.data
.../maps/phong_A.pgm
.../maps/phong_A.yaml
```

| Cặp file | Chứa gì về mặt chức năng? | Dùng trong tuyến nào? |
| --- | --- | --- |
| `.posegraph` + `.data` | Đồ thị pose và dữ liệu được SLAM Toolbox serialize | Nạp lại bằng localization của SLAM Toolbox trong dự án |
| `.pgm` + `.yaml` | Ảnh lưới và metadata đặt ảnh theo đơn vị/toạ độ | Xem, kiểm tra, trao đổi map theo định dạng lưới |

**Serialize** là chuyển cấu trúc đang dùng trong bộ nhớ sang dạng lưu/truyền được. Graph chứa quan hệ quan sát/pose cần cho thư viện; không thể suy ngược đầy đủ graph chỉ từ một ảnh tường.

File nằm trên **Pi**, vì gateway và SLAM ghi file ở đó. Bấm nút trên Windows không đồng nghĩa đã tải bộ map vào thư mục ứng dụng Windows hay đưa map lên GitHub.

## 3. `Action("save")`: làm gì trước khi gọi service?

UI bỏ thao tác nếu đang demo, đã có một operation, hoặc chưa kết nối. Với thao tác thật, nó đặt `operation=true`, xóa hướng đang giữ, khóa control lái rồi gửi vận tốc 0 trước khi gọi service.

```csharp
await SendVelocity(0,0);
var result=await client.CallAsync(action,MapName.Text.Trim(),x,y,yaw*Math.PI/180);
```

Với save, x/y/yaw được khởi tạo bằng 0 và không dùng làm vị trí lưu map. Các trường đó phục vụ localization ở bài 25.

`await` chờ kết quả bất đồng bộ mà không cần giữ UI thread đứng yên bằng một vòng chờ. Trong `CallAsync()`, một `id` riêng được gắn với yêu cầu; `ReceiveAsync()` dùng đúng id của response để hoàn thành lời gọi đang chờ. Nhắc bài 06 về JSON giao thức rosbridge.

Hai mức kết quả cần phân biệt: rosbridge xử lý được lời gọi service, và response ứng dụng có `success=true`. Một service được gọi thành công về mặt giao tiếp vẫn có thể trả `success=false` vì map chưa tồn tại hoặc tên bị trùng.

## 4. `request(save)`: kiểm trạng thái và giữ snapshot lưới

Gateway chỉ cho một operation chính chạy mỗi lần qua `self.operation.acquire(blocking=False)`. Nếu đang có thao tác khác, nó trả ngay thông báo bận.

Trong nhánh save, code kiểm đang có SLAM active, có `self.map`, không bận và mode là `mapping`. Sau đó:

```python
grid = self.map
# ... sau các kiểm tra ...
self.busy, self.target, self.last_command = True, (0.0, 0.0), 0.0
```

`grid` giữ tham chiếu tới message lưới dùng cho lần lưu này. Đặt busy làm điều kiện lái không đạt; `self.tick()` được gọi để xuất lệnh dừng. Không chỉ có C# tự khóa nút: phía Pi cũng giữ trạng thái cho thao tác.

`busy` không phải lời gọi pause thuật toán SLAM. Hai cặp file được ghi nối tiếp; đây **không phải giao dịch nguyên tử đồng bộ toàn bộ graph với một grid tại đúng cùng timestamp**. Source lấy grid ở đầu thao tác rồi serialize graph sau đó. Đừng mô tả như bốn file luôn là một snapshot đồng thời tuyệt đối.

## 5. Tên map được kiểm thế nào?

Nếu không nhập tên, code sinh tên theo mẫu `room_YYYYMMDD_HHMMSS` bằng giờ hệ thống Pi. Nếu có tên, `map_prefix()` yêu cầu:

```python
re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,95}', name)
```

**Biểu thức chính quy** là mẫu kiểm chuỗi. Mẫu này chấp nhận 1–96 ký tự: ký tự đầu là chữ ASCII hoặc số; các ký tự sau có thể thêm `_` và `-`. Ví dụ `phong_A-01` được; `phòng 1`, `a.pgm`, `../map` không theo hợp đồng tên này.

Hàm ghép tên bên trong `maps_dir`, kiểm đường dẫn sau resolve không đi ra ngoài thư mục. Trước khi ghi, nếu một trong bốn đuôi đã có file, nhánh save từ chối tên đó. Nó không âm thầm ghi đè map cũ.

## 6. Lưu graph bằng service của SLAM Toolbox

```python
request = SerializePoseGraph.Request(filename=str(prefix))
result = self.await_service(self.serialize, request)
if result.result != 0:
    raise RuntimeError('SLAM khong ghi duoc pose graph.')
self.validate_graph(prefix, [0, 0, 0])
```

`self.serialize` là client của `/slam_toolbox/serialize_map`. Đây là service khác với `/dashboard/command`: C# gọi gateway; gateway gọi tiếp SLAM.

Trong hợp đồng [SerializePoseGraph.srv của thư viện](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/srv/SerializePoseGraph.srv), mã kết quả 0 là thành công. `result.result` nghĩa là đọc trường `result` của đối tượng response, không phải gọi hai phép lưu.

`validate_graph()` kiểm hai file `.data` và `.posegraph` có tồn tại và không rỗng. Đối số `[0,0,0]` ở lời gọi kiểm này chỉ đáp ứng hợp đồng kiểm pose của hàm dùng chung; nó **không đưa xe về gốc hay reset vị trí**.

`await_service()` chờ service sẵn sàng tối đa 2 s, gửi request rồi chờ event kết quả với timeout mặc định 30 s. Gateway dùng executor nhiều thread và callback group phù hợp để callback hoàn thành có thể chạy trong khi luồng thao tác đang chờ. Chưa cần thuộc cấu trúc thread, nhưng cần hiểu chờ service khác với chạy công thức SLAM ngay trong Python.

## 7. `write_grid()`: biến occupancy thành ảnh PGM

**Raster** là ảnh chia thành các pixel. **PGM** là định dạng ảnh xám đơn giản. Hàm kiểm kích thước/dữ liệu/resolution rồi đổi các ô của `OccupancyGrid` thành byte màu:

```python
for row in range(h - 1, -1, -1):
    for value in grid.data[row*w:(row+1)*w]:
        pixels.append(205 if value < 0 else round((100 - min(value, 100))*254/100))
```

Giải thích cú pháp đủ dùng:

- `range(h−1,−1,−1)`: duyệt từ hàng cuối về hàng đầu.
- `a:b`: lấy một đoạn mảng, ở đây là cả một hàng lưới.
- Giá trị âm → màu xám 205 cho vùng chưa biết.
- Occupancy 0 → màu 254 gần trắng; occupancy 100 → màu 0 đen.

Đảo hàng có cùng lý do hình học đã học ở bài 23: +Y của lưới đi lên, hàng đầu của ảnh ở phía trên.

Ví dụ dữ liệu giả 2×2 `[0,100,-1,50]`:

```text
Các byte màu sau đảo hàng: [205,127,254,0]
Hàng trên: chưa biết, mức 50
Hàng dưới: trống, vật cản
```

`write_bytes()` ghi header `P5`, width/height, mức màu tối đa 255, rồi các byte ảnh. `P5` chỉ dạng PGM nhị phân; file không phải JSON.

Màu PGM và màu bitmap C# không giống từng byte: UI dùng bảng màu để dễ nhìn, file xuất dùng quy tắc ảnh map. Cả hai vẫn phải giữ đúng quan hệ ô và tọa độ.

## 8. YAML giữ những gì mà ảnh không có?

Ví dụ metadata cho **lưới giả 2×2** nói trên, resolution 0.05, origin `(-1,0,0)`:

```yaml
image: phong_A.pgm
mode: trinary
resolution: 0.05
origin: [-1.0, 0.0, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

`image` dẫn tới ảnh; `resolution` đổi kích thước pixel sang mét; `origin` đặt lưới trong map bằng x/y/yaw. Hai ngưỡng và `mode` mô tả cách diễn giải mức ảnh thành các trạng thái occupancy khi đọc bằng công cụ phù hợp.

Ảnh tự nó không cho biết một pixel là 5 cm hay 50 cm, và góc ảnh tương ứng tọa độ nào. Vì vậy tách `.pgm` khỏi `.yaml` có thể làm mất ngữ cảnh sử dụng của map.

Yaw trong metadata được tính từ quaternion origin bằng `atan2`, cùng quan hệ đã gặp ở bài 23. Nó là góc **gốc lưới**, không nhất thiết là hướng robot lúc bấm lưu.

## 9. Vì sao không dùng luôn service `save_map` của SLAM?

Trong đường nút bấm hiện tại, gateway gọi **`serialize_map`** để lưu graph rồi tự gọi **`write_grid()`** để xuất PGM/YAML từ lưới nó đang giữ. Không có lời gọi `save_map` trong nhánh save này.

Biết tên một service của thư viện chưa đủ để khẳng định nó là đường được dự án dùng. Đây là lý do luôn lần từ handler nút bấm tới nhánh `request()` cụ thể.

## 10. Thành công, timeout và file còn dang dở

Nếu mọi bước đạt, gateway đặt `selected_map`, trả `success=true`, thông báo đã lưu bốn file và gửi `state_json`. C# đọc kết quả, hiện tên map và cập nhật danh sách.

Nếu lỗi ở bước sau, các file đã ghi trước đó có thể vẫn còn; code không rollback cả bốn file thành một nhóm. Timeout chờ kết quả cũng không đủ chứng minh server chưa ghi file. Trước khi thử lại một tên, cần đối chiếu kết quả/đường dẫn và log; nhánh save hiện tại không ghi đè tên đã tồn tại.

Trong `finally`, gateway đưa target về 0, gọi `drive.trip()` và nhả khóa operation. Thao tác kết thúc không phát lại lệnh chạy trước đó; trạng thái quyền lái phải được thiết lập lại theo cơ chế đã học ở bài 07.

Danh sách `maps` trong `state()` tìm `.posegraph` không rỗng và có file `.data`; bước nạp ở bài 25 còn kiểm `.data` không rỗng. “Có trong danh sách” chưa phải kiểm tra đọc graph thành công hay chất lượng map ngoài đời.

## 11. Ba ý cần nhớ

1. Nút trên Windows gửi yêu cầu; Pi mới là nơi thực hiện lưu và giữ file.
2. PGM/YAML là biểu diễn lưới; graph/data là dữ liệu để tuyến SLAM Toolbox hiện tại nạp lại.
3. Lưu được file chứng minh đường lưu hoạt động, chưa chứng minh kích thước và định vị trên map đã chính xác.

## 12. Tự kiểm tra

1. Có ảnh chụp màn hình map thì đã đủ nạp localization của dự án chưa?
2. `filename=str(prefix)` có cần thêm `.posegraph` trong request này không?
3. `validate_graph(prefix,[0,0,0])` có reset odometry không?
4. Vì sao cùng lưới 2×2 mà thứ tự byte ảnh không trùng nguyên thứ tự `grid.data`?
5. Service timeout có bảo đảm chưa file nào được tạo không?

<details>
<summary>Đối chiếu</summary>

1. Chưa; tuyến nạp hiện tại yêu cầu cặp graph/data của SLAM Toolbox.
2. Không; truyền prefix, thư viện tạo các file liên quan theo định dạng của nó.
3. Không; đây là kiểm đầu vào/file, không xuất lệnh reset pose.
4. Phải đổi thứ tự hàng theo quy ước ảnh, đồng thời đổi occupancy thành mức xám.
5. Không; có thể đã ghi một phần hoặc thao tác phía server chưa được xác nhận kết thúc.

</details>

[Tiếp bài 25 — Nạp graph và định vị lại trên map đã lưu](28_bai_25_nap_map_va_dinh_vi_lai.md)
