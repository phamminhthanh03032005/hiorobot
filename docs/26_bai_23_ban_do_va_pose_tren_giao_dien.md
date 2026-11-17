# Bài 23 — Bản đồ và vị trí xe đi từ Pi lên màn hình Windows

[← Bài 22](25_bai_22_slam_va_ban_do.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 24 →](27_bai_24_luu_ban_do_va_pose_graph.md)

**Câu hỏi:** C# lấy x/y của xe ở đâu? Vì sao ô bản đồ tính bằng mét nhưng màn hình lại dùng pixel? Phóng to hình có làm vị trí xe chính xác hơn không?

Ở bài 22, SLAM đã tạo `/map` và TF `map → odom`; EKF giữ TF `odom → base_link`. Bài này theo hai đầu ra ấy tới Windows. Có thể đọc **mục 1–5: dữ liệu qua mạng**, rồi **mục 6–11: tọa độ và cách vẽ**.

## 1. Các file cần đọc

| File | Hàm/phần chính | Chạy ở đâu? |
| --- | --- | --- |
| [dashboard_server.py](../scripts/dashboard_server.py) | `report()`, `state()` | Pi: lấy pose từ TF, phát trạng thái |
| [RosbridgeClient.cs](../dashboard/HiorobotDashboard/RosbridgeClient.cs) | `SubscribeAsync()`, `ReceiveAsync()` | Windows: nhận message qua WebSocket |
| [MainWindow.xaml.cs](../dashboard/HiorobotDashboard/MainWindow.xaml.cs) | `Receive()`, `SetPose()`, `ApplyStatus()`, `Tick()` | Windows: phân loại dữ liệu, cập nhật màn hình |
| [MapGeometry.cs](../dashboard/HiorobotDashboard/MapGeometry.cs) | `Pose2`, `GridMap.Parse()`, `Compose()` | Windows: đọc pose/map và tính hình học |
| [MapView.cs](../dashboard/HiorobotDashboard/MapView.cs) | `SetMap()`, `Screen()`, `OnRender()` | Windows: vẽ bitmap, xe và vệt đường |

Nhắc [bài 06](09_bai_06_websocket_rosbridge.md): Windows không cần tự tham gia DDS như một node ROS gốc. `rosbridge` chuyển message ROS thành các gói JSON qua WebSocket cho ứng dụng.

```mermaid
flowchart TD
    A["SLAM: /map"] --> D["rosbridge trên Pi"]
    B["TF: map đến odom đến base_link"] --> C["Gateway.report: /dashboard/pose"]
    C --> D
    D -->|"WebSocket / JSON"| E["RosbridgeClient.ReceiveAsync"]
    E --> F["MainWindow.Receive"]
    F --> G["GridMap.Parse: lưới thành pixel"]
    F --> H["Pose2.FromJson: x, y, yaw"]
    G --> I["MapView: cùng một phép đổi mét ra màn hình"]
    H --> I
```

## 2. Pi tìm pose thân xe theo map

Trong `report()`:

```python
transform = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
```

Nhắc [bài 15](18_bai_15_he_toa_do_va_tf.md): **pose** là vị trí và hướng của một frame so với frame khác; **TF** lưu các quan hệ ấy. Lời gọi này xin quan hệ để biểu diễn `base_link` trong `map`, ghép qua chuỗi TF đang có.

`rclpy.time.Time()` mặc định biểu diễn mốc 0. Với API tra TF này, 0 yêu cầu transform mới nhất có thể tra được trong chuỗi, không yêu cầu pose tại đầu năm hay lúc bật xe. Quy ước được ghi trong [source `Buffer.lookup_transform()` của tf2](https://github.com/ros2/geometry2/blob/jazzy/tf2_ros_py/tf2_ros/buffer.py).

Gateway kiểm timestamp transform: tuổi phải trong khoảng từ `−0.1` đến `1.0` s so với giờ ROS trên Pi. Nếu đang `busy`, chưa tra được chuỗi, hoặc dữ liệu ngoài khoảng chấp nhận thì không xuất pose ở lần đó.

Sau đó nó chép translation và rotation vào `PoseStamped`, phát `/dashboard/pose`. **PoseStamped** là pose kèm header chứa timestamp và frame. Gateway không tự tích phân vận tốc C# để tạo x/y cho tuyến xe thật này.

## 3. Tại sao có vận tốc nhưng chưa có vị trí trên map?

Windows nhận các dữ liệu theo nhánh khác nhau:

| Topic | UI dùng phần nào? |
| --- | --- |
| `/odometry/filtered` | `twist.twist.linear.x` để hiện vận tốc |
| `/imu/ekf` | `angular_velocity.z` để hiện tốc độ quay |
| `/ultrasonic/range` | `range` để hiện khoảng cách |
| `/dashboard/pose` | Pose trong frame map để hiện x/y/yaw và vẽ xe |
| `/map` | Lưới bản đồ để vẽ môi trường |
| `/dashboard/status` | Trạng thái, mode, generation, quyền lái, danh sách map |

EKF có thể đang chạy và phát vận tốc trong khi SLAM chưa tạo được quan hệ `map → odom` dùng được. Lúc ấy ô vận tốc có số nhưng pose theo map chưa có. Không nên lấy x/y của một frame khác điền vào cho màn hình “đỡ trống”.

`/dashboard/status` là message `String` có JSON bên trong `data`. `/dashboard/pose` và `/map` có cấu trúc message riêng được rosbridge biểu diễn thành JSON. Đây là ví dụ thực của phân biệt **khuôn message** với **nội dung một chuỗi JSON**, đã học ở bài 03.

## 4. Nhận WebSocket xong, ai sửa các control WPF?

`RosbridgeClient.ReceiveAsync()` ghép các phần WebSocket đến khi hết một message, đọc JSON rồi phát sự kiện `Published(topic,msg)` khi `op="publish"`. Networking và xử lý hình học nằm ở các lớp khác nhau.

Khi nối sự kiện, `MainWindow` dùng:

```csharp
next.Published+=(topic,msg)=>Dispatcher.BeginInvoke(()=>
{
    if(client!=next||closing)return;
    try{Receive(topic,msg);}catch(Exception ex){TxtAction.Text="Dữ liệu chưa hợp lệ: "+ex.Message;}
});
```

**Thread**, hay luồng thực thi, là một tuyến chạy công việc trong chương trình. **UI thread** phụ trách control giao diện. `Dispatcher.BeginInvoke` gửi việc cập nhật sang luồng UI thay vì sửa trực tiếp control từ luồng nhận mạng. Đây là cơ chế của [mô hình luồng WPF](https://learn.microsoft.com/en-us/dotnet/desktop/wpf/advanced/threading-model).

`client!=next` bỏ sự kiện từ một kết nối cũ khi người dùng đã đổi kết nối. `closing` chặn cập nhật lúc cửa sổ đang đóng. Sau đó `Receive()` dùng `switch(topic)` để chuyển tới đúng nhánh dữ liệu.

## 5. Từ quaternion sang góc yaw để hiển thị

ROS biểu diễn orientation bằng **quaternion**, gồm bốn thành phần `x,y,z,w`. Đây là cách mã hóa phép quay; `z` của quaternion không phải trực tiếp góc yaw, và cũng không phải gyro Z ở bài 19.

Trong `Pose2.YawOf()`:

```csharp
return Math.Atan2(2*(w*z+x*y), 1-2*(y*y+z*z));
```

Với quaternion hợp lệ biểu diễn quay quanh Z, `q=(0,0,sin(ψ/2),cos(ψ/2))`. Ví dụ quay trái 90° có `q≈(0,0,0.707107,0.707107)`; công thức cho yaw gần `π/2 rad`. `Atan2` xác định góc có xét đúng phần tư, trả góc trong khoảng quanh `−π…π`.

`Pose2.FromJson()` đọc position X/Y và yaw này. `SetPose()` lưu các số theo mét/radian, rồi mới đổi `yaw×180/π` để hiện độ trên nhãn.

Định dạng `F3` cho x/y nghĩa là in ba chữ số sau dấu thập phân. Nó không chứng minh định vị chính xác đến 1 mm. Hiển thị và độ chính xác đo là hai việc riêng.

## 6. `GridMap.Parse()`: từ ô lưới đến màu

Nhắc [bài 22](25_bai_22_slam_va_ban_do.md): map gồm kích thước, resolution, origin và mảng occupancy. Hàm đọc yêu cầu frame map, kích thước dương, resolution hữu hạn/dương, số ô đúng `width×height`; còn có giới hạn 16 triệu ô.

`data` thường là mảng JSON các số. Code còn nhận chuỗi base64 cho biến thể bridge; khi đó nó diễn giải byte thành số nguyên có dấu để byte 255 có thể mang nghĩa occupancy `−1`.

Phép chọn màu thực:

```csharp
byte shade=value<0 ? (byte)75 : value>=65 ? (byte)15 :
           value<=19 ? (byte)228 : (byte)(228-value*2);
```

`? :` là cách chọn kết quả theo điều kiện. Tại đây ô chưa biết dùng xám 75, vật cản dùng màu gần đen 15, trống dùng màu sáng 228; mức giữa có cách tô trung gian. Ba kênh B/G/R nhận cùng `shade`, alpha bằng 255 nên không trong suốt.

Đó là **quy tắc vẽ**. Tô một ô sáng hơn không thay đổi ước lượng SLAM hoặc làm vùng chưa biết trở thành vùng đã đo an toàn.

## 7. Vì sao phải đảo thứ tự hàng?

Trong lưới map, hàng tăng theo +Y địa phương. Ảnh màn hình có hàng đầu ở trên. Source tính vị trí pixel:

```csharp
int p=((h-1-i/w)*w+i%w)*4;
```

`i/w` chia nguyên để lấy hàng, `i%w` lấy cột. `h−1−hàng` đảo thứ tự hàng; nhân 4 vì mỗi pixel có bốn byte BGRA.

Ví dụ lưới 2×2, mảng ROS là `[0,100,-1,50]`:

```text
Theo tọa độ lưới:             Bitmap, hàng trên trước:
hàng Y=1:  −1   50           [75, 128]
hàng Y=0:   0  100           [228, 15]
```

Không được thêm một lần đảo hàng tùy ý ở nơi khác chỉ vì thấy Y màn hình hướng xuống. Parser chuyển hàng lưới thành hàng ảnh; renderer đặt chính ảnh đó vào không gian map theo origin và hướng của nó.

## 8. Resolution và origin đặt bản đồ ở đâu?

**Resolution** là mét mỗi ô, còn **origin** là pose của gốc lưới trong map. Một lưới rộng 400 ô, cao 200 ô, resolution 0.025 m/ô có kích thước hình học 10×5 m.

Nếu origin `(-2,-1,0)` thì miền lưới trải từ x=−2 đến 8, y=−1 đến 4; tâm ở `(3,1.5)`. Nó không bắt buộc có góc dưới tại `(0,0)`.

Với ô cột `c`, hàng `r`, tọa độ **tâm ô trong trục lưới** là:

```text
x_local = (c+0.5)×resolution
y_local = (r+0.5)×resolution
```

Muốn sang map phải quay/dịch theo origin. `Pose2.Compose()` thực hiện quan hệ đã học ở bài 15:

```csharp
public Pose2 Compose(Pose2 local) => new(
    X+Math.Cos(Yaw)*local.X-Math.Sin(Yaw)*local.Y,
    Y+Math.Sin(Yaw)*local.X+Math.Cos(Yaw)*local.Y,
    Math.Atan2(Math.Sin(Yaw+local.Yaw), Math.Cos(Yaw+local.Yaw)));
```

Ví dụ origin `(1,2,π/2)`, một điểm local `(2,0)` thành điểm map `(1,4)`. Code tính cả origin quay, không chỉ cộng hai số offset x/y.

## 9. `Screen()`: mét thành tọa độ vẽ

```csharp
private Point Screen(double x,double y) => new(
    ActualWidth/2+pan.X+(x-centreX)*scale,
    ActualHeight/2+pan.Y-(y-centreY)*scale);
```

`centreX/Y` chọn điểm map nằm giữa màn hình, `pan` là độ kéo hình, `scale` là số đơn vị vẽ trên một mét. Trong WPF đây là đơn vị giao diện độc lập DPI; ở mức hình dung có thể coi như pixel logic.

Ví dụ khung vẽ 800×600, tâm map đang nhìn `(0,0)`, pan bằng 0, scale=50: pose `(1,2)` thành vị trí vẽ `(450,200)`. Dấu trừ ở công thức Y làm phía +Y của map đi lên màn hình.

`OnRender()` dùng cùng quan hệ tọa độ cho ảnh bản đồ, vệt đường và robot. Khi vẽ bitmap, nó ghép resolution, phép quay origin và độ dịch; khi vẽ xe, nó quay hình theo `−yaw×180/π` để phù hợp trục màn hình.

**Zoom** đổi `scale`; **pan** đổi `pan`; **Fit** chọn tâm/tỷ lệ để nhìn map vừa khung. Chúng không sửa resolution, pose ROS hay graph SLAM. Hình xe còn được giới hạn kích thước hiển thị để dễ nhìn, nên không dùng thước đo thân biểu tượng làm phép đo cơ khí.

## 10. Dữ liệu mới, dữ liệu đúng và dữ liệu phiên mới

Gateway gọi `report()` mỗi 0.5 s. UI đăng ký pose với throttle 200 ms và map 2000 ms. **Throttle** giới hạn nhịp chuyển tiếp của subscription; nó không làm nguồn pose 2 Hz thành nguồn 5 Hz, và không thay nhịp SLAM nội bộ.

Windows giữ thời điểm **nhận** pose bằng `Stopwatch`. Nếu quá 2 s chưa nhận pose mới, nó xóa số x/y/yaw và tô xe xám. Pi trước đó đã kiểm tuổi timestamp TF bằng đồng hồ ROS. Hai phép kiểm bổ sung nhau, chưa phải phép đo độ chính xác định vị.

Trong `ApplyStatus()`, nếu `generation` đổi, UI gọi `Map.ResetSession()` để xóa map, pose và trail đang giữ. Generation là số phiên SLAM do gateway tăng, không phải số vòng quay bánh. Bài 25 sẽ theo việc đổi phiên.

Vệt đường UI chỉ giữ tối đa 2000 điểm, thêm điểm khi dịch chuyển trên khoảng 2 cm. Nó là lịch sử hiển thị được rút gọn, không phải pose graph SLAM hay bộ dữ liệu chuẩn để tính sai số quỹ đạo.

## 11. Kể lại toàn tuyến

```text
SLAM + EKF → chuỗi TF → gateway tra pose theo map → /dashboard/pose
SLAM → /map
             ↓ rosbridge / WebSocket
C# nhận JSON → Pose2 / GridMap → MapView
             ↓
Ảnh lưới + biểu tượng xe + nhãn số cùng hệ tọa độ map
```

C# đang hiển thị các ước lượng do Pi cung cấp; nó không thay SLAM định vị xe. Chế độ **xem thử** trong UI dùng dữ liệu giả và tự tích phân pose minh họa, nên không dùng chuyển động của demo để chứng minh xe thật đã chạy.

## 12. Tự kiểm tra

1. X/y trên map đến trực tiếp từ trường nào của `/odometry/filtered` trong UI này?
2. Quaternion Z, gyro Z và yaw có phải cùng một loại số không?
3. Map rộng 400 ô, resolution 0.025 m/ô thì rộng bao nhiêu mét?
4. Tăng zoom gấp đôi có giảm sai số định vị xuống một nửa không?
5. Một pose mới nhận có đủ chứng minh xe ở đúng vị trí ngoài đời không?

<details>
<summary>Đối chiếu</summary>

1. Không lấy x/y map trực tiếp từ topic đó; gateway tra TF map–base_link rồi gửi `/dashboard/pose`.
2. Không: thành phần mã hóa phép quay, vận tốc góc và góc hướng là các đại lượng khác nhau.
3. 10 m.
4. Không; chỉ thay tỷ lệ vẽ.
5. Không; mới về thời gian khác với đúng so với tham chiếu vật lý.

</details>

[Tiếp bài 24 — Bấm lưu map tạo bốn file như thế nào?](27_bai_24_luu_ban_do_va_pose_graph.md)
