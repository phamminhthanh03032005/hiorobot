# Bài 25 — Nạp map và định vị lại: pose gợi ý, phiên SLAM và generation

[← Bài 24](27_bai_24_luu_ban_do_va_pose_graph.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 26 →](29_bai_26_cac_tang_dung_va_timeout.md)

**Câu hỏi:** Hôm qua đã lưu map, hôm nay đặt xe lại trong phòng rồi bấm “Nạp map” thì chương trình làm gì? Nó có tự biết xe đang ở đâu? Encoder và EKF có bị khởi động lại không?

Bài 24 đã tạo bộ file. Bài này dùng lại **graph/data** để mở phiên localization. Có thể đọc **mục 1–6: yêu cầu và quá trình chuyển**, sau đó **mục 7–11: định vị, frame và giới hạn**.

## 1. Các file cần mở

| File | Phần quan trọng |
| --- | --- |
| [MainWindow.xaml.cs](../dashboard/HiorobotDashboard/MainWindow.xaml.cs) | `Load_Click()`, `Action()`, `UsePose_Click()`, `ApplyStatus()` |
| [DashboardCommand.srv](../srv/DashboardCommand.srv) | `map_name`, `x`, `y`, `yaw` |
| [dashboard_server.py](../scripts/dashboard_server.py) | `request(localization)`, `validate_graph()`, `start_session()`, `stop_slam()`, `poll_nodes()` |
| [mapper_params_localization.yaml](../config/mapper_params_localization.yaml) | Chế độ và cấu hình localization |
| [launch_real.launch.py](../launch/launch_real.launch.py) | Kiểm đầu vào localization khi mở toàn hệ thống bằng launch |

```mermaid
flowchart TD
    A["C#: tên map và x/y/hướng gợi ý"] --> B["Service /dashboard/command: localization"]
    B --> C["Kiểm prefix, pose hữu hạn, graph/data có dữ liệu"]
    C --> D["Khóa chạy, dừng SLAM cũ, tăng generation"]
    D --> E["YAML phiên: map_file_name và map_start_pose"]
    E --> F["SLAM Toolbox localization"]
    G["Scan LiDAR mới và TF odometry"] --> F
    F --> H["Pose theo map và TF map đến odom"]
    H --> I["Gateway /dashboard/pose và C# vẽ xe"]
```

## 2. Mapping và localization khác nhau ở mục tiêu

**Mapping** xây bản đồ/graph trong khi ước lượng pose. **Localization trên map đã lưu** dùng dữ liệu môi trường đã có để ước lượng pose hiện tại.

SLAM Toolbox localization nạp graph đã serialize, giữ một bộ đệm các scan gần đây để hỗ trợ định vị; các scan rời bộ đệm không làm mở rộng vĩnh viễn bản đồ nền theo kiểu mapping mới. Đây là chế độ dự án chọn, được mô tả trong [phần Localization của thư viện](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/README.md#localization).

Không có AMCL được khởi động trong nhánh localization này. Tên “localization” chỉ mục tiêu định vị; phải xem package/executable để biết thuật toán cụ thể được dùng.

## 3. Pose gợi ý là pose trong map đã chọn

UI yêu cầu x/y theo mét và hướng theo **độ** để người nhập dễ hình dung. Khi gọi service:

```csharp
var result=await client.CallAsync(action,MapName.Text.Trim(),x,y,yaw*Math.PI/180);
```

Yaw gửi sang Pi là **radian**, đúng hợp đồng `.srv`. Ví dụ nhập `(x=1.2, y=-0.4, hướng=90°)` thì Pi nhận `[1.2,-0.4,1.570796...]`.

Đây là ước lượng ban đầu của `map → base_link` trong **map đang nạp**. Nó không phải số count encoder, không phải pose theo odom, và không phải đích muốn xe chạy tới.

**Gợi ý ban đầu** giúp thuật toán biết khu vực cần tìm sự phù hợp giữa scan mới và map. Nó chưa phải phép đo độc lập chứng minh xe đứng chính xác tại tọa độ đó.

## 4. Tên và pose được kiểm trước khi đổi phiên

Trong nhánh service:

```python
prefix = map_prefix(self.maps_dir, req.map_name)
pose = [req.x, req.y, req.yaw]
self.validate_graph(prefix, pose)
self.start_session('localization', prefix, pose)
```

`map_prefix()` kiểm tên và đường dẫn như bài 24. `validate_graph()` cần pose là danh sách đúng 3 số hữu hạn, không nhận boolean thay số; đồng thời hai file `.data`, `.posegraph` phải có và không rỗng.

Chỉ có `.pgm/.yaml` thì không qua được đường nạp này. Hai file graph có kích thước dương cũng chưa chứng minh nội dung hợp định dạng/phiên bản: việc đọc thật do SLAM Toolbox thực hiện sau đó.

Nếu tên/pose sai ngay ở bước kiểm, chương trình chưa gọi `start_session()` để thay SLAM. Nếu lỗi sau khi đã bắt đầu chuyển phiên, phiên cũ có thể đã dừng; không có cơ chế tự rollback toàn bộ phiên về đúng trạng thái trước thao tác.

## 5. Vì sao phải dừng lệnh trước khi nạp?

C# xóa hướng đang giữ và gửi 0 trước khi gọi service. Phía Pi còn tự thực hiện:

```python
with self.lock:
    self.inhibit_motion()
    self.busy, self.target, self.last_command = True, (0.0, 0.0), 0.0
self.tick()
self.stop_slam()
self.tf.clear()
```

`inhibit_motion()` khóa quyền chạy và trip lease. `tick()` xuất lệnh phù hợp với trạng thái đó, tức 0. Nhắc [bài 07](10_bai_07_quyen_dieu_khien_lease.md): không chỉ tin giao diện đã bỏ nút, gateway cũng phải kiểm quyền và thời hạn lệnh.

`stop_slam()` gửi tín hiệu cho **nhóm tiến trình SLAM cũ**, lần lượt thử SIGINT, SIGTERM, SIGKILL với các thời gian chờ. SIGINT cho cơ hội dọn dẹp bình thường; các mức sau phục vụ trường hợp chương trình chưa thoát. File YAML tạm của phiên cũ cũng được dọn.

`self.tf.clear()` chỉ xóa buffer TF của gateway, không phát một lệnh “xóa TF toàn ROS”.

## 6. File YAML phiên được tạo thế nào?

Gateway đọc `mapper_params_localization.yaml`, rồi ghi giá trị thật vào nhóm parameter của SLAM:

```python
values = params['slam_toolbox']['ros__parameters']
if mode == 'localization':
    values.update(map_file_name=str(prefix), map_start_pose=pose)
```

Ví dụ **trích phần cấu hình sau khi bổ sung**, với prefix giả định trên Pi:

```yaml
slam_toolbox:
  ros__parameters:
    mode: localization
    map_file_name: /home/sangnice/hiorobot_ws/maps/phong_A
    map_start_pose: [1.2, -0.4, 1.5707963267948966]
```

Đường dẫn phải là đường thật trên Pi đang chạy; ví dụ này chỉ minh họa cấu trúc. Không thêm đuôi `.posegraph` vào `map_file_name`.

Sau đó gateway mở `localization_launch.py` với file YAML tạm, `use_sim_time=false`, `autostart=true`. Nó không chỉ đổi biến `mode` trong UI rồi giữ nguyên thuật toán mapping đang chạy.

Trong mode mapping mới, source còn loại `map_file_name`, `map_start_pose`, `map_start_at_dock` khỏi parameter phiên để không vô tình dùng gợi ý nạp graph cũ.

## 7. Một số khác biệt trong cấu hình localization

| Parameter | Mapping | Localization | Ý nghĩa cần nhớ |
| --- | --- | --- | --- |
| `mode` | `mapping` | `localization` | Hai nhiệm vụ/chế độ |
| `use_map_saver` | `true` | `false` | Cấu hình dịch vụ lưu lưới của thư viện; không quyết định toàn bộ nút lưu của gateway |
| `enable_interactive_mode` | `true` | `false` | Không bật tính năng chỉnh graph tương tác ở phiên localization này |
| `scan_buffer_size` | `10` | `3` | Cấu hình số scan trong bộ đệm liên quan xử lý |
| `loop_match_minimum_chain_size` | `10` | `3` | Ngưỡng chuỗi cho phần matching tương ứng |
| `scan_topic`, các frame | `/scan`, map/odom/base_link | Giống mapping | Vẫn cần cảm biến/TF đang sống |

Resolution 0.025 m vẫn là kích thước ô lưới, không đổi thành mức chính xác đã được chứng minh chỉ vì chuyển mode.

File localization có ghi chú lịch sử về Gazebo và pose mặc định `[0,0,0]`. Trong tuyến nạp từ dashboard xe thật, `start_session()` **ghi đè bằng pose người dùng gửi**. Vì vậy đọc cấu hình phải theo cả nơi nạp và nơi bổ sung parameter, không chỉ đọc một comment.

## 8. `active` rồi còn phải đợi gì?

`start_session()` chờ tối đa khoảng 30 s để quan sát SLAM active; nếu tiến trình thoát hoặc hết thời gian thì báo lỗi. `poll_nodes()` gọi service lifecycle và kiểm state id 3 để cập nhật `slam_active`.

Trong khi đó SLAM cần scan mới và pose odometry/TF đúng thời điểm để ghép quan sát với graph đã nạp. Nhánh localization của thư viện thực hiện matching gần pose gợi ý rồi tiếp tục cập nhật định vị, xem [source localization](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/src/slam_toolbox_localization.cpp).

Thông báo service thành công nói rằng đường chuyển phiên đã hoàn tất theo các điều kiện của gateway. Nó không phải điểm số xác nhận scan đã khớp map chính xác. Tương tự, có TF mới chỉ chứng minh hiện có ước lượng để trao đổi; muốn biết đúng bao nhiêu cần tham chiếu ngoài, sẽ học ở bài 28.

Pose gợi ý sai quá xa, chọn nhầm map, hành lang lặp giống nhau hoặc môi trường đã thay đổi đều có thể làm matching khó. Đây không phải cam kết “đặt xe ở đâu trong phòng cũng tự tìm đúng mà không cần gợi ý”.

## 9. Vì sao không cần reset encoder và EKF?

Nhắc [bài 22](25_bai_22_slam_va_ban_do.md):

```text
map ── SLAM ──→ odom ── EKF ──→ base_link
```

Khi đổi phiên qua gateway, **base/controller/driver và EKF được giữ chạy**. SLAM mới tính quan hệ map–odom phù hợp với graph và scan hiện tại. Encoder vẫn đo bánh, EKF vẫn ước lượng chuyển động cục bộ.

Ví dụ các trục cùng hướng: EKF đang có `x_odom=5 m`, nhưng pose xe theo map đã chọn là `x_map=1 m`. Quan hệ map–odom có thể dịch tương ứng `−4 m`; không cần đặt số encoder về 0 để làm hai frame nối được.

Nếu tắt cả hệ thống rồi bật lại thì lifecycle driver có bước lấy origin encoder cho phiên mới, đã học ở bài 09. Đó là tình huống khác với chỉ đổi phiên SLAM từ UI.

## 10. Generation giúp UI và callback tránh lẫn phiên

Trong `start_session()`:

```python
self.map, self.slam_active = None, False
self.mode = mode
self.selected_map = prefix.name if prefix else ''
self.generation += 1
```

**Generation** là số thứ tự phiên, không phải tọa độ. C# thấy generation đổi thì xóa map, pose và trail đang giữ, rồi đợi dữ liệu phiên tiếp theo. Nó tránh giữ nguyên hình phiên cũ như thể đang là dữ liệu mới.

Callback hỏi lifecycle còn ghi nhớ generation lúc gửi request. Nếu response SLAM về sau khi đã đổi generation thì không dùng response đó để đánh dấu SLAM mới active. Đây là ví dụ về xử lý kết quả bất đồng bộ tới muộn.

Không phải mọi message ROS đều mang generation này. Cơ chế vẫn cần các bước dọn cache, kiểm timestamp và trạng thái; chỉ thêm một số phiên không tự chứng minh loại được mọi dữ liệu cũ trong mọi hàng đợi.

## 11. Nút “Lấy vị trí hiện tại” có tự biết pose ban đầu đúng không?

`UsePose_Click()` chép pose UI đang có sang các ô gợi ý nếu pose đủ mới. Nó đổi yaw từ radian sang độ cho ô nhập. Đây là thao tác **tiện nhập số**, không phải một thuật toán tái định vị độc lập.

Nếu xe vẫn ở cùng map và ít thay đổi vị trí, pose vừa có có thể là gợi ý hữu ích. Nếu đã nhấc xe sang chỗ khác hoặc chọn map có gốc khác, cần gợi ý theo vị trí thật trong map mới; không được coi ba số vừa chép luôn đúng.

Sau đổi mode, quyền chạy không được tự phục hồi theo phím đang giữ. Thả nút, kiểm trạng thái rồi dùng cơ chế cho phép điều khiển như đã học. Localization cũng chưa tạo đường tự chạy tới một tọa độ.

## 12. Tự kiểm tra

1. Gợi ý `(x,y,yaw)` là đích di chuyển hay ước lượng pose ban đầu?
2. UI nhập 90° thì service nhận yaw khoảng bao nhiêu radian?
3. Vì sao chỉ có PGM/YAML không đủ với đường nạp hiện tại?
4. Đổi phiên SLAM từ UI có gọi reset encoder/EKF không?
5. `success=true` của lệnh nạp có chứng minh định vị đạt sai số vài cm không?

<details>
<summary>Đối chiếu</summary>

1. Ước lượng pose ban đầu theo map được chọn.
2. `π/2≈1.570796` rad.
3. Code yêu cầu cặp graph/data để SLAM Toolbox nạp cấu trúc đã serialize.
4. Không; các khối cục bộ được giữ, SLAM mới thiết lập quan hệ map–odom.
5. Không; cần kiểm matching và đo sai số theo tham chiếu ngoài.

</details>

[Tiếp bài 26 — Các tầng dừng, timeout và tình huống mất kết nối](29_bai_26_cac_tang_dung_va_timeout.md)
