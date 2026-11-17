# Bài 02 — Node, topic, message, publisher và subscriber

[← Bài 01: Bức tranh xe thật](04_bai_01_buc_tranh_xe_that.md) · [Lộ trình 28 bài](03_lo_trinh_hoc_xe_that.md)

Trong bài này đọc source theo đường lệnh ROS từ gateway đến controller trên Pi. Có thể nhìn thêm **trang 3, đoạn B → C** trong [PDF luồng xử lý](HIOROBOT_So_do_luong_xu_ly.pdf) để định hướng; PDF là phần tóm tắt tham khảo.

**Câu hỏi của bài:** Pi có nhiều thành phần phần mềm. Làm sao phần phát lệnh vận tốc chuyển dữ liệu đến phần điều khiển xe?

## 1. Nối với bài 01

Bài trước đã chia nhiệm vụ: Windows nhận thao tác, Pi xử lý/chuyển lệnh, Motion điều khiển motor. Bây giờ phóng to **bên trong Pi**:

```mermaid
flowchart LR
    G["Pi: dashboard_server<br/>chuẩn bị và phát lệnh"] -->|"Publisher phát message"| T["Topic /cmd_vel<br/>kiểu TwistStamped"]
    T -->|"Subscription nhận message"| C["Pi: controller diff_cont<br/>xử lý lệnh vận tốc thân xe"]
```

Controller là thành phần xử lý điều khiển. Ở bài này chỉ cần biết `diff_cont` nhận yêu cầu tiến/quay của thân xe; cách đổi thành vận tốc bốn bánh học ở bài 08.

Hình vẽ đặt topic ở giữa để chỉ đường dữ liệu, không có nghĩa tồn tại một chương trình riêng tên `/cmd_vel` ngồi chuyển tiếp mọi bản tin.

## 2. Năm từ cần phân biệt

| Khái niệm | Cách hiểu | Ví dụ đang học |
| --- | --- | --- |
| **Node** | Thành phần tham gia ROS, có nhiệm vụ xử lý và giao tiếp | Node tên `dashboard_server` |
| **Topic** | Kênh có tên để phát/nhận bản tin ROS | `/cmd_vel` |
| **Message** | Một bản tin có các trường dữ liệu theo kiểu đã định | Một lệnh có `linear.x = 0.10`, `angular.z = 0.0` |
| **Publisher** | Đầu phát bản tin của node lên topic | Đối tượng được lưu ở `self.cmd_pub` |
| **Subscriber / subscription** | Đầu đăng ký nhận bản tin từ topic | Subscription lệnh của `diff_cont` |

Một cách liên tưởng: node là người làm việc, topic là tên kênh liên lạc, message là nội dung một lần gửi, publisher/subscriber là đầu gửi/nhận. Khi đọc code phải quay lại các đối tượng thật trong bảng, không xem phép liên tưởng là mô tả hạ tầng mạng.

**Kiểu message** là khuôn dữ liệu, còn **một message** là bản tin cụ thể được tạo theo khuôn đó. `TwistStamped` là kiểu; biến `out` trong code bên dưới chứa một bản tin cụ thể.

Khái niệm nền có thể đối chiếu với [ROS 2: Nodes](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Basic/About-Nodes.rst) và [ROS 2: Topics](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Basic/About-Topics.rst).

## 3. Nhìn thấy node trong mã nguồn

Mở [scripts/dashboard_server.py](../scripts/dashboard_server.py), tìm:

```python
class DashboardServer(Node):
    def __init__(self):
        super().__init__('dashboard_server')
```

Đọc từng phần:

- `class DashboardServer`: định nghĩa một lớp, có thể hiểu là khuôn để tạo đối tượng thực hiện công việc gateway.
- `(Node)`: lớp này kế thừa chức năng ROS của lớp `Node`, được nhập từ `rclpy.node`. `rclpy` là thư viện để viết thành phần ROS bằng Python.
- `__init__`: hàm thiết lập ban đầu khi tạo đối tượng.
- `self`: đối tượng hiện tại; `self.cmd_pub` là một thuộc tính thuộc đối tượng đó.
- `super().__init__('dashboard_server')`: gọi phần khởi tạo của lớp `Node` và đặt tên node là `dashboard_server`.

Ở cuối file có:

```python
rclpy.init()
node = DashboardServer()
```

Dòng đầu khởi tạo môi trường ROS cho chương trình. Dòng sau tạo đối tượng từ lớp vừa định nghĩa.

Phân biệt ba tên: `dashboard_server.py` là **file**, `DashboardServer` là **lớp**, `dashboard_server` là **tên node khi chạy**. Mở file trong IDE chỉ để đọc/sửa source; chương trình phải được thực thi mới tạo node.

Một node có thể có nhiều đầu phát và đầu nhận. Trong file này, gateway vừa phát lệnh vừa nhận trạng thái cảm biến. Driver `Motion2350System` và helper `MotionTelemetry` đã gặp trước đây cũng không được mặc định coi là hai process riêng chỉ vì nằm ở hai file C++.

## 4. Tạo publisher: chuẩn bị đầu phát

Vẫn trong phần khởi tạo của `DashboardServer`:

```python
self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 1)
```

| Phần mã | Ý nghĩa |
| --- | --- |
| `self.create_publisher(...)` | Yêu cầu node tạo một publisher |
| `TwistStamped` | Kiểu message được phát |
| `'/cmd_vel'` | Tên topic |
| `1` | Độ sâu lịch sử KEEP_LAST trong cấu hình QoS ở cách gọi này |
| `self.cmd_pub = ...` | Lưu publisher để những hàm sau sử dụng |

**QoS** là nhóm chính sách truyền và giữ bản tin. Tạm hiểu số `1` đặt độ sâu lịch sử là một mẫu cho publisher này; nó không phải số bánh, số subscriber, số lần gửi hay tần số gửi. Chi tiết độ tin cậy và tương thích QoS sẽ quay lại sau.

**Tạo publisher chưa phát lệnh.** Nó chuẩn bị đầu phát; cần gọi `.publish(...)` mới giao một bản tin cho ROS truyền đi.

Trong source có nhiều lời gọi `create_publisher()` vì cùng node này còn phát trạng thái và vị trí cho UI. Mỗi lời gọi chỉ rõ kiểu và tên topic riêng.

## 5. Message `TwistStamped` chứa gì và được phát khi nào?

Kiểu đầy đủ là `geometry_msgs/msg/TwistStamped`. `geometry_msgs` là gói cung cấp kiểu dữ liệu; `msg` chỉ nhóm message; `TwistStamped` là tên kiểu.

Cấu trúc cần nhìn ở bài này:

```text
TwistStamped
├─ header
│  ├─ stamp          thời điểm
│  └─ frame_id       tên hệ tọa độ tham chiếu
└─ twist
   ├─ linear         vận tốc dài: x, y, z
   └─ angular        vận tốc góc: x, y, z
```

Định nghĩa chính thức ghép [Header và Twist](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/TwistStamped.msg); [Twist](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/Twist.msg) có hai nhóm `linear` và `angular`.

Với xe này, hai trường điều khiển chính là:

| Trường | Ý nghĩa | Đơn vị |
| --- | --- | --- |
| `twist.linear.x` | Vận tốc tiến/lùi mong muốn của thân xe | m/s |
| `twist.angular.z` | Tốc độ quay trái/phải mong muốn của thân xe | rad/s |

`0.10 m/s` tương đương 10 cm/s. `rad/s` là đơn vị tốc độ góc; nó khác với `rad` là đơn vị góc. Giá trị quay bằng zero nghĩa là không yêu cầu quay.

Trong `tick()`, **sau phần lấy mục tiêu và kiểm tra quyền điều khiển**, source có đoạn:

```python
out = TwistStamped()
out.header.stamp = self.get_clock().now().to_msg()
out.header.frame_id = 'base_link'
out.twist.linear.x, out.twist.angular.z = float(lin), float(ang)
self.cmd_pub.publish(out)
```

Theo từng dòng:

1. `TwistStamped()` tạo một bản tin mới, lưu ở `out`.
2. `get_clock().now().to_msg()` lấy thời điểm theo đồng hồ ROS của node trên Pi và đổi thành dạng dùng trong message. Timestamp giúp phía nhận kiểm tra tuổi lệnh.
3. `frame_id = 'base_link'` ghi tên hệ tọa độ thân xe. Hệ tọa độ là mốc cùng các trục dùng để diễn giải số đo; bài 15 sẽ giải thích kỹ.
4. `float(lin), float(ang)` đổi hai giá trị sang số thực rồi gán vào hai trường. Phép gán đôi có thể đọc như hai dòng: `linear.x = float(lin)` và `angular.z = float(ang)`.
5. `.publish(out)` phát bản tin vừa chuẩn bị lên topic của publisher, tức `/cmd_vel`.

Ví dụ giả sử gateway đã chấp nhận mục tiêu `lin = 0.10`, `ang = 0.0`. Bản tin sẽ có yêu cầu tiến 0,10 m/s, không quay, cùng timestamp vừa tạo. Đây là **lệnh yêu cầu**, chưa phải số đo xe thực tế đạt 0,10 m/s.

Phần khởi tạo còn có:

```python
self.create_timer(0.1, self.tick)
```

Timer đăng ký để ROS gọi `self.tick` khoảng mỗi 0,1 giây, tức nhịp danh định 10 Hz. **Callback** là hàm được đăng ký để framework gọi khi đến lúc hoặc khi có dữ liệu. Đây là nơi quyết định nhịp phát lệnh, khác số `1` của `create_publisher()`.

Nếu mục tiêu giữ nguyên qua nhiều lượt, các message có thể mang cùng vận tốc nhưng timestamp mới. Chúng là những bản tin được phát ở các lần khác nhau.

## 6. Subscriber nhận ở đâu? Có gọi trực tiếp hàm của bên kia không?

Đầu nhận `/cmd_vel` trong tuyến này thuộc `diff_cont`. Controller dùng thư viện ROS có sẵn nên không có một hàm Python nhận `/cmd_vel` tự viết trong `dashboard_server.py`.

Trong [launch_robot.launch.py](../launch/launch_robot.launch.py), đoạn:

```text
-r /diff_cont/cmd_vel:=/cmd_vel
```

đổi tên topic đầu nhận của controller sang `/cmd_vel`. Thao tác đổi tên này gọi là **remap**. Nhờ đó đầu phát và đầu nhận được nối theo tên topic đang dùng trong dự án. Controller nhận kiểu `TwistStamped` và sử dụng `linear.x`, `angular.z`, theo [tài liệu diff_drive_controller Jazzy](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html).

Gateway không gọi một hàm kiểu `diff_cont.chay_tien(0.10)`. Nó phát message; framework ROS chuyển dữ liệu đến subscription tương thích. Tên topic, kiểu message và chính sách QoS phải phù hợp; chỉ giống tên là chưa đủ.

Để nhìn thấy cú pháp nhận dữ liệu ngay trong source dự án, xem một ví dụ ngắn khác của chính gateway:

```python
self.create_subscription(Bool, '/imu/ready', self.ready, self.qos_latched)
```

Đọc là: nhận message kiểu `Bool` từ topic `/imu/ready`, và khi ROS xử lý bản tin nhận được thì gọi hàm `self.ready` với bản tin đó.

```python
def ready(self, msg):
    with self.lock:
        self.imu_ready = msg.data
```

`Bool` có trường `data` chứa `True` hoặc `False`. `msg` là bản tin nhận được; hàm lưu cờ đó vào `self.imu_ready`. `with self.lock` bảo vệ đoạn cập nhật dữ liệu dùng chung; chưa cần học chi tiết xử lý đồng thời ở bài này. `self.qos_latched` là cấu hình QoS được tạo trước đó.

Ví dụ này chỉ để hiểu subscriber/callback, chưa học cách IMU tính trạng thái ready. Nó cho thấy **cùng node gateway vừa phát `/cmd_vel`, vừa nhận `/imu/ready`**.

Trong `main()`, `executor.spin()` duy trì việc phục vụ các callback của node, trong đó có timer và subscriber. Executor có thể hiểu là bộ điều phối việc thực thi callback. Tạo subscription xong rồi thoát chương trình sẽ không duy trì việc nhận/xử lý dữ liệu.

## 7. Theo dấu một lệnh cụ thể

Giả sử hệ thống đã cho phép điều khiển và gateway có mục tiêu tiến `0.10 m/s`, quay `0.0 rad/s`:

```text
Đến lượt timer
    ↓
DashboardServer.tick()
    ├─ Lấy mục tiêu đã qua kiểm tra
    ├─ Tạo out theo kiểu TwistStamped
    ├─ Điền thời điểm và hai vận tốc
    └─ self.cmd_pub.publish(out)
                 ↓
Topic /cmd_vel, kiểu geometry_msgs/msg/TwistStamped
                 ↓
Subscription lệnh của controller diff_cont
                 ↓
Controller xử lý yêu cầu vận tốc thân xe
                 ↓
Các bước ra lệnh bánh, USB và PWM sẽ học ở bài 08–13
```

Trong một lần thực hiện `tick()`, publisher đã tồn tại từ lúc khởi tạo; message `out` mới được tạo và phát. Vì vậy không nhầm publisher với từng message đi qua nó.

Thông tin Windows gửi đến gateway có đường vào `/dashboard/drive`, còn `/cmd_vel` là đầu ra ROS từ gateway đến controller. Bài 06–07 sẽ nối hai đoạn đó; ở đây chưa cần giải mã JSON hay hiểu lease.

## 8. Bốn nhầm lẫn cần tránh và cách quan sát

| Nhầm lẫn | Cách hiểu đúng |
| --- | --- |
| Topic `/cmd_vel` là một file hoặc một hàm | Đây là tên kênh dữ liệu ROS; hàm xử lý nằm trong thành phần phát/nhận |
| Mỗi file source là một node riêng | Node được tạo khi chương trình chạy; một process có thể chứa nhiều node và một node có thể dùng nhiều file |
| Thay `TwistStamped` bằng `Twist` vẫn nhận vì cùng `/cmd_vel` | Hai kiểu khác nhau; đầu phát và nhận phải tương thích về kiểu dữ liệu |
| `publish()` thành công nghĩa là bánh đã đạt vận tốc | Đó là thao tác phát lệnh; trạng thái thực cần phản hồi phần cứng |

Một topic có thể có nhiều subscriber. Cấu trúc đó giúp công cụ quan sát nhận thêm dữ liệu mà không phải sửa hàm phát. Chỉ có tên topic hoặc đầu nhận xuất hiện cũng chưa chứng minh đang có bản tin mới.

**Phần tùy chọn, chỉ đọc:** nếu hệ thống xe đã chạy và terminal Pi đã nạp môi trường ROS/workspace, có thể quan sát bằng:

```bash
ros2 node list
ros2 node info /dashboard_server
ros2 topic info /cmd_vel --verbose
ros2 interface show geometry_msgs/msg/TwistStamped
```

Theo thứ tự, chúng cho biết node đang thấy, giao tiếp của gateway, thông tin các đầu phát/nhận `/cmd_vel`, và cấu trúc kiểu message. Đây là các lệnh kiểm tra; chúng không khởi động toàn bộ hệ thống xe. Bài này không cần phát thử lệnh motor để hiểu các khái niệm.

## 9. Chốt bài và tự kiểm tra

Ba ý cần nhớ:

1. **Node làm việc; topic nối đường dữ liệu; message mang nội dung.**
2. **Publisher phát, subscription nhận; callback xử lý một sự kiện hoặc bản tin.**
3. Trong xe này, `dashboard_server` phát **lệnh thân xe** kiểu `TwistStamped` lên `/cmd_vel` cho `diff_cont`; Motion còn nằm phía sau driver USB.

Tự trả lời trước khi mở đáp án:

1. Trong dòng `self.create_publisher(TwistStamped, '/cmd_vel', 1)`, đâu là kiểu message, đâu là tên topic? Số `1` có phải 1 Hz không?
2. Vì sao tạo publisher chưa đủ để gửi một yêu cầu tiến? Dòng nào thực sự phát message?
3. `out.twist.linear.x = 0.10` cho biết yêu cầu của người điều khiển hay tốc độ thực đo của bánh?
4. Nếu đổi tên topic đầu phát nhưng không đổi đầu nhận, điều gì sẽ xảy ra với đường lệnh này?

<details>
<summary>Đối chiếu sau khi tự trả lời</summary>

1. `TwistStamped` là kiểu, `/cmd_vel` là tên topic; `1` là độ sâu lịch sử ở cách tạo publisher này. Nhịp danh định 10 Hz ở đây đến từ timer 0,1 giây.
2. Tạo publisher chỉ chuẩn bị đầu phát. `self.cmd_pub.publish(out)` phát bản tin cụ thể.
3. Là vận tốc tiến mong muốn của **thân xe**, đơn vị m/s. Tốc độ bánh thực đo là dữ liệu khác.
4. Hai bên không còn cùng topic cho đường này nên subscription đó không nhận message từ publisher vừa đổi tên; cần nối lại bằng tên/cấu hình phù hợp.

</details>

Bài tiếp theo: [**03 — Service, parameter, JSON và YAML**](06_bai_03_service_parameter_json_yaml.md). Ta sẽ dùng những khái niệm node/message vừa học và giải thích thêm kiểu yêu cầu–phản hồi, không chuyển ngay sang thuật toán SLAM.

Tham khảo cách tạo publisher, timer và subscription: [hướng dẫn Python pub/sub của ROS 2 Jazzy](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Py-Publisher-And-Subscriber.rst). Các đoạn code trong bài được trích từ source HIOROBOT; không cần sao chép chương trình ví dụ ngoài để học đường dữ liệu này.
