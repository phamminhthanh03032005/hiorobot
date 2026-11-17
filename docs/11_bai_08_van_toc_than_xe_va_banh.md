# Bài 08 — Từ vận tốc thân xe đến vận tốc bốn bánh

[← Bài 07](10_bai_07_quyen_dieu_khien_lease.md) · [Lộ trình học](03_lo_trinh_hoc_xe_that.md)

**Câu hỏi của bài:** Một bản tin chỉ có vận tốc tiến và quay thì làm sao tạo được bốn lệnh motor? Hai chữ `velocity` ở command và state khác nhau ở đâu?

Đến đây, sau các bước ở bài 05–07, gateway đã có mục tiêu hợp lệ và phát `TwistStamped` lên `/cmd_vel` như bài 02. Bài này dừng tại **mục tiêu vận tốc bánh mà driver đọc được**. Dòng CMD, PI và PWM học ở các bài tiếp theo.

## 1. Các file dùng trong bài

| File | Phần cần đọc |
| --- | --- |
| [config/real_controllers.yaml](../config/real_controllers.yaml) | Controller manager, tên bánh, bán kính và khoảng cách trái–phải |
| [description/motion_control.xacro](../description/motion_control.xacro) | Giao diện lệnh và phản hồi của từng joint |
| [launch/launch_robot.launch.py](../launch/launch_robot.launch.py) | Remap `/cmd_vel` và cách nạp controller đã học ở bài 04 |
| [src/motion2350_system.cpp](../src/motion2350_system.cpp) | Dòng `get_command()` và giới hạn tốc độ bánh trong `write()` |
| [include/hiorobot/motion2350_system.hpp](../include/hiorobot/motion2350_system.hpp) | Thứ tự bốn joint khi driver làm việc |

Phép đổi vận tốc được triển khai trong thư viện **diff_drive_controller** của ROS. Dự án cấu hình mô hình và đưa đầu ra tới phần cứng; không có một hàm tự viết nhân chia toàn bộ công thức này trong `dashboard_server.py`.

## 2. Controller manager và hai controller

Trong YAML:

```yaml
controller_manager:
  ros__parameters:
    update_rate: 30
    use_sim_time: false
    diff_cont:
      type: diff_drive_controller/DiffDriveController
    joint_broad:
      type: joint_state_broadcaster/JointStateBroadcaster
```

`diff_cont` là tên instance trong xe này; `diff_drive_controller/DiffDriveController` chỉ kiểu triển khai được nạp. Có thể liên tưởng lớp/đối tượng ở bài 02: tên gọi cụ thể và kiểu của nó không phải cùng thứ.

`controller_manager` tổ chức nhịp làm việc với phần cứng và controller, ở đây cấu hình 30 Hz. Trong một chu kỳ, ý chính là:

```text
read(): đọc phản hồi và cập nhật state
                ↓
update controller: tính toán từ lệnh và state
                ↓
write(): lấy command mới, gửi ra phần cứng
```

`joint_broad` xuất state bánh thành `/joint_states`. `diff_cont` dùng state interfaces và command interfaces của hệ `ros2_control`; nó không cần vòng qua topic `/joint_states` để thực hiện phép tính này.

## 3. Joint và interface là gì?

**Joint** trong mô hình là khớp giữa các bộ phận. Bánh xe có joint quay; tên joint giúp phần mềm xác định đúng bánh.

**Interface** là giao diện trao đổi một đại lượng giữa controller và driver. Trong `motion_control.xacro`, mỗi bánh có:

```xml
<command_interface name="velocity"/>
<state_interface name="position"/>
<state_interface name="velocity"/>
```

| Interface | Ai cung cấp giá trị? | Ý nghĩa và đơn vị |
| --- | --- | --- |
| command `velocity` | Controller ghi | Vận tốc quay bánh mong muốn, rad/s |
| state `position` | Driver cập nhật từ phản hồi | Góc bánh đã quay theo mốc phiên, rad |
| state `velocity` | Driver cập nhật từ phản hồi | Vận tốc quay bánh đo được, rad/s |

Đây là dữ liệu được framework quản lý trong chương trình; không phải tự động mỗi interface là một topic có dấu `/` riêng trên mạng.

Hai bên đều có chữ `velocity` nhưng khác chiều và vai trò. Vận tốc đặt có thể là 3,077 rad/s trong lúc state vận tốc thực mới là 2,8 rad/s; PI trên Motion sẽ xử lý sai lệch, không phải đổi tên state thành command.

## 4. Bốn bánh được ghép thành hai bên

Trong phần `diff_cont`:

```yaml
left_wheel_names: [front_left_wheel_joint, rear_left_wheel_joint]
right_wheel_names: [front_right_wheel_joint, rear_right_wheel_joint]
wheel_separation: 0.243
wheel_radius: 0.0325
```

Mô hình nhìn từ trên:

```text
                 Phía trước xe
       LF (trái trước)     RF (phải trước)
              │                 │
       LB (trái sau)       RB (phải sau)
              ←── b = 0.243 m ──→

       Mỗi bánh có bán kính r = 0.0325 m
```

Bán kính 0,0325 m tương ứng đường kính 65 mm. `b` là khoảng cách trái–phải của mô hình điều khiển, không phải khoảng cách bánh trước–sau `wheelbase`.

Hai bánh cùng bên nhận cùng mục tiêu vận tốc. Chúng vẫn có encoder và vòng điều khiển riêng; không có bảo đảm tốc độ thực hai bánh luôn bằng nhau trên mọi tải.

Đây là xấp xỉ **vi sai tương đương cho skid-steer**: xe đổi hướng bằng khác biệt chuyển động hai bên, các trục bánh không bẻ lái như ô tô. Khi quay thực tế có trượt ngang nên mô hình có sai số.

## 5. Tách hai loại vận tốc trước khi tính

| Ký hiệu | Nghĩa | Đơn vị |
| --- | --- | --- |
| `v` | Vận tốc tiến của tâm/thân xe được yêu cầu | m/s |
| `Ω` | Tốc độ quay yaw của thân xe được yêu cầu | rad/s |
| `u_L`, `u_R` | Vận tốc dài tương đương của hai bên | m/s |
| `ω_L`, `ω_R` | Vận tốc quay bánh tương đương hai bên | rad/s |
| `r`, `b` | Bán kính bánh, khoảng cách trái–phải | m |

`Ω` và `ω` cùng đơn vị nhưng nói về hai chuyển động khác nhau: thân xe đổi hướng và trục bánh quay. Bánh có thể quay nhanh khi thân xe không quay, chẳng hạn đi thẳng.

Trong mô hình:

```text
u_L = v − bΩ/2
u_R = v + bΩ/2
```

Tại sao có `b/2`? Mỗi bên nằm cách tâm xe một nửa bề rộng. Với thành phần quay trái dương, bên phải cần thêm chuyển động tiến, bên trái cần bớt chuyển động tiến.

Quan hệ quãng đường cung tròn là `s = rθ`, nên quan hệ vận tốc là `u = rω`. Vì vậy:

```text
ω_L = (v − bΩ/2) / r
ω_R = (v + bΩ/2) / r
```

Đó là phép biến đổi được dùng để tính lệnh hai bên trong [source DiffDriveController Jazzy](https://github.com/ros-controls/ros2_controllers/blob/jazzy/diff_drive_controller/src/diff_drive_controller.cpp). Ở bước này công thức tạo **mục tiêu**, chưa đo quãng đường thực trên sàn.

## 6. Tính ba ví dụ để thấy dấu và đơn vị

**Ví dụ A — W: tiến thẳng 0,10 m/s, không quay.**

```text
v = 0.10, Ω = 0
ω_L = ω_R = 0.10 / 0.0325 ≈ 3.077 rad/s
```

Cả hai bên dương và bằng nhau. Lệnh bốn bánh theo thứ tự driver LF, RF, LB, RB:

```text
[+3.077, +3.077, +3.077, +3.077]
```

**Ví dụ B — A: quay trái tại chỗ 0,60 rad/s.**

```text
v = 0, Ω = +0.60
bΩ/2 = 0.243 × 0.60 / 2 = 0.0729 m/s
ω_L = −0.0729 / 0.0325 ≈ −2.243 rad/s
ω_R = +0.0729 / 0.0325 ≈ +2.243 rad/s
```

Mục tiêu bên trái lùi, bên phải tiến, tạo quay trái:

```text
[−2.243, +2.243, −2.243, +2.243]
```

**Ví dụ C — W+A: vừa tiến 0,10 m/s vừa quay trái 0,60 rad/s.**

```text
ω_L = (0.10 − 0.0729) / 0.0325 ≈ 0.834 rad/s
ω_R = (0.10 + 0.0729) / 0.0325 = 5.320 rad/s
```

Cả hai bên đều tiến, bên phải nhanh hơn. Không phải mọi lệnh quay trái đều làm bánh trái quay âm; điều đó phụ thuộc cả vận tốc tiến và quay.

## 7. Topic được nối tới controller như thế nào?

Nhắc bài 02, phần remap trong launch:

```text
-r /diff_cont/cmd_vel:=/cmd_vel
```

Gateway phát `/cmd_vel`; controller được nối đầu nhận vào tên đó. `TwistStamped` cung cấp `linear.x` và `angular.z`. Controller dùng hai trường này, áp dụng giới hạn vận tốc thân xe và xử lý lệnh quá hạn theo cấu hình. Đây là giao diện được mô tả trong [tài liệu controller](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html).

YAML có:

```yaml
cmd_vel_timeout: 0.5
linear.x.max_velocity: 0.35
linear.x.min_velocity: -0.35
angular.z.max_velocity: 2.0
angular.z.min_velocity: -2.0
```

Đây là trần **thân xe**, khác giới hạn vận tốc bánh của driver. Bài 07 đã có timeout gateway 0,3 giây và lease 0,8 giây; timeout controller 0,5 giây là một lớp khác, kiểm luồng `/cmd_vel` có timestamp.

## 8. Driver lấy command của từng bánh ra sao?

Controller đã ghi command interface của từng joint. Trong `Motion2350System::write()`:

```cpp
commands[i] = get_command(joints_[i] + "/velocity");
```

`i` là chỉ số bánh. `joints_[i]` lấy tên từ mảng trong header; nối `"/velocity"` để chỉ interface lệnh của joint đó. Giá trị được đưa vào mảng `commands` để gửi theo thứ tự LF, RF, LB, RB.

Thứ tự liệt kê trong YAML trái `[LF,LB]`, phải `[RF,RB]` không có nghĩa driver gửi USB theo LF,LB,RF,RB. Framework nối theo **tên joint**, còn driver tự dùng mảng thứ tự protocol của nó.

Một sơ đồ đủ cả chiều đọc và ghi:

```text
                Chu kỳ manager khoảng 30 Hz

Motion phản hồi → driver.read() → state interfaces
                                      │
                                      ▼
/cmd_vel ───────────────────────→ diff_cont.update
                                      │
                                      ▼
                              command interfaces
                                      │
                                      ▼
                         driver.write(): get_command()
                                      │
                                      ▼
                              send() xuống Motion
```

State được dùng cho odometry; bài 16 sẽ theo chiều tính vị trí. Bài này chỉ cần phân biệt nó với command vừa tạo.

## 9. Vì sao hai trần UI có thể không đạt đồng thời?

Driver kiểm số lớn nhất trong bốn lệnh. Nếu vượt `wheel_speed_limit_`, nó giảm cùng tỷ lệ:

```cpp
if (largest > wheel_speed_limit_) {
    for (auto & value : commands) {value *= wheel_speed_limit_ / largest;}
}
```

`auto & value` ở đây tham chiếu từng phần tử để sửa ngay phần tử trong mảng. `wheel_speed_limit_` thực tế được nạp từ `motion_control.xacro`, đang là `12.0 rad/s`, dù header có mặc định khác.

Nếu yêu cầu `v=0.35 m/s`, `Ω=2.0 rad/s` cùng lúc:

```text
ω_L ≈ 3.292 rad/s
ω_R ≈ 18.246 rad/s
```

Bánh phải vượt 12. Driver nhân cả hai bên với `12/18.246`, thu được xấp xỉ trái `2.165`, phải `12.000 rad/s`. Nó giữ tỷ lệ lệnh hai bên để giữ hình dạng rẽ theo mô hình, nhưng giảm cả vận tốc tiến và quay tương ứng.

Trần UI không phải cam kết xe thật sẽ đạt đồng thời mọi cực đại. Đạt được tốc độ còn phụ thuộc PWM, tải, nguồn và trượt. Không dùng thanh trượt để suy ra trực tiếp phần trăm PWM.

## 10. Ôn cả chặng từ bài 05 đến đây

```text
Giữ W/A
  → UI lưu trạng thái phím
  → Direction(): vận tốc thân xe (v, Ω)
  → JSON có lease/client/held qua WebSocket
  → rosbridge: /dashboard/drive
  → gateway kiểm nguồn/quyền/tuổi lệnh
  → timer gateway phát /cmd_vel: TwistStamped
  → diff_cont đổi (v, Ω) thành ω_L, ω_R
  → command velocity của bốn joint
  → driver đọc bốn số, giới hạn và chuẩn bị gửi USB
```

Đến đây vẫn chưa phải bốn mức PWM. Motion sẽ đổi mục tiêu rad/s sang RPM, dùng encoder và PI để tính mức điều khiển; ta sẽ đọc đúng đoạn đó ở bài 09–13.

## 11. Tự kiểm tra

1. Nếu xe đi thẳng, thân xe có tốc độ quay zero thì bánh có phải dừng quay không?
2. `wheel_separation` khác `wheelbase` thế nào?
3. `state/velocity` và `command/velocity` cùng chữ velocity có bảo đảm cùng giá trị không?
4. Nếu YAML liệt kê bánh theo nhóm trái/phải, vì sao driver vẫn gửi đúng thứ tự LF, RF, LB, RB?
5. PI điều chỉnh duty nằm trong controller đang học hay trên Motion?

<details>
<summary>Đối chiếu</summary>

1. Không; hai bên bánh vẫn quay cùng hướng, cùng mục tiêu để thân xe tiến mà không đổi hướng.
2. Khoảng cách trái–phải so với khoảng cách trước–sau.
3. Không; một bên là số đo, một bên là yêu cầu.
4. Interface được gắn theo tên joint, driver đọc mảng tên theo thứ tự protocol riêng.
5. PI/PWM nằm trên Motion. Controller đang học tính vận tốc bánh và odometry.

</details>

Giữ ba ý: **lệnh thân xe được biến đổi bằng hình học thành lệnh bánh; command/state là hai chiều khác nhau; driver và firmware tiếp tục xử lý để thực hiện mục tiêu**.

Bài kế tiếp là [**09 — Driver, lifecycle và dòng CMD qua USB**](12_bai_09_driver_va_usb.md). Có thể quay lại bài 05 rồi lần theo cùng một ví dụ đến đây trước khi đọc tiếp tuyến phần cứng.
