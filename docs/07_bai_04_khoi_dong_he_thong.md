# Bài 04 — Một lần start mở những chương trình nào?

[← Bài 03](06_bai_03_service_parameter_json_yaml.md) · [Lộ trình học](03_lo_trinh_hoc_xe_that.md) · [Bài 05 →](08_bai_05_tu_phim_den_van_toc.md)

**Câu hỏi của bài:** File launch bạn đang mở có phải chương trình tự điều khiển xe không? Từ lệnh start đến các node đang chạy có những bước nào?

Chỉ theo nhánh xe thật: `run_robot.sh` chạy full launch với dashboard và EKF. Các đoạn shell dưới đây được giải thích để đọc hiểu, không phải bài yêu cầu khởi động robot ngay.

## 1. Gợi nhớ: cấu hình khác dữ liệu đang truyền

Bài 02 đã có node/topic; bài 03 đã có parameter. Bây giờ cần một nơi chỉ rõ **chạy chương trình nào, cấu hình gì và nối tên giao tiếp ra sao**. Đó là nhiệm vụ của launch.

| Từ | Cách hiểu trong dự án |
| --- | --- |
| Source | Các file mã bạn đang đọc/sửa |
| Package ROS | Gói tổ chức mã, mô tả dependency và tài nguyên; ví dụ `hiorobot`, `controller_manager` |
| Executable | Chương trình có thể được thực thi; ví dụ `ros2_control_node`, `imu_yaw_input` |
| Process | Một lần chương trình đang chạy, được hệ điều hành quản lý và cấp PID |
| Node ROS | Thành phần tham gia ROS; một process có thể chứa nhiều node |
| Launch | Mô tả cách khởi chạy và ghép hệ thống |
| Workspace | Không gian source, sản phẩm build và môi trường cài đặt ROS của dự án |

ROS launch hỗ trợ mô tả và giám sát nhiều chương trình, thay vì phải mở từng lệnh thủ công. Xem [khái niệm Launch của ROS 2](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Basic/About-Launch.rst).

## 2. Đường khởi động tổng thể

```mermaid
flowchart TD
    U["Trên Pi: robot_session.py start"] --> S["RobotSession.start()<br/>tạo process, ghi log"]
    S --> R["run_robot.sh<br/>nạp môi trường, kiểm tra cổng"]
    R --> L["launch_real.launch.py<br/>ghép nhánh xe thật"]
    L --> B["launch_robot.launch.py<br/>base: mô hình, driver, controller, IMU/EKF"]
    L --> D["sllidar_node<br/>driver LiDAR"]
    L --> W["rosbridge<br/>đầu nối với C#"]
    L --> G["dashboard_server.py<br/>quản lý lệnh và phiên"]
    G --> M["Process SLAM Toolbox<br/>do gateway quản lý"]
```

Sơ đồ là quan hệ khởi tạo/ghép. Các nhánh base, LiDAR và gateway không phải xếp hàng chờ nhánh trước hoàn tất toàn bộ rồi mới chạy nhánh sau.

## 3. `robot_session.py`: chạy phiên và quản lý log

Mở [scripts/robot_session.py](../scripts/robot_session.py), tìm `RobotSession.start()`:

```python
with log.open('wb') as stream:
    child = subprocess.Popen(['bash', str(self.runner)], cwd=str(self.workspace),
        stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT,
        start_new_session=True, close_fds=True)
```

`Popen` tạo một process con. Đọc các tham số theo mục đích:

- `['bash', str(self.runner)]`: chạy script `run_robot.sh` bằng Bash.
- `cwd`: thư mục làm việc của process.
- `stdout=stream`, `stderr=STDOUT`: gom thông báo thường và lỗi vào file log.
- `stdin=DEVNULL`: không đợi dữ liệu nhập từ terminal SSH.
- `start_new_session=True`: tách process sang phiên riêng, phục vụ cách quản lý không phụ thuộc terminal SSH còn mở.

Sau đó script lưu PID, thời điểm tạo process và đường dẫn log. Nó kiểm phiên cũ trước khi start để tránh mở trùng phiên do chính script quản lý.

**Mất SSH không tự đồng nghĩa phiên này dừng.** SSH là đường vào terminal; lệnh lái C# là đường khác. Phiên cũng không tự sống lại sau Pi reboot. Các cách stop và kiểm PID học kỹ ở bài 27.

## 4. `run_robot.sh`: chuẩn bị môi trường rồi chạy launch

Trong [scripts/run_robot.sh](../scripts/run_robot.sh):

```bash
source /opt/ros/jazzy/setup.bash
```

Script nạp ROS Jazzy, rồi nếu có thì nạp workspace `ros2_ws` và workspace xe `hiorobot_ws`. `source` thực thi script thiết lập trong shell hiện tại để các biến môi trường biết chỗ tìm package, thư viện và chương trình.

Đây là **nạp môi trường đã có**, không phải build hay cài ROS lại mỗi lần.

Script còn kiểm các package cần thiết, cổng USB có quyền đọc/ghi và có bị chương trình khác giữ không. Cổng Motion và cổng LiDAR được chỉ riêng.

Dòng cuối:

```bash
exec ros2 launch hiorobot launch_real.launch.py dashboard:=true foxglove:=false "$@"
```

- `ros2 launch`: yêu cầu hệ thống ROS chạy launch.
- `hiorobot`: package chứa launch.
- `launch_real.launch.py`: file được chọn.
- `dashboard:=true`: chọn nhánh gateway quản lý phiên.
- `foxglove:=false`: bỏ trình xem Foxglove trong đường chạy này.
- `"$@"`: chuyển tiếp những đối số script được nhận thêm.
- `exec`: thay process shell bằng chương trình launch, thuận tiện theo dõi/quản lý process.

## 5. `launch_real.launch.py`: ghép các nhánh

Mở [launch/launch_real.launch.py](../launch/launch_real.launch.py). `generate_launch_description()` khai báo lựa chọn, trong đó:

```python
DeclareLaunchArgument('use_ekf', default_value='true')
DeclareLaunchArgument('dashboard', default_value='true', choices=['true', 'false'])
```

**Launch argument** là đầu vào cho bản mô tả launch. Nó khác parameter của node, dù launch có thể dùng nó để tạo parameter hoặc quyết định có chạy node hay không.

`OpaqueFunction(function=compose)` cho phép gọi `compose(context)` khi đã có ngữ cảnh launch. `LaunchConfiguration('...').perform(context)` lấy giá trị cụ thể từ ngữ cảnh đó. Chưa cần học lớp này sâu; chỉ cần hiểu vì sao phần ghép cần chờ biết người dùng chọn gì.

Nhánh base được include:

```python
base = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(os.path.join(package, 'launch', 'launch_robot.launch.py')),
    launch_arguments={
        'serial_port': LaunchConfiguration('serial_port'),
        'use_ekf': LaunchConfiguration('use_ekf'),
    }.items(),
)
```

`IncludeLaunchDescription` là ghép một launch khác và truyền lựa chọn sang. Trong đường full launch, `use_ekf=true` được truyền vào base, dù file base tự khai báo mặc định `false` nếu chạy riêng.

Trong `compose()`, nhánh LiDAR tạo `sllidar_node`, nhánh rosbridge mở cầu nối mạng, nhánh dashboard tạo gateway.

Ở phần trả về có lựa chọn **dashboard hoặc SLAM trực tiếp**. Khi `dashboard=true`, gateway khởi tạo process SLAM trong `start_session()` của nó. Vì vậy không có chuyện full launch mở SLAM trực tiếp rồi gateway lại mở thêm một bản nữa theo đường mặc định.

## 6. `launch_robot.launch.py`: khởi tạo base

Mở [launch/launch_robot.launch.py](../launch/launch_robot.launch.py), tìm `generate_launch_description()`.

```python
params_file = os.path.join(pkg_path, 'config', 'real_controllers.yaml')
manager = Node(
    package='controller_manager', executable='ros2_control_node',
    output='screen', parameters=[params_file],
    remappings=[('~/robot_description', '/robot_description')],
    on_exit=[EmitEvent(event=Shutdown(reason='Controller manager exited'))],
)
```

Đọc nhiệm vụ từng phần:

- Tìm cấu hình controller xe thật.
- Chuẩn bị chạy executable `ros2_control_node` từ package `controller_manager`.
- Nạp YAML làm parameter.
- Remap tên đường nhận mô hình robot.
- Nếu manager thoát, yêu cầu launch shutdown.

**`Node(...)` trong launch là đối tượng mô tả việc khởi chạy**, được nhập từ `launch_ros.actions`. Nó khác lớp `rclpy.node.Node` mà `DashboardServer` kế thừa ở bài 02. Hai thứ cùng tên nhưng xuất hiện ở hai vai trò khác nhau.

`LaunchDescription([...])` gom các hành động để framework thực thi. File launch này không có vòng PI điều chỉnh PWM.

## 7. Mô hình xe giúp manager biết phải nạp driver nào

`rsp.launch.py` gọi Xacro để tạo mô tả robot dạng XML. **URDF** là định dạng mô tả các link/joint của robot; **Xacro** hỗ trợ biến, macro và ghép file để sinh URDF.

Trong nhánh xe thật, launch truyền:

```python
'sim_mode': 'false', 'use_sim_time': 'false'
```

[robot.urdf.xacro](../description/robot.urdf.xacro) dùng lựa chọn này để ghép `motion_control.xacro`. File đó khai báo:

```xml
<plugin>hiorobot/Motion2350System</plugin>
```

[motion2350_plugin.xml](../motion2350_plugin.xml) ánh xạ tên plugin này tới lớp C++ và thư viện chứa nó. **Plugin** là thành phần thư viện được framework nạp theo một giao diện đã quy định; driver không cần một cửa sổ hay `main()` độc lập cho từng file.

`robot_state_publisher` nhận mô tả robot và xuất `/robot_description`; manager được nối với topic đó. Node này còn cung cấp quan hệ giữa các bộ phận trong mô hình, sẽ học ở bài 15.

## 8. Vì sao có hai spawner?

Manager cần nạp hai controller:

- `joint_broad`: xuất trạng thái bánh ra `/joint_states`.
- `diff_cont`: nhận vận tốc thân xe, tính lệnh bánh và odometry.

**Spawner** là chương trình yêu cầu manager nạp/cấu hình/kích hoạt controller. Spawner hoàn tất rồi thoát không có nghĩa controller vừa được nạp cũng dừng; controller chạy trong manager.

Trong source:

```python
def after_joint(event, context):
    del context
    if event.returncode != 0:
        return [LogInfo(msg='joint_broad failed; stopping real base launch'),
                EmitEvent(event=Shutdown(reason='Joint broadcaster failed'))]
    return [diff_spawner]
```

`returncode == 0` là spawner trước hoàn tất thành công, khi đó mới yêu cầu chạy spawner `diff_cont`. Nếu lỗi thì yêu cầu shutdown. Chương trình không giả định khởi chạy tiến trình là đủ để controller sẵn sàng.

IMU input và EKF được khai báo với `IfCondition(use_ekf)`. Chúng còn cần nhận dữ liệu thật và lấy mốc; việc process xuất hiện sớm không bảo đảm đã có output hợp lệ.

## 9. Khởi động khác sẵn sàng điều khiển

```text
Process được tạo
   ↓
Driver mở USB, kiểm firmware và phản hồi
   ↓
Controller được kích hoạt
   ↓
IMU có dữ liệu, lấy mốc xong; LiDAR có scan; SLAM active
   ↓
Gateway kiểm các nguồn còn mới
   ↓
Người dùng mở quyền điều khiển, thả rồi giữ nút để chạy
```

Đây là quan hệ điều kiện sẵn sàng, không phải tất cả các bước luôn xảy ra đúng thứ tự thời gian như một chuỗi hàm đồng bộ. Các nhánh có thể khởi tạo đồng thời rồi chờ dữ liệu của nhau.

Gateway dùng trạng thái thực tế và độ mới của dữ liệu để quyết định mở điều khiển. Vì thế màn hình hiện “đã nối Pi” chưa đồng nghĩa motor đã được phép chạy.

## 10. Tự kiểm tra

1. `launch_robot.launch.py` có trực tiếp đọc encoder bằng chân GPIO không?
2. Vì sao chạy full launch thường bật EKF dù base launch khai báo mặc định tắt?
3. Khi spawner thành công rồi thoát, controller được nạp có nhất thiết thoát theo không?
4. Khi đóng SSH, phiên do `RobotSession` tách riêng có tự dừng không?

<details>
<summary>Đối chiếu</summary>

1. Không; nó ghép các chương trình và cấu hình. Encoder được đọc trên Motion, driver lấy phản hồi USB.
2. Full launch truyền giá trị `true` vào base; mặc định chỉ dùng khi không bị cung cấp giá trị khác.
3. Không; spawner làm yêu cầu nạp/kích hoạt, controller ở trong manager.
4. Không thể suy ra như vậy; phiên được thiết kế tách khỏi SSH và cần quản lý stop riêng.

</details>

Giữ ba ý: **session quản lý process/log; launch ghép chương trình và cấu hình; các trạng thái/phép đo mới quyết định hệ thống sẵn sàng**.

[Tiếp bài 05: Giữ W/A thì C# tạo ra giá trị gì? →](08_bai_05_tu_phim_den_van_toc.md)
