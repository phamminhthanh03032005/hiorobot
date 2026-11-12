# Hiểu chương trình HIOROBOT và trình bày đồ án

Tài liệu này giải thích source ngày **12/11/2026** (ứng dụng v5), theo đường đi của lệnh và dữ liệu trên xe thật. Đọc mục 1–3 trước để có bức tranh chung, sau đó mở từng file theo mục 4–12. Các mục cuối hướng dẫn chạy, đánh giá và liên hệ với chương 3–6 của sườn báo cáo.

## 1. Hệ thống đang giải quyết bài toán nào?

Bạn điều khiển xe bằng C# để đi trong môi trường, LiDAR quét khoảng cách xung quanh, hệ thống tạo bản đồ 2D. Sau khi lưu, bạn có thể nạp lại bản đồ và cho xe di chuyển để cập nhật vị trí trên đó.

Có hai công việc khác nhau:

- **Mapping/SLAM:** vừa tìm vị trí xe, vừa xây bản đồ chưa biết trước.
- **Localization:** dùng bản đồ đã lưu, ước lượng vị trí xe trên bản đồ đó. Trong dự án này là chế độ localization của SLAM Toolbox với graph đã serialize và vị trí ban đầu gợi ý.

Xe vẫn do người lái. Không có bộ lập đường tự tới đích, điều khiển quay tới góc đích, hoặc tránh vật cản bằng HC-SR04. Ba việc đó là hướng phát triển sau khi mapping/localization ổn định.

## 2. Sơ đồ khối và hai luồng chính

```mermaid
flowchart LR
    UI["Laptop Windows: C# WPF"] <-->|"WebSocket 9090 / rosbridge"| GW["Pi: dashboard_server"]
    GW -->|"TwistStamped /cmd_vel"| CTRL["diff_drive_controller"]
    CTRL -->|"4 vận tốc bánh"| HW["Motion2350System: C++"]
    HW <-->|"USB CMD / JSON"| MCU["Motion: firmware PI + guards"]
    MCU --> MOTOR["4 motor"]
    MOTOR --> ENC["4 encoder"]
    ENC --> MCU
    SENS["MPU6050 + HC-SR04"] --> MCU
    HW -->|"trạng thái bánh"| CTRL
    HW --> TEL["MotionTelemetry"]
    TEL --> IMU["imu_yaw_input"]
    CTRL -->|"/odom"| EKF["robot_localization EKF"]
    IMU -->|"/imu/ekf"| EKF
    LIDAR["A1M8 + sllidar_node"] -->|"/scan"| SLAM["SLAM Toolbox"]
    EKF -->|"TF odom → base_link"| SLAM
    SLAM -->|"/map + TF map → odom"| GW
    TEL -->|"cảm biến"| UI
    GW -->|"pose + trạng thái"| UI
```

Đây là sơ đồ chức năng. C# thực tế trao đổi topic/service qua rosbridge, không mở cổng USB hay I2C trực tiếp. SLAM dùng TF odometry tại thời điểm scan, không chỉ lấy ba số tọa độ hiển thị trên UI.

**Luồng điều khiển:** ngón tay → sự kiện C# → gói điều khiển có thời hạn → gateway Pi → vận tốc thân xe → vận tốc từng bánh → USB → PI → PWM → motor.

**Luồng đo/ước lượng:** bánh quay → encoder → vị trí/vận tốc bánh → odometry; gyro → xử lý yaw → EKF; LiDAR + TF từ EKF → SLAM → map và vị trí toàn cục → C#.

Pi xử lý ROS, thuật toán và vận hành. Motion xử lý vòng motor và cảm biến mức thấp. Laptop chỉ làm giao diện, điều khiển tay và mô phỏng khi cần. Không chạy Gazebo/RViz hoặc remote desktop trên Pi khi không cần chúng.

## 3. Bản đồ thư mục: mở file nào để hiểu việc gì?

```text
hiorobot/
├── README.md                         điểm vào để chạy/build
├── CMakeLists.txt                    build C++, service và cài tài nguyên ROS
├── package.xml                       dependency/metadata package
├── motion2350_plugin.xml             tên plugin → thư viện/lớp C++
├── LICENSE.md                        giấy phép có sẵn của package
├── .vscode/c_cpp_properties.json      gợi ý include/compile commands trong IDE
├── firmware/motion2350/
│   ├── code.py                       chương trình thực thi trên Motion
│   └── motor_guard.py                kiểm tra lệnh và gửi telemetry có giới hạn
├── src/
│   ├── motion2350_system.cpp          driver phần cứng ros2_control
│   ├── motion_telemetry.cpp           chuyển JSON cảm biến thành topic ROS
│   ├── imu_yaw_input.cpp              chuẩn bị gyro cho EKF
│   └── imu_yaw_input_main.cpp         khởi tạo/spin node gyro
├── include/hiorobot/
│   ├── motion2350_system.hpp          khai báo driver và trạng thái serial/bánh
│   ├── motion_telemetry.hpp           khai báo phần xuất cảm biến
│   ├── imu_yaw_input.hpp              khai báo node gyro
│   └── yaw_projection.hpp             phép lấy mốc/chiếu gyro, độc lập I/O
├── description/
│   ├── robot.urdf.xacro              ghép mô hình, chọn thật/mô phỏng
│   ├── robot_core.xacro              khung, bánh, joint, collision/inertia
│   ├── lidar.xacro                   vị trí LiDAR và sensor mô phỏng
│   ├── real_sensors.xacro            mô hình/vị trí HC-SR04
│   ├── motion_control.xacro          giao diện bánh dùng driver Motion
│   └── ros2_control.xacro            giao diện bánh dùng Gazebo
├── config/
│   ├── real_controllers.yaml         controller xe thật
│   ├── my_controllers.yaml           controller mô phỏng
│   ├── ekf.yaml                      đầu vào, frame và chế độ EKF
│   ├── mapper_params_online_async.yaml   SLAM tạo map
│   ├── mapper_params_localization.yaml   định vị trên graph
│   ├── gz_bridge.yaml                bridge /clock và /scan mô phỏng
│   ├── sim.rviz                      cấu hình xem mô phỏng
│   ├── slam.rviz                     cấu hình xem map/xe/scan
│   └── lidar.rviz                    cấu hình xem riêng scan
├── launch/
│   ├── rsp.launch.py                 xacro → robot_description + TF mô hình
│   ├── launch_robot.launch.py        base thật: manager, controllers, IMU/EKF
│   ├── launch_real.launch.py         toàn bộ xe thật + LiDAR + dashboard/SLAM
│   ├── launch_sim.launch.py          Gazebo + spawn robot + controllers/bridge
│   ├── launch_slam.launch.py         mô phỏng tạo map
│   └── launch_localization.launch.py mô phỏng định vị trên graph đã lưu
├── scripts/
│   ├── robot_session.py              start/stop/status/logs của phiên trên Pi
│   ├── run_robot.sh                  source môi trường, kiểm tra cổng, launch
│   ├── dashboard_server.py           gateway điều khiển, TF, quản lý map/SLAM
│   ├── drive_lease.py                lệnh có hạn dùng và quyền điều khiển
│   ├── check_stop_firmware.py        kiểm metadata firmware, chỉ gửi zero
│   ├── deploy_robot.sh               triển khai source/firmware, không tự start
│   └── package_project.py            đóng gói source gửi Pi
├── srv/DashboardCommand.srv          hợp đồng yêu cầu/trả lời dashboard
├── dashboard/
│   ├── HiorobotDashboard/            source C# WPF
│   │   ├── HiorobotDashboard.csproj  project Windows/.NET
│   │   ├── App.xaml                 tài nguyên/điểm vào WPF
│   │   ├── App.xaml.cs              xử lý khởi tạo/đối số chương trình
│   │   ├── AssemblyInfo.cs          metadata theme/assembly WPF
│   │   ├── MainWindow.xaml          bố cục, nút, thanh trượt
│   │   ├── MainWindow.xaml.cs       điều phối dữ liệu, thao tác UI
│   │   ├── RosbridgeClient.cs       WebSocket và giao thức rosbridge
│   │   ├── MapGeometry.cs           dữ liệu lưới và phép đổi tọa độ
│   │   └── MapView.cs               vẽ map, xe, quỹ đạo, zoom/pan
│   └── dist/                        4 file chạy Windows đã build
├── worlds/{empty,obstacles,mapping_room}.sdf
├── maps/room_demo.{pgm,yaml,data,posegraph}   map MÔ PHỎNG
├── tests/                           các bài kiểm tra, không chạy cùng xe
│   ├── test_stop_guards.py           logic lệnh/timeout/USB
│   ├── test_firmware_loop.py         chạy firmware với phần cứng giả
│   ├── test_robot_session.py         tách SSH, định danh PID, stop
│   ├── test_dashboard_runtime.py     gateway ROS, typed JSON, TF/service
│   ├── test_full_bringup.py          driver/controller/EKF/SLAM với USB giả
│   ├── test_lidar_respawn.py         chính sách respawn với tiến trình giả
│   ├── hardware/test_pi_usb.py       THỬ MOTOR THẬT, có gửi lệnh quay
│   ├── dashboard_protocol/          project kiểm hình học/giao thức C#
│   └── dashboard_ui/                kiểm WPF: thanh trượt và reconnect
└── docs/                            note so sánh và tài liệu này
```

Các thư mục do công cụ tạo như `build/install/log`, `bin/obj`, cache không phải thuật toán. `install/` là kết quả build để ROS tìm package; sửa source rồi thường cần build lại để cập nhật chương trình/thành phần cài đặt. `.hpp` khai báo kiểu và giao diện C++; `.cpp` chứa cài đặt; `.yaml` là tham số; `.xacro` sinh XML URDF; `.launch.py` mô tả cách khởi động các process.

`CMakeLists.txt` tạo thư viện `hiorobot_motion2350`, thư viện xử lý IMU, executable `imu_yaw_input`, sinh service và cài gateway/launch/config. File plugin XML nối tên `hiorobot/Motion2350System` trong Xacro với lớp C++ trong thư viện. Nếu thiếu bước build/cài plugin, URDF đúng vẫn chưa điều khiển được phần cứng.

`package.xml` khai báo những gói ROS cần có; nó không tự chứa source SLAM/EKF. Những gói đó được cài riêng và được launch sử dụng.

Metadata maintainer/email trong package dùng tài khoản GitHub `phamminhthanh03032005` và email noreply đã cấu hình cho Git. Đây là thông tin phụ trách package; ghi nhận nguồn kế thừa trong note so sánh vẫn được giữ, không đồng nghĩa toàn bộ thư viện/firmware đều tự viết từ đầu.

## 4. Phần cứng, mô hình và quy ước

### 4.1. Thông số hiện tại và mức tin cậy

| Hạng mục | Cấu hình/giá trị | Cần hiểu khi báo cáo |
| --- | --- | --- |
| Pi | Pi 5 RAM 8 GB, Ubuntu 24.04.5 ARM64, ROS Jazzy | Xử lý ROS/thuật toán, không trực tiếp tạo PWM motor |
| Motion | RP2350, CircuitPython 10.3.1 | Chương trình riêng trên vi điều khiển |
| Motor | 4 JGB37-520, 12 V, 176 RPM, có encoder | Thông số nhãn không phải tốc độ khi chịu mọi tải |
| Bánh | D65: đường kính 0,065 m, bán kính 0,0325 m | Controller dùng bán kính |
| Khoảng hai hàng bánh | 0,243 m trong model/controller | Xe skid-steer còn có ảnh hưởng trượt khi quay |
| Khoảng hai trục trước/sau | 0,180 m trong model | Liên quan hình học, ma sát khi quay |
| Hai sàn | 300 × 200 mm; dày 10 mm và 5 mm; hở 50 mm | Hình học mô hình dựa cấu hình đã cung cấp |
| Khối lượng tổng | Khoảng 2,35 kg do bạn cân | Tổng thực, nhưng phân bố khối lượng trong model là xấp xỉ |
| LiDAR | A1M8, USB CP2102, 115200 baud | Phát LaserScan từ driver riêng |
| MPU6050 | Gyro + accelerometer qua I2C | Hiện chỉ gyro đã xử lý được đưa vào EKF |
| HC-SR04 | Khoảng cách phía trước, tâm cao khoảng 45 mm so với đất | Chưa dùng tự dừng/tránh vật cản |

URDF đang phân bố khối lượng 1,50 kg phần dưới, 0,48 kg phần trên, 0,17 kg LiDAR và bốn bánh 0,05 kg/bánh, tổng 2,35 kg. Đây là cách gom khối lượng để mô phỏng; tâm khối lượng/quán tính chưa được đo riêng cho từng linh kiện.

### 4.2. Trục tọa độ và TF

Quy ước thân xe: **x ra trước** về HC-SR04, **y sang trái**, **z lên trên**. Tiến có `linear.x > 0`; quay trái có `angular.z > 0` khi nhìn từ trên xuống.

```mermaid
flowchart TD
    M[map] -->|"SLAM Toolbox"| O[odom]
    O -->|"EKF khi use_ekf=true"| B[base_link]
    B --> C[chassis]
    C --> U[upper_chassis]
    U --> L[lidar_link]
    L --> F[laser_frame]
    B --> W["4 wheel links: TF qua joint states"]
    B --> H["ultrasonic_frame: qua nhánh mô hình cảm biến"]
```

Sơ đồ giản lược các nhánh cố định; quan hệ parent cụ thể xem Xacro. `map` là hệ tọa độ bản đồ. `odom` là mốc tích lũy chuyển động cục bộ, cần liên tục nhưng có trôi. `base_link` gắn với thân xe. `laser_frame` là nơi diễn giải tia quét.

SLAM có thể sửa `map → odom` khi nhận ra sai lệch/loop closure. Vì vậy thấy mốc `odom` dịch tương đối với map chưa đủ kết luận odometry bị reset. Muốn phân biệt, phải theo dõi riêng `odom → base_link`, `map → odom`, thời điểm restart và log.

`base_link` của mô hình đặt ở cao độ trục bánh, không phải mặt đất. TF đã quan sát từ base tới laser khoảng `[-0.080, 0, 0.167]` m. Z đó là tương đối với base; không lấy nó làm chiều cao từ sàn nhà. Tọa độ HC-SR04 cũng đã trừ bán kính bánh khi quy từ độ cao mặt đất.

### 4.3. Visual, collision và inertia làm gì?

Trong `robot_core.xacro`, `visual` quy định hình nhìn thấy; `collision` cho mô phỏng tiếp xúc/va chạm; `inertial` cho khối lượng, tâm khối lượng và tensor quán tính. RViz chỉ hiện hình không chứng minh các thông số động lực học đúng.

Với hộp đồng chất kích thước a,b,c: `Ixx=m(b²+c²)/12`, các trục còn lại hoán vị tương ứng. Với trụ tròn đặc dọc trục z: `Izz=mr²/2`, `Ixx=Iyy=m(3r²+h²)/12`. Đây là xấp xỉ các vật đơn giản đang dùng, không mô tả chính xác từng pin, PCB và dây.

`robot.urdf.xacro` luôn ghép khung và LiDAR; `sim_mode=true` ghép `ros2_control.xacro` cho Gazebo; `false` ghép `motion_control.xacro` và cảm biến thật. LiDAR thật do driver phát scan, không phải do khối sensor mô phỏng trong URDF.

### 4.4. Dây, nguồn và thứ tự bánh

| Thứ tự trong mảng | Kênh | Bánh | PWM A/B | Encoder A/B | Dấu |
| --- | --- | --- | --- | --- | --- |
| 0 | M1 | Trái trước LF | GP8/9 | GP2/3 | −1 |
| 1 | M2 | Phải trước RF | GP10/11 | GP4/5 | +1 |
| 2 | M3 | Trái sau LB | GP12/13 | GP16/17 | −1 |
| 3 | M4 | Phải sau RB | GP14/15 | GP18/19 | +1 |

MPU6050: SCL GP27, SDA GP26. HC-SR04: TRIG GP0, ECHO GP1. Bảng là cấu hình phần mềm đã đối chiếu bằng thử từng bánh; báo cáo sơ đồ dây vẫn cần thể hiện đường nguồn, GND chung và xử lý mức điện áp thực tế. Không suy ra có mạch chuyển mức chỉ từ tên chân trong code.

Pin 3S cấp nhánh VIN motor và buck cấp Pi. Phải phân biệt điện áp cả bộ pin, điện áp sau buck và điện áp tại VIN lúc tải. BMS là lớp bảo vệ cuối của bộ pin, không phải lý do tiếp tục vận hành tới khi Pi tự sập. Trong xe này từng xảy ra sụt nguồn và tắt Pi; cần sạc/kiểm tra nguồn trước phiên đo.

Motion còn có thể nhận năng lượng qua USB: ngắt riêng VIN chưa đồng nghĩa mọi đường có khả năng cấp cho motor đều đã cách ly. Khi thử firmware có thể dùng cách kê chắc cả bốn bánh và đặt ngắt điện ở vị trí dễ thao tác như đã làm.

## 5. Firmware Motion: `code.py` và `motor_guard.py`

### 5.1. Đây là chương trình thật, không phải bài test

Pi giữ bản source ở `firmware/motion2350/`; bản thực thi phải được chép vào ổ `CIRCUITPY` của Motion. Vi điều khiển tự chạy `code.py` sau boot. Nó không chạy `ros2`, `colcon` hay node ROS.

Thứ tự chính: khởi tạo PWM zero → encoder → guard/watchdog/USB → MPU6050 và cảm biến → vòng lặp đọc lệnh, kiểm timeout, cập nhật điều khiển và phát dữ liệu. Nhấn Ctrl+C vào REPL làm dừng chương trình; lúc đó ROS sẽ không còn nhận firmware JSON như bình thường.

Các nhóm hàm:

| Hàm/khối | Nhiệm vụ |
| --- | --- |
| `set_motor_pwm()` | Chọn đầu A/B theo dấu và đặt duty đã giới hạn |
| `stop_all_motors()` | Đưa cả tám đầu PWM về zero |
| `lock_i2c()`, `read_register()`, `write_register()` | Giao tiếp thanh ghi MPU, có giới hạn chờ |
| `signed_word()` | Đổi hai byte MPU thành số nguyên có dấu |
| `read_mpu6050_rads()` | Đọc gyro/gia tốc, đổi đơn vị, xác định tính hợp lệ |
| `read_hcsr04_fast()` | Phát trigger, đo echo có timeout, trả khoảng cách/cờ đo |
| Vòng điều khiển | Tính tốc độ từ encoder, PI+bù trước cho bốn motor, chuẩn bị JSON |
| `MotorGuard` | Phân tích lệnh, khóa/zero sau lỗi hoặc mất lệnh |
| `TelemetryWriter` | Giữ tối đa một gói chờ và gửi USB không chặn |

### 5.2. Encoder biến thành góc và vận tốc

Gọi N=2482,47 count/vòng, n là số count đã nhân dấu. Firmware dùng:

```text
p = n × 2π/N                            rad
ω = (n_now − n_before) × 2π/(N × Δt)     rad/s
RPM = (n_now − n_before) × 60/(N × Δt)
```

Dấu encoder được chuẩn hóa để cả bốn bánh quay theo chiều xe tiến đều cho `p` tăng và `v` dương. Đây là lý do đã phải xoay/thử từng bánh, không suy luận chỉ từ “chiều kim đồng hồ” nhìn ở hai mặt đối diện.

N phụ thuộc cách đếm cạnh, `divisor`, encoder và hộp số. Tỷ số truyền 1:168 không tự nó cho N. Hệ số đang kế thừa nhóm cần được ghi đúng nguồn; muốn xác nhận độc lập, đánh dấu bánh rồi so count qua nhiều vòng hoàn chỉnh.

### 5.3. Bộ PI có bù trước

Vận tốc nhận qua USB là rad/s, nhưng bộ điều khiển trong firmware đổi mục tiêu sang RPM:

```text
RPM_target = ω_target × 60/(2π)
e = RPM_target − RPM_measured
u_ff = KF × RPM_target
u_P  = KP × e
I_candidate = I_previous + KI × e × Δt
u = u_ff + u_P + I
```

Bù trước cho PWM nền phù hợp tốc độ mong muốn. P phản ứng với sai lệch hiện tại. I tích lũy để bù sai lệch kéo dài do tải/ma sát. Khi tổng thử vượt giới hạn ±0,8, tích phân không tiếp tục tăng theo cách gây bão hòa; đó là anti-windup. Mục tiêu gần zero làm dừng PWM và xóa tích phân.

Giá trị `KF=0.34/60`, `KP=0.002`, `KI=0.003` giữ từ nhóm. Không gọi đây là PID vì không có thành phần D. PI giúp tốc độ bánh bám mục tiêu, nhưng không biết bánh có trượt trên gạch hay xe đang vượt gờ: encoder vẫn đếm chuyển động trục.

### 5.4. Giao thức USB

Một dòng lệnh Pi gửi Motion:

```text
CMD,2.000,2.000,2.000,2.000\n
```

Bốn số là rad/s theo LF,RF,LB,RB. Ký hiệu `\n` ở ví dụ chỉ byte xuống dòng kết thúc gói; không gửi hai ký tự dấu gạch chéo và n. Zero dùng cùng cấu trúc với bốn số 0.

Phản hồi là một JSON trên một dòng. Nhóm trường quan trọng gồm:

| Nhóm | Ý nghĩa |
| --- | --- |
| `p`, `v` | Bốn góc bánh rad và vận tốc rad/s |
| `gz`, `d` | Trường tương thích: yaw rate chọn trục và khoảng cách cm |
| Dữ liệu IMU ba trục, cờ hợp lệ | Cung cấp phép đo để Pi chuẩn bị đầu vào EKF |
| Sequence/tuổi/cờ HC-SR04 | Phân biệt phép đo mới với lần timeout hoặc giá trị giữ lại |
| `sensor_version`, `safety_version` | Phiên bản hợp đồng cảm biến/dừng |
| `hw_watchdog`, `cmd_armed`, `wheel_speed_limit` | Khả năng firmware báo về để driver kiểm tra |

Xem tên trường đầy đủ ở đoạn tạo packet trong `code.py` và nơi đọc ở `motion_telemetry.cpp`; không tự sửa một đầu của giao thức mà bỏ đầu còn lại.

### 5.5. Vì sao phải có guard và watchdog?

`MotorGuard.accept()` chỉ chấp nhận đủ bốn số hữu hạn trong giới hạn. `receive()` ghép từng byte thành dòng, giới hạn độ dài. `check()` kiểm tra USB còn connected và tuổi lệnh. `trip()` xóa mục tiêu và hạ `armed`.

Sau boot hoặc trip, một gói zero mới có thể mở lại `armed`; lệnh chạy cũ đang chờ không được tự mở motor. Cấu hình thực tế trong `code.py` đặt giới hạn 12 rad/s, dù constructor helper có giá trị mặc định khác.

Firmware dùng USB CDC với `write_timeout=0`; `TelemetryWriter` gửi dần phần chưa gửi, tránh một lệnh in bị chặn giữ toàn bộ vòng motor. Nếu khung chờ quá 0,2 s, phần điều khiển phát hiện lỗi. Hardware watchdog reset vi điều khiển nếu vòng chính không phục vụ trong khoảng 0,8 s. Đây là các lớp xử lý khác nhau; cần thử trên phần cứng để biết thời gian dừng thực, không chỉ nhìn metadata `true`.

## 6. Driver C++: nối firmware vào ros2_control

### 6.1. Lifecycle trong `Motion2350System`

Driver không tự là một ứng dụng độc lập có cửa sổ. Controller manager nạp thư viện theo plugin XML và gọi các hàm lifecycle:

| Hàm | Việc thực hiện |
| --- | --- |
| `on_init()` | Kiểm tra đúng bốn joint, command `velocity`, state `position/velocity`; đọc cổng và timeout từ URDF |
| `on_configure()` | Mở serial không chặn, đặt baud/DTR, giành quyền cổng; gửi zero và chờ firmware hợp lệ, bánh dừng |
| `on_activate()` | Lấy mốc vị trí encoder hiện tại, khởi tạo state/command trước khi chạy |
| `read()` | Nhận dữ liệu mới, kiểm tuổi phản hồi, đưa p/v vào state interfaces |
| `write()` | Lấy lệnh bốn bánh từ controller, kiểm hữu hạn/giới hạn, gửi `CMD` |
| Deactivate/cleanup/shutdown/error | Cố gửi zero, đóng/reset tài nguyên theo tình huống |

Configure có khoảng chờ tối đa 8 s, cần một số mẫu liên tiếp cho thấy bánh dừng. Nó còn kiểm `safety_version=2`, hardware watchdog và giới hạn bánh firmware đủ đáp ứng cấu hình. Firmware cũ không được coi là tương thích chỉ vì vẫn có trường `p` và `v`.

`receive()` tích lũy byte tới dấu xuống dòng, bỏ các dòng REPL/log không phải JSON và chỉ cập nhật bộ state khi đủ dữ liệu. `update_states()` ghi `position − origin` để đầu phiên ROS có mốc cục bộ mới. Việc controller khởi động lại vì vậy có thể đổi mốc odom; không nên restart controller giữa lượt mapping rồi tiếp tục xem đó là cùng một phép đo liên tục.

Khi phản hồi quá 0,5 s không còn mới hoặc I/O lỗi, driver trả lỗi và cố đưa lệnh zero. Bản hiện tại yêu cầu xử lý lỗi/restart có chủ động; không tự khôi phục chuyển động cũ sau khi USB quay lại.

`write()` giảm **cùng tỷ lệ** cả bốn lệnh nếu bánh lớn nhất vượt 12 rad/s. Cách này giữ tỷ lệ trái/phải của lệnh rẽ tốt hơn việc cắt riêng từng bánh. Tuy nhiên tốc độ thực tế vẫn còn bị PWM, tải và nguồn giới hạn.

### 6.2. `MotionTelemetry` tách công việc xuất topic

`receive()` chuyển packet mới cho `MotionTelemetry.update()`. Timer gọi `publish()` lấy snapshot; mutex dùng `try_lock` để bỏ một lượt bận thay vì chặn. Mỗi packet chỉ được xuất một lần và mẫu quá cũ bị bỏ.

Timer khoảng 20 ms không có nghĩa cảm biến tạo 50 mẫu mới/giây: firmware điều khiển/phát gói khoảng 30 Hz, HC-SR04 khoảng 10 Hz.

- `/imu/data_raw`: gyro XYZ rad/s, gia tốc XYZ m/s², frame `imu_sensor_frame`. Orientation chưa được ước lượng nên covariance đầu orientation là −1. Tên raw ở đây là trước bước chiếu yaw trên Pi; gyro đã có xử lý offset trong firmware.
- `/imu/data`: trường yaw tương thích từ `gz`. Topic này còn được giữ, nhưng cấu hình EKF hiện tại dùng `/imu/ekf`.
- `/ultrasonic/range`: cm được đổi sang m; chỉ xuất mẫu hợp lệ/mới theo sequence và tuổi đo. Frame là `ultrasonic_frame`, khoảng dùng 0,02–2,5 m. Góc mở khoảng 15° là giả định cấu hình, chưa phải kết quả đo chùm tia trên xe.

Timestamp cảm biến được gắn phía Pi khi nhận packet, không phải đồng hồ đo độc lập đồng bộ trên RP2350. Vì vậy vẫn có độ trễ USB/chu kỳ đọc; khi đánh giá đồng bộ cần nhớ giới hạn này.

## 7. Vận tốc thân xe, bốn bánh và odometry

`real_controllers.yaml` khai báo hai controller:

- `joint_broad`: đưa state bánh thành `/joint_states` để URDF/TF và node IMU dùng.
- `diff_cont`: đổi vận tốc thân xe thành lệnh bánh và tính odometry từ phản hồi encoder.

Cả hai do `controller_manager` chạy. Cấu hình thật có update rate 30 Hz, `open_loop=false`, `position_feedback=true`: odometry dựa vào góc bánh đo được, không giả định bánh luôn chạy đúng bằng lệnh gửi.

### 7.1. Động học vi sai xấp xỉ cho xe skid-steer

Gọi v là vận tốc tiến m/s, Ω là tốc độ quay rad/s, r=0,0325 m, b=0,243 m:

```text
ω_left  = (v − bΩ/2) / r
ω_right = (v + bΩ/2) / r
```

Hai bánh cùng bên nhận cùng mục tiêu. Tiến: cả hai bên dương. Quay trái tại chỗ: trái âm, phải dương. Quay phải thì ngược lại. Xe bốn bánh cố định trục phải có trượt ngang khi quay; đây là mô hình vi sai tương đương, không phải cơ cấu lái Ackermann.

Ví dụ v=0,10 m/s, Ω=0 cho khoảng 3,077 rad/s mỗi bánh. Quay tại chỗ Ω=0,60 rad/s cho trái khoảng −2,243 và phải +2,243 rad/s. Đây là lệnh tính toán, không phải cam kết xe quay đạt đúng tốc độ đó trên mọi sàn.

Thanh trượt “tốc độ quay” thay Ω. Giữ 0,6 rad/s trong 3 s cho góc lý tưởng 1,8 rad, nhưng thời gian tăng tốc, ma sát và trượt khiến góc thật khác. Chưa có bộ điều khiển góc kín để tự dừng đúng 90°.

### 7.2. Từ encoder tới odometry

Trong mỗi khoảng thời gian, lấy trung bình góc hai bánh mỗi bên. Diễn giải hình học:

```text
Δs_left  = r × mean(Δθ_front_left, Δθ_rear_left)
Δs_right = r × mean(Δθ_front_right, Δθ_rear_right)
Δs = (Δs_right + Δs_left) / 2
Δψ = (Δs_right − Δs_left) / b
```

Sau đó tích phân chuyển động theo hướng xe để cập nhật x,y,yaw. Có thể hiểu bằng công thức gần đúng điểm giữa `Δx≈Δs cos(ψ+Δψ/2)`, `Δy≈Δs sin(ψ+Δψ/2)`; controller chính thức có cài đặt tích phân của nó, không phải một hàm tự viết trong driver dự án.

Độ tin cậy bị ảnh hưởng bởi bán kính bánh, count/vòng, khoảng cách hiệu dụng khi quay, bánh trượt, một bánh không quay, và việc xe bị nhấc/vượt gờ. Encoder chỉ biết trục quay, không trực tiếp đo xe dịch bao nhiêu trên đất.

`/odom` chứa pose, twist và covariance. Khi bật EKF, vẫn cần `/odom` làm phép đo, nhưng controller không phát TF cạnh odom→base nữa. Xem chi tiết loại giao diện/phản hồi ở [tài liệu diff_drive_controller](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html).

## 8. MPU6050 và EKF

### 8.1. Vì sao không dùng thẳng gyro Z?

Bạn nói bo nằm sát sàn nhưng khi xe đứng yên, gia tốc đo được phân bố trên nhiều trục. Điều đó có thể do hướng/độ nghiêng lắp hoặc sai lệch cảm biến; không nên lập tức coi Z thô bằng trục quay yaw thân xe.

`imu_yaw_input.cpp` theo dõi `/joint_states` và `/imu/data_raw`. Nó chỉ lấy mốc khi đủ bốn bánh đứng yên, dữ liệu còn mới và các đại lượng hợp lệ. `yaw_projection.hpp` chứa phần tính toán:

1. Gom 150 mẫu liên tiếp, khoảng 5 s ở 30 Hz.
2. Loại/khởi tạo lại chuỗi lấy mốc nếu bánh chuyển động, độ lớn gyro lớn hoặc độ lớn gia tốc ngoài khoảng kiểm tra 7,5–12 m/s².
3. Lấy trung bình vector gia tốc rồi chuẩn hóa thành hướng “up” trong hệ trục cảm biến.
4. Lấy trung bình gyro làm bias và tính phương sai phép chiếu. Áp dụng sàn phương sai 0,0004 để không khai báo phép đo gần như tuyệt đối.
5. Khi đã ready, trừ bias rồi chiếu gyro lên hướng up.

```text
up = mean(acceleration) / norm(mean(acceleration))
bias = mean(gyro_when_stopped)
yaw_rate = dot(gyro − bias, up)
```

Đây là cách lấy tốc độ quay quanh phương thẳng đứng cho xe chạy phẳng. Không phải thuật toán AHRS 3D, không tìm hướng Bắc và không tự hiệu chuẩn đủ ma trận sai lệch accelerometer. Nếu tháo/lắp đổi góc IMU sau lấy mốc thì cần khởi động/lấy mốc lại. Khi xe nghiêng nhiều qua gờ, giả định chuyển động phẳng cũng yếu đi.

`/imu/ready` dùng durability transient-local để subscriber mới nhận được trạng thái đã công bố. Timer theo dõi mẫu cũ để hạ ready khi dữ liệu mất. `/imu/ekf` gắn frame `base_link`, chỉ có yaw rate cần thiết; không phải đo orientation của xe.

### 8.2. EKF nhận gì và bỏ gì?

`config/ekf.yaml` dùng node `ekf_filter_node` thuộc robot_localization. Dự án **cấu hình bộ lọc có sẵn**, không cài lại EKF trong C++.

Mảng lựa chọn có 15 vị trí theo thứ tự:

```text
x, y, z, roll, pitch, yaw,
vx, vy, vz, vroll, vpitch, vyaw,
ax, ay, az
```

| Đầu vào | Biến bật | Giải thích |
| --- | --- | --- |
| `/odom` | vx, vy, vyaw | Vận tốc bánh; vy=0 thể hiện ràng buộc không chuyển động ngang theo mô hình |
| `/imu/ekf` | vyaw | Tốc độ quay gyro sau lấy mốc/chiếu |
| Orientation IMU | Không dùng | MPU6050 hiện không cung cấp hướng tuyệt đối đã kiểm chứng |
| Gia tốc IMU | Không dùng | Tránh tích phân gia tốc chưa hiệu chuẩn thành vị trí trôi nhanh |
| Pose tích phân từ `/odom` | Không fuse trực tiếp | Tránh đưa lại cùng thông tin encoder dưới nhiều dạng tương quan |

Ràng buộc vy=0 là xấp xỉ của mô hình; skid-steer khi quay vẫn có trượt ngang. Covariance ban đầu được cấu hình để bắt đầu tích hợp, chưa phải sai số đã đo trên mọi loại sàn. Chi tiết cách chọn biến và tránh thông tin trùng có trong [hướng dẫn cấu hình robot_localization](https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ros2/doc/configuring_robot_localization.rst).

Cấu hình khác: `frequency=30`, `two_d_mode=true`, `world_frame=odom`, `publish_tf=true`, `use_control=false`. Khi không có phép đo mới, bộ lọc có thể dự đoán trạng thái; có output không có nghĩa mọi sensor đang tốt. Gateway vì vậy kiểm riêng độ mới từng nguồn.

### 8.3. Cơ chế EKF cần hiểu để báo cáo

Diễn giải toán học tổng quát của bộ lọc mở rộng:

```text
Dự đoán:  x⁻ = f(x, Δt)
          P⁻ = F P Fᵀ + Q
Cập nhật: K = P⁻ Hᵀ (H P⁻ Hᵀ + R)⁻¹
          x = x⁻ + K (z − h(x⁻))
          P được cập nhật theo bước hiệu chỉnh
```

x là trạng thái ước lượng, P là độ bất định của trạng thái, z là phép đo, R là độ bất định phép đo, Q là nhiễu mô hình; F/H là các Jacobian tuyến tính hóa. Covariance thấp hơn làm phép đo có trọng số lớn hơn trong điều kiện tương ứng. Không hiểu R như “chỉnh nhỏ thì chính xác hơn”.

Encoder giúp suy ra tiến/lùi và quay. Gyro bổ sung thông tin quay mà encoder có thể sai vì trượt. EKF giúp kết hợp, nhưng vẫn có trôi vì không có mốc toàn cục trong tầng này. SLAM mới dùng cấu trúc môi trường LiDAR để hiệu chỉnh mối liên hệ với map.

Một cạnh TF chỉ có một chủ phát: khi `use_ekf=true`, `launch_robot.launch.py` ghi đè `enable_odom_tf=false` cho diff_cont và để EKF phát `odom → base_link`. Khi chỉ chạy base không EKF, controller có thể phát cạnh này.

## 9. LiDAR, SLAM và lưu/nạp map

### 9.1. LiDAR thật tạo phép đo như thế nào?

`launch_real.launch.py` khởi chạy `sllidar_node` của package ngoài `sllidar_ros2` với baud 115200, frame `laser_frame`, bù góc và thời gian thực. Dữ liệu đi bằng USB khác Motion; không qua RP2350.

Một `LaserScan` chứa dãy khoảng cách theo góc: điểm k có góc `angle_min + k×angle_increment`. Đổi điểm về mặt phẳng LiDAR bằng `x=r cos(angle)`, `y=r sin(angle)`; TF đưa nó vào hệ xe/map. Những khoảng ngoài giới hạn, không có phản hồi hoặc không hữu hạn phải được thư viện xử lý theo loại dữ liệu.

Mô phỏng dùng sensor Gazebo và `/scan` qua bridge; xe thật dùng driver USB. Không mở cả hai nguồn `/scan` trong cùng hệ thống để rồi coi đó là cùng một cảm biến.

**LiDAR vẫn quay chưa chứng minh đã có `/scan`.** Hiện có trường hợp SDK không bắt đầu scan, ví dụ log mã `80008000`, trong khi motor quay. Chính sách `respawn` sau 5 s chỉ áp dụng khi process thoát; không chữa trường hợp process còn sống nhưng không xuất mẫu.

### 9.2. SLAM dùng dữ liệu gì?

SLAM Toolbox nhận scan và tra TF nối `odom`, `base_link`, `laser_frame` tại thời điểm phép đo. Luồng khái niệm:

1. Dùng odometry làm dự đoán ban đầu vị trí của scan mới.
2. Scan matching tìm phép dịch/quay khiến scan khớp cấu trúc đã quan sát.
3. Lưu những tư thế/scan cần thiết vào pose graph, với các ràng buộc giữa chúng.
4. Khi phát hiện quay về vùng đã đi, bổ sung loop closure và tối ưu graph.
5. Dùng các scan đã gắn tư thế để tạo lưới occupancy; xuất `/map` và TF `map → odom`.

Bộ tối ưu Ceres và triển khai SLAM nằm trong thư viện ngoài; gateway chỉ quản lý phiên và lưu/nạp. Xem [mô tả của SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox#introduction).

`mapper_params_online_async.yaml` chọn mapping bất đồng bộ; cấu hình hiện dùng ô 0,025 m, khoảng laser 0,15–12 m, ngưỡng dịch chuyển khoảng 0,1 m và góc khoảng 0,1 rad, chu kỳ cập nhật map khoảng 1 s. Ý nghĩa: không nhất thiết thêm một node graph cho mọi gói scan khi xe gần như đứng yên. **Ô 2,5 cm không đồng nghĩa định vị chính xác 2,5 cm.**

Map có ô chưa biết, trống, vật cản. LiDAR 2D chỉ nhìn một mặt phẳng cao độ; không tạo bản đồ 3D mọi vật và không thấy chắc chắn chướng ngại dưới/trên mặt quét.

### 9.3. Bốn file map dùng vào đâu?

Ví dụ lưu tên `test1` trên Pi:

```text
~/hiorobot_ws/maps/test1.pgm
~/hiorobot_ws/maps/test1.yaml
~/hiorobot_ws/maps/test1.data
~/hiorobot_ws/maps/test1.posegraph
```

| File | Chức năng |
| --- | --- |
| `.pgm` | Ảnh raster lưới occupancy để quan sát/trao đổi |
| `.yaml` | Độ phân giải, origin, đường dẫn ảnh và ngưỡng diễn giải |
| `.posegraph` và `.data` | Cặp graph/dữ liệu serialize của SLAM Toolbox để dùng chế độ localization hiện tại |

Chỉ giữ ảnh PNG/chụp màn hình là chưa đủ để tái chạy localization này. Cũng không nạp file `.yaml` lưới vào chỗ launch yêu cầu prefix graph rồi mong nó tương đương.

Gateway gọi service serialize graph, kiểm hai file graph có dữ liệu rồi ghi PGM/YAML từ `OccupancyGrid`. Dữ liệu ảnh được đảo thứ tự hàng để đúng quy ước ảnh, YAML giữ origin của map. Tên chỉ nhận chữ/số/gạch dưới/gạch ngang; không ghi đè tên đã có và không dùng tên như lệnh shell.

Nếu thao tác lưu báo lỗi, kiểm kết quả bốn file trước khi thử tên khác; ghi file không phải giao dịch nguyên tử bao trùm cả bộ nên có thể có bộ chưa hoàn chỉnh sau lỗi. Không lấy mỗi thông báo kết nối làm bằng chứng đã lưu thành công.

### 9.4. Định vị trên map cũ

C# chọn tên map và gửi ước lượng `x,y,yaw` ban đầu. UI nhập hướng bằng độ, đổi sang radian khi gọi service. Pi kiểm graph rồi dừng process SLAM cũ, tạo tham số và chạy node localization. Base, encoder và EKF tiếp tục hoạt động; không cần reset cả xe chỉ để đổi mode.

Vị trí gợi ý giúp scan matching bắt đầu gần vùng đúng. “Lấy vị trí đang hiển thị làm gợi ý” chỉ hợp lý nếu xe còn ở gần vị trí tương ứng; nếu đã nhấc xe sang nơi khác, số cũ không tự biết điều đó. Đây không phải định vị toàn cục tự động và không phải AMCL.

Hai thao tác UI có ý nghĩa khác nhau:

- **Xóa nét quỹ đạo:** chỉ bỏ đường đã vẽ trên C#, không sửa map/odom/EKF.
- **Bản đồ mới → Quét lại:** tạo phiên mapping mới, thay nội dung map đang quan sát. Map đã lưu ở tên khác không tự bị xóa.

Map “room_demo” trong repository là dữ liệu mô phỏng để minh họa/báo cáo. Map thật của phiên chạy trên Pi phải giữ riêng đúng môi trường, không trộn hai bộ để đánh giá.

## 10. Gateway, lệnh có thời hạn và các tầng dừng

### 10.1. `dashboard_server.py` thực hiện những việc nào?

Đây là node Python trên Pi, không phải server web vẽ giao diện. Nó có bốn nhóm trách nhiệm:

| Nhóm | Các hàm tiêu biểu | Quan hệ với thành phần khác |
| --- | --- | --- |
| Theo dõi dữ liệu | `mark()`, `ready()`, `fresh()`, `poll_nodes()`, `drive_reason()` | Kiểm timestamp sensor, IMU ready, controller active, SLAM lifecycle |
| Điều khiển | `leased_command()`, `inhibit_motion()`, `tick()` | Kiểm lệnh qua `DriveLease`, xuất TwistStamped ở 10 Hz |
| Cung cấp UI | `state()`, `report()` | Trạng thái JSON, pose tra từ TF, tên map/giới hạn hiện tại |
| Quản lý SLAM/map | `start_session()`, `stop_slam()`, `request()`, `write_grid()` | Chạy đúng một phiên SLAM, gọi serialize, lưu và nạp graph |

Khi chế độ dashboard bật, gateway sở hữu process SLAM con. `launch_real` không khởi chạy thêm một SLAM song song. Nếu gateway thoát, full launch được yêu cầu dừng. Khi controller manager/EKF/node IMU thoát, launch cũng có cơ chế yêu cầu shutdown; không tự restart base rồi tiếp tục lệnh cũ.

Đổi/lưu map dùng khóa thao tác để tránh hai yêu cầu cùng lúc. Worker và executor nhiều thread cho phép xử lý kết quả service trong khi một yêu cầu đang đợi. Trạng thái busy và các lần chuyển phiên khóa lệnh chạy; sau đó phải thả nút/mở lại theo UI.

### 10.2. Một lệnh từ C# đi qua những bước nào?

```mermaid
sequenceDiagram
    participant C as C#
    participant R as rosbridge
    participant G as dashboard_server
    participant D as diff_cont
    participant M as Motion
    G->>R: status + token có hạn
    R->>C: trạng thái và token
    C->>R: held=false, vận tốc zero, client ID
    R->>G: /dashboard/drive (JSON String)
    G->>G: xác nhận nguồn đủ mới, mở quyền cho client
    C->>R: giữ nút: held=true, linear/angular, token
    R->>G: lệnh đang giữ
    G->>D: /cmd_vel có timestamp Pi
    D->>M: qua driver: 4 vận tốc bánh
    C->>R: thả nút: held=false, zero
    R->>G: yêu cầu dừng
    G->>D: vận tốc zero
    Note over G,M: Nếu client mất: timeout gateway; nếu Pi/USB mất: guard Motion
```

`drive_lease.py` dùng thời gian monotonic trên Pi. Token sống 0,8 s và được cấp mới trong status; khoảng không nhận lệnh hợp lệ quá 0,3 s làm trip. `client` xác định chủ điều khiển; gói nonzero không tự mở quyền sau boot/lỗi. `held=false` hợp lệ phải kèm hai vận tốc zero.

Thời hạn giúp gói cũ trong hàng đợi mạng không trông như lệnh mới chỉ vì vừa tới Pi. Đây là cơ chế độ mới/quyền điều khiển của ứng dụng, không phải hệ thống đăng nhập hay mã hóa chống truy cập trái phép. Không mở rosbridge ra Internet chỉ vì giao thức có token.

C# gửi số double 0 có thể được JSON biểu diễn là `0`. Python đọc thành int; gateway chuyển rõ về float trước khi gán ROS float64. Việc nhỏ này từng là lỗi tích hợp làm process thoát, nên có test hồi quy.

Topic `/dashboard/cmd_vel` cũ còn được nhận để dừng/khóa; không phải đường lệnh chạy chính. Không bật teleop ngoài gateway cùng lúc: nhiều publisher `/cmd_vel` có thể tranh nhau, vượt ý nghĩa khóa ở gateway.

### 10.3. Khi nào dashboard khóa điều khiển?

Gateway yêu cầu controller active, IMU ready và mới, odometry mới, scan mới, SLAM active, không busy/lỗi và đã mở điều khiển. Nguồn scan/odom quá khoảng 1 s hoặc IMU quá 0,5 s không còn được coi là mới. Thời hạn lệnh kiểm riêng, không lấy mỗi việc WebSocket còn kết nối làm điều kiện đủ.

Bản v5 bỏ profile thử và checkbox giá kê. Sau boot/chuyển phiên/lỗi, chỉ cần thả hết phím/nút rồi bấm **Cho phép điều khiển** (`drive_enable`) khi các nguồn đã khỏe. Gateway vẫn khóa sau mất tín hiệu và yêu cầu gói zero trước lệnh chạy; không tự chạy lại khi mạng về. Trần luôn là 0,35 m/s và 2 rad/s; C# khởi đầu 0,25 m/s và 0,8 rad/s, giữ giá trị người dùng chọn qua các lần kết nối lại trong cùng cửa sổ.

Giới hạn driver/firmware là rad/s **bánh**, còn UI/controller là m/s và rad/s **thân xe**. Đây không phải cùng một tham số. Với v=0,35 m/s đi thẳng cần khoảng 10,77 rad/s mỗi bánh; quay tại chỗ Ω=2 rad/s cần khoảng 7,48 rad/s mỗi bên. Nếu kết hợp đồng thời cả hai cực đại, bánh ngoài yêu cầu khoảng 18,25 rad/s: driver giảm đồng đều về trần 12, nên vận tốc thân xe thực không đạt đồng thời cả hai mức đặt. Nguồn/tải cũng quyết định khả năng bám thực. Thanh trượt là giá trị vật lý đặt, không phải phần trăm PWM; không chọn tốc độ chỉ theo vị trí núm trên giao diện khác.

### 10.4. Các lớp dừng và giới hạn kiểm chứng

| Lớp | Khi nào có tác dụng | Điều không tự đảm bảo |
| --- | --- | --- |
| C# | Thả nút/phím, Space/Esc, mất focus, đóng/ngắt kết nối cố gửi zero | Không gửi được gì nếu mạng/app đã chết |
| Gateway Pi | Lệnh quá hạn, token sai/cũ, nguồn đo lỗi, khóa/chuyển map | Nếu chính Pi treo, cần lớp thấp hơn |
| diff_cont | `/cmd_vel` quá hạn 0,5 s thì phanh theo controller | Gateway vẫn phát một lệnh cũ sẽ làm timeout này không tự đủ |
| Driver | Phản hồi USB cũ/lỗi thì zero và trả lỗi | Ghi zero có thể thất bại khi USB đứt |
| Motion guard | Mất CMD 0,35 s, USB disconnected, gói sai, TX nghẽn | Vòng xử lý bị treo cần watchdog phần cứng |
| Hardware watchdog | Reset nếu firmware không feed khoảng 0,8 s | Cần kiểm đường điện/PWM và hành vi thực tế |
| Ngắt điện cơ học | Người dùng dừng nguồn khi các lớp khác không đủ | Phải tiếp cận được và ngắt đúng nhánh có khả năng cấp motor |

Sau lỗi, không tự tái phát chuyển động đang giữ từ trước; phải thả/mở lại. Không gọi hệ thống “an toàn tuyệt đối”. Những bài thử đã làm chỉ xác nhận các trường hợp cụ thể; đặc biệt test giả không chứng minh phần công suất thực đã ngắt.

## 11. Giao diện C# hiểu dữ liệu và vẽ xe thế nào?

### 11.1. Vai trò từng file

`HiorobotDashboard.csproj` chọn WPF và .NET 10 cho Windows. `App.xaml`/`App.xaml.cs` khởi tạo ứng dụng; `AssemblyInfo.cs` khai báo tài nguyên assembly. `MainWindow.xaml` định nghĩa bố cục. Logic tương tác trong `MainWindow.xaml.cs` theo dõi trạng thái kết nối, dữ liệu mới, map generation, profile và phím/nút đang giữ.

`RosbridgeClient.cs` thương lượng nén WebSocket per-message deflate với rosbridge (launch bật `use_compression=true`), giảm số byte truyền trên Wi-Fi mà không đổi nội dung JSON/map. Bản đồ lên C# tối đa một lần mỗi 2 giây; odometry/gyro hiển thị tối đa 4 Hz, siêu âm 2 Hz. Nhịp cảm biến, EKF/SLAM và lệnh motor trên Pi không bị hạ.

Client có một vòng nhận WebSocket và tuần tự hóa việc gửi để tránh hai lệnh ghi đồng thời lên socket. Nó subscribe topic, advertise/publish lệnh và chờ phản hồi service theo ID. Hàng đợi topic được giới hạn để không cố hiển thị mãi các pose cũ. Mất transport phải thông báo UI; nó không có khả năng sửa Wi-Fi hoặc driver USB.

`MapGeometry.cs` đọc OccupancyGrid và biểu diễn pose 2D, origin, kích thước, resolution. `MapView.cs` vẽ map, robot, lưới mét, quỹ đạo và xử lý zoom/pan. Quỹ đạo có giới hạn số điểm; đây là đường biểu diễn các pose nhận được, không phải kế hoạch đường đi.

### 11.2. Từ ô map tới tọa độ và pixel

Ô i,j có vị trí tâm trong hệ map:

```text
p_local = [(i+0.5) × resolution, (j+0.5) × resolution]
p_map = translation_origin + rotation_origin × p_local
```

Phải dùng cả origin và resolution. Không lấy số cột/hàng nhân một hệ số tùy ý rồi đặt xe bằng tọa độ odom. Khi vẽ ảnh, trục y màn hình đi xuống còn y map đi lên, nên cần đảo hàng hoặc đảo phép đổi tọa độ tương ứng.

Biểu tượng xe đặt theo `/dashboard/pose`, cùng frame map. Quaternion được đổi yaw bằng công thức `atan2(2(wz+xy), 1−2(y²+z²))`; UI hiển thị độ cho dễ đọc. Các phép tính ROS/động học dùng radian.

OccupancyGrid dùng −1 cho chưa biết, thang 0–100 cho mức chiếm chỗ. UI chọn màu theo ngưỡng; màu là diễn giải hiển thị. Hình biểu tượng robot mang tính minh họa, không phải footprint được một hệ thống tránh va chạm sử dụng.

### 11.3. Các giá trị trên UI lấy ở đâu?

| Giá trị | Nguồn | Đừng nhầm với |
| --- | --- | --- |
| X,Y,hướng trên map | `/dashboard/pose`, Pi tra TF map→base | Pose riêng của `/odom` |
| Vận tốc EKF | `/odometry/filtered` | Tốc độ đặt trên thanh trượt |
| Gyro đã xử lý | `/imu/ekf` | Góc yaw tuyệt đối |
| HC-SR04 | `/ultrasonic/range` | Khoảng cách LiDAR hoặc hệ tránh vật cản |
| Map | `/map` | Ảnh chụp màn hình hoặc world Gazebo |
| Base/IMU/LiDAR/SLAM, khóa chạy | `/dashboard/status` | Đánh giá sai số định vị đã đo |

Thông báo “Có TF map → base_link mới” chỉ chứng minh có ước lượng đủ mới để hiển thị. Muốn đánh giá đúng/sai, cần vị trí/hướng tham chiếu ngoài hệ thống.

## 12. Bảng topic, service, đồng hồ và QoS

| Tên | Kiểu | Bên tạo → bên dùng | Nhịp/ý nghĩa hiện tại |
| --- | --- | --- | --- |
| `/dashboard/drive` | `std_msgs/String` chứa JSON | C# → gateway | Khoảng 10 Hz khi client làm việc; có held/token/client |
| `/cmd_vel` | `geometry_msgs/TwistStamped` | Gateway → diff_cont | 10 Hz; v m/s, Ω rad/s; timestamp Pi |
| `/joint_states` | `sensor_msgs/JointState` | joint_broad → RSP/IMU | Theo cấu hình controller, khoảng 30 Hz |
| `/odom` | `nav_msgs/Odometry` | diff_cont → EKF/gateway | Khoảng 30 Hz, encoder |
| `/imu/data_raw` | `sensor_msgs/Imu` | telemetry → imu_yaw_input | Theo packet mới, khoảng 30 Hz |
| `/imu/ekf` | `sensor_msgs/Imu` | imu_yaw_input → EKF/UI | Yaw rate sau lấy mốc |
| `/imu/ready` | `std_msgs/Bool` | imu_yaw_input → gateway | Trạng thái giữ lại cho subscriber mới |
| `/ultrasonic/range` | `sensor_msgs/Range` | telemetry → UI | Khoảng 10 Hz, mét |
| `/odometry/filtered` | `nav_msgs/Odometry` | EKF → gateway/UI | 30 Hz theo cấu hình |
| `/scan` | `sensor_msgs/LaserScan` | Slamtec → SLAM/gateway | Thực tế đã quan sát khoảng 7,27 Hz; không cố định từ UI |
| `/map` | `nav_msgs/OccupancyGrid` | SLAM → gateway/UI | Cập nhật khoảng 1 s khi mapping |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | EKF/SLAM/RSP → tf2 | Transform động/cố định |
| `/dashboard/status` | `std_msgs/String` JSON | Gateway → C# | 0,5 s/lần |
| `/dashboard/pose` | `geometry_msgs/PoseStamped` | Gateway → C# | Theo report, chỉ khi TF đủ mới |
| `/dashboard/command` | `hiorobot/DashboardCommand` service | C# → gateway | list/save/mapping/localization/drive_enable |

Service có request gồm action, tên map, x,y,yaw; response gồm success, message và state_json. Topic dùng dữ liệu liên tục; service dùng yêu cầu có kết quả. Không dùng service để gửi từng phím 10 Hz.

Xe thật dùng `use_sim_time=false`; mô phỏng dùng true và `/clock` từ Gazebo. Sai lựa chọn có thể làm timeout, TF hoặc lệnh luôn cũ. C# không đóng timestamp ROS điều khiển bằng Windows; gateway làm trên Pi. Timeout dùng monotonic để tránh đồng hồ hệ thống nhảy làm thay đổi tuổi lệnh.

QoS sensor-data ưu tiên mẫu mới, thường best-effort; trạng thái/map có transient-local để bên vừa vào nhận dữ liệu giữ lại. Khi echo sensor có thể cần `--qos-reliability best_effort`; với `/imu/ready` cần durability tương thích. Không thấy echo chưa đủ kết luận node không chạy: kiểm đúng domain, topic type và QoS trước.

## 13. Khởi động, chạy và kết thúc một phiên thật

### 13.1. Trước khi chạy

Pin đã sạc, đầu dây M1/M2/M3/M4 chắc, LiDAR cắm đúng USB, không có miniterm/test motor đang giữ Motion. Kê chắc bánh khi kiểm dừng. Pi và laptop cùng mạng; IP có thể đổi sau mỗi lần kết nối hotspot, dùng `hostname -I` thay vì nhớ IP hôm trước.

Cổng by-id đang theo thiết bị của xe này:

```text
Motion: /dev/serial/by-id/usb-Cytron_MOTION_2350_Pro_F0107F4AB4270408-if00
LiDAR:  /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
```

By-id giúp tránh nhầm khi ttyUSB0/ttyACM0 đổi, không chữa được dây USB lỏng hoặc adapter không trả lời.

### 13.2. Một điểm start, không mở các launch trùng

Trong SSH Pi:

```bash
python3 ~/hiorobot_ws/src/hiorobot/scripts/robot_session.py start
python3 ~/hiorobot_ws/src/hiorobot/scripts/robot_session.py status
python3 ~/hiorobot_ws/src/hiorobot/scripts/robot_session.py logs --tail 50
```

`robot_session.py` tạo session riêng, lưu PID, tick bắt đầu process và boot ID, ghi log trong `~/hiorobot_ws/log/robot_sessions/`. Các dữ liệu đó giúp tránh gửi stop nhầm PID đã được hệ điều hành tái sử dụng. Start lặp lại không mở thêm bản do chính script quản lý.

`run_robot.sh` source Jazzy → overlay driver `~/ros2_ws` → overlay `~/hiorobot_ws`, kiểm package/cổng rồi gọi `launch_real` với dashboard và rosbridge, tắt Foxglove không cần thiết. `local_setup.bash` giúp ghép đúng overlay hiện có thay vì vô tình thay đường tìm package từ workspace khác.

Full launch mở base, IMU/EKF, LiDAR, rosbridge và gateway. Joint broadcaster được spawn trước diff controller. Gateway khởi SLAM; IMU cần xe đứng yên để ready. Lúc chờ một nhánh, không cần mở thêm driver tương tự từ terminal khác.

Mất SSH chỉ làm mất cửa sổ điều khiển shell; session tách nền có thể vẫn chạy. Dùng `status/logs` sau khi vào lại. `uptime` và boot ID mới giúp phân biệt Pi reboot với Wi-Fi rớt, không kết luận từ câu `client_loop: ... Connection reset` một mình.

### 13.3. C# và lượt quét

Mở `dashboard/dist/HiorobotDashboard.exe` trên Windows hoặc chạy project trong Visual Studio. Giữ cả bốn file trong dist cạnh nhau, cài .NET 10 Desktop Runtime phù hợp. Địa chỉ là `ws://<IP-Pi>:9090`.

Đợi dữ liệu đủ, thả hết nút và bấm Cho phép điều khiển. Không cần qua chế độ giá kê để mở thanh trượt nữa. Sau thay đổi chương trình điều khiển, vẫn kiểm dừng với bánh kê trước khi thử trên sàn. Khi chạy bắt đầu tốc độ vừa phải; mất tín hiệu thì xe dừng, sau nối lại thả phím và bấm cho phép, tốc độ đã chọn được giữ. Đi vòng có vùng quan sát chồng lặp, hạn chế quay gấp và vượt gờ trong lượt đo. Nếu map đã sai rõ, không tiếp tục quét thật lâu rồi coi việc lưu sẽ sửa nó.

Khi hoàn tất: thả nút/nhấn dừng → đợi xe đứng yên → đặt tên mới và lưu map → kiểm thông báo đủ bốn file. Nếu muốn thử localization ngay, giữ xe ở vị trí đã biết, lấy vị trí đang hiển thị làm gợi ý hợp lý, nạp map, đợi scan khớp và mở lại điều khiển theo UI. Sau khi đã nhấc xe đổi chỗ phải cập nhật gợi ý.

### 13.4. Dừng phiên

```bash
python3 ~/hiorobot_ws/src/hiorobot/scripts/robot_session.py stop
```

Nếu cần tắt Pi sau khi chương trình dừng:

```bash
sudo poweroff
```

Đợi hệ thống tắt rồi mới ngắt nguồn. Nếu motor chạy ngoài ý muốn hoặc mất điều khiển, ưu tiên ngắt điện phần cứng; đừng phụ thuộc kết nối SSH để xử lý tình huống đó.

### 13.5. Khi LiDAR báo chờ

Đã gặp hai trạng thái: driver không giao tiếp được USB từ đầu, hoặc process vẫn sống/motor vẫn quay nhưng không phát scan. Kiểm tra trong SSH:

```bash
source /opt/ros/jazzy/setup.bash
# Chạy trong lúc phiên robot đang mở driver, không mở thêm driver thứ hai.
timeout 10s ros2 topic hz /scan
```

**Lệnh trên chỉ đo.** Khi có khoảng 7,3 Hz là đã nhận được mẫu; không phải `hz` khởi động sensor. Quy trình khôi phục đã có tác dụng trong các lần thử: stop phiên → rút USB LiDAR vài giây rồi cắm lại → start phiên → đo lại scan. Không chỉ rút/cắm và đo khi tất cả driver đều đã stop rồi chờ tự có dữ liệu.

Lỗi này vẫn mở. Không thêm giả dữ liệu hoặc chỉ nới ngưỡng freshness để UI báo OK. Nếu tái diễn, lưu log đầu phiên và `dmesg`, tách lỗi SDK/USB/nguồn khỏi Wi-Fi. Bản dọn source lần này không đổi hành vi driver đó.

## 14. Build, triển khai và mô phỏng

### 14.1. Build ROS và ý nghĩa workspace

Pi: `~/hiorobot_ws/src/hiorobot` là source, `build/` là trung gian, `install/` chứa thư viện/executable/tài nguyên đã cài, `log/` lưu kết quả build và phiên. Laptop WSL dùng `~/dev_ws` tương tự. Hai máy có source giống nhau không có nghĩa hai bản install tự đồng bộ.

Chỉ build khi thay source/config cần cập nhật, không build lại mỗi lần start. Lệnh ở README giới hạn hai job CMake để giảm tải, dùng colcon tuần tự. Nhiệt độ/tản nhiệt cần quan sát khi build; không có quy tắc rằng mọi lệnh colcon luôn dùng hết RAM/CPU hoặc mọi SSH rớt là do nóng.

Các phụ thuộc chính: ros2_control/controller-manager, diff-drive và joint-state-broadcaster, robot-localization, slam-toolbox, rosbridge-server, Xacro/RSP, sllidar_ros2. Gazebo/ros_gz/gz_ros2_control/RViz dành cho mô phỏng trên laptop. Gói sllidar hiện nằm trong overlay riêng của Pi nên phải source đúng.

### 14.2. Triển khai bản source này khi cần

Trong laptop WSL, từ root dự án, tạo gói:

```bash
python3 scripts/package_project.py
```

Với mạng hotspot đã thử, WSL không nối trực tiếp được Pi. Mở **PowerShell Windows** để gửi gói (thay `IP_CUA_PI` bằng địa chỉ thật):

```powershell
scp -o ConnectTimeout=10 "\\wsl.localhost\Ubuntu-24.04\tmp\hiorobot_release\hiorobot-source.tar.gz" sangnice@IP_CUA_PI:~/
```

Đợi truyền hiện 100% rồi thực hiện bước giải nén trên Pi; nếu chưa gửi xong, `tar` sẽ báo không tìm thấy file.

Trong SSH Pi, sau khi đã chuẩn bị xe đứng yên/kê chắc và đóng client:

```bash
mkdir -p ~/hiorobot_deploy
# Thư mục staging nên riêng cho lần triển khai; không trộn gói cũ.
tar xzf ~/hiorobot-source.tar.gz -C ~/hiorobot_deploy
bash ~/hiorobot_deploy/scripts/deploy_robot.sh --app-only
```

Với `--app-only`, script dừng phiên do nó quản lý, kiểm cổng/dependency, sao lưu các file bị thay, copy source theo manifest rồi build; không mở cổng serial, gửi lệnh motor hoặc sửa CIRCUITPY. Chế độ này dùng cập nhật ứng dụng v5; firmware hiện hành không cần thay. Chạy script không có cờ này mới thực hiện phần đồng bộ `motor_guard.py` trước `code.py`, kiểm metadata bằng zero và yêu cầu chuẩn bị bánh kê/cách ly. Cả hai chế độ không start robot và không xóa map.

Đây là script triển khai, **không phải trình đồng bộ xóa sạch source cũ trên Pi**. Các file lịch sử đã có trên Pi có thể vẫn còn; lần dọn này chỉ làm gọn repository laptop. Không xóa từ xa những file đang dùng chỉ để cây hai máy trông giống nhau.

Sau cập nhật firmware/đường điều khiển phải kiểm dừng trên giá kê lại. Metadata đúng không thay bài thử thực. Kiểm metadata riêng bằng `check_stop_firmware.py` chỉ khi driver/miniterm đã đóng; script gửi zero, khác với `tests/hardware/test_pi_usb.py` có lệnh quay motor thật.

### 14.3. Build C#

Mở `dashboard/HiorobotDashboard/HiorobotDashboard.csproj` trong Visual Studio, chọn .NET Desktop Development/.NET 10. Có thể publish trên Windows từ thư mục dự án:

```powershell
dotnet publish .\dashboard\HiorobotDashboard\HiorobotDashboard.csproj `
  -c Release --self-contained false -o .\dashboard\dist
```

Source C# là phần cần nộp/giải thích; dist chỉ giúp chạy nhanh. `bin/obj` là sản phẩm build có thể tạo lại. Không cần sao chép các thư mục đó vào phần báo cáo mã nguồn.

### 14.4. Mô phỏng được giữ vì có trong sườn báo cáo

`launch_sim` mở Gazebo, robot_description, spawn robot, controller và bridge. Bánh dùng plugin Gazebo ros2_control thay cho driver USB Motion. `gz_bridge.yaml` chỉ nối `/clock` và `/scan`; lệnh bánh, `/odom`, `/joint_states` đi qua ros2_control nên không cần bridge chúng như cấu hình cũ.

`launch_slam` thêm mapping và RViz. `launch_localization` yêu cầu prefix graph đã lưu và thêm localization trong world tương ứng. Các file SDF trống, vật cản và phòng quét giúp trình bày từng mức thử; map room_demo giữ làm ví dụ mô phỏng.

Không chạy mô phỏng chung domain 0 với Pi đang hoạt động; hai bộ publisher `/scan`, `/cmd_vel`, `/tf` có thể bị trộn. Thực hiện mô phỏng khi xe thật đã dừng hoặc đặt domain riêng và source đúng workspace.

## 15. Đưa vào chương 3–6 và đánh giá đúng mức

### 15.1. Gắn source với sườn báo cáo

| Phần sườn | Nội dung có thể dùng | Hình/bảng/bằng chứng nên chuẩn bị |
| --- | --- | --- |
| Chương 3.1–3.2: yêu cầu, kiến trúc | Mục tiêu mapping/localization, phân việc laptop/Pi/Motion, luồng lệnh/phản hồi | Sơ đồ khối ở mục 2, yêu cầu chức năng có tiêu chí kiểm |
| Chương 3.3–3.6: thiết bị, cơ khí, dây/nguồn, lắp thử | Thông số và sơ đồ chân, model và ảnh xe thật | Bảng linh kiện, kích thước, sơ đồ nguồn/signal riêng, ảnh lắp và thử từng motor |
| Chương 4.1–4.2: môi trường, ROS | Version, package, node/topic/TF/USB | Bảng topic, cây TF, phiên bản phần mềm thực dùng |
| Chương 4.3–4.4: LiDAR và Motion | Driver A1, encoder/PI/giao thức/dừng | Luồng firmware, đồ thị tốc độ đặt/đo nếu có dữ liệu, scan đo thực |
| Chương 4.5–4.6: URDF và Gazebo | Visual/collision/inertia, hai plugin thật/mô phỏng | Mô hình RViz/Gazebo và world có vật cản |
| Chương 4.7: SLAM | TF, EKF, scan matching/graph ở mức nguyên lý, lưu và định vị | Luồng mapping/localization, bộ bốn file, UI hiển thị |
| Chương 5.1–5.3: điều kiện/thử khối/mô phỏng | Tách bài thử phần cứng, thử giả và mô phỏng | Bảng điều kiện pin/sàn/tốc độ, log và ảnh từng thử |
| Chương 5.4–5.6: kết quả và hạn chế | Map, định vị, chồng tường, độ trôi, mạng/USB | Số đo tham chiếu, nhiều lượt thử; nêu cả lượt lỗi |
| Chương 6 | Đã làm, chưa làm, hướng phát triển | Không viết tự điều hướng/né vật cản là kết quả hiện có |

Tài liệu sườn và báo cáo tiến độ gốc đã chuyển vào archive trước dọn; không mất nội dung tham chiếu. Hai note này tổng hợp phần phù hợp source hiện hành, không thay số đo thực nghiệm của bạn.

### 15.2. Những bài đo còn cần cho một kết luận thuyết phục

Không cần thực hiện ngay trong tác vụ dọn source. Khi có pin và không gian phù hợp, nên lên một phiên thu dữ liệu có kế hoạch:

- **Tịnh tiến:** đo quãng đường bằng thước ở nhiều lần/chều dài, ghi chênh lệch vị trí odom và map; không chỉ so X nếu xe đã có yaw khác zero.
- **Quay:** đánh dấu hướng ban đầu và góc thật bằng mốc sàn, so yaw encoder/EKF/map trên cùng khoảng thời gian; phân biệt tốc độ đặt và góc đạt.
- **Map:** so một vài khoảng tường/đồ vật đo được với map; ghi sàn, gờ, tốc độ, số lượt, thời gian. Kích thước ô không thay phép đo sai số.
- **Localization:** đưa xe tới mốc độc lập đã biết trên map, ghi sai lệch x,y,yaw qua nhiều lần khởi tạo. Pose thay đổi trên UI mới là kiểm tra chức năng, chưa là kiểm tra độ chính xác.
- **Độ ổn định/dừng:** ghi thời gian chạy, lần mất scan/SSH, log, nhiệt độ thực và phản ứng khi thả nút/mất client trên giá kê. Không chỉ giữ ảnh lượt thành công.

Có thể định nghĩa sai số vị trí `e_p=sqrt((x_est−x_ref)²+(y_est−y_ref)²)` và sai số hướng bằng hiệu góc đã chuẩn hóa về khoảng ±π. Báo cáo số lượt, trung bình/độ phân tán và cách lấy tham chiếu; không tự điền số cho đẹp.

Hiện có kiểm tra sơ bộ đi khoảng 0,52 m với odometry dịch khoảng 0,511 m, các bài motor 2 rad/s và lượt map/định vị đã chạy. Những bằng chứng này nên ghi là kiểm tra ban đầu, không biến thành thông số độ chính xác tổng quát.

### 15.3. Vì sao map có thể bị chồng ở chỗ quay/gờ?

Khi quay trên gạch, skid-steer trượt; khi vượt gờ xe nghiêng, mặt quét không còn song song sàn; odometry có thể sai dự đoán. Môi trường ít đặc trưng/kính/người di chuyển và trễ/mất phép đo cũng ảnh hưởng scan matching. Một lần khớp sai hoặc loop closure sai có thể làm các đoạn tường chồng/đổi hướng.

Đó là các cơ chế có thể xảy ra, chưa phải chẩn đoán duy nhất cho map của bạn. Cần log đồng bộ, quan sát scan trên map, TF và quỹ đạo, cùng phép đo ngoài để phân biệt. C# vẽ map đang nhận; đổi scale UI tùy ý để “làm tường khớp” sẽ che lỗi đo thay vì sửa ước lượng.

### 15.4. Các câu nên tự trả lời được khi bảo vệ

1. **Vì sao dùng Pi và Motion cùng lúc?** Pi chạy ROS/SLAM/giao tiếp; Motion xử lý motor/encoder và vòng thấp có nhịp phù hợp.
2. **Vì sao bốn bánh vẫn dùng diff drive?** Hai bánh mỗi bên được gom theo vận tốc vi sai; skid-steer được xấp xỉ bằng mô hình hai bên và có sai lệch do trượt.
3. **Encoder có đo vị trí trên map không?** Không trực tiếp; nó đo quay trục, controller tích phân thành odometry tương đối.
4. **MPU6050 cho biết xe ở đâu không?** Hiện gyro bổ sung tốc độ quay cho EKF; không cung cấp tọa độ toàn cục hoặc yaw la bàn tuyệt đối.
5. **EKF khác SLAM ở đâu?** EKF kết hợp vận tốc cục bộ; SLAM dùng quan sát môi trường để dựng/khớp map và hiệu chỉnh map→odom.
6. **Vì sao vừa có map vừa có odom?** Odom liên tục nhưng trôi; map là mốc toàn cục có thể hiệu chỉnh. Hai vai trò khác nhau.
7. **Tốc độ quay 0,8 nghĩa là quay 0,8 độ?** Không, 0,8 rad/s là tốc độ góc; góc phụ thuộc thời gian và phản hồi thực.
8. **HC-SR04 đã tránh vật cản chưa?** Chưa; đang đo và hiển thị. LiDAR/SLAM cũng không tự đồng nghĩa có bộ tránh va chạm.
9. **Lưu map cần gì?** Ảnh+lưới metadata để xem và cặp graph/data để chế độ localization hiện dùng nạp lại.
10. **Code nào của nhóm, code nào tích hợp mới?** Xem note so sánh; firmware/ý tưởng UI có kế thừa, driver/gateway/xử lý đầu vào được tổ chức/hiệu chỉnh cho xe, thuật toán nền dùng thư viện.
11. **Mất kết nối xe dừng nhờ đâu?** Lệnh UI/gateway có hạn, controller timeout, Motion guard/watchdog và ngắt điện; từng tầng xử lý lỗi khác nhau.
12. **Đã đánh giá chính xác bao nhiêu?** Chỉ trả lời bằng phép đo có lưu điều kiện/số lượt; hiện chưa có bộ số liệu đủ để công bố một sai số tổng quát.

## 16. Kiểm tra phần mềm giữ lại làm gì?

Các test không chạy trên xe trong phiên thông thường. `test_stop_guards` thử gói sai/mất lệnh/USB và quyền lệnh; `test_firmware_loop` cung cấp phần cứng giả để kiểm firmware; `test_robot_session` dùng process ngủ thay robot để thử tách SSH và stop đúng PID. Ba nhóm này chạy được bằng Python, không gửi lệnh ra motor.

`test_dashboard_runtime` chạy node ROS thật với dữ liệu giả để kiểm gateway/service/SLAM. `test_full_bringup` ghép driver C++, controller, EKF/SLAM qua pseudo-terminal giả Motion và domain ROS riêng. `test_lidar_respawn` dùng executable giả để kiểm launch chỉ restart driver khi process thoát; **không chứng minh driver đang sống nhưng không có scan sẽ tự phục hồi**.

`tests/dashboard_protocol` còn có kiểm tra thương lượng nén thật với rosbridge qua cờ `--require-deflate`. Khi mạng nghẽn, không tăng hàng đợi hay kéo dài timeout dừng để che tình trạng chậm; cần giảm tải truyền và kiểm Wi-Fi.

`tests/dashboard_protocol` build trực tiếp các lớp hình học/network từ source C#. Không đối số chỉ kiểm hình học; phần có endpoint là bài tích hợp riêng, không tùy tiện trỏ vào robot đang bật.

`tests/dashboard_ui` mở các control WPF thực với status giả, kiểm việc bỏ checkbox giá kê, mặc định/trần thanh trượt và giá trị tốc độ sau fault/disconnect/reconnect; không kết nối Pi.

`tests/hardware/test_pi_usb.py` khác các bài trên: nó gửi lệnh quay motor thật. Chỉ dùng trong SSH Pi, đóng driver/miniterm, kê chắc bốn bánh, chuẩn bị ngắt điện. Đây là công cụ kiểm tra, không phải chương trình điều khiển chính hay file cần chạy trước mỗi phiên.

Source ít file hơn không đồng nghĩa ít lỗi hơn; điều quan trọng là một luồng chạy rõ, tham số nhất quán và có bằng chứng kiểm tra. Cây dự án hiện tại giữ các thành phần phục vụ những mục đó và hai note để bạn lần ngược từ sơ đồ xuống từng file.
