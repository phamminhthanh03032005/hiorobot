# So sánh mã nguồn và phạm vi đóng góp

Tài liệu cập nhật theo source ngày **12/11/2026**, phục vụ thuyết minh chương 3–6. Đây là bản ghi nguồn gốc và các thay đổi kỹ thuật; không phải khẳng định mọi thành phần đều tự viết từ đầu hoặc hệ thống đã được đo kiểm đầy đủ.

## 1. So sánh với những nguồn nào?

Có ba lớp nguồn cần phân biệt:

- **Source bạn cùng nhóm:** [SangNice/localiz_bot](https://github.com/SangNice/localiz_bot/tree/d115f2b548a94a5b52dccfb2a25df7585710a7fd), snapshot `d115f2b548a94a5b52dccfb2a25df7585710a7fd`; và [SangNice/localizbotDashboard](https://github.com/SangNice/localizbotDashboard/tree/f1f3f304b54673ebce0489d8d1e635c4b93aaa5c), snapshot `f1f3f304b54673ebce0489d8d1e635c4b93aaa5c`. So sánh dưới đây dựa vào những file đã đọc ở hai snapshot này, không đại diện mọi phiên bản trên máy bạn cùng nhóm.
- **Mô hình/mô phỏng hiorobot đã làm cùng quá trình học:** URDF/Xacro, Gazebo, bridge LiDAR, launch và map mẫu. Chúng tiếp tục được giữ vì sườn báo cáo có phần mô phỏng.
- **Thư viện nền:** ROS 2, ros2_control, diff_drive_controller, robot_localization, SLAM Toolbox, driver Slamtec, rosbridge và CircuitPython. Dự án cấu hình/tích hợp các thư viện đó; không tự viết lại thuật toán EKF hay bộ tối ưu SLAM.

Cách diễn đạt phù hợp trong báo cáo: “Hệ thống kế thừa firmware và ý tưởng giao diện của nhóm; hiệu chỉnh ánh xạ phần cứng, xây dựng lớp tích hợp ROS 2 và giao diện vận hành cho cấu hình xe thực tế.” Ghi nhận hỗ trợ từ bạn cùng nhóm, tài liệu và công cụ phát triển theo quy định của trường. Dọn thư mục nhằm giúp kiểm tra source dễ hơn, không làm thay đổi nguồn gốc của nó.

## 2. Những phần giữ, thay đổi và bổ sung

| Thành phần | Giữ/kế thừa | Thay đổi/bổ sung hiện tại | Lý do |
| --- | --- | --- | --- |
| Firmware Motion | CircuitPython, encoder, PWM, PI có bù trước, đọc MPU6050 và HC-SR04 | Sửa thứ tự/chân encoder; chuẩn hóa dấu; mở rộng dữ liệu cảm biến; bổ sung các lớp dừng | Khớp dây xe đang lắp và không phụ thuộc duy nhất kết nối C# |
| Giao thức USB | Dòng lệnh `CMD` với bốn vận tốc; phản hồi `p`, `v`, `gz`, `d` | Kiểm tra cả gói, giới hạn giá trị, phiên bản firmware, cờ hợp lệ và tuổi dữ liệu | Tránh dùng dữ liệu thiếu/cũ và tránh ghép nhầm firmware |
| Driver ROS phần cứng | Ý tưởng nối ros2_control với Motion qua serial | Viết lại lớp `hiorobot/Motion2350System`, tách xuất cảm biến khỏi vòng điều khiển | Hợp API Jazzy đang cài và kiểm soát lỗi đọc/ghi |
| Điều khiển vi sai | Dùng controller chính thức | Bốn joint, bán kính D65 đúng, tham số xe thật, remap `/cmd_vel`, `/odom` | Dùng chung cấu trúc điều khiển cho mô phỏng và phần cứng |
| MPU6050/EKF | Dùng gyro hỗ trợ quay và robot_localization | Học hướng thẳng đứng, bù bias, `/imu/ekf`, phân quyền phát TF | Giảm phụ thuộc việc bo IMU có lắp đúng trục Z tuyệt đối hay không |
| HC-SR04 | Cách đọc xung echo và offset sẵn có | Cờ hợp lệ, tuổi/chu kỳ đo, xuất `Range` theo mét | Hiển thị phép đo mới; chưa dùng tránh vật cản |
| LiDAR | Driver A1 của Slamtec | Cổng by-id, frame trùng URDF, ghép vào launch, thử khởi động lại khi tiến trình thoát | Nhận `/scan` trên Pi; lỗi khởi động vẫn còn cần xử lý riêng |
| SLAM/định vị | SLAM Toolbox | Tách hai chế độ, lưu đủ bốn file, nạp graph và vị trí gợi ý từ C# | Hoàn thành bài toán quét map rồi định vị trên map cũ |
| C# | Ý tưởng bố cục map, vị trí xe, cảm biến, nút và thanh trượt | Tách networking/hình học/vẽ; dùng pose do Pi tính; lệnh có thời hạn; thao tác map qua service | Phù hợp luồng ROS thực tế và xử lý dữ liệu cũ/mất liên lạc |
| Vận hành | ROS launch và terminal SSH | `robot_session.py`, `run_robot.sh`, log phiên, quy trình triển khai thống nhất | Một điểm khởi động; không mở nhiều bản controller/SLAM trùng |
| Mô phỏng | Xacro, Gazebo, RViz, world và map mẫu | Giữ phần ros2_control hiện hành; bỏ plugin vi sai cũ không còn được include | Làm bằng chứng mô hình, điều khiển và luồng dữ liệu trong báo cáo |

### 2.1. Firmware: phần cốt lõi được kế thừa

`firmware/motion2350/code.py` **không phải chương trình hoàn toàn mới**. Các thông số dưới đây được giữ từ nguồn nhóm:

| Thông số | Giá trị đang dùng | Mức xác nhận |
| --- | --- | --- |
| Số count/vòng bánh | `2482.47`, encoder `divisor=1` | Kế thừa hệ số nhóm; phiên làm này chưa đo lại độc lập đủ một vòng |
| PWM | 1.000 Hz, giới hạn duty 80% | Giữ cấu hình firmware |
| Bù trước | `KF = 0.34 / 60` với tốc độ tính RPM | Giữ hệ số nhóm |
| PI | `KP = 0.002`, `KI = 0.003` | Giữ; bài thử hiện tại không phải quy trình nhận dạng/tối ưu PI mới |
| Chu kỳ motor | 0,033 s, xấp xỉ 30 Hz | Giữ cấu trúc vòng điều khiển |
| Chu kỳ HC-SR04 | 0,100 s | Giữ nhịp 10 Hz |
| Offset HC-SR04 | +1,5 cm | Kế thừa; không coi là hệ số đã hiệu chuẩn lại trong lần này |

Chân công suất giữ nguyên GP8–GP15. MPU dùng GP27/GP26; HC-SR04 dùng GP0/GP1. Bộ PI vẫn so tốc độ mục tiêu với tốc độ đo, bù trước, tích phân và giới hạn đầu ra. Phần mới tập trung vào tích hợp đúng phần cứng, chất lượng gói dữ liệu và hành vi khi lỗi.

Một số chú thích cũ trong firmware viết “đã đo ở ĐA2” là chú thích kế thừa từ nguồn nhóm. Khi báo cáo, phải phân biệt nó với số đo do chính bạn thực hiện.

### 2.2. Ánh xạ motor/encoder đã xác nhận trên xe

Đầu xe là phía HC-SR04. Thứ tự xuyên suốt firmware, USB và driver là **LF, RF, LB, RB**:

| Kênh | Bánh | PWM A/B | Encoder A/B | Dấu encoder hiện tại |
| --- | --- | --- | --- | --- |
| M1 | Trái trước | GP8/GP9 | GP2/GP3 | −1 |
| M2 | Phải trước | GP10/GP11 | GP4/GP5 | +1 |
| M3 | Trái sau | GP12/GP13 | GP16/GP17 | −1 |
| M4 | Phải sau | GP14/GP15 | GP18/GP19 | +1 |

Nguồn tham chiếu đặt encoder LF ở GP4/5 và RF ở GP2/3, với mảng dấu đều +1. Xe này đã thử từng bánh để xác định lại. `DIR_MOTOR` hiện vẫn `[1,1,1,1]`: bấm A của cả bốn kênh cho chiều tiến đã quan sát.

Driver hiện tại gửi đúng bốn vận tốc đã chuẩn hóa, **không đảo dấu hai bánh phải thêm lần nữa** như driver tham chiếu. Không được mang một mảng đảo dấu từ xe khác vào mà không kiểm tra dây và quy ước chiều.

Lần M1 không quay về sau đã tìm được dây lỏng và xử lý cơ khí. Không quy mọi biểu hiện mất motor cho lỗi phần mềm hoặc hệ số PI.

### 2.3. Các lớp dừng được bổ sung

Nguồn firmware cũ có kiểm tra thời gian lệnh trong vòng lặp. Bản hiện tại bổ sung `motor_guard.py` và thay cách xử lý USB:

- Sau boot/lỗi, Motion chỉ nhận lệnh chạy sau khi đã nhận gói zero hợp lệ. Bốn số được kiểm tra đồng thời: đúng cấu trúc, hữu hạn và trong giới hạn.
- Mất lệnh quá 0,35 s hoặc mất trạng thái kết nối USB làm mục tiêu về zero. Vòng đọc có giới hạn kích thước để không tích lũy vô hạn.
- Telemetry USB được gửi không chặn; một khung đang chờ quá 0,2 s làm phát hiện lỗi thay vì để `print()` giữ vòng điều khiển mãi.
- Watchdog phần cứng RP2350 được cấu hình reset sau khoảng 0,8 s nếu firmware không phục vụ nó. Giá trị metadata không chứng minh riêng rằng toàn bộ đường điện đã dừng đúng trong mọi tình huống.
- Firmware và driver cùng kiểm tra giới hạn bánh 12 rad/s. Gateway/C# còn có thời hạn lệnh, chủ điều khiển và trạng thái khóa sau lỗi.

Các lớp này xử lý những lỗi khác nhau; không cộng các timeout thành một “thời gian dừng đảm bảo” nếu chưa đo trên xe. Chúng cũng không thay thế công tắc/ngắt nguồn cơ học.

### 2.4. Driver C++ và cấu hình điều khiển

Driver tham chiếu đọc JSON bằng thao tác chuỗi và gom xuất cảm biến trong cùng lớp. Driver hiện tại dùng `nlohmann::json`, chỉ cập nhật bộ trạng thái bánh khi nhận đủ bốn `p` và bốn `v` hợp lệ. Có nhận từng phần dòng serial, giới hạn buffer, độc quyền cổng và kiểm tra metadata khi configure.

`motion2350_system.cpp` thực hiện lifecycle và `read()/write()`. `motion_telemetry.cpp` giữ bản sao gói mới rồi xuất topic cảm biến bằng timer; timer không giữ vòng đọc/ghi để chờ một subscriber.

API đang nhắm đến `ros-jazzy-hardware-interface` 4.48.x: dùng `HardwareComponentInterfaceParams` và giao diện state/command của framework. Đây là lớp tích hợp phần cứng của dự án; phép tính vận tốc vi sai và odometry vẫn do `diff_drive_controller` thực hiện.

Nguồn tham chiếu dùng `wheel_radius: 0.065`; D65 trên xe nghĩa là **đường kính 65 mm**, nên hiện tại dùng `wheel_radius: 0.0325` m. Khoảng cách hai hàng bánh đang cấu hình là 0,243 m, so với 0,228 m trong nguồn tham chiếu. Mô hình và controller hiorobot đã đồng bộ bán kính. Sai bán kính có thể gây sai tỷ lệ quãng đường đáng kể; không nên coi việc sửa bán kính chỉ là thay hình vẽ.

Khung chính thống nhất là `base_link`, thay vì `base_footprint` trong nguồn tham chiếu. Tên joint được thống nhất với mô hình hiorobot, ví dụ `front_left_wheel_joint`. Xe thật dùng thời gian thực và lệnh `TwistStamped`; mô phỏng dùng `/clock`.

### 2.5. MPU6050, EKF và quyền phát TF

Nguồn tham chiếu lấy một trục gyro cho EKF. Bản này còn nhận ba trục gyro và gia tốc, dùng `YawProjection` để học hướng thẳng đứng khi xe đứng yên trên sàn phẳng, rồi chiếu vận tốc góc lên hướng đó. `/imu/ready` báo hoàn thành lấy mốc; `/imu/ekf` là đầu vào gyro của EKF.

EKF hiện dùng vận tốc từ `/odom` và tốc độ quay từ `/imu/ekf`; không hợp nhất gia tốc, không dùng orientation tuyệt đối của MPU6050 và không giả định MPU6050 có la bàn. Phần cấu hình yaw rate được giữ theo mục tiêu của nguồn nhóm, còn bước chuẩn bị phép đo và các đầu vào/TF được tổ chức lại.

Khi bật EKF, controller ngừng phát TF `odom → base_link`, EKF phát TF đó. SLAM phát `map → odom`. Tránh hai node cùng phát một cạnh TF là yêu cầu kiến trúc, không phải chỉnh giao diện cho đẹp.

### 2.6. Giao diện C# và giao tiếp Pi

Ý tưởng điều khiển và hiển thị của giao diện bạn cùng nhóm được giữ. Trong bản hiện tại:

- `MainWindow` điều phối UI, `RosbridgeClient` lo WebSocket, `MapGeometry` xử lý tọa độ/map, `MapView` vẽ. Các file App/AssemblyInfo giữ vai trò khởi tạo WPF thông thường; namespace cũ còn được giữ trong source.
- C# nhận `/dashboard/pose`, là pose `map → base_link` do Pi tra TF. Không ghép odom và TF bằng một bộ xử lý riêng trên Windows như bản tham chiếu.
- Lệnh chạy đi qua `/dashboard/drive` và gateway Python. Pi đóng dấu thời gian cho `/cmd_vel`; tránh dùng đồng hồ Windows làm timestamp điều khiển ROS trên Pi.
- Có giới hạn thời gian, chủ điều khiển, yêu cầu thả nút sau lỗi, khóa khi dữ liệu đầu vào không còn mới. Bản cũ gửi lệnh trực tiếp tới controller.
- Có lưu/list map, khởi tạo map mới, tải graph để định vị và nhập vị trí gợi ý. “Xóa nét quỹ đạo” chỉ xóa đường vẽ, không reset SLAM.
- Thanh trượt điều chỉnh **tốc độ quay rad/s**, không đặt góc đích. Bản v5 dùng trần 0,35 m/s và 2 rad/s, mặc định 0,25 m/s và 0,8 rad/s. Đã bỏ checkbox/profile thử trên giá kê; sau lỗi giữ nguyên khoảng tốc độ và giá trị đã chọn, chỉ cần thả phím và bấm Cho phép điều khiển. Dừng khi mất lệnh và giới hạn bánh 12 rad/s vẫn giữ.

Bộ EKF và SLAM chạy trên Pi, không nằm trong chương trình C#. Sửa màu/map zoom không cải thiện độ chính xác định vị.

## 3. Dọn gọn dự án lần này

Bản sao trước dọn có 279 file, được lưu ngoài thư mục dự án:

```text
/home/thanh/dev_ws/hiorobot_archive/before_cleanup_20261111_135515.tar.gz
/home/thanh/dev_ws/hiorobot_archive/before_cleanup_20261111_135515.manifest.json
```

Bản `.manifest.json` ghi đường dẫn, kích thước và SHA-256 để đối chiếu. Không đưa bản sao này trở lại cây source chỉ để “giữ cho đủ”. Khi cần tài liệu cũ, trích riêng file từ archive.

| Cách xử lý | Nội dung |
| --- | --- |
| Giữ | Driver, firmware hai file, gateway, launch/config xe thật, URDF, mô phỏng Gazebo, map mô phỏng `room_demo`, định nghĩa service, source C# và kiểm tra hồi quy |
| Gom điểm vào | `README.md` hướng dẫn hiện tại; hai note trong `docs/`; một script đóng gói `package_project.py` và một script triển khai `deploy_robot.sh` |
| Chuyển chỗ | Thử motor `test_pi_usb.py` sang `tests/hardware/`; kiểm tra giao thức C# sang `tests/dashboard_protocol/`; bản C# hiện hành sang `dashboard/dist/` |
| Bỏ khỏi cây làm việc, đã sao lưu | Note sửa lỗi theo từng ngày, README con cũ, báo cáo/tài liệu đầu vào trong `tai_lieu/`, gói cập nhật theo đợt, dashboard v1–v3, ảnh preview/build trùng, `bin/obj/__pycache__` |
| Bỏ file không còn được dùng | Plugin Gazebo vi sai cũ `gazebo_control.xacro`, cấu hình trống `empty.yaml`, world Gazebo Classic `empty.world`, launch SLAM thật riêng cũ đã được thay bởi full bringup |

Hai script triển khai mới thay công việc của nhiều script `apply_*` lịch sử; không thay thuật toán điều khiển. Bản `dist` cần bốn file đi cùng, không chỉ `.exe`. Dọn thư mục không tự đồng bộ qua Pi hoặc sửa project C# ở một đường dẫn khác trên Windows.

Ngay sau lần dọn 11/11, cây dự án còn **77 file**, gồm bốn file chạy C# và bộ map mô phỏng. Đã kiểm tra build ROS thành công, sinh URDF ở cả hai chế độ, 10 bài kiểm tra logic dừng/firmware/session, 3 bài gateway ROS, 6 tình huống full bringup với USB giả và bài hình học C#. Gói source có manifest đã được đối chiếu từng byte. Đây là kiểm tra phần mềm trên laptop, không phải một lượt đo mới trên xe thật; script triển khai chưa được chạy lên Pi trong tác vụ này.

Cập nhật v5 ngày 12/11 thay giao diện, gateway và trần controller; thêm nén WebSocket và giảm nhịp dữ liệu hiển thị sau khi đo thấy hàng đợi rosbridge đầy khi truyền bản đồ; không đổi firmware Motion, hệ số PI, encoder, EKF hay SLAM. Thay đổi này cần cập nhật ứng dụng trên Pi cùng với C#, không thể chỉ kéo thanh trượt ở Windows. Có thêm bài kiểm WPF xác nhận kết nối lại không đặt lại tốc độ.

Trong lần dọn 11/11, nội dung thuật toán C++/firmware/C#/cấu hình đang chạy được giữ; chỉ sửa đường dẫn thông báo tài liệu, mô tả package và cách tổ chức/đóng gói. Các test đã được giữ vì kiểm tra cơ chế dừng và tích hợp là bằng chứng phù hợp chương 5, dù chúng không chạy cùng robot.

## 4. Kết quả đã quan sát và những điều chưa kết luận

| Bằng chứng đang có | Có thể nói | Chưa thể suy ra |
| --- | --- | --- |
| Thử từng motor 2 rad/s trong 3 s: trung bình nửa sau M1–M4 khoảng 1,978; 1,951; 1,956; 1,952 rad/s | Có phản hồi encoder, điều khiển tốc độ và dừng ở bài thử này | Độ chính xác tốc độ tuyệt đối nếu chưa xác nhận lại count/vòng; đáp ứng dưới mọi tải |
| Đi thước khoảng 0,52 m; odom từ (0,842; −0,022) đến (1,341; 0,089), độ dịch chuyển khoảng 0,511 m | Kiểm tra sơ bộ tỷ lệ quãng đường | Một chỉ số sai số trung bình có ý nghĩa thống kê |
| `/scan` quan sát khoảng 7,25–7,3 Hz sau khi khởi động đúng | Driver có phát phép đo trên Pi | Motor LiDAR quay đồng nghĩa có scan; hoặc `topic hz` đã sửa driver |
| Tạo/lưu/nạp map và vị trí xe đổi trên C# | Luồng mapping/localization đã hoạt động cơ bản | Map đúng kích thước tuyệt đối, định vị chính xác đến từng cm |
| Bài thử gần đây: thả nút thì dừng; đóng cưỡng bức C# khi xe kê thì bánh dừng | Đã thử một số đường dừng trên phần cứng | Đã kiểm chứng mọi lỗi Wi-Fi, treo Pi, treo firmware hoặc mạch công suất |
| Map bị chồng khi rẽ gần gờ cửa | Cần đánh giá độ trượt, nghiêng, odom và scan matching | Đã xác định duy nhất lỗi thuộc LiDAR, EKF hoặc C# |

Vấn đề đang mở: LiDAR đôi lúc khởi động nhưng không có scan; mạng hotspot từng rớt; chưa có thử nghiệm lặp đủ để đánh giá sai số và tính ổn định. Nhiệt độ Pi là một yếu tố cần đo, chưa có bằng chứng đủ để kết luận nó là nguyên nhân của mọi lần SSH mất kết nối.

Phạm vi đã triển khai có **đọc và hiển thị HC-SR04**, **dùng gyro MPU6050 cho EKF**, **SLAM/định vị bằng LiDAR**. Chưa có Nav2/tự đến đích, chưa tránh vật cản tự động, chưa điều khiển quay chính xác tới một góc đặt. Đây là giới hạn nên trình bày thẳng trong chương 6.

## 5. Các nguồn nền nên trích dẫn

Ngoài hai repository nhóm đã ghim ở đầu tài liệu, có thể dẫn [bài hướng dẫn Articulated Robotics](https://articulatedrobotics.xyz/tutorials/mobile-robot/applications/ros2_control-concepts), [diff_drive_controller của ros2_control](https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html), [robot_localization](https://github.com/cra-ros-pkg/robot_localization), [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox), [Slamtec sllidar_ros2](https://github.com/Slamtec/sllidar_ros2), [rosbridge_suite](https://github.com/RobotWebTools/rosbridge_suite) và [CircuitPython](https://docs.circuitpython.org/en/latest/README.html). Khi nộp báo cáo, ghi phiên bản thực tế, ngày truy cập và phần đã sử dụng; không ghi mình tự xây dựng toàn bộ các thư viện này.
