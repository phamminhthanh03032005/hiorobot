# Bài 27 — Source, build, triển khai và một phiên chạy trên Pi

[← Bài 26](29_bai_26_cac_tang_dung_va_timeout.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 28 →](31_bai_28_kiem_chung_va_bao_cao.md)

**Câu hỏi:** Sửa C++ trong VS Code rồi xe có chạy code mới ngay không? GitHub, source trên Pi, thư viện đã build và hai file trên Motion liên quan thế nào? Vì sao mất SSH mà robot vẫn còn chạy?

Bài này nối [bài 04 về khởi động](07_bai_04_khoi_dong_he_thong.md) với quá trình tạo ra chương trình được khởi động. Các lệnh bên dưới phục vụ đọc hiểu quy trình; bài học này không thực hiện triển khai hay mở xe. Đọc **mục 1–6: build**, rồi **mục 7–12: cập nhật và quản lý phiên**.

## 1. Các file nên đọc theo thứ tự

| File | Trả lời câu hỏi nào? |
| --- | --- |
| [package.xml](../package.xml) | Package dùng/đòi hỏi những thư viện ROS nào? |
| [CMakeLists.txt](../CMakeLists.txt) | Source C++/service được tạo thành sản phẩm gì, cài ở đâu? |
| [motion2350_plugin.xml](../motion2350_plugin.xml) | ros2_control tìm lớp driver bằng tên nào? |
| [HiorobotDashboard.csproj](../dashboard/HiorobotDashboard/HiorobotDashboard.csproj) | Ứng dụng Windows được build cho nền tảng nào? |
| [package_project.py](../scripts/package_project.py) | Những file nào được đóng gói mang sang Pi? |
| [deploy_robot.sh](../scripts/deploy_robot.sh) | Source được cập nhật, build và tùy chọn chép lên Motion thế nào? |
| [run_robot.sh](../scripts/run_robot.sh) | Môi trường ROS nào được nạp trước launch? |
| [robot_session.py](../scripts/robot_session.py) | Ai giữ PID/log, tách SSH và dừng đúng phiên? |

## 2. Bốn nơi không tự đồng bộ với nhau

```text
Source đang mở trên laptop/WSL
        ↓ commit/push
Repository GitHub

Source được gửi/cập nhật trên Pi
        ↓ colcon build
build/ + install/ trên Pi
        ↓ source môi trường, launch
Các tiến trình đang chạy

firmware/motion2350/{code.py,motor_guard.py} trong source
        ↓ thao tác cập nhật firmware riêng
Hai file trên ổ CIRCUITPY của Motion
```

GitHub giữ lịch sử và chia sẻ source/tài liệu. Push một file không tự copy nó sang Pi, không build thư viện và không thay chương trình trên Motion.

Thư mục workspace trên laptop hiện là `~/dev_ws`; luồng vận hành trong script dùng `~/hiorobot_ws` trên Pi. Cùng tên package `hiorobot` không chứng minh hai thư mục có cùng nội dung hay phiên bản.

## 3. Source, build và install là ba vai trò

- **Source**: mã và cấu hình con người chỉnh sửa.
- **Build**: quá trình biên dịch/sinh mã và vùng sản phẩm trung gian.
- **Install**: cây thư viện, executable, interface và tài nguyên được công cụ ROS tra để chạy.

**Biên dịch** biến C++ thành mã máy/thư viện cho hệ điều hành và kiến trúc đang build. Không lấy một thư viện C++ build trên laptop x86 rồi mặc định dùng được trên Pi ARM64.

Trong workspace thường có:

```text
src/hiorobot/    source của package
build/hiorobot/  thông tin/sản phẩm build trung gian
install/        package đã được cài để môi trường ROS tìm thấy
log/            log build; còn có log phiên do script tạo
```

`--symlink-install` cho phép một số tài nguyên được liên kết về source trong quy trình install. Nó không khiến mọi thay đổi C++ tự biên dịch lại hoặc tiến trình đang chạy tự nạp thư viện mới. Khi kiểm một thay đổi, cần biết **file được chạy/đọc thực tế nằm ở đâu**.

## 4. `package.xml` và `CMakeLists.txt` phối hợp ra sao?

`package.xml` khai báo package, dependency và build type `ament_cmake`. **Dependency** là thành phần khác cần có để build hoặc chạy: ví dụ `hardware_interface`, `rclcpp`, `sensor_msgs`, `robot_localization`, `slam_toolbox`, `sllidar_ros2`.

`CMakeLists.txt` mô tả công việc build cụ thể. Ví dụ:

```cmake
add_library(hiorobot_motion2350 SHARED src/motion2350_system.cpp src/motion_telemetry.cpp)
```

**Shared library** là thư viện dùng chung được chương trình khác nạp. Ở đây hai file driver/telemetry thành thư viện phần cứng, không phải hai executable cần tự mở ở hai terminal.

Các sản phẩm quan trọng:

| Lệnh/phần trong CMake | Kết quả/vai trò |
| --- | --- |
| `rosidl_generate_interfaces(...)` | Sinh mã dùng `DashboardCommand.srv` cho các ngôn ngữ ROS hỗ trợ |
| `add_library(hiorobot_motion2350 SHARED ...)` | Thư viện driver Motion |
| `add_library(hiorobot_imu_input SHARED ...)` | Thư viện xử lý node IMU |
| `add_executable(imu_yaw_input ...)` | Chương trình có `main()` khởi động node IMU |
| `install(PROGRAMS scripts/dashboard_server.py ...)` | Đặt script gateway ở vị trí `ros2 run`/launch có thể tìm |
| `install(DIRECTORY config description launch worlds ...)` | Cài tài nguyên vào share của package |

Python gateway không cần biên dịch thành mã máy C++ nhưng vẫn cần được cài, có dependency và có mã service đã sinh. Đó là lý do chỉ copy `dashboard_server.py` vào một thư mục bất kỳ chưa tái tạo đầy đủ môi trường chạy.

## 5. Plugin driver được nạp như thế nào?

Trong [motion_control.xacro](../description/motion_control.xacro), nhánh xe thật khai báo:

```xml
<plugin>hiorobot/Motion2350System</plugin>
```

File `motion2350_plugin.xml` ánh xạ tên đó tới lớp C++ `hiorobot::Motion2350System` trong thư viện `hiorobot_motion2350`. CMake xuất mô tả plugin cho `hardware_interface`.

**Plugin** là thành phần được chương trình chủ nạp theo hợp đồng lớp/giao diện. Controller manager nạp driver rồi gọi lifecycle/read/write, nhắc [bài 09](12_bai_09_driver_va_usb.md); người vận hành không chạy `motion2350_system.cpp` như một file script.

Nhánh `ros2_control.xacro` dành cho mô phỏng dùng plugin Gazebo khác. Cùng controller bánh có thể nối với phần cứng thật hoặc mô phỏng thông qua các interface đã khai báo, nhưng hai driver không phải một chương trình.

## 6. Vì sao phải `source` đúng thứ tự?

`source .../setup.bash` nạp biến môi trường để shell tìm package, thư viện và tài nguyên. Nó không phải thao tác gửi source code lên xe.

`run_robot.sh` nạp theo thứ tự:

```bash
source /opt/ros/jazzy/setup.bash
if [[ -f "$HOME/ros2_ws/install/local_setup.bash" ]]; then
  source "$HOME/ros2_ws/install/local_setup.bash"
fi
source "$HOME/hiorobot_ws/install/local_setup.bash"
```

ROS nền là **underlay**; workspace bổ sung là **overlay**. Overlay bổ sung/ưu tiên các package phía trên theo môi trường đã nối. `local_setup.bash` nạp workspace đó khi ta đã quản lý các underlay trước, theo [tài liệu colcon về nhiều workspace](https://colcon.readthedocs.io/en/released/user/using-multiple-workspaces.html).

`ros2 pkg prefix hiorobot` giúp xem package shell đang tìm thấy ở đâu. Nếu trỏ về install của workspace khác, chỉnh source trước mặt chưa chắc tác động tới lần chạy này.

Ví dụ lệnh build trên Pi, đã có các dependency và source đúng môi trường:

```bash
cd ~/hiorobot_ws
CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2 colcon build \
  --executor sequential --symlink-install --packages-select hiorobot \
  --cmake-args -DBUILD_TESTING=OFF
```

`--packages-select` chọn package; các giới hạn song song giảm tải build. `BUILD_TESTING=OFF` nói không build phần test theo cấu hình đó, **không có nghĩa test đã pass**. Build thành công cũng chưa xác nhận USB, dây motor hoặc scan LiDAR hoạt động.

## 7. Ứng dụng C# là sản phẩm build riêng

Project khai báo:

```xml
<TargetFramework>net10.0-windows</TargetFramework>
<UseWPF>true</UseWPF>
```

Nó nhắm Windows/WPF. Windows cần bộ SDK để build và runtime phù hợp cho kiểu bản publish đang dùng; quy trình cụ thể đang ghi trong [README](../README.md). Build ROS trên Pi không tự build lại UI Windows.

`dashboard/dist` là đầu ra publish, được Git bỏ qua. Bộ ứng dụng hiện được mô tả gồm `.exe`, `.dll`, `.deps.json`, `.runtimeconfig.json`; không chỉ chép mỗi `.exe` rồi mặc định đủ mọi dependency.

Khi source C# thay đổi, cần build/publish rồi chạy đúng bản mới. `drive_protocol=2`, `release_version=5` trong trao đổi status giúp UI phát hiện một số tổ hợp Pi/UI cũ, nhưng hai con số đó không thay việc ghi rõ commit/bản triển khai thực tế.

## 8. `package_project.py` đóng gói gì?

Script lấy một số file gốc và các thư mục:

```text
config, description, launch, worlds, include, src, srv, docs, scripts, firmware
```

Nó bỏ `__pycache__`, `.pyc`, không lấy cây build/install/log, thư mục Windows dashboard hay thư mục maps từ danh sách này. **Có cả tài liệu và source firmware trong gói**, nhưng chưa có thao tác ghi chúng lên Motion.

Kết quả mặc định là `/tmp/hiorobot_release/hiorobot-source.tar.gz`, kèm `source-files.txt` bên trong. **Manifest** này là danh sách đường dẫn file trong gói, không tự chứa checksum hay chứng nhận gói trùng một commit Git.

```bash
python3 scripts/package_project.py
```

Đóng gói lấy nội dung file đang có trên đĩa, kể cả sửa chưa commit. Vì vậy ghi nhận Git commit chỉ đủ nếu còn kiểm các thay đổi ngoài commit; một gói có thể khác bản GitHub dù tạo trong cùng repository.

## 9. `deploy_robot.sh`: hai nhánh cần phân biệt

Script được thiết kế chạy trên Pi ARM64. Nó dừng phiên đang quản lý, kiểm cổng serial không bị chiếm, nạp môi trường, kiểm một số dependency, cập nhật source theo manifest và build package.

Các file bị thay có bản sao trong `~/hiorobot_backups/deploy_...` theo cách script thực hiện. Source nhận vào được kiểm đường dẫn tương đối hợp lệ trước copy.

| Chế độ | Source trong workspace Pi | Build ROS | File trên Motion/CIRCUITPY |
| --- | --- | --- | --- |
| `--app-only` | Cập nhật theo gói/manifest | Có | Giữ nguyên, không chạy bước chép/kiểm firmware |
| Không có cờ | Cập nhật theo gói/manifest | Có | Có nhánh kiểm, backup và chép firmware nếu khác |

Chi tiết cần đọc đúng: `--app-only` vẫn có thể cập nhật **bản source firmware nằm trong workspace Pi** vì manifest chứa chúng; điều nó bỏ qua là cập nhật **firmware trên bo Motion**. Không đồng nhất hai nơi đó.

Nhánh firmware parse cú pháp hai file, kiểm ổ `CIRCUITPY`, chép dependency `motor_guard.py` trước `code.py` nếu cần, rồi kiểm metadata bằng lệnh zero. Script không tự mở phiên lái sau triển khai.

## 10. Giới hạn của kiểm tra trong triển khai

`check_stop_firmware.py` đọc packet và gửi **CMD zero**, kiểm `safety_version`, `hw_watchdog`, giới hạn bánh và trạng thái armed. Nó xác nhận hợp đồng metadata đang phản hồi, không thay thử watchdog điện hay đo thời gian bánh dừng. Điều kiện chuẩn bị phần cứng đã ghi ngay trong script.

Lỗi thụt dòng của `motor_guard.py` hiện có, nhắc bài 26, sẽ làm bước parse của nhánh cập nhật firmware không đạt trước khi chép lên bo. Tuy nhiên cập nhật source/build ROS nằm **trước** bước parse đó trong script, nên không mô tả cả deployment là một giao dịch không thay gì nếu bất kỳ bước sau nào lỗi.

Với mục tiêu học ở đây, chỉ đọc luồng và ghi nhận giới hạn. Khi thật sự triển khai cần xử lý bản nguồn chạy được và đối chiếu bản trên thiết bị; việc viết tài liệu không tự sửa lỗi hoặc triển khai thay người vận hành.

## 11. `RobotSession`: giữ phiên độc lập SSH

**Process/PID** là tiến trình và số định danh của nó; **process group** là nhóm có thể nhận tín hiệu chung. `RobotSession.start()` mở `run_robot.sh` với:

```python
child = subprocess.Popen(['bash', str(self.runner)], cwd=str(self.workspace),
    stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT,
    start_new_session=True, close_fds=True)
```

Input không phụ thuộc terminal SSH, output/error vào file log, và tiến trình có session riêng. `run_robot.sh` dùng `exec ros2 launch ...` để chương trình launch thay vị trí shell chạy cuối script.

Source dùng file lock để tránh hai lệnh start đồng thời, ghi `session.json` trong `~/hiorobot_ws/log/robot_sessions/`. Record có PID, thời điểm bắt đầu tiến trình theo `/proc`, boot id và đường log.

`alive()` không chỉ kiểm PID tồn tại: nó còn đối chiếu boot, identity và process group để tránh coi một PID được hệ điều hành tái sử dụng là phiên cũ. Start lần nữa khi đúng phiên vẫn sống sẽ trả phiên đó, không mở thêm bản launch.

Chờ 0.8 s sau mở process chỉ giúp phát hiện lỗi thoát sớm. Nó không bảo đảm IMU đã lấy đủ mẫu hay SLAM/LiDAR sẵn sàng; các cổng trạng thái runtime vẫn cần hoạt động.

## 12. Dừng phiên và xem log khác với dừng ý định lái

Các lệnh vận hành chuẩn trên Pi:

```bash
python3 ~/hiorobot_ws/src/hiorobot/scripts/robot_session.py status
python3 ~/hiorobot_ws/src/hiorobot/scripts/robot_session.py logs --tail 50
python3 ~/hiorobot_ws/src/hiorobot/scripts/robot_session.py stop
```

`status` báo tiến trình phiên còn sống, không phải đo đầy đủ độ khỏe mọi node. `logs` đọc log đã lưu. `stop` gửi tín hiệu tới nhóm tiến trình được xác thực của phiên, theo thứ tự SIGINT → SIGTERM → SIGKILL nếu cần.

Gateway còn quản lý nhóm tiến trình SLAM con riêng và dọn nó qua `close()/stop_slam()`. Dọn dẹp có chủ đích tốt hơn chỉ đóng terminal; nếu một process bị kill cưỡng bức thì không giả định mọi callback cleanup của nó đã chạy.

Phiên không tự sống lại sau mất nguồn/reboot Pi; record cũ có thể còn nhưng boot id đã khác. Mất SSH không tự dừng phiên, cũng không thay lease lái đã học ở bài 26.

## 13. Tự kiểm tra

1. Push C++ lên GitHub có tự thay thư viện đang chạy trên Pi không?
2. `motion2350_system.cpp` là executable riêng hay thành phần trong thư viện plugin?
3. `--app-only` giữ nguyên firmware ở nơi nào?
4. `RobotSession status` hiện RUNNING có chứng minh SLAM khớp map tốt không?
5. Vì sao cần PID kèm start identity và boot id?

<details>
<summary>Đối chiếu</summary>

1. Không; cần source đúng trên Pi, build/install và chạy lại chương trình phù hợp.
2. Thành phần thư viện được controller manager nạp qua plugin.
3. Trên bo Motion/CIRCUITPY; bản source firmware trong workspace Pi vẫn có thể được copy theo manifest.
4. Không; nó kiểm sự sống của tiến trình phiên, không đánh giá độ chính xác định vị.
5. Để phân biệt phiên thật với PID được tái sử dụng hoặc record từ lần boot khác.

</details>

[Tiếp bài 28 — Kiểm chứng, ôn toàn tuyến và trình bày báo cáo](31_bai_28_kiem_chung_va_bao_cao.md)
