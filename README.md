# HIOROBOT — lập bản đồ và định vị bằng LiDAR 2D

Xe bốn bánh dùng Raspberry Pi 5, Motion 2350 Pro, RPLIDAR A1M8, encoder và MPU6050. ROS 2 Jazzy xử lý điều khiển, EKF và SLAM; giao diện C# chạy trên Windows. Mục tiêu hiện tại là **điều khiển thủ công để quét map, lưu map và định vị trên map đã lưu**. Chưa triển khai tự tìm đường hoặc tự tránh vật cản.

## Tài liệu để học và làm báo cáo

1. [So sánh mã nguồn: kế thừa, thay đổi, bổ sung và dọn gọn](docs/01_so_sanh_ma_nguon.md).
2. [Giải thích toàn bộ hệ thống: thư mục, chương trình, thuật toán và vận hành](docs/02_giai_thich_he_thong.md).
3. [Lộ trình học xe thật: 28 bài nhỏ theo luồng xử lý, đối chiếu PDF](docs/03_lo_trinh_hoc_xe_that.md).
4. [Bắt đầu bài 01: ba máy cùng làm việc trên xe thật](docs/04_bai_01_buc_tranh_xe_that.md).
5. [Bài 02: node, topic, message, publisher và subscriber](docs/05_bai_02_node_topic_message.md).
6. [Bài 03: service, parameter, JSON và YAML](docs/06_bai_03_service_parameter_json_yaml.md).
7. [Bài 04: một lần start mở những chương trình nào?](docs/07_bai_04_khoi_dong_he_thong.md).
8. [Bài 05: từ bàn phím đến vận tốc thân xe](docs/08_bai_05_tu_phim_den_van_toc.md).
9. [Bài 06: WebSocket và rosbridge nối Windows với Pi](docs/09_bai_06_websocket_rosbridge.md).
10. [Bài 07: quyền điều khiển, lease và timeout](docs/10_bai_07_quyen_dieu_khien_lease.md).
11. [Bài 08: từ vận tốc thân xe đến vận tốc bốn bánh](docs/11_bai_08_van_toc_than_xe_va_banh.md).
12. [Bài 09: driver, lifecycle và dòng CMD qua USB](docs/12_bai_09_driver_va_usb.md).
13. [Bài 10: MotorGuard ghép, kiểm tra và khóa lệnh](docs/13_bai_10_motor_guard.md).
14. [Bài 11: PWM, duty và chiều motor](docs/14_bai_11_pwm_va_chieu_motor.md).
15. [Bài 12: encoder đổi count thành góc và vận tốc](docs/15_bai_12_encoder_goc_va_van_toc.md).
16. [Bài 13: PI có bù trước và chống bão hòa tích phân](docs/16_bai_13_pi_va_bu_truoc.md).
17. [Bài 14: JSON phản hồi từ Motion vào ROS](docs/17_bai_14_json_phan_hoi_vao_ros.md).
18. [Bài 15: hệ tọa độ, pose, mô hình và TF](docs/18_bai_15_he_toa_do_va_tf.md).
19. [Bài 16: từ góc bánh đến odometry](docs/19_bai_16_encoder_thanh_odometry.md).
20. [Bài 17: MPU6050 và HC-SR04 từ số đo đến topic ROS](docs/20_bai_17_cam_bien_vao_ros.md).
21. [Bài 18: đứng yên lấy mốc IMU, bias và phương thẳng đứng](docs/21_bai_18_lay_moc_imu.md).
22. [Bài 19: chiếu gyro thành yaw rate và tính phương sai](docs/22_bai_19_chieu_gyro_va_phuong_sai.md).
23. [Bài 20: EKF kết hợp vận tốc bánh và gyro](docs/23_bai_20_cau_hinh_va_nguyen_ly_ekf.md).
24. [Bài 21: LiDAR, driver và message LaserScan](docs/24_bai_21_lidar_va_laserscan.md).
25. [Bài 22: scan matching, SLAM, bản đồ và TF map–odom](docs/25_bai_22_slam_va_ban_do.md).
26. [Bài 23: bản đồ và pose từ Pi lên giao diện Windows](docs/26_bai_23_ban_do_va_pose_tren_giao_dien.md).
27. [Bài 24: lưu PGM/YAML và pose graph qua service](docs/27_bai_24_luu_ban_do_va_pose_graph.md).
28. [Bài 25: nạp graph, pose gợi ý và định vị lại](docs/28_bai_25_nap_map_va_dinh_vi_lai.md).
29. [Bài 26: các tầng dừng, lease, timeout và watchdog](docs/29_bai_26_cac_tang_dung_va_timeout.md).
30. [Bài 27: source, build, triển khai và phiên chạy trên Pi](docs/30_bai_27_build_trien_khai_va_phien_chay.md).
31. [Bài 28: kiểm chứng, đo sai số và ôn báo cáo toàn dự án](docs/31_bai_28_kiem_chung_va_bao_cao.md).

## Cấu trúc

| Thư mục | Nội dung |
| --- | --- |
| `src/`, `include/hiorobot/` | Driver USB Motion, xuất dữ liệu cảm biến, xử lý gyro |
| `firmware/motion2350/` | Hai file chạy trên Motion: `code.py`, `motor_guard.py` |
| `description/`, `config/`, `launch/` | Mô hình xe, tham số và cách ghép các node |
| `scripts/` | Phiên chạy trên Pi, cầu nối dashboard, đóng gói và triển khai |
| `dashboard/HiorobotDashboard/` | Mã C# WPF; mở file `.csproj` bằng Visual Studio |
| `dashboard/dist/` | Bản Windows đã build: `HiorobotDashboard.exe` và ba file đi kèm |
| `srv/` | Định nghĩa dịch vụ lưu map, chuyển chế độ và mở điều khiển |
| `worlds/`, `maps/room_demo.*` | Môi trường và map **mô phỏng**, phục vụ đối chiếu trong báo cáo |
| `tests/` | Kiểm tra hồi quy; `hardware/` chứa bài thử motor riêng |
| `docs/` | Tài liệu hệ thống, sơ đồ PDF và lộ trình học xe thật |

`dashboard/dist/` là sản phẩm sinh từ source và được bỏ qua bởi Git. Map thật nằm trên Pi trong `~/hiorobot_ws/maps/`; thao tác dọn dự án không sửa các map đó.

## Chạy lại xe thật đã cài đặt

Trong SSH trên Pi, giữ xe đứng yên trên mặt phẳng lúc lấy mốc IMU:

```bash
python3 ~/hiorobot_ws/src/hiorobot/scripts/robot_session.py start
python3 ~/hiorobot_ws/src/hiorobot/scripts/robot_session.py status
```

Trên Windows mở `dashboard/dist/HiorobotDashboard.exe` (v5) hoặc build project C#. Kết nối `ws://<IP-Pi>:9090` bằng IP từ `hostname -I`. Đợi Base, IMU, LiDAR, SLAM có dữ liệu mới, thả hết phím/nút rồi bấm **Cho phép điều khiển**. Mất tín hiệu làm xe dừng; kết nối lại chỉ cần cho phép lại, không có bước xác nhận trên giá kê. Tốc độ đã chọn không bị đặt lại. Giữ nút/phím để chạy, thả để dừng; Space/Esc là dừng.

Thanh trượt: tối đa **0,35 m/s** và **2 rad/s**, mặc định **0,25 m/s** và **0,8 rad/s**. Giới hạn bánh vẫn 12 rad/s; lệnh vừa tiến vừa quay có thể được giảm cùng tỷ lệ. Sau thay đổi đường điều khiển, kiểm tra dừng với bánh kê khỏi sàn trước khi thử trên sàn; đây không còn là bước khóa trong giao diện.

```bash
# Xem log hoặc dừng toàn bộ phiên, không cần nhớ nhiều cửa sổ launch.
python3 ~/hiorobot_ws/src/hiorobot/scripts/robot_session.py logs --tail 50
python3 ~/hiorobot_ws/src/hiorobot/scripts/robot_session.py stop
```

Mất SSH không tự dừng phiên đã tách nền. Nếu xe tiếp tục chạy ngoài ý muốn, ngắt nguồn motor bằng phần cứng; đừng chờ kết nối lại để dừng.

Nếu C# chập chờn và rosbridge báo `Write queue full`: bản hiện tại bật nén WebSocket hai phía và giảm nhịp hiển thị map xuống 0,5 Hz. Cần cập nhật cả C# và launch trên Pi rồi khởi động lại phiên. Đã đo thấy đường hotspot mất gói khi truyền đủ topic; kiểm `iw dev wlan0 get power_save` và dùng `sudo iw dev wlan0 set power_save off` nếu đang bật. Thiết lập bằng iw có thể cần làm lại sau reboot. Không kéo dài timeout dừng để che mạng chậm.

**LiDAR khởi động còn có thể bị chờ:** `ros2 topic hz /scan` chỉ đo dữ liệu đang phát, không khởi động hay sửa LiDAR. Quy trình khôi phục đã dùng: dừng phiên, rút/cắm lại USB LiDAR rồi `start` lại; xem chi tiết và giới hạn trong tài liệu hệ thống. Bản dọn gọn không thay driver LiDAR.

## Build và cập nhật

Pi đã có ROS Jazzy, `sllidar_ros2` trong `~/ros2_ws` và các gói điều khiển/EKF/SLAM/rosbridge. Không cần build lại chỉ để chạy phiên mới.

```bash
# Build source tại workspace trên Pi khi thực sự sửa chương trình.
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/local_setup.bash
cd ~/hiorobot_ws
CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2 colcon build \
  --executor sequential --symlink-install --packages-select hiorobot \
  --cmake-args -DBUILD_TESTING=OFF
```

Đóng gói source để gửi Pi từ máy đang giữ dự án:

```bash
python3 scripts/package_project.py
# Gói sinh ở /tmp/hiorobot_release/hiorobot-source.tar.gz, ngoài dự án.
```

Với mạng hiện tại, WSL không truy cập được Pi qua hotspot; gửi gói bằng **PowerShell Windows** (thay `IP_CUA_PI` bằng IP thật):

```powershell
scp -o ConnectTimeout=10 "\\wsl.localhost\Ubuntu-24.04\tmp\hiorobot_release\hiorobot-source.tar.gz" sangnice@IP_CUA_PI:~/
```

Đợi truyền hoàn tất rồi mới giải nén/chạy script trong SSH Pi.

Gửi gói sang Pi, giải nén vào thư mục staging riêng rồi chạy `bash scripts/deploy_robot.sh --app-only` trong thư mục vừa giải nén để cập nhật ứng dụng v5. Đóng C#/teleop trước. Script dừng phiên, sao lưu file bị thay và build ROS; **không đụng firmware, không gửi lệnh motor và không tự khởi động xe**. Cần cập nhật cả C# lẫn ứng dụng Pi; bản C# v5 sẽ báo không tương thích nếu Pi còn v4.

Chạy không có `--app-only` chỉ khi cần đồng bộ firmware: chế độ này còn chép hai file firmware nếu khác và kiểm tra bằng lệnh zero. Chuẩn bị bánh kê chắc/cách ly motor khi dùng chế độ firmware. Không chạy script triển khai trên laptop.

C# cần Visual Studio với .NET Desktop Development và .NET 10 SDK; bản `dist` hiện tại cần .NET 10 Desktop Runtime Windows. Khi sửa C#, build/publish lại từ `.csproj`, không sửa bản `.dll`.

## Mô phỏng trên laptop WSL

```bash
source /opt/ros/jazzy/setup.bash
cd ~/dev_ws
colcon build --symlink-install --packages-select hiorobot --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 launch hiorobot launch_slam.launch.py
```

Trong terminal khác đã source cùng workspace:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p use_sim_time:=true -p speed:=0.10 -p turn:=0.50
```

Không chạy mô phỏng và xe thật chung ROS domain cùng lúc. Không dùng `teleop_twist_keyboard` song song với gateway C# trên xe thật.

## Bản sao trước khi dọn

Đã sao lưu toàn bộ 279 file trước khi dọn, gồm tài liệu gốc, các note cũ và các bản vá/build, tại:

```text
/home/thanh/dev_ws/hiorobot_archive/before_cleanup_20261111_135515.tar.gz
/home/thanh/dev_ws/hiorobot_archive/before_cleanup_20261111_135515.manifest.json
```

Bản sao ở ngoài thư mục dự án; có thể trích một file cần xem lại mà không khôi phục toàn bộ cây cũ. Việc dọn ngày 11/11/2026 chỉ áp dụng source trên laptop; chưa triển khai bản dọn này lên Pi.
