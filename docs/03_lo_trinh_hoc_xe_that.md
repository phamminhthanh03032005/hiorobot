# Lộ trình học HIOROBOT theo luồng xe thật

Lộ trình lập ngày **15/11/2026**; cập nhật ngày **18/11/2026**, đã có đủ nội dung **28/28 bài**. Các bài đọc trực tiếp các nhánh chạy xe thật trong repository, dùng tài liệu ROS/thư viện để đối chiếu khái niệm. PDF 9 trang chỉ là sơ đồ tham khảo thêm, không quyết định toàn bộ nội dung hoặc thay thế source. Đây là lộ trình đọc hiểu, không phải kết quả kiểm thử xe hay xác nhận bản source đã được chép lên Pi/Motion.

Bắt đầu tại [Bài 01 — Bức tranh xe thật](04_bai_01_buc_tranh_xe_that.md). Mỗi lượt học tiếp một bài nhỏ trong lộ trình dưới đây.

Các bài đã có nội dung, đọc theo thứ tự:

| Bài | Nội dung | Nối sang bước tiếp theo |
| --- | --- | --- |
| [01 — Bức tranh xe thật](04_bai_01_buc_tranh_xe_that.md) | Windows/Pi/Motion và hai chiều lệnh–phản hồi | Phần mềm bên Pi trao đổi thế nào? |
| [02 — Node, topic và message](05_bai_02_node_topic_message.md) | Publisher, subscription, callback, `/cmd_vel` | Thao tác cần kết quả phản hồi thì dùng gì? |
| [03 — Service, parameter, JSON và YAML](06_bai_03_service_parameter_json_yaml.md) | Hợp đồng `.srv`, gọi/nhận kết quả, đọc cấu hình | Ai khởi động các chương trình với cấu hình đó? |
| [04 — Khởi động hệ thống](07_bai_04_khoi_dong_he_thong.md) | Session, shell, launch, mô hình, manager, spawner | Khi hệ thống đã chạy, UI tạo lệnh từ phím ra sao? |
| [05 — Từ phím đến vận tốc](08_bai_05_tu_phim_den_van_toc.md) | Handler WPF, tập phím, `Direction()`, timer, thả/dừng | Hai số vận tốc đi qua mạng thế nào? |
| [06 — WebSocket và rosbridge](09_bai_06_websocket_rosbridge.md) | JSON hai lớp, gửi/nhận socket, callback gateway | Nhận được lệnh có đồng nghĩa chấp nhận chạy không? |
| [07 — Quyền điều khiển và lease](10_bai_07_quyen_dieu_khien_lease.md) | Điều kiện khỏe, `drive_enable`, zero/held, owner, timeout | Mục tiêu hợp lệ được đổi thành lệnh bánh thế nào? |
| [08 — Vận tốc thân xe và bánh](11_bai_08_van_toc_than_xe_va_banh.md) | Controller, joint/interface, hình học vi sai, trần bánh | Driver gửi bốn số đó xuống USB ra sao? |
| [09 — Driver và USB](12_bai_09_driver_va_usb.md) | Định dạng CMD, serial, plugin, lifecycle và mốc đầu phiên | Motion ghép và kiểm dòng lệnh thế nào? |
| [10 — MotorGuard](13_bai_10_motor_guard.md) | Chunk/byte/dòng, kiểm bốn số, armed, zero, timeout | Mức tác động được xuất ra chân motor thế nào? |
| [11 — PWM và chiều motor](14_bai_11_pwm_va_chieu_motor.md) | Duty/tần số, A/B, giới hạn, vùng chết và dấu | Đo bánh đã thực hiện được bao nhiêu bằng gì? |
| [12 — Encoder, góc và vận tốc](15_bai_12_encoder_goc_va_van_toc.md) | Count, chuẩn hóa dấu, delta count, dt, rad/RPM/rad/s | Có số đo rồi thì sửa tốc độ bằng cách nào? |
| [13 — PI có bù trước](16_bai_13_pi_va_bu_truoc.md) | Sai lệch, P/I, mức nền, anti-windup, dừng | Số đo quay lại ROS theo đường nào? |
| [14 — JSON phản hồi vào ROS](17_bai_14_json_phan_hoi_vao_ros.md) | Writer, ghép/kiểm JSON, state bánh và nhánh cảm biến | Các mốc góc/vị trí khác nhau ở đâu? |
| [15 — Hệ tọa độ và TF](18_bai_15_he_toa_do_va_tf.md) | Frame/pose/yaw, link/joint, mô hình và phép đổi tọa độ | Góc bánh tích lũy thành pose thân xe ra sao? |
| [16 — Encoder thành odometry](19_bai_16_encoder_thanh_odometry.md) | Quãng đường hai bên, tích phân, `/odom`, TF và trôi | Chặng sau bổ sung gyro/cảm biến vào ước lượng |
| [17 — Cảm biến vào ROS](20_bai_17_cam_bien_vao_ros.md) | MPU/siêu âm, byte, đổi đơn vị, cờ/tuổi/sequence, telemetry | Vì sao còn phải đứng yên lấy mốc IMU? |
| [18 — Lấy mốc IMU](21_bai_18_lay_moc_imu.md) | Kiểm mẫu và bánh, vector, bias dư, phương thẳng đứng, ready | Chiếu gyro lên phương ấy như thế nào? |
| [19 — Chiếu gyro và phương sai](22_bai_19_chieu_gyro_va_phuong_sai.md) | Dot product, `z`/`yaw_rate()`, variance, covariance, `/imu/ekf` | EKF dùng phép đo và độ bất định ra sao? |
| [20 — Cấu hình và nguyên lý EKF](23_bai_20_cau_hinh_va_nguyen_ly_ekf.md) | 15 cờ, input vận tốc, predict/correct, P/Q/R, ví dụ số, TF | Quan sát môi trường tới từ đâu? |
| [21 — LiDAR và LaserScan](24_bai_21_lidar_va_laserscan.md) | USB riêng, driver, góc/range, điểm quét, frame và thời gian | Ghép nhiều vòng quét thành map thế nào? |
| [22 — SLAM và bản đồ](25_bai_22_slam_va_ban_do.md) | Phiên SLAM, scan matching, pose graph, khép vòng, lưới map, TF | Map và pose tới màn hình Windows thế nào? |
| [23 — Bản đồ và pose trên giao diện](26_bai_23_ban_do_va_pose_tren_giao_dien.md) | TF → pose, WebSocket, quaternion/yaw, origin, lưới/pixel, zoom/pan | Bấm lưu sẽ ghi những dữ liệu nào? |
| [24 — Lưu map và pose graph](27_bai_24_luu_ban_do_va_pose_graph.md) | Service hai tầng, prefix, serialize, PGM/YAML, bốn file và kết quả | Dùng graph đã lưu để định vị lại ra sao? |
| [25 — Nạp map và định vị lại](28_bai_25_nap_map_va_dinh_vi_lai.md) | Pose gợi ý, localization, đổi tiến trình/parameter, generation, giữ base/EKF | Khi mất tín hiệu hoặc gặp lỗi thì tầng nào dừng? |
| [26 — Các tầng dừng và timeout](29_bai_26_cac_tang_dung_va_timeout.md) | Thả nút, quyền/armed, lease, đồng hồ, lỗi mạng/USB/firmware, watchdog | Làm sao biết source nào thực sự đang chạy? |
| [27 — Build, triển khai và phiên chạy](30_bai_27_build_trien_khai_va_phien_chay.md) | Source/build/install, plugin, interface, package/deploy, PID/log/SSH | Cần bằng chứng nào để đánh giá và báo cáo? |
| [28 — Kiểm chứng và báo cáo](31_bai_28_kiem_chung_va_bao_cao.md) | Test giả/tích hợp/phần cứng, tham chiếu/sai số, toàn tuyến và đóng góp | Ôn theo tình huống và câu tự kiểm tra |

Đợt bài 09–16 gồm hai chặng liên tục: đọc 09–12 để hiểu lệnh xuống motor và số đo encoder; đọc 13–16 để khép vòng điều khiển rồi theo số đo về odometry. Bài 13 và 16 có thể chia hai lượt theo các nhóm mục ngay đầu bài.

Đợt bài **17–22** nối cảm biến với ước lượng và bản đồ: 17 đưa số đo vào ROS, 18–19 xử lý gyro, 20 kết hợp bánh/gyro bằng EKF, 21 đọc LiDAR, 22 nối tất cả vào SLAM. Mỗi bài có các khái niệm cơ bản, đoạn source quan trọng, ví dụ và câu tự kiểm tra; các bài dài chỉ rõ nhóm mục để chia lượt đọc.

Đợt cuối **23–28** đã có đủ: hiển thị map/pose, lưu/nạp graph, định vị lại, các tầng dừng, build/triển khai/phiên chạy, rồi kiểm chứng và ôn báo cáo. Bài 28 có sơ đồ toàn dự án và câu hỏi theo tình huống. Bạn vẫn có thể đọc từ bài 03 theo tốc độ của mình, dùng liên kết đầu/cuối bài để đọc liên tục tới hết; không cần đợi soạn thêm bài.

## 1. Học theo câu chuyện của xe

Câu chuyện xuyên suốt là: **mở hệ thống → nối giao diện → yêu cầu xe tiến → motor quay → nhận số đo → ước lượng chuyển động → dựng map → hiển thị → lưu/nạp → dừng và kiểm chứng**.

Số **bài** trong tài liệu này khác với số **mục** của `02_giai_thich_he_thong.md`. Ví dụ bài 07 mới sẽ dùng nội dung mục 10 cũ, vì cần hiểu gateway trước khi lần theo lệnh xuống motor.

Ba tài liệu có vai trò khác nhau:

| Tài liệu | Cách sử dụng |
| --- | --- |
| [PDF sơ đồ luồng](HIOROBOT_So_do_luong_xu_ly.pdf) | Giữ sơ đồ để biết đang đứng ở khối nào; mỗi bài chỉ nhìn một nhánh cần học |
| [02 — Giải thích hệ thống](02_giai_thich_he_thong.md) | Tra cứu chi tiết sau khi đã hiểu nhiệm vụ của khối |
| [01 — So sánh mã nguồn](01_so_sanh_ma_nguon.md) | Tra nguồn gốc, phần kế thừa, phần tích hợp và giới hạn đóng góp |

Mã hiện tại có thêm ghi chú nên số dòng có thể khác PDF. Tìm **tên hàm/lớp** được chỉ ra trong bài, không phụ thuộc số dòng cũ.

## 2. Cấu trúc của một bài

Mỗi bài được giải thích theo cùng trình tự:

1. **Tình huống:** một câu hỏi cụ thể, chẳng hạn “giữ W thì phần mềm tạo ra số gì?”.
2. **Nối bài trước:** nhắc lại một ý đã biết và đánh dấu khối đang học trên PDF.
3. **Khái niệm mới:** giải thích từ cơ bản, có ví dụ ngay trong xe này; chưa dùng thuật ngữ như thể người học đã biết.
4. **Đầu vào và đầu ra:** ghi dữ liệu, đơn vị, nơi chạy và cách truyền.
5. **Mã quan trọng:** thường 1–2 hàm, vài đoạn ngắn; giải thích biến, điều kiện và lời gọi cần cho tình huống đó.
6. **Theo dấu một ví dụ:** đi qua đoạn mã bằng số cụ thể, phân biệt giá trị yêu cầu với số đo thực.
7. **Chốt và tự kể lại:** sơ đồ ngắn, ba ý cần nhớ, hai hoặc ba câu tự kiểm tra.

Tài liệu có thể được soạn nhiều bài mỗi đợt để đọc liên tục mà không phải nhắn xin từng bài. Khi học, tập trung một bài hoặc một phần a/b tại một thời điểm. Các bài có toán như PI, phép chiếu gyro và EKF cần tách thêm khi người học còn vướng. Không cần giảng trọn một file chỉ vì đã mở file đó.

Các khái niệm được giới thiệu tại nơi cần dùng. Khi xuất hiện lại, nhắc một câu kèm bài đã học. Ví dụ “publisher là đầu phát dữ liệu của node, đã gặp ở bài 02”.

Nếu cú pháp cản việc hiểu luồng, giải thích ngay phần đang gặp như `self`, lớp/đối tượng, `if`, `for`, callback/lambda hay `async`. Với toán, giới thiệu đơn vị, vector, trung bình và phương sai trước khi dùng chúng. Không mặc định các kiến thức đó đã vững chỉ vì đã từng xuất hiện trong lượt giải thích cũ.

Ba mức đọc mã:

- **Nắm luồng:** biết khối làm gì, ở đâu, nhận/trả gì.
- **Hiểu quyết định:** đọc được điều kiện cho chạy/dừng, công thức và đổi đơn vị quan trọng.
- **Tra cứu:** cú pháp thư viện, cấu hình tối ưu sâu, phần sinh tự động; mở khi cần chứng minh một chi tiết.

Không dùng thời lượng hay số dòng làm thước đo hiểu bài. Mốc chuyển bài là tự diễn đạt được tình huống vừa học.

## 3. Sơ đồ dẫn đường

```text
KHỞI ĐỘNG
robot_session.py → run_robot.sh → launch_real.launch.py
                                    ├─ base: mô hình + controller + driver + IMU/EKF
                                    ├─ driver LiDAR
                                    ├─ rosbridge
                                    └─ dashboard_server quản lý phiên SLAM

LỆNH CHẠY
Windows C# → rosbridge → gateway Pi → diff_cont → driver USB → Motion → motor
    A                       B            C            D          E

PHẢN HỒI
Encoder → Motion → USB → driver → trạng thái joint → diff_cont → /odom
Gyro    → Motion → USB → MotionTelemetry → xử lý yaw → /imu/ekf
                                                           │
                            /odom + /imu/ekf → EKF → TF cục bộ
                                               F/G

BẢN ĐỒ VÀ HIỂN THỊ
LiDAR → driver riêng → /scan ─┐
TF cục bộ + vị trí LiDAR ─────┴→ SLAM → /map và TF map → odom
                                   H                │
                         gateway tra TF map → base_link
                                                   │
                                  /map + /dashboard/pose
                                                   ↓
                                             C# vẽ map/xe
                                                   I
```

Các mũi tên có thể là gọi hàm nội bộ, ROS topic, service, WebSocket hoặc USB. Mỗi bài phải nói rõ loại kết nối; không coi chúng là cùng một cơ chế. Các chương trình hoạt động đồng thời, không chờ toàn bộ sơ đồ kết thúc rồi mới lặp.

## 4. Chặng 1 — Ba máy và cách phần mềm được ghép lại

Mục tiêu: trước khi đọc thuật toán, chỉ đúng chương trình đang chạy trên thiết bị nào và hiểu những từ dùng để nối chúng.

| Bài | Câu hỏi dẫn đường | Khái niệm và đoạn mã sẽ học | Đối chiếu |
| --- | --- | --- | --- |
| **01** | Xe đang làm bài toán gì, Windows/Pi/Motion chia việc thế nào? | Phần cứng, phần mềm, firmware; lệnh và số đo. Chỉ nhận diện `MainWindow.xaml.cs`, `dashboard_server.py`, `code.py` | PDF trang 1; mục 1–3 cũ |
| **02** | Các phần ROS gửi dữ liệu cho nhau thế nào? | Node, topic, message, publisher/subscriber. Dùng `DashboardServer(Node)`, publisher `/cmd_vel` và `tick()` làm ví dụ | PDF trang 3; mục 12 cũ |
| **03** | Bấm lưu map khác gửi vận tốc ở điểm nào? Cấu hình nằm ở đâu? | Service request/response; parameter; JSON và YAML. Nhìn `DashboardCommand.srv`, `request()`, `declare_parameter()`; chưa đi sâu lưu file | PDF trang 3 và 9 |
| **04** | Một lần start mở những chương trình nào? | Package, executable, process, launch, môi trường workspace. Theo `RobotSession.start()` → `run_robot.sh` → `compose()` → `generate_launch_description()`; nhận diện `rsp.launch.py` | PDF trang 2; mục 13–14 cũ |

Tự kiểm tra: `code.py` chạy ở đâu? Topic có phải một file không? Mở file `.cpp` có làm chương trình đó chạy không?

## 5. Chặng 2 — Theo một lệnh từ bàn phím đến bốn vận tốc bánh

Mục tiêu: hiểu đầy đủ phía tạo lệnh trước khi tính PWM.

| Bài | Câu hỏi dẫn đường | Khái niệm và đoạn mã sẽ học | Đối chiếu |
| --- | --- | --- | --- |
| **05** | Giữ W hoặc A thì C# tạo ra gì? | Sự kiện/callback, timer, vận tốc tiến m/s, tốc độ quay rad/s, dấu. Đọc `Window_KeyDown()`, `Direction()`, phần gọi gửi trong `Tick()` | Khối A, PDF trang 3 |
| **06** | Lệnh đi từ Windows vào ROS trên Pi bằng đường nào? | Client/server, WebSocket, JSON, rosbridge. Theo `SendVelocity()` → `RosbridgeClient.SendAsync()` → `/dashboard/drive` → `leased_command()` | A → B, PDF trang 3 |
| **07** | Vì sao nối mạng rồi vẫn chưa được chạy? | Service `drive_enable`, điều kiện dữ liệu khỏe, `held`, client, lease, timeout. Đọc nhánh `request(drive_enable)`, `drive_reason()` và `DriveLease.receive()/tick()` từng phần | Khối B; mục 10 cũ |
| **08** | Từ yêu cầu tiến/quay tính ra vận tốc từng bánh thế nào? | Controller, joint, command/state interface. Đọc `real_controllers.yaml`, `motion_control.xacro`; tính mô hình vi sai rồi nối đến `get_command()` | B → C → D, PDF trang 4 |

Ví dụ giữ nguyên để theo dấu: yêu cầu tiến thẳng `v = 0.10 m/s`, `Omega = 0`. Với `r = 0.0325 m`, mỗi bánh có mục tiêu khoảng `3.077 rad/s`. Đây là mục tiêu tính toán, chưa phải số đo bánh đang đạt.

Tự kiểm tra: vận tốc thân xe khác vận tốc bánh ở đâu? C# có gửi phần trăm PWM không? `drive_enable` và `held=false` có cùng nhiệm vụ không?

## 6. Chặng 3 — USB, lệnh hợp lệ, PWM và encoder

Mục tiêu: giải thích được cách yêu cầu vận tốc đi vào phần cứng và cách lấy số đo bánh.

| Bài | Câu hỏi dẫn đường | Khái niệm và đoạn mã sẽ học | Đối chiếu |
| --- | --- | --- | --- |
| **09** | Bốn số vận tốc được đưa xuống Motion ra sao? | Driver, plugin, lifecycle, serial, byte, dòng kết thúc bằng `\n`. Đọc `write()/send()` trước; `on_init()/on_configure()/on_activate()` sau. Tra `motion2350_plugin.xml` | Khối D, PDF trang 2 và 4 |
| **10** | Motion ghép và chấp nhận CMD như thế nào? | Bộ đệm, kiểm tra hữu hạn, trạng thái `armed`, zero để mở lại, timeout. Đọc `MotorGuard.receive()/accept()/check()/trip()` | D → E, PDF trang 5 |
| **11** | Một mức PWM làm motor quay theo chiều nào? | Chân A/B điều khiển, duty, tần số, giới hạn, dấu. Chỉ đọc `motors_pwm`, `set_motor_pwm()`, `stop_all_motors()` | Khối E, PDF trang 5 |
| **12** | Encoder cho biết bánh quay bao nhiêu và nhanh bao nhiêu? | Count/vòng, số đếm tích lũy, chênh lệch count, thời gian thực `dt`, rad/RPM/rad/s. Đọc đoạn `curr_count` đến `vel_rads[i]` | Khối E, PDF trang 5 |

Tự kiểm tra: PWM 34% có phải tốc độ 34 RPM không? `p` và `v` khác nhau thế nào? Một dây USB có đảm bảo mỗi lần đọc nhận đúng một gói hoàn chỉnh không?

## 7. Chặng 4 — Vòng PI và chuyển động cục bộ

Mục tiêu: đóng được vòng phản hồi motor rồi hiểu vì sao ROS suy ra xe đã đi bao xa.

| Bài | Câu hỏi dẫn đường | Khái niệm và đoạn mã sẽ học | Đối chiếu |
| --- | --- | --- | --- |
| **13** | Bánh quay chậm hơn yêu cầu thì chương trình sửa thế nào? | Phản hồi kín, sai lệch, bù trước, P, I, bão hòa và anti-windup. Đọc `error`, `base_pwm`, `next_i`, `trial_pwm`, `pwm_out` trong `code.py` | Khối E, PDF trang 5 |
| **14** | Số đo quay lại Pi và vào ROS bằng đường nào? | JSON packet, gửi từng phần, cờ hợp lệ, state interface. Theo `packet` → `TelemetryWriter` → driver `receive()/read()/update_states()`; tách nhánh p/v và cảm biến, nhận diện `joint_broad` | E → D → C, PDF trang 5–6 |
| **15** | “Vị trí” đang được nói so với mốc nào? | Frame, pose, yaw, TF, joint/link, URDF/Xacro. Đọc `robot.urdf.xacro`, phần bánh trong `robot_core.xacro`, `rsp.launch.py`, `origin_`. Chỉ học mốc `odom`, thân `base_link`, và vị trí gắn cảm biến trước | PDF trang 2, 6, 8; mục 4 cũ |
| **16** | Từ bốn góc bánh tính ra x/y/hướng xe thế nào? | Odometry, trung bình hai bánh mỗi bên, `ds`, `d_yaw`, tích phân, trượt bánh. Đọc `open_loop`, `position_feedback` và đường state vào controller; chỉ mở thuật toán ROS khi cần | Khối C, PDF trang 6; mục 7 cũ |

Tự kiểm tra: vòng PI dùng số đo ở đâu? Vì sao cùng góc encoder mà xe có thể đi ít hơn trên sàn trơn? `p[i]` có phải tọa độ x của xe không?

## 8. Chặng 5 — Cảm biến, gyro và EKF

Mục tiêu: phân biệt phép đo thô, phép đo đã chuẩn bị và trạng thái ước lượng.

| Bài | Câu hỏi dẫn đường | Khái niệm và đoạn mã sẽ học | Đối chiếu |
| --- | --- | --- | --- |
| **17** | MPU6050 và HC-SR04 đi vào ROS thế nào? | Gyro, gia tốc, thanh ghi, I2C, xung echo, đổi đơn vị, cờ/tuổi mẫu. Chia nhỏ việc đọc MPU và siêu âm; nối `code.py` với `MotionTelemetry.update()/publish()` | Nhánh cảm biến E → D → F, PDF trang 7 |
| **18** | Vì sao phải giữ xe đứng yên lúc lấy mốc gyro? | Bias, vector, độ lớn, phương up và chuẩn hóa. Đọc điều kiện `/joint_states` trong `receive_imu()` và phần gom 150 mẫu của `YawProjection.calibrate()` | Khối F, PDF trang 7 |
| **19** | Sau lấy mốc, tốc độ yaw và độ bất định được tạo thế nào? | Tích vô hướng, phép chiếu, phương sai/covariance. Đọc phần tính `z`, `variance_`, `yaw_rate()`, message `/imu/ekf`, `set_ready()` và kiểm dữ liệu cũ | Khối F, PDF trang 7 |
| **20** | EKF kết hợp encoder và gyro theo cách nào? | Dự đoán/cập nhật, trạng thái 15 biến, P/Q/R, chọn biến. Tách hai lượt: đọc `ekf.yaml` bằng ví dụ trước, nguyên lý bộ lọc sau; xác định bên phát TF trong `launch_robot.launch.py` | Khối G, PDF trang 7; mục 8 cũ |

Tự kiểm tra: yaw khác yaw rate ở đâu? Gia tốc còn dùng vào việc gì khi EKF không fuse gia tốc? Có `/odometry/filtered` mới có đảm bảo mọi đầu vào còn tốt không?

## 9. Chặng 6 — LiDAR, bản đồ và hình vẽ trên màn hình

Mục tiêu: nối ước lượng chuyển động với môi trường và phân biệt dữ liệu bản đồ với cách hiển thị.

| Bài | Câu hỏi dẫn đường | Khái niệm và đoạn mã sẽ học | Đối chiếu |
| --- | --- | --- | --- |
| **21** | Một lần quét LiDAR chứa dữ liệu gì? | LaserScan, khoảng cách theo góc, timestamp, frame cảm biến. Đọc `lidar_driver()` và nhánh `laser_frame` trong `lidar.xacro`; phân biệt USB LiDAR với USB Motion | Nhánh LiDAR → H, PDF trang 8 |
| **22** | SLAM tạo và hiệu chỉnh map thế nào? | Scan matching, pose graph, loop closure, occupancy grid, resolution. Chia thành khớp scan và dựng graph/lưới; đọc những nhóm tham số chính trong `mapper_params_online_async.yaml`, nối `map → odom` với TF EKF | Khối H, PDF trang 8 |
| **23** | C# lấy x/y của xe ở đâu và vẽ map ra sao? | Metre so với pixel, origin, quaternion → yaw, đổi chiều Y. Theo `report()` → `/dashboard/pose` và `/map` → `Receive()` → `GridMap.Parse()/Pose2` → `MapView`; tách networking khỏi hình học | H → I, PDF trang 8; mục 11 cũ |
| **24** | Bấm lưu map tạo những file nào? | Service, serialize, ảnh raster và metadata, graph/data, prefix. Theo `Action()/CallAsync()` → `request(save)` → `serialize_map` → `write_grid()`; đọc hai nhánh lưu thành từng lượt | PDF trang 9; mục 9.3 cũ |

Tự kiểm tra: tại sao UI có vận tốc mà có thể chưa có x/y trên map? Ô 2,5 cm có phải độ chính xác 2,5 cm không? Ảnh chụp màn hình có đủ để nạp localization hiện tại không?

## 10. Chặng 7 — Định vị lại, dừng, triển khai và báo cáo

Mục tiêu: hoàn thiện vòng đời sử dụng xe và biết bằng chứng nào hỗ trợ từng kết luận.

| Bài | Câu hỏi dẫn đường | Khái niệm và đoạn mã sẽ học | Đối chiếu |
| --- | --- | --- | --- |
| **25** | Nạp map cũ thay đổi những gì trong hệ thống? | Mapping/localization, gợi ý pose, độ/radian, lifecycle/process, generation. Đọc `request(localization)`, `validate_graph()`, `start_session()/stop_slam()`, cấu hình localization; đối chiếu nút C# | PDF trang 9; mục 9.4 cũ |
| **26** | Thả nút, mất Wi-Fi, mất USB hay firmware treo khác nhau thế nào? | Timestamp/đồng hồ monotonic, timeout, lease, watchdog, trạng thái lỗi. Lần theo C# → gateway → controller → driver → Motion và tổng kết các nhịp, QoS, giới hạn kiểm chứng | Ôn A–I; mục 10 và 12 cũ |
| **27** | Source được build, đưa lên xe và chạy thành phiên thế nào? | Source/build/install, thư viện/executable, dependency, triển khai, log/PID, bản source so với bản đang chạy. Đọc từng phần `CMakeLists.txt`, `package.xml`, `.csproj`, `package_project.py`, `deploy_robot.sh`, `RobotSession` | PDF trang 2; mục 13–14 cũ |
| **28** | Làm sao chứng minh xe hoạt động và trình bày đúng đóng góp? | Test giả so với thử phần cứng, sai số/tham chiếu, số lượt/điều kiện đo, phần tự làm/kế thừa/thư viện. Đối chiếu nhóm test, tài liệu 01 và mục 15–16 của tài liệu 02 | Ôn toàn sơ đồ |

Tự kiểm tra: chuyển map có reset encoder/EKF không? Vì sao mất SSH khác mất lệnh lái? Một test với PWM giả chứng minh được điều gì và chưa chứng minh được điều gì?

## 11. Bản đồ trang PDF để quay lại đúng chỗ

| Trang PDF | Nội dung | Bài trong lộ trình mới |
| --- | --- | --- |
| 1 | Tổng quan A–I | 01 và các lượt ôn |
| 2 | Khởi động, mô hình và lifecycle driver | 04, 08–09, 15, 27 |
| 3 | Phím lái, WebSocket, gateway, quyền lệnh | 02–03, 05–07, 26 |
| 4 | Controller, command interfaces, CMD | 08–09 |
| 5 | Firmware, encoder, PI, PWM, gửi phản hồi | 10–14 |
| 6 | Phản hồi bánh thành odometry | 14–16 |
| 7 | Cảm biến, xử lý gyro, EKF | 17–20 |
| 8 | LiDAR, SLAM, TF và vẽ map | 21–23 |
| 9 | Lưu/nạp map và các điểm truy vết | 24–25 |

Các bài 26–28 hệ thống hóa xử lý lỗi, vận hành và đánh giá mà PDF chỉ thể hiện một phần.

## 12. Những điểm phải phân biệt khi giải thích

- Một file, một lớp, một process và một ROS node là các khái niệm khác nhau. Driver `Motion2350System` là plugin phần cứng được framework nạp; không coi mỗi file C++ là một node chạy riêng.
- `code.py` trên Motion không chạy ROS. Pi và Motion trao đổi dòng CMD/JSON qua USB; đó không phải topic giữa hai node ROS.
- C# dùng WebSocket/rosbridge để tương tác ROS trên Pi. C# không điều khiển trực tiếp chân PWM và không cần tự tính EKF/SLAM.
- `MotionTelemetry` dùng node/framework để xuất cảm biến; nó không mở thêm một cổng USB và không tính odometry.
- `diff_cont` lấy phản hồi từ state interfaces; `/joint_states` là nhánh xuất song song. Không vẽ `/joint_states` như đường bắt buộc từ encoder đến controller tính odometry.
- Giá trị `v` trong lệnh thân xe có đơn vị m/s. Mảng `v` trong JSON Motion là bốn vận tốc bánh rad/s. `yaw` là góc; `yaw_rate` là tốc độ góc.
- Gia tốc được dùng tìm phương up ở bước xử lý IMU, dù cấu hình EKF không nhận gia tốc làm phép đo. `/imu/ekf` cung cấp tốc độ yaw, không cung cấp hướng la bàn tuyệt đối.
- Khi bật EKF, EKF phát `odom → base_link`; SLAM phát `map → odom`; robot_state_publisher cung cấp các nhánh mô hình. SLAM không nhận hiệu chỉnh bằng cách reset encoder.
- `/map` và `/dashboard/pose` là hai dữ liệu khác nhau. Hình xe trên UI cần pose và phép đổi tọa độ, không chỉ ảnh bản đồ.
- HC-SR04 hiện đọc/hiển thị; chưa có tránh vật cản tự động. Dự án hiện điều khiển tay, chưa có điều hướng tự đến đích hoặc quay kín đến góc đặt.

## 13. Phạm vi source được phân vào các bài

| Nhóm file | Nơi đọc |
| --- | --- |
| `firmware/motion2350/code.py`, `motor_guard.py` | 09–14, 17, 26 |
| `src/motion2350_system.cpp`, `motion_telemetry.cpp` và header tương ứng | 08–09, 14, 17, 26 |
| `src/imu_yaw_input*.cpp`, `include/hiorobot/imu_yaw_input.hpp`, `yaw_projection.hpp` | 18–20 |
| `scripts/dashboard_server.py`, `drive_lease.py`, `srv/DashboardCommand.srv` | 02–03, 06–07, 23–26 |
| `launch/launch_real.launch.py`, `launch_robot.launch.py`, `rsp.launch.py` | 04, 09, 15, 20–22, 25 |
| `description/robot.urdf.xacro`, `robot_core.xacro`, `motion_control.xacro`, `lidar.xacro`, `real_sensors.xacro` | 04, 08, 15, 17, 21 |
| `config/real_controllers.yaml`, `ekf.yaml`, `mapper_params_*.yaml` | 08, 16, 20, 22, 25 |
| `dashboard/HiorobotDashboard/MainWindow.xaml(.cs)`, `RosbridgeClient.cs` | 05–07, 23–26 |
| `MapGeometry.cs`, `MapView.cs`, `App.xaml(.cs)`, `.csproj`, `AssemblyInfo.cs` | 23, 27; phần khởi tạo/tài nguyên chỉ tra khi cần |
| `scripts/robot_session.py`, `run_robot.sh`, `deploy_robot.sh`, `package_project.py`, `check_stop_firmware.py` | 04, 26–28 |
| `CMakeLists.txt`, `package.xml`, `motion2350_plugin.xml`, `README.md`, `LICENSE.md` | 04, 09, 27–28 |
| Test Python, test C# và `tests/hardware/test_pi_usb.py` | 28; phân biệt rõ các bài nói chuyện với motor thật |

`worlds/`, `maps/room_demo.*`, `my_controllers.yaml`, `ros2_control.xacro`, `gz_bridge.yaml`, các launch mô phỏng và cấu hình RViz được giữ để đối chiếu. Chúng không nằm trong tuyến học vận hành xe thật ở trên. Dữ liệu map thật lưu trên Pi là đối tượng cần bảo quản/đánh giá riêng.

## 14. Lưu ý khi đối chiếu source hiện tại

Trong lần đọc ngày 15/11/2026, kiểm tra cú pháp bằng `ast.parse` phát hiện `firmware/motion2350/motor_guard.py` có lỗi thụt dòng trong `MotorGuard.receive()`, báo tại dòng 45: `unindent does not match any outer indentation level`. Nhánh gặp byte xuống dòng cũng đang khác đoạn có `if self.line` trong phiên bản đã giải thích trước đó. Vì thế chưa được coi bản firmware trong workspace này là bản chạy được. Cần xử lý riêng trước lần triển khai firmware tiếp theo; ghi chú này không khẳng định bản đang nằm trên Motion cũng có cùng lỗi.

Khi soạn bài 09–16 ngày 17/11/2026, lỗi đó vẫn còn trong workspace. Bài 10 chỉ rõ bản `receive()` tham chiếu từ commit `92cd609` trên Git; các ví dụ kiểm thuật toán guard/writer của đợt này dùng bản đã commit đó và dữ liệu giả trong bộ nhớ. Không ngầm sửa file firmware đang học hoặc xem ví dụ giả là kiểm chứng phần cứng.

Không thay nội dung các file chương trình trong tác vụ lập lộ trình này. Các giải thích sẽ đối chiếu cấu trúc, thân hàm và hợp đồng dữ liệu; ghi chú người học trong mã cần được kiểm tra lại nếu khác với hành vi thực tế.
