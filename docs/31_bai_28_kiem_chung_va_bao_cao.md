# Bài 28 — Kiểm chứng xe, ôn toàn tuyến và trình bày báo cáo

[← Bài 27](30_bai_27_build_trien_khai_va_phien_chay.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Quay lại bài 01](04_bai_01_buc_tranh_xe_that.md)

**Câu hỏi:** Đọc nhiều code rồi, làm sao biết mình đã hiểu những phần cần trình bày? Test pass cho phép kết luận gì? Muốn nói xe định vị chính xác thì cần đo ra sao?

Đây là bài khép lộ trình, không yêu cầu thuộc từng dòng. Mục tiêu là tự nối được **đầu vào → xử lý → đầu ra → giới hạn → bằng chứng**. Có thể đọc **mục 1–5 để hiểu kiểm chứng**, **mục 6–9 để chuẩn bị số liệu**, rồi dùng **mục 10–13 để ôn báo cáo**.

## 1. Tài liệu và code dùng trong bài

| Nguồn | Dùng để làm gì? |
| --- | --- |
| [01 — So sánh mã nguồn](01_so_sanh_ma_nguon.md) | Phân biệt kế thừa, hiệu chỉnh/tích hợp và thư viện nền |
| [02 — Giải thích hệ thống, mục 15–16](02_giai_thich_he_thong.md) | Gắn vào báo cáo và tra các nhóm bằng chứng |
| [tests/](../tests) | Đọc test phần mềm và giới hạn của môi trường giả |
| [test_pi_usb.py](../tests/hardware/test_pi_usb.py) | Hiểu bài thử có gửi lệnh quay bánh thật |
| [check_stop_firmware.py](../scripts/check_stop_firmware.py) | Phân biệt kiểm metadata/zero với thử motor |
| [robot_session.py](../scripts/robot_session.py) | Lấy log phiên và nhận diện process đang chạy |

Các số liệu cũ trong tài liệu 01/02 ghi lại những lượt thử được mô tả ở thời điểm đó. Chúng không tự trở thành kết quả mới của mọi bản source sau này. Những ví dụ số trong bài này là **minh họa cách tính**, không phải phép đo mới trên xe.

## 2. Bốn mức bằng chứng khác nhau

| Mức | Ví dụ | Kết luận phù hợp |
| --- | --- | --- |
| Kiểm cấu trúc/cú pháp/build | Parse Python, build C++, sinh service | Mã qua được bước kiểm tương ứng |
| Test logic với dữ liệu giả | Token hết hạn, JSON chia nhiều chunk, grid 2×2 | Logic xử lý đúng các trường hợp đã đưa vào test |
| Tích hợp phần mềm/mô phỏng | Node ROS thật + USB giả, hoặc Gazebo | Các thành phần nối được trong môi trường thử đó |
| Thử và đo phần cứng thật | Encoder/PWM thực, quãng đường có thước tham chiếu | Chức năng/sai số ở điều kiện và các lượt đã đo |

**Unit test** tập trung một phần logic; **integration test** kiểm nhiều thành phần phối hợp. **Mock/fake** thay một thiết bị/thành phần bằng đối tượng có hành vi do bài test dựng. **Mô phỏng Gazebo** mô hình hóa cả môi trường/chuyển động theo cơ chế riêng; nó không giống việc chỉ thay `serial.write()` bằng một hàm giả.

Một assert kiểu `target==0` chứng minh biến mục tiêu đã về 0 trong test, chưa đo chân PWM thật hoặc thân xe đã hết quán tính.

## 3. Các nhóm test của dự án kiểm phần nào?

| File/nhóm | Thành phần thật/giả quan trọng | Phạm vi cần nói đúng |
| --- | --- | --- |
| [test_stop_guards.py](../tests/test_stop_guards.py) | Lớp guard/lease với gói dữ liệu và thời gian giả | Kiểm lệnh sai, quá hạn, zero mở lại, token/owner |
| [test_firmware_loop.py](../tests/test_firmware_loop.py) | Thực thi firmware với time/USB/PWM/encoder/watchdog giả | Kiểm đường điều khiển khi mất lệnh, mất kết nối, gửi bị kẹt trong mô hình test |
| [test_robot_session.py](../tests/test_robot_session.py) | `RobotSession` thật, runner tạm chạy `sleep` | Kiểm tách SSH, không start trùng, log và stop đúng phiên |
| [test_dashboard_runtime.py](../tests/test_dashboard_runtime.py) | Gateway/ROS/SLAM thật, dữ liệu sensor và base dựng trong test | Kiểm service, phiên SLAM, lưu/nạp và lệnh trong môi trường cô lập |
| [test_full_bringup.py](../tests/test_full_bringup.py) | Driver/controller/EKF và luồng ROS, Motion giả qua pseudo-terminal | Kiểm đường tích hợp và một số lỗi mà không có motor thật |
| [test_lidar_respawn.py](../tests/test_lidar_respawn.py) | Launch LiDAR thật, executable LiDAR giả | Kiểm restart khi process thoát; không chứng minh LiDAR còn sống nhưng không scan sẽ hồi phục |
| [dashboard_protocol](../tests/dashboard_protocol) | Dùng trực tiếp lớp hình học/network C# | Không endpoint: hình học; có endpoint: bài tích hợp mạng riêng |
| [dashboard_ui](../tests/dashboard_ui) | Control WPF thật, status giả, không nối Pi | Kiểm hành vi UI và giữ giá trị thanh trượt qua fault/reconnect |

**Pseudo-terminal** là cặp cổng do hệ điều hành tạo cho phần mềm giao tiếp như terminal/serial. Nó hữu ích để thử driver C++, nhưng không tái tạo mọi tính chất điện và lỗi USB của Motion thật.

Các test ROS tích hợp yêu cầu môi trường/domain riêng như source hướng dẫn; có test phát các topic lệnh giả. Không trỏ bài tích hợp vào mạng/endpoint robot đang hoạt động để rồi gọi đó là “test không phần cứng”.

## 4. Đọc một test thay vì chỉ nhìn chữ PASS

Trong `test_robot_session.py`, runner được tạo trong thư mục tạm và chạy `sleep`, không mở `run_robot.sh` thật của xe. Test tạo phiên, ngắt process giả lập cửa SSH rồi kiểm phiên con còn sống; tiếp theo dừng đúng nhóm đó.

Có thể chạy riêng nhóm này trên môi trường Linux phù hợp:

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tests -p 'test_robot_session.py'
```

Khi đọc một test, hỏi bốn việc:

1. Nó gọi hàm/lớp nào của chương trình thật?
2. Nó thay thành phần nào bằng giả?
3. Nó kiểm điều kiện cụ thể nào bằng assert?
4. Phần nào của xe thật chưa đi qua bài thử?

Trong test C# hình học có grid 2×2 và phép ghép pose đã gặp ở bài 23. Pass giúp phát hiện đảo Y, sai origin/scale theo các ví dụ đó; không chứng minh SLAM đã đặt tường đúng trong phòng thật.

## 5. Cú pháp hiện tại phải qua trước khi kiểm hành vi

Trong workspace lúc soạn lộ trình, `motor_guard.py` đang có lỗi thụt dòng trong `receive()` tại dòng 45. Các test import file đó như `test_stop_guards`, `test_firmware_loop`, `test_full_bringup` sẽ không kiểm được hành vi bình thường trước khi giải quyết lỗi cú pháp.

Bài 10 đã chỉ bản tham chiếu commit `92cd609` cho hàm `receive()`. Nếu dùng một snapshot đã commit để kiểm ví dụ, phải ghi rõ snapshot đó; không chuyển kết quả test của bản tham chiếu thành lời khẳng định bản workspace đang lỗi đã pass.

Ví dụ cách kiểm cú pháp không ghi bytecode và không mở thiết bị:

```python
import ast
from pathlib import Path

for name in ('motor_guard.py', 'code.py'):
    path = Path('firmware/motion2350') / name
    ast.parse(path.read_text())
```

Chạy với nguồn hiện tại sẽ dừng ở lỗi đã nêu. Đây là kết quả kiểm có ích: biết đang bị chặn ở lớp nào trước khi bàn về PI/USB. Tác vụ soạn tài liệu không thay source chương trình hoặc xác nhận bản firmware trên bo có cùng lỗi.

## 6. Thử motor thật kiểm được gì?

`tests/hardware/test_pi_usb.py` gửi CMD không-zero để quay từng bánh và đọc `p/v`. Đây là bài thử khác hẳn các fake ở trên; source yêu cầu chạy trên Pi, bốn bánh kê chắc, không để driver/miniterm chiếm cùng cổng và có khả năng ngắt nguồn.

Các bước chính trong `run()`:

```text
Đọc đủ packet firmware
       ↓
Gửi zero, kiểm baseline gần đứng yên
       ↓
Đặt một phần tử target bánh bằng tốc độ thử
       ↓
Gửi đều, đọc phản hồi, kiểm lỗi bánh/chiều và mất dữ liệu
       ↓
Gửi stop, kiểm phản hồi bánh giảm về ngưỡng
       ↓
Tính trung bình tốc độ nửa sau và delta góc
```

**Đáp ứng tốc độ** là cách tốc độ đo thay đổi theo yêu cầu, không chỉ một giá trị trung bình cuối cùng. Khi có dữ liệu, có thể xem thời gian lên, dao động, sai lệch ổn định và thay đổi theo tải.

Encoder dùng hệ số count/vòng đã cấu hình. So sánh target với tốc độ encoder giúp đánh giá bám theo **chính thang đo đó**; chưa độc lập xác nhận count/vòng hoặc tốc độ vật lý tuyệt đối nếu chưa đo lại bằng tham chiếu khác.

`check_stop_firmware.py` chỉ gửi zero/đọc metadata; nó không tự thực hiện toàn bộ bài thử motor kể trên. Bài này giải thích công cụ, không tự chạy motor trong lúc soạn tài liệu.

## 7. Đo quãng đường và vị trí: đặt tham chiếu cho đúng

**Tham chiếu** là giá trị dùng đối chiếu với ước lượng, có cách xác định riêng. Nếu lấy x/y UI làm chuẩn rồi so chính x/y UI với nó thì chưa có phép đánh giá độc lập.

Với một lượt đi gần thẳng, ghi điểm đầu/cuối, quãng đường thật theo mốc/thước và độ dịch chuyển ước lượng theo cùng khoảng thời gian. Nếu xe đi cong, đừng so độ dài cả đường đi với khoảng cách thẳng nối hai đầu mà coi chúng cùng đại lượng.

Sai số vị trí tại một mốc:

```text
e_p = √((x_est−x_ref)² + (y_est−y_ref)²)
```

Ví dụ giả định `p_ref=(1,2) m`, `p_est=(1.03,1.96) m` thì `e_p=0.05 m`. Sai số là 5 cm, dù nhãn UI in được nhiều chữ số hơn.

Muốn so odom với map, phải giữ rõ frame/gốc và cách lấy mốc của từng tuyến. [Bài 15](18_bai_15_he_toa_do_va_tf.md) giải thích vì sao hai cặp x/y khác frame không được trừ tùy tiện.

## 8. Đo sai số góc và tổng hợp nhiều lượt

Góc có tính vòng: 179° và −179° gần nhau chứ không lệch gần một vòng. Dùng hiệu góc được chuẩn hóa:

```text
Δψ = ψ_est − ψ_ref
e_ψ = atan2(sin(Δψ), cos(Δψ))
```

Ví dụ giả định `ψ_ref=179°`, `ψ_est=−179°`: hiệu sau chuẩn hóa khoảng `+2°`, không phải sai lệch độ lớn 358°. Đổi sang radian trước khi dùng các hàm lượng giác trong code.

Một lượt tốt không đủ mô tả toàn hệ thống. Ghi N lượt và điều kiện từng lượt. Với sai số có dấu `e_i` của cùng một đại lượng:

| Chỉ số | Công thức | Nó cho biết gì? |
| --- | --- | --- |
| Trung bình sai số có dấu | `Σe_i/N` | Xu hướng lệch một phía; âm/dương có thể triệt tiêu |
| MAE | `Σabs(e_i)/N` | Độ lớn sai số trung bình |
| RMSE | `√(Σe_i²/N)` | Mức sai số có nhấn mạnh các lệch lớn |

Ví dụ giả định hai lỗi `+0.02` và `−0.02 m`: trung bình có dấu bằng 0 nhưng MAE/RMSE đều 0.02 m. Không dùng sự triệt tiêu đó để nói “không có sai số”. Nêu cả số lượt, phân tán và độ không chắc của tham chiếu.

## 9. Một kế hoạch đo gắn với từng chức năng

| Chức năng | Dữ liệu cần giữ | Kết luận phải giới hạn theo gì? |
| --- | --- | --- |
| Tốc độ bánh | Target, p/v theo thời gian, bánh nào, tải/nguồn | Thang encoder, tải, chiều và tốc độ thử |
| Đi thẳng/quay | Mốc đầu/cuối hoặc hướng chuẩn, odom/EKF/map cùng lúc | Frame, mặt sàn, trượt và cách lấy thời điểm |
| Mapping | Kích thước môi trường đo ngoài, đoạn tương ứng trên map, các lượt lỗi | Độ phân giải lưới khác độ đúng kích thước |
| Localization | Mốc đã biết trong map, pose gợi ý, pose ước lượng sau ổn định | Map chọn, vị trí/heading khởi tạo, môi trường thay đổi |
| Dừng/mất liên lạc | Loại lỗi, lúc tác động, lệnh/encoder/PWM hoặc quan sát đồng bộ | Ngưỡng phần mềm khác thời gian dừng cơ học |
| Độ ổn định | Thời gian chạy, số lần mất scan, log, điều kiện mạng/nguồn | Không bỏ các lượt cần khởi động lại |

Có thể dùng bảng ghi cho mỗi lượt: mã lượt, phiên bản source/bản triển khai, điều kiện, yêu cầu, tham chiếu, kết quả, sai số và ghi chú lỗi. Đặt tiêu chí đạt theo yêu cầu đề tài trước khi chọn kết quả, không tự điền một con số “đẹp” khi chưa đo.

Nếu cần chứng minh dừng do mất client, hãy kiểm đúng lỗi đó. Chỉ thử nhả phím chưa kiểm hết trường hợp đóng cưỡng bức C#, mất Wi-Fi, treo Pi, mất USB hoặc reset Motion. Xem [bài 26](29_bai_26_cac_tang_dung_va_timeout.md) để chọn tầng/bằng chứng cần quan sát.

## 10. Sơ đồ toàn dự án để tự kể lại

```text
KHỞI ĐỘNG
Source/build đúng trên Pi → RobotSession → run_robot.sh → launch_real
                                                    ↓
                                    base, IMU/EKF, LiDAR, gateway/SLAM, rosbridge

ĐIỀU KHIỂN
Phím/nút Windows → WebSocket/rosbridge → gateway kiểm quyền + lease
        → /cmd_vel → diff_cont → driver USB CMD
        → MotorGuard → PI có bù trước → PWM → motor

PHẢN HỒI CHUYỂN ĐỘNG
Encoder → count → góc/tốc độ bánh → JSON USB → driver state
        → diff_cont → /odom ─────────────────────────────┐
MPU6050 → JSON → /imu/data_raw → bias/up/chiếu gyro      │
        → /imu/ekf ─────────────────────────────────────┤
                                                       ↓
                                              EKF → odom → base_link

MÔI TRƯỜNG VÀ VỊ TRÍ TRÊN MAP
LiDAR → driver riêng → /scan ───┐
TF chuyển động + vị trí LiDAR ──┴→ SLAM → /map + map → odom
                                        ↓
                    gateway tra map → base_link → /dashboard/pose
                                        ↓
                    rosbridge → C# đổi mét/pixel → map và xe trên màn hình

LƯU VÀ DÙNG LẠI
C# gọi service → gateway → serialize graph/data + xuất PGM/YAML
        → lần sau nạp graph + pose gợi ý → phiên localization

DỪNG
Thả nút / quyền mất / dữ liệu cũ / lỗi USB / vòng lặp kẹt
        → các tầng phát hiện theo điều kiện riêng → zero/PWM/reset
        → phản ứng vật lý cần kiểm chứng
```

Không cần vẽ tất cả các nhánh phụ trong mọi lần trả lời. Chọn đường liên quan câu hỏi rồi nêu rõ nơi chạy, loại dữ liệu và đơn vị ở từng bước.

## 11. Đóng góp nào được trình bày là gì?

| Nhóm | Cách trình bày theo nguồn gốc dự án |
| --- | --- |
| Firmware và ý tưởng UI kế thừa | Ghi nhận nguồn nhóm; nêu phần ánh xạ phần cứng, giao thức và xử lý được hiệu chỉnh |
| Driver/gateway/tổ chức dữ liệu của dự án | Giải thích cách nối ros2_control–USB, điều kiện dữ liệu, lease, phiên SLAM, hiển thị/lưu/nạp |
| Thuật toán/thư viện nền | ROS 2, diff_drive_controller, robot_localization, SLAM Toolbox/Ceres, sllidar_ros2, rosbridge, CircuitPython |
| Thử nghiệm/đánh giá | Nêu những gì đã thật sự chạy/đo, điều kiện và giới hạn; phân biệt với ví dụ giả |

Đối chiếu chi tiết trong [tài liệu nguồn gốc](01_so_sanh_ma_nguon.md). Có thể nói “hệ thống tích hợp và cấu hình EKF/SLAM cho xe này”; không nói tự viết bộ lọc hay solver chỉ vì project có YAML của chúng. Ghi nhận hỗ trợ nhóm/công cụ theo yêu cầu của trường và phần công việc thực tế.

Một cấu trúc trình bày hợp lý là **mục tiêu → kiến trúc → luồng chính → các quyết định kỹ thuật → bằng chứng → hạn chế**. Những hạn chế hiện hữu gồm trượt/skid-steer, định vị tương đối/khớp scan, lỗi khởi động LiDAR, mạng và phạm vi kiểm chứng; chọn các điểm có liên hệ trực tiếp với dữ liệu bạn giữ.

## 12. Các câu hỏi ôn báo cáo

| Câu hỏi | Ý chính cần tự nói được |
| --- | --- |
| Vì sao cần Pi và Motion? | Pi xử lý ROS/mạng/ước lượng; Motion đọc encoder/cảm biến, vòng PI và PWM, có đường kiểm lệnh riêng |
| C# có gửi PWM không? | Gửi yêu cầu vận tốc thân xe; controller/driver/Motion chuyển tiếp tới mục tiêu bánh và PWM |
| Encoder có cho tọa độ trên map không? | Đo quay bánh; hình học/tích lũy tạo odometry tương đối; SLAM mới liên hệ môi trường/map |
| Vì sao thêm gyro? | Bổ sung quan sát tốc độ quay thân xe; cần xử lý bias/trục/độ bất định; không cho hướng tuyệt đối |
| Ai phát các cạnh TF chính? | SLAM: map–odom; EKF khi bật: odom–base_link; mô hình: các nhánh cảm biến cố định |
| Nạp map cần file gì? | Tuyến SLAM Toolbox hiện tại cần graph/data và pose gợi ý; ảnh PGM/YAML có vai trò khác |
| Nút xe trên UI có phải xe thật luôn đúng chỗ? | Đó là pose ước lượng mới được hiển thị; cần đo tham chiếu để kết luận độ chính xác |
| Siêu âm có tránh vật cản chưa? | Đang đo/hiển thị; chưa có thuật toán tự tránh vật cản trong luồng này |
| Mất mạng có chạy lại lệnh cũ khi nối lại không? | Lease/quyền/armed và yêu cầu thả lại ngăn đường chạy tự tiếp tục theo trạng thái cũ |
| Test pass có chứng minh mọi lỗi phần cứng đều dừng được không? | Chỉ chứng minh những điều kiện và thành phần đi qua bài thử; cần thử/đo phần cứng tương ứng |

## 13. Mốc tự đánh giá sau 28 bài

Bạn có thể tự chọn một tình huống như “giữ W”, “bánh trượt”, “mất Wi-Fi”, “bấm lưu” hoặc “đổi map”, rồi kể:

1. Khối nào nhận sự kiện đầu tiên, chạy trên máy nào?
2. Nó đọc/gửi dữ liệu gì, đơn vị và frame là gì?
3. Hàm/công thức/điều kiện quan trọng quyết định điều gì?
4. Khối tiếp theo dùng kết quả ra sao?
5. Nếu sai hoặc thiếu dữ liệu thì phản ứng nào có trong code, và bằng chứng nào xác nhận nó?

Tự trả lời được như vậy là đang hiểu cấu trúc và hành vi, dù vẫn cần mở source để tra một API hay cú pháp. Khi vướng, quay về đúng nhóm: [lệnh/gateway — bài 05–07](08_bai_05_tu_phim_den_van_toc.md), [motor/encoder/PI — bài 10–13](13_bai_10_motor_guard.md), [frame/ước lượng — bài 15–20](18_bai_15_he_toa_do_va_tf.md), [bản đồ/hiển thị/lưu nạp — bài 21–25](24_bai_21_lidar_va_laserscan.md).

## 14. Tự kiểm tra bằng tình huống

1. UI đang demo và xe biểu tượng chạy rất đẹp: điều đó kiểm được điều gì về xe thật?
2. Một bài fake cho `target=0`: còn thiếu bằng chứng gì để nói bánh đã đứng yên sau 0.3 s?
3. Ước lượng `(1.03,1.96) m`, tham chiếu `(1,2) m`: sai số vị trí bao nhiêu?
4. Sau thay source, build pass nhưng `/scan` không có: có thể kết luận phần cứng LiDAR đã hoạt động không?
5. Nếu thầy hỏi một dòng API bạn chưa thuộc, bạn có thể dùng hiểu biết nào để giải thích phần đó?

<details>
<summary>Đối chiếu</summary>

1. Demo chỉ kiểm một phần hiển thị/hành vi với dữ liệu giả; không xác nhận xe thật hay định vị thực.
2. Cần quan sát/đo chuỗi đầu ra và phản ứng vật lý theo thời gian, ở đúng tình huống lỗi và cấu hình phần cứng.
3. `√(0.03²+0.04²)=0.05 m`, tức 5 cm.
4. Không; build kiểm chương trình qua biên dịch, còn USB/driver/thiết bị và phép đo runtime phải được kiểm riêng.
5. Nêu vai trò hàm, đầu vào/đơn vị/frame, đầu ra, nơi chạy và cách nối khối trước/sau; tra source/API cho cú pháp chính xác.

</details>

**Lộ trình 28 bài đã có đủ nội dung.** Bạn có thể đọc theo thứ tự của mình, dùng câu tự kiểm tra và sơ đồ để nối các phần; không cần biến việc học thành ghi nhớ từng dòng của toàn repository.
