# Bài 20 — EKF: kết hợp vận tốc bánh và gyro để ước lượng chuyển động

[← Bài 19](22_bai_19_chieu_gyro_va_phuong_sai.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 21 →](24_bai_21_lidar_va_laserscan.md)

**Câu hỏi:** Đã có `/odom` từ bánh rồi, EKF bổ sung gì? File YAML chọn dữ liệu nào? Vì sao một nguồn biết tốc độ quay mà xe vẫn có thể trôi vị trí?

Có thể đọc **mục 1–6 để hiểu hệ thống thật đang nối gì**, **mục 7–10 để hiểu bộ lọc bằng một ví dụ số**, rồi đọc mục 11–13 để phân biệt các frame và giới hạn. Không cần học thuộc phép nhân ma trận để kể được luồng xe này.

## 1. Các file của dự án và phần thuật toán thư viện

| File | Vai trò |
| --- | --- |
| [ekf.yaml](../config/ekf.yaml) | Chọn input, biến cần fuse, frame, tần số, chế độ phẳng |
| [launch_robot.launch.py](../launch/launch_robot.launch.py) | Khởi động `imu_yaw_input` và `ekf_node` khi bật `use_ekf`; phân quyền phát TF |
| [launch_real.launch.py](../launch/launch_real.launch.py) | Launch xe thật mặc định bật `use_ekf=true` |
| [imu_yaw_input.cpp](../src/imu_yaw_input.cpp) | Cung cấp yaw rate và covariance đã học ở bài 18–19 |
| [real_controllers.yaml](../config/real_controllers.yaml) | Nguồn cấu hình odometry bánh, đã học ở bài 16 |

**EKF** là Extended Kalman Filter, một thuật toán ước lượng trạng thái từ mô hình chuyển động và các phép đo có sai số. **Fuse dữ liệu** nghĩa là kết hợp thông tin theo mô hình và độ bất định, không phải nối hai JSON rồi lấy trung bình mọi trường.

Thuật toán EKF ở đây nằm trong package có sẵn `robot_localization`. Phần dự án là xử lý đầu vào, cấu hình, nối topic và bảo đảm mỗi biến/frame mang nghĩa đúng.

## 2. Hai nguồn vào khác nhau ở đâu?

```mermaid
flowchart TD
    A["Encoder bốn bánh"] --> B["diff_cont: /odom"]
    C["MPU6050"] --> D["MotionTelemetry: /imu/data_raw"]
    D --> E["imu_yaw_input: /imu/ekf"]
    B -->|vx, vy, vyaw| F["robot_localization: EKF"]
    E -->|vyaw và covariance| F
    F --> G["/odometry/filtered"]
    F --> H["TF odom đến base_link"]
    H --> I["Bài 22: SLAM dùng chuyển động cục bộ"]
```

Nhắc bài 16: odometry bánh suy chuyển động thân xe từ góc quay bánh và hình học. Bánh trượt thì số quay bánh có thể không còn phản ánh đúng chuyển động thân.

Gyro đo tốc độ quay của cảm biến gắn trên thân, nên bổ sung một cách quan sát quay khác với bánh. Nó cũng có bias/nhiễu, đã xử lý một phần ở bài 18–19. EKF dùng hai nguồn để ước lượng, không tuyên bố nguồn nào luôn đúng.

## 3. 15 cờ trong YAML tương ứng 15 biến

Một **trạng thái** là bộ đại lượng bộ lọc đang ước lượng. Thứ tự cấu hình của `robot_localization` là:

```text
x, y, z,
roll, pitch, yaw,
vx, vy, vz,
vroll, vpitch, vyaw,
ax, ay, az
```

`v...` là vận tốc tuyến tính hoặc góc tương ứng; `a...` là gia tốc. Dù xe được cấu hình chạy phẳng, file vẫn dùng đủ 15 vị trí để chọn biến. `true` nghĩa là lấy biến tương ứng từ nguồn đó; `false` nghĩa là không chọn nó từ nguồn đó. Xem [quy ước cấu hình sensor của robot_localization](https://github.com/cra-ros-pkg/robot_localization/blob/ros2/doc/configuring_robot_localization.rst#sensor-configuration).

Đọc chính các cờ hiện có trong dự án:

```yaml
odom0: /odom
odom0_config: [false, false, false,
               false, false, false,
               true, true, false,
               false, false, true,
               false, false, false]

imu0: /imu/ekf
imu0_config: [false, false, false,
              false, false, false,
              false, false, false,
              false, false, true,
              false, false, false]
```

| Nhóm biến | Từ `/odom` | Từ `/imu/ekf` |
| --- | --- | --- |
| Vị trí x/y/z | Không chọn | Không chọn |
| Góc roll/pitch/yaw | Không chọn | Không chọn |
| Vận tốc vx/vy/vz | Chọn vx, vy | Không chọn |
| Vận tốc góc | Chọn vyaw | Chọn vyaw |
| Gia tốc ax/ay/az | Không chọn | Không chọn |

Chữ `yaw` và `vyaw` là hai vị trí khác nhau. Source hiện tại fuse **tốc độ thay đổi yaw**, không fuse góc yaw tuyệt đối từ IMU.

Khi ghi chú bên cạnh và mảng cờ khiến bạn phân vân, đối chiếu mảng theo đúng thứ tự biến. Chính giá trị parameter mới quyết định hành vi thư viện.

## 4. Vì sao lấy `vy` từ xe vi sai, thường bằng 0?

Theo mô hình vi sai của controller, xe không có cơ cấu chủ động chạy ngang. Twist bánh xuất `vy≈0` trong trục thân xe. Đưa số này vào EKF là dùng ràng buộc mô hình: **chuyển động ngang thân xe được kỳ vọng nhỏ**.

Điều này không nói `y` trong frame `odom` luôn bằng 0. Ví dụ xe quay trái 90° rồi tiến: vận tốc vẫn chủ yếu theo X của thân, nhưng tọa độ Y trong `odom` tăng. Nhắc phép đổi trục ở bài 15.

Với xe bốn bánh quay kiểu skid-steer, vẫn có trượt ngang khi rẽ. Vì vậy ràng buộc `vy=0` là gần đúng của mô hình, cần covariance phù hợp; nó không phải phép đo độc lập từ cảm biến chuyển động ngang.

## 5. Vì sao không chọn cả pose bánh và vận tốc bánh?

`/odom` chứa pose lẫn twist, nhưng cả hai đều được suy từ cùng encoder. Nếu đưa nhiều đại lượng phát sinh từ cùng một nguồn vào như thể chúng cung cấp thông tin độc lập, bộ lọc có thể trở nên quá tự tin vào nguồn đó.

Cấu hình dự án chọn các vận tốc từ `/odom`, không chọn pose encoder. Trạng thái vị trí vẫn có thể hình thành qua dự đoán/tích lũy chuyển động; không cần có phép đo trực tiếp `x,y` ở mỗi bước mới xuất được pose ước lượng.

Gia tốc IMU không vào EKF này, nhưng không phải nó vô dụng trong toàn hệ thống: bài 18 đã dùng gia tốc để học phương thẳng đứng. Đọc tên topic hoặc thấy trường có số không đủ; cần xem **khối nào sử dụng trường nào**.

## 6. Các parameter còn lại: hiểu ý nghĩa cần dùng

| Parameter thực tế | Ý nghĩa trong tuyến này |
| --- | --- |
| `frequency: 30.0` | Nhịp mục tiêu xuất ước lượng của bộ lọc sau khi có đầu vào |
| `sensor_timeout: 0.2` | Khi thiếu cập nhật đủ lâu, bộ lọc có thể dự đoán tiếp mà không hiệu chỉnh bằng mẫu mới |
| `two_d_mode: true` | Ràng buộc bài toán vào mặt phẳng; bỏ các chuyển động ngoài mặt phẳng theo cơ chế thư viện |
| `use_control: false` | Không đưa lệnh điều khiển vào mô hình dự đoán qua tính năng control của EKF |
| `odom0_queue_size`, `imu0_queue_size: 10` | Độ sâu hàng đợi message, không phải tần số 10 Hz |
| `odom0_differential`, `imu0_differential: false` | Không dùng chế độ lấy sai phân pose của nguồn đo; các input đang chọn vốn là vận tốc |
| `imu0_remove_gravitational_acceleration: false` | Không yêu cầu bước loại trọng lực trong input này; các cờ gia tốc đều tắt |
| `publish_tf: true`, `world_frame: odom` | Bộ lọc đảm nhiệm TF cục bộ `odom → base_link` |

`differential` của bộ lọc không phải công tắc bật/tắt mô hình xe vi sai trong controller. `use_control=false` cũng không tắt PI của Motion hay chặn gateway gửi lệnh motor.

Timeout của EKF **không phải lệnh dừng xe**. MotorGuard/gateway có cơ chế riêng. Bộ lọc còn phát output không chứng minh mọi sensor còn khỏe: nó có thể đang dự đoán. Cơ chế predict khi timeout được mô tả trong [tài liệu parameter của robot_localization](https://github.com/cra-ros-pkg/robot_localization/blob/ros2/doc/state_estimation_nodes.rst).

## 7. Hai việc lặp lại: dự đoán và hiệu chỉnh

**Dự đoán**: từ trạng thái trước và thời gian đã qua, mô hình dự kiến trạng thái mới.

Ví dụ đơn giản cho xe phẳng đang có vận tốc dọc thân `v`, chưa xét vận tốc ngang:

```text
x_mới ≈ x_cũ + v×cos(ψ)×Δt
y_mới ≈ y_cũ + v×sin(ψ)×Δt
ψ_mới ≈ ψ_cũ + ω×Δt
```

Đây là công thức minh họa quan hệ vận tốc–pose trong mặt phẳng, không phải chép nguyên toàn bộ mô hình 15 trạng thái của thư viện. Nó giải thích vì sao có vận tốc đo được thì vẫn có thể cập nhật vị trí, và vì sao sai yaw ảnh hưởng hướng tích lũy x/y.

**Hiệu chỉnh**: khi nhận phép đo, so nó với giá trị mô hình dự đoán cho cùng đại lượng. Mức sửa phụ thuộc độ bất định của dự đoán và phép đo.

Bộ lọc phải mang theo cả **giá trị ước lượng** lẫn **mức không chắc của giá trị đó**. Đó là lý do covariance ở bài 19 có tác dụng, không chỉ là trường để điền cho đủ message.

## 8. Ví dụ một chiều để hiểu mức tin

Đây là **ví dụ học nguyên lý**, không phải kết quả chạy node thật hay bộ tham số trong YAML. Ta chỉ xét một biến tốc độ quay:

```text
dự đoán ω⁻ = 0.50 rad/s, phương sai P⁻ = 0.04
phép đo  z = 0.40 rad/s, phương sai R  = 0.01
```

Trong trường hợp một chiều đơn giản, **Kalman gain** là hệ số xác định mức hiệu chỉnh:

```text
K = P⁻ / (P⁻ + R) = 0.04 / 0.05 = 0.8
sai lệch phép đo = z − ω⁻ = −0.10 rad/s
ω⁺ = ω⁻ + K×(z−ω⁻) = 0.50 + 0.8×(−0.10) = 0.42 rad/s
P⁺ = (1−K)×P⁻ = 0.008
```

Dấu `−`/`+` phía trên ở đây chỉ trước/sau hiệu chỉnh, không nói vận tốc âm/dương. `P` và `R` có đơn vị `(rad/s)²` trong ví dụ này.

Phép đo có phương sai nhỏ hơn dự đoán nên kết quả nghiêng về phép đo. Nếu `R` rất lớn, `K` nhỏ, cùng độ lệch `−0.10` sẽ làm trạng thái đổi ít hơn.

EKF thật có nhiều biến liên hệ, nhiều phép cập nhật theo thời gian và các phép đổi frame; không được lấy công thức một chiều này để khẳng định output thật luôn bằng trung bình có trọng số của hai số mới nhất.

## 9. P, Q, R khác nhau ra sao?

| Ký hiệu | Ý nghĩa | Câu hỏi nó trả lời |
| --- | --- | --- |
| `P` | Covariance của trạng thái đang ước lượng | Bộ lọc đang không chắc về trạng thái tới mức nào? |
| `Q` | Nhiễu/bất định mô hình trong bước dự đoán | Chuyển động thực có thể lệch khỏi mô hình bao nhiêu? |
| `R` | Covariance phép đo | Phép đo cụ thể đáng tin tới mức nào? |

Bài 19 cung cấp một phần `R` qua covariance yaw rate. Nó không trực tiếp đặt toàn bộ `P` hay `Q`. Dự đoán theo mô hình không hoàn hảo làm bất định tiến triển; phép đo thích hợp giúp hiệu chỉnh và thường giảm bất định ở các hướng được quan sát.

Trong launch, covariance twist của odometry được đặt với đường chéo `[0.0025, 0.0025, 1.0, 1.0, 1.0, 0.04]`, theo thứ tự vx/vy/vz/vroll/vpitch/vyaw. Đây là giá trị khởi đầu trong cấu hình, không phải kết quả đánh giá độ chính xác thực nghiệm của xe.

## 10. Vì sao có chữ “Extended”?

Quan hệ chuyển động có `sin(ψ)`, `cos(ψ)`, nên không chỉ là cộng/nhân tuyến tính theo mọi biến. EKF dùng xấp xỉ tuyến tính **quanh trạng thái hiện tại** để lan truyền covariance và tính mức hiệu chỉnh.

Nếu gặp công thức thư viện, chỉ cần đọc vai trò:

```text
Prediction:
  x⁻ = f(x, Δt)
  P⁻ ≈ F P Fᵀ + Q

Correction:
  innovation = z − h(x⁻)
  K = P⁻ Hᵀ (H P⁻ Hᵀ + R)⁻¹
  x⁺ = x⁻ + K innovation
```

`x` là vector trạng thái, không chỉ tọa độ x. `f` là mô hình chuyển động; `h` mô tả một sensor dự kiến nhìn thấy gì từ trạng thái. `F,H` là các ma trận mô tả độ nhạy của hai hàm quanh điểm đang xét; `ᵀ` là chuyển vị, `⁻¹` là nghịch đảo ma trận.

Chưa cần tự tính các ma trận 15×15 để hiểu tích hợp dự án. Điều phải kể được là **dự đoán từ mô hình, so với phép đo, rồi sửa theo độ bất định**.

## 11. Ai phát `/odom`, ai phát TF?

Với launch xe thật mặc định bật EKF:

```text
diff_cont ──→ /odom                     vẫn có message odometry bánh
                  └──→ EKF ←── /imu/ekf
                         ├──→ /odometry/filtered
                         └──→ TF: odom → base_link
```

Trong `launch_robot.launch.py`, giá trị `enable_odom_tf` cho controller được chọn theo `use_ekf`:

```python
IfElseSubstitution(LaunchConfiguration('use_ekf'), 'false', 'true')
```

Bật EKF → controller không phát cạnh TF đó; EKF đảm nhiệm. Tắt EKF → controller phát TF odometry bánh. Message `/odom` vẫn cần khi bật EKF vì chính nó là input của bộ lọc.

Nhắc bài 15: TF là quan hệ giữa các frame, khác với một topic mang message `Odometry`. Tắt **TF từ controller** không đồng nghĩa ngừng tính và xuất `/odom`.

## 12. EKF chưa làm thay công việc của SLAM

`world_frame=odom` đặt ước lượng này trong hệ cục bộ. Tên `map_frame=map` có trong YAML không tự biến EKF thành thuật toán dựng bản đồ hoặc làm nó phát cạnh `map → odom` trong cấu hình này.

Gyro chỉ quan sát quay, không có hướng tuyệt đối; vận tốc tiến vẫn phụ thuộc bánh. Sai số vẫn tích lũy. Hai nguồn có thể cùng sai trong một tình huống, hoặc covariance chưa phản ánh đúng thực tế.

Ví dụ xe quay tại chỗ nhưng bánh trượt: gyro có thể giúp ước lượng tốc độ quay hơn việc chỉ tin bánh. Xe tiến thẳng mà mọi bánh quay trượt nhiều: gyro gần 0 không đủ cho biết quãng đường tiến thực là bao nhiêu.

LiDAR và SLAM ở bài 21–22 sẽ bổ sung quan sát môi trường để liên hệ chuyển động với bản đồ.

## 13. Tự kiểm tra

1. IMU đang cung cấp `yaw` hay `vyaw` cho EKF?
2. `vy=0` theo thân xe có bắt buộc `y_odom=0` không?
3. Vì sao `/odom` vẫn tồn tại khi controller tắt `enable_odom_tf`?
4. `sensor_timeout=0.2` có phải timeout dừng motor không?
5. Vì sao EKF có gyro vẫn chưa loại hết trôi vị trí?

<details>
<summary>Đối chiếu</summary>

1. `vyaw`, tức tốc độ quay yaw; không có góc hướng tuyệt đối từ IMU trong input đang chọn.
2. Không; khi thân quay, hướng tiến theo thân có thành phần theo Y của odom.
3. Message là input vận tốc cho EKF; cạnh TF được giao cho EKF để có một nguồn đảm nhiệm.
4. Không; đó là cơ chế dữ liệu của bộ lọc, cơ chế dừng motor nằm ở các khối điều khiển khác.
5. Gyro có sai số và không đo quãng đường; vận tốc bánh còn chịu ảnh hưởng trượt, hình học và mô hình.

</details>

[Tiếp bài 21 — LiDAR và ý nghĩa một message `/scan`](24_bai_21_lidar_va_laserscan.md)
