# Bài 12 — Encoder: từ số đếm đến góc bánh và vận tốc

[← Bài 11](14_bai_11_pwm_va_chieu_motor.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 13 →](16_bai_13_pi_va_bu_truoc.md)

**Câu hỏi:** Nếu chương trình chỉ nhận số đếm tăng/giảm, làm sao biết bánh quay được bao nhiêu radian và đang quay bao nhiêu RPM?

Mở phần `encoders`, các hằng số và vòng `for i in range(4)` trong [code.py](../firmware/motion2350/code.py). Chưa cần học PI trong bài này.

## 1. Hai chiều đã bắt đầu khép vòng

```text
Mức PWM → mạch công suất → motor/bánh quay
                                 │
                                 ▼
                              encoder
                                 │
                                 ▼
                   count → góc và vận tốc đo
```

PWM là đầu tác động. Encoder là phản hồi chuyển động quay. Không có encoder, chương trình có thể biết đã ra lệnh gì nhưng không trực tiếp biết bánh đã thực hiện được bao nhiêu.

Encoder không đo tọa độ xe trong phòng; nó đo chuyển động quay ở cơ cấu trục gắn với nó. Liên hệ từ quay trục đến vòng bánh phải đúng với encoder/hộp số và hệ số quy đổi đang sử dụng.

## 2. Cặp A/B giúp suy ra hướng quay

Encoder tăng dần kiểu quadrature tạo hai tín hiệu A/B lệch pha. Theo thứ tự thay đổi của chúng, phần đọc suy ra số đếm và chiều tăng/giảm. Không cần tự viết thuật toán bắt cạnh trong vòng Python vì thư viện `rotaryio` thực hiện phần đó.

Trong source, mỗi bánh được tạo như:

```python
rotaryio.IncrementalEncoder(ENC_LF_A, ENC_LF_B, divisor=1)
```

`position` của đối tượng là số đếm hiện tại. Nó chưa tự là radian, mét hoặc số vòng. `divisor` và phần cứng ảnh hưởng số đếm/vòng; không tự thay `divisor` mà giữ nguyên hệ số hiệu chuẩn. Xem [IncrementalEncoder của CircuitPython](https://docs.circuitpython.org/en/latest/shared-bindings/rotaryio/index.html#rotaryio.IncrementalEncoder).

Đây là A/B **đầu vào encoder**, khác cặp A/B đầu ra motor ở bài 11.

## 3. `COUNTS_PER_REV` đang biểu diễn điều gì?

```python
COUNTS_PER_REV = 2482.47
RAD_PER_COUNT = (2.0 * math.pi) / COUNTS_PER_REV
```

Một vòng bằng `2π rad`, xấp xỉ 6,283 rad. Nếu hệ thống có `N` count/vòng bánh, mỗi count tương ứng `2π/N rad`.

`2482.47` là hệ số hiệu dụng đang kế thừa từ phần hiệu chuẩn của nhóm. Count tại một thời điểm là số nguyên, nhưng hệ số ước lượng trung bình qua phép đo có thể là số thập phân. Chưa được gọi đây là kết quả mình vừa đo lại độc lập trong bài học.

Hệ số này phải phù hợp encoder, hộp số và cách đếm cạnh. Chỉ biết tỉ số truyền hộp số không đủ suy ra N nếu chưa biết encoder và chế độ đếm.

## 4. Chuẩn hóa dấu số đếm

```python
curr_count = encoders[i].position * DIR_ENCODER[i]
```

`encoders[i].position` lấy số đếm của bánh i. `DIR_ENCODER=[-1,1,-1,1]` hiện đổi dấu hai bánh trái để quy ước bốn bánh quay theo chiều xe tiến đều cho số dương.

Ví dụ một bánh trái tiến làm số thư viện giảm từ −100 xuống −140. Nhân −1 cho `curr_count` tương ứng +100 rồi +140, nên chênh lệch là +40.

Nhắc bài 11: dấu motor điều chỉnh tác động; dấu encoder điều chỉnh phản hồi. Chuẩn hóa sai có thể khiến bộ điều khiển hiểu bánh đang quay ngược với thực tế.

## 5. Count hiện tại khác chênh lệch count

```python
delta_count = curr_count - prev_count[i]
prev_count[i] = curr_count
```

`prev_count[i]` lưu giá trị ở lần cập nhật trước. Sau khi lấy chênh lệch, thay nó bằng giá trị mới để chuẩn bị lần tiếp theo.

| Lượt | `curr_count` | `prev_count` trước phép tính | `delta_count` |
| --- | ---: | ---: | ---: |
| 1 | 140 | 100 | +40 |
| 2 | 175 | 140 | +35 |
| 3 | 165 | 175 | −10 |

`curr_count` cho biết góc tích lũy theo mốc bộ đếm; `delta_count` cho biết chuyển động trong một khoảng thời gian. Lấy toàn bộ `curr_count/dt` sẽ không cho vận tốc của khoảng vừa qua.

Trước vòng lặp, source chụp các vị trí encoder vào `prev_count`. Nó không mặc định count đầu tiên luôn bằng zero để lấy chênh lệch.

## 6. `dt` là khoảng thời gian thực tế

```python
dt = now - prev_control_time
if dt >= CONTROL_PERIOD:
    prev_control_time = now
```

`CONTROL_PERIOD=0.033` đặt ngưỡng khoảng 33 ms. `dt` vẫn được tính từ hai lần chụp thời gian, không gán cố định bằng 0,033.

Nếu vòng cập nhật mất 0,040 s vì còn công việc khác, công thức dùng 0,040. Cùng số count mà mất nhiều thời gian hơn thì vận tốc phải nhỏ hơn.

Chi tiết cần đọc đúng: `now` trong source được lấy ở đầu lượt `while True`, còn encoder đọc sau đó. Vì vậy `dt` là thời gian theo lịch vòng điều khiển, không phải timestamp phần cứng độc lập cho đúng từng cạnh encoder. Khi phân tích chính xác thời gian, phải nhớ các tác vụ xen giữa.

## 7. Tính góc tích lũy `p`

```python
pos_rad[i] = curr_count * RAD_PER_COUNT
```

Hay:

```text
p = count × 2π/N
```

Nếu count đã chuẩn hóa là 1000:

```text
p ≈ 1000 × 2π/2482.47 ≈ 2.5310 rad
```

Đó là góc quay của bánh theo mốc đếm, không phải yaw thân xe. Góc tích lũy có thể vượt `2π`; quay ba vòng vẫn cần ghi được ba vòng, không cuộn lại về góc ban đầu.

Driver trên Pi sau này trừ thêm `origin_` để tạo mốc góc của phiên ROS. Hai bước quy đổi và trừ mốc là hai việc khác nhau.

## 8. Tính vận tốc RPM rồi rad/s

```python
rpm_actual = (delta_count / COUNTS_PER_REV) * (60.0 / dt)
vel_rads[i] = rpm_actual * (2.0 * math.pi) / 60.0
```

Đọc từng phép:

1. `delta_count / N`: số vòng trong khoảng dt.
2. Chia dt: số vòng/giây.
3. Nhân 60: vòng/phút, tức RPM.
4. Nhân `2π/60`: từ RPM sang rad/s.

Viết trực tiếp dạng tương đương:

```text
ω = delta_count × 2π/(N × dt)
```

Đổi qua RPM vì PI đang dùng RPM làm đơn vị sai lệch; JSON gửi về ROS dùng rad/s.

## 9. Một ví dụ nối lại lệnh tiến ở bài 08

Giả sử đo được +40 count trong 0,033 s:

```text
Δθ = 40 × 2π/2482.47 ≈ 0.101241 rad
RPM ≈ 29.2963
ω ≈ 3.0679 rad/s
```

Lệnh tính ở bài 08 là khoảng 3,077 rad/s. Số đo giả định này gần mục tiêu nhưng không bằng chính xác. PI sẽ dựa vào sai lệch, không giả định lệnh gửi xuống đã được thực hiện hoàn hảo.

Nếu vẫn 40 count nhưng mất 0,040 s:

```text
RPM ≈ 24.1695
ω ≈ 2.5310 rad/s
```

Đó là lý do không thay dt thực bằng một hằng số chỉ vì cấu hình ghi “30 Hz”. Ví dụ là số giả định để theo phép tính, không phải log thử xe.

## 10. Dữ liệu nào phục vụ việc gì?

```text
Encoder count đã chuẩn hóa
       ├─ toàn bộ count × rad/count → pos_rad → JSON p → odometry
       └─ chênh lệch / dt → rpm_actual → PI điều khiển tốc độ
                                      └─ đổi rad/s → JSON v
```

Trượt bánh vẫn làm encoder đếm khi trục quay. Xe bị nhấc lên cũng có thể làm bánh quay mà thân xe không tịnh tiến trên sàn. Số đo trục là cơ sở tính odometry, không phải quan sát trực tiếp vị trí thân xe.

## 11. Tự kiểm tra

1. `position` của `IncrementalEncoder` có đơn vị rad ngay từ thư viện không?
2. Tại sao tính góc bằng count tích lũy nhưng vận tốc bằng delta count?
3. Một vòng được đếm qua nhiều lần cập nhật có cần reset count mỗi lượt không?
4. Bánh quay trên không, encoder có thể thay đổi không? Điều đó chứng minh xe đã đi trên sàn chưa?

<details>
<summary>Đối chiếu</summary>

1. Không; đó là số đếm, phải dùng hệ số quy đổi phù hợp.
2. Góc cần tổng chuyển động theo mốc; vận tốc cần chuyển động trong một khoảng thời gian.
3. Không; lưu lần trước rồi lấy hiệu, đồng thời giữ được góc tích lũy.
4. Có thể thay đổi; chưa chứng minh thân xe dịch chuyển trên sàn.

</details>

[Tiếp bài 13: PI dùng vận tốc đo để điều chỉnh PWM →](16_bai_13_pi_va_bu_truoc.md)
