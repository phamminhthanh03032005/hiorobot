# Bài 13 — PI có bù trước: dùng tốc độ đo để điều chỉnh PWM

[← Bài 12](15_bai_12_encoder_goc_va_van_toc.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 14 →](17_bai_14_json_phan_hoi_vao_ros.md)

**Câu hỏi:** Nếu lệnh là 60 RPM mà encoder mới đo được 50 RPM, tại sao firmware tăng/giảm PWM theo cách đang viết trong code?

Đọc khối `if abs(target_rpm[i]) < 0.5` đến `set_motor_pwm(i, pwm_out)` trong [code.py](../firmware/motion2350/code.py). Bài này có thể chia hai lượt: **mục 1–6 để hiểu ba thành phần**, **mục 7–10 để hiểu giới hạn và dừng**.

## 1. Gợi nhớ ba bài vừa học

- Bài 10: MotorGuard cung cấp mục tiêu bánh còn hợp lệ.
- Bài 11: `set_motor_pwm()` nhận mức tác động có dấu và ghi duty A/B.
- Bài 12: encoder cung cấp vận tốc thực đo.

Bây giờ ghép thành **vòng điều khiển kín**:

```mermaid
flowchart LR
    T["RPM mục tiêu"] --> E["Sai lệch<br/>mục tiêu − đo"]
    E --> P["PI + bù trước"]
    T --> P
    P --> U["Giới hạn, xuất PWM"]
    U --> M["Motor và tải"]
    M --> N["Encoder → RPM đo"]
    N --> E
```

“Kín” nghĩa là kết quả đo được quay lại ảnh hưởng lệnh điều khiển tiếp theo. Không phải PWM được tính một lần rồi mặc định bánh sẽ luôn quay đúng khi tải thay đổi.

## 2. Đơn vị phải thống nhất trước khi trừ

CMD nhận rad/s, nhưng PI dùng RPM:

```python
target_rpm = [v * 60.0 / (2.0 * math.pi) for v in target]
```

Ví dụ `3.077 rad/s` sau làm tròn của driver tương ứng khoảng `29.3832 RPM`. `rpm_actual` từ bài 12 cũng là RPM, nên mới trừ được trực tiếp:

```python
error = target_rpm[i] - rpm_actual
```

Không lấy `3.077 - 29.3` làm sai lệch: đó là trừ hai số khác đơn vị. Mức PWM đầu ra là tỷ lệ không có đơn vị vận tốc.

Vì sai lệch tính bằng RPM, ý nghĩa hệ số KP/KI cũng gắn với RPM. Chỉ đổi công thức số đo sang rad/s mà giữ nguyên hệ số như thể đơn vị không đổi sẽ thay hành vi bộ điều khiển.

## 3. Sai lệch có dấu để làm gì?

| Mục tiêu | Đo | Sai lệch |
| ---: | ---: | ---: |
| +60 RPM | +50 RPM | +10 RPM |
| +60 RPM | +70 RPM | −10 RPM |
| −60 RPM | −50 RPM | −10 RPM |

Nếu chạy tiến chưa đủ nhanh, sai lệch dương bổ sung tác động chiều dương. Nếu chạy lùi chưa đủ nhanh theo chiều lùi, sai lệch âm bổ sung tác động chiều âm.

Điều này dựa vào việc chuẩn hóa dấu motor/encoder đúng. Phản hồi ngược dấu có thể khiến bộ điều khiển xử lý sai hướng.

## 4. Bù trước `base_pwm`: ước lượng mức nền

```python
base_pwm = KF * target_rpm[i]
```

Hệ số đang dùng:

```python
KF = 0.34 / 60.0
```

Từ quan hệ nền được kế thừa, ở mục tiêu 60 RPM, mức bù trước là `0.34`, tương ứng 34% PWM trước các hiệu chỉnh khác.

Nó **chỉ phụ thuộc mục tiêu**, không chờ có sai lệch mới tạo tác động. Điều đó giúp có một mức khởi đầu phù hợp hơn khi đặt tốc độ.

Đây là xấp xỉ tuyến tính từ cấu hình/hiệu chuẩn nhóm, không bảo đảm mọi tốc độ và tải đều đúng theo một đường thẳng. Bù trước không thay việc kiểm bằng encoder.

## 5. Thành phần P: sửa theo sai lệch hiện tại

```python
p_term = KP * error
```

`KP=0.002`. Sai lệch +10 RPM cho `p_term=+0.02`, tức cộng thêm 2 điểm phần trăm duty vào tổng mức điều khiển.

Sai lệch lớn hơn tạo hiệu chỉnh lớn hơn theo tỷ lệ. Khi sai lệch về zero, P về zero. Khi giữ một tải cố định, chỉ P có thể cần một sai lệch còn lại để tạo phần tác động bù tải; đó là lý do có thêm I.

P không tự là “giá trị PWM cuối”; còn bù trước và I cùng tham gia.

## 6. Thành phần I: tích lũy sai lệch theo thời gian

```python
next_i = i_term[i] + KI * error * dt
```

`i_term[i]` là giá trị tích phân đã lưu từ trước của riêng bánh i. `next_i` chỉ là ứng viên mới, chưa chắc sẽ được chấp nhận.

Với `KI=0.003`, sai lệch 10 RPM và `dt=0.033 s`:

```text
Phần tăng I = 0.003 × 10 × 0.033 = 0.00099
```

Nếu sai lệch cùng dấu kéo dài, I tiếp tục tích lũy. Nếu sai lệch đảo dấu, phần cộng có thể làm I giảm hoặc đổi dấu. Nhân dt để ảnh hưởng theo thời gian, không chỉ đếm số lần vòng lặp chạy.

**Không phải cứ có I là phải tăng PWM mãi.** Dấu sai lệch và điều kiện giới hạn quyết định nó thay đổi thế nào.

Ví dụ một lượt, giả sử I cũ bằng zero:

| Thành phần | Mục tiêu 60 RPM, đo 50 RPM |
| --- | ---: |
| Bù trước | 0.34000 |
| P | 0.02000 |
| I ứng viên | 0.00099 |
| Tổng thử | 0.36099 |

Tổng 0,36099 nằm trong ±0,80, nên I được nhận. Hàm PWM cuối đặt mức khoảng 36,099%, không phải 60% vì mục tiêu 60 RPM.

## 7. Bão hòa và anti-windup trong mã

**Bão hòa** là yêu cầu vượt khả năng/giới hạn đầu ra. `set_motor_pwm()` chỉ cho tới ±0,80, nên yêu cầu 1,10 cũng không tạo duty 110%.

Nếu I vẫn tiếp tục tăng khi PWM đã chạm trần, nó có thể tích lũy quá lớn; khi sai lệch giảm, phần tích lũy cũ làm phục hồi chậm. Đó là hiện tượng windup mà khối này hạn chế:

```python
trial_pwm = base_pwm + p_term + next_i
if -PWM_MAX <= trial_pwm <= PWM_MAX:
    i_term[i] = next_i

pwm_out = base_pwm + p_term + i_term[i]
set_motor_pwm(i, pwm_out)
```

Đọc theo thứ tự:

1. Tính tổng thử với I ứng viên.
2. Tổng thử còn trong giới hạn thì lưu I mới.
3. Nếu vượt, giữ I cũ.
4. Tính tổng cuối bằng I được giữ, rồi gọi hàm PWM để giới hạn đầu ra lần cuối.

Ví dụ hợp lệ trong trần vận tốc CMD: mục tiêu 100 RPM, đo 0 RPM, I cũ 0,1 và dt 0,033 s:

```text
base_pwm = 0.566667
p_term = 0.200000
next_i = 0.109900
trial_pwm ≈ 0.876567 > 0.80 → không lưu next_i
pwm_out ≈ 0.566667 + 0.200000 + 0.100000 = 0.866667
set_motor_pwm giới hạn xuống 0.80
```

100 RPM tương ứng khoảng 10,472 rad/s, vẫn trong trần firmware 12 rad/s. Ví dụ chỉ để theo phép tính, không phải yêu cầu thử khóa bánh thực tế.

Code dùng cách **chỉ cập nhật I khi tổng thử trong khoảng**. Không nên diễn giải thành mọi dạng anti-windup đều giống nhau, hay thuật toán này tối ưu cho mọi trạng thái bão hòa.

## 8. Mục tiêu gần zero được xử lý riêng

```python
if abs(target_rpm[i]) < 0.5:
    i_term[i] = 0.0
    set_motor_pwm(i, 0.0)
```

Nhánh này không để I cũ tiếp tục yêu cầu tác động khi người dùng đã muốn dừng. Với mục tiêu có độ lớn dưới 0,5 RPM, nó xóa I của bánh và đặt PWM zero.

Đúng bằng 0,5 RPM không thỏa dấu `<`, nên đi nhánh điều khiển còn lại. Nhưng PWM cuối vẫn có vùng chết ±1% ở bài 11; hai điều kiện khác đại lượng.

Khi guard khóa, vòng ngoài còn gọi `stop_all_motors()` và xóa I của cả bốn bánh. Đừng chỉ nhìn nhánh PI mà quên điều kiện an toàn bên ngoài.

## 9. Bốn bánh có bốn phần I

```python
i_term = [0.0, 0.0, 0.0, 0.0]
```

Mỗi lượt `for i in range(4)` tính riêng số đo, sai lệch và I cho từng bánh. Hai bánh cùng bên có thể nhận cùng mục tiêu từ controller nhưng cần mức PWM khác nhau để bám mục tiêu dưới tải khác nhau.

Các hệ số KF/KP/KI hiện dùng chung cho bốn bánh. Điều đó không biến bốn vòng thành một vòng đo trung bình duy nhất.

PI trên Motion đang điều khiển **vận tốc bánh**, không điều khiển trực tiếp vị trí x/y hay góc yaw của thân xe. Nó cũng không nhận map để biết bánh đang trượt.

## 10. Đọc đúng mức đóng góp và giới hạn

Source có P và I, cùng bù trước, không có thành phần đạo hàm D; vì vậy gọi là **PI có bù trước**, không gọi PID chỉ vì đó là tên bộ điều khiển quen thuộc.

KF/KP/KI đang kế thừa cấu hình nhóm. Hiểu công thức chưa phải bằng chứng đã tự chỉnh định tối ưu. Để đánh giá bám tốc độ cần mục tiêu và số đo theo thời gian, tải/nguồn và nhiều tình huống thử.

```text
Mục tiêu thay đổi → sai lệch đổi → P đổi ngay theo mẫu
Sai lệch kéo dài  → I tích lũy nếu được chấp nhận
Đầu ra vượt trần → I bị giữ, PWM cuối vẫn bị chặn
Mục tiêu dừng    → I bị xóa và PWM về zero
```

## 11. Tự kiểm tra

1. Bù trước khác P ở việc có dùng sai lệch không?
2. Vì sao I nhân dt? I của bánh LF có được dùng chung cho RF không?
3. `trial_pwm` vượt trần thì source có lưu `next_i` không?
4. Mục tiêu quay bánh bằng zero nhưng I cũ còn lớn sẽ đi nhánh nào?

<details>
<summary>Đối chiếu</summary>

1. Bù trước từ mục tiêu; P từ mục tiêu trừ số đo.
2. Để tích lũy theo thời gian; mỗi bánh có I riêng.
3. Không, giữ I cũ; đầu ra cuối vẫn được hàm PWM giới hạn.
4. Nhánh mục tiêu gần zero: xóa I bánh đó và đặt PWM zero.

</details>

[Tiếp bài 14: Số đo được đóng gói và đưa về ROS thế nào? →](17_bai_14_json_phan_hoi_vao_ros.md)
