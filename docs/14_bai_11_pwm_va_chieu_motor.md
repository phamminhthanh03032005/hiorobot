# Bài 11 — PWM, duty và hai đầu A/B điều khiển motor

[← Bài 10](13_bai_10_motor_guard.md) · [Lộ trình](03_lo_trinh_hoc_xe_that.md) · [Bài 12 →](15_bai_12_encoder_goc_va_van_toc.md)

**Câu hỏi:** Khi firmware tính được một mức như `+0.34` hoặc `−0.34`, nó chuyển thành tín hiệu phần cứng thế nào? Vì sao số đó không phải tốc độ bánh?

Chỉ đọc phần khởi tạo PWM, `set_motor_pwm()` và `stop_all_motors()` trong [code.py](../firmware/motion2350/code.py). Bài 13 mới giải thích cách PI tạo mức PWM.

## 1. Ba đại lượng không được nhập làm một

| Đại lượng | Ví dụ | Ý nghĩa |
| --- | --- | --- |
| Vận tốc thân xe | 0,10 m/s | Yêu cầu cả xe tiến nhanh bao nhiêu |
| Vận tốc bánh | 3,077 rad/s | Yêu cầu trục bánh quay nhanh bao nhiêu |
| Mức PWM có dấu | +0,34 | Chọn chiều điều khiển và tỷ lệ duty |

Bài 08 đã đổi dòng đầu thành dòng thứ hai. Trên Motion, bộ PI dùng số đo encoder để chọn dòng thứ ba. Không có quy tắc “3,077 rad/s luôn bằng duty 30,77%”.

Motor nhận năng lượng từ phần công suất/nguồn motor. Chân điều khiển PWM của vi điều khiển đưa tín hiệu tới mạch điều khiển công suất trên bo; không hiểu rằng GPIO trực tiếp cấp dòng tải cho motor.

## 2. PWM là bật/tắt theo chu kỳ

**PWM** là điều chế độ rộng xung. Trong một chu kỳ, tín hiệu có khoảng mức cao và mức thấp. **Duty cycle** là phần thời gian ở mức cao:

```text
duty = thời gian mức cao / thời gian một chu kỳ
```

Ví dụ hình thời gian khái niệm:

```text
Duty 25%:  ┌──┐      ┌──┐
           │  │      │  │
          ─┘  └──────┘  └──────

Duty 75%:  ┌──────┐  ┌──────┐
           │      │  │      │
          ─┘      └──┘      └──
```

Độ dài ký tự trên hình chỉ minh họa. Tần số đang dùng trong firmware là:

```python
PWM_HZ = 1000
PWM_MAX = 0.80
```

1000 Hz nghĩa là 1000 chu kỳ tín hiệu/giây, mỗi chu kỳ khoảng 1 ms. Duty 34% tương ứng mức cao khoảng 0,34 ms và mức thấp khoảng 0,66 ms trong chu kỳ đó.

Tần số PWM không phải số vòng quay motor/giây. Tốc độ motor còn phụ thuộc tải, nguồn, ma sát và điều khiển. Duty cũng không phải một phép đo điện áp/công suất chính xác cho mọi điều kiện vận hành.

## 3. Cấu trúc `motors_pwm`

Trong source, danh sách có bốn phần tử. Mỗi phần tử là một cặp `PWMOut` cho đầu điều khiển A/B của motor tương ứng:

```text
motors_pwm[0] → cặp A/B của LF
motors_pwm[1] → cặp A/B của RF
motors_pwm[2] → cặp A/B của LB
motors_pwm[3] → cặp A/B của RB

motors_pwm[idx][0] → đầu A của bánh idx
motors_pwm[idx][1] → đầu B của bánh idx
```

Chỉ số bắt đầu từ zero. `motors_pwm[2][1]` nghĩa là đầu B của motor trái sau, không phải bánh thứ hai phía phải.

`PWMOut(..., frequency=PWM_HZ, duty_cycle=0)` khởi tạo đầu ra với duty zero. Các đầu ra được tạo trước vòng điều khiển, không tạo lại đối tượng mỗi 33 ms.

A/B ở đây là **đầu điều khiển motor**. Hai tín hiệu A/B encoder ở bài sau là một cặp khác, làm nhiệm vụ đo.

## 4. Tham số và bước điều chỉnh chiều

```python
def set_motor_pwm(idx, pwm_val):
    pwm_val = pwm_val * DIR_MOTOR[idx]
```

`idx` chọn bánh; `pwm_val` là mức tác động có dấu, không có đơn vị vận tốc. `DIR_MOTOR` cho phép đổi chiều phần cứng theo từng motor để thống nhất quy ước.

Với `DIR_MOTOR[idx]=+1`, giữ nguyên dấu. Với `−1`, đổi dấu: yêu cầu `+0.34` thành `−0.34` trước khi chọn A/B.

Source hiện đặt `DIR_MOTOR=[1,1,1,1]`. Không suy ra dấu từ việc nhìn chiều kim đồng hồ ở hai phía xe; quy ước tiến phải đối chiếu cách gắn/đấu motor thực tế.

`DIR_ENCODER` là hệ số chuẩn hóa dấu **số đo**, không phải cùng biến với `DIR_MOTOR`. Đổi dấu đầu ra và đổi dấu phản hồi có mục đích khác nhau.

## 5. Giới hạn trước khi đổi sang duty phần cứng

```python
pwm_val = max(-PWM_MAX, min(PWM_MAX, pwm_val))
duty = int(abs(pwm_val) * 65535)
```

Đọc từ trong ra ngoài: `min` chặn phía trên, `max` chặn phía dưới. Với trần 0,80:

| Mức sau chỉnh dấu | Mức sau giới hạn |
| ---: | ---: |
| +0.34 | +0.34 |
| +1.20 | +0.80 |
| −0.50 | −0.50 |
| −1.20 | −0.80 |

`abs` lấy độ lớn, giữ việc quyết định chiều cho nhánh `if`. `int` bỏ phần thập phân để có số nguyên.

CircuitPython cung cấp giao diện `duty_cycle` trên thang 16 bit. Không được suy ra bo/tần số hiện tại luôn có đủ 16 bit độ phân giải PWM vật lý chỉ vì API nhận số trên thang đó. Xem [PWMOut và duty_cycle](https://docs.circuitpython.org/en/latest/shared-bindings/pwmio/index.html#pwmio.PWMOut.duty_cycle).

Theo công thức của source:

```text
34% → int(0.34 × 65535) = 22281
80% → int(0.80 × 65535) = 52428
```

## 6. Chọn A/B và vùng chết quanh zero

```python
if pwm_val > 0.01:
    motors_pwm[idx][0].duty_cycle = duty
    motors_pwm[idx][1].duty_cycle = 0
elif pwm_val < -0.01:
    motors_pwm[idx][0].duty_cycle = 0
    motors_pwm[idx][1].duty_cycle = duty
else:
    motors_pwm[idx][0].duty_cycle = 0
    motors_pwm[idx][1].duty_cycle = 0
```

| Mức sau xử lý | Đầu A sau nhánh | Đầu B sau nhánh |
| --- | --- | --- |
| Lớn hơn +0.01 | duty | 0 |
| Nhỏ hơn −0.01 | 0 | duty |
| Trong đoạn [−0.01, +0.01] | 0 | 0 |

Đây là **vùng chết lệnh PWM** quanh zero: mức quá nhỏ được bỏ qua. Vì điều kiện là `>` và `<`, đúng +0,01 hoặc −0,01 cũng được đưa về hai đầu zero.

Không nhầm ngưỡng 1% này với điều kiện `abs(target_rpm)<0.5` của vòng PI. Một cái xét mức tác động PWM, một cái xét vận tốc mục tiêu theo RPM.

Bảng mô tả trạng thái được gán khi thực hiện nhánh; code viết lần lượt hai thuộc tính, không phải một lệnh cập nhật nguyên tử cả cặp. Muốn kết luận dạng chuyển mạch điện, chế độ phanh/thả trôi phải xét mạch driver, không chỉ hai dòng Python.

## 7. Đi hết một lần gọi

```text
set_motor_pwm(0, −0.34)
  → chọn LF
  → DIR_MOTOR[0]=1 nên vẫn −0.34
  → trong giới hạn ±0.80
  → duty=22281
  → nhánh âm: A=0, B=22281
```

Sau khi hàm kết thúc, phần cứng PWM tiếp tục tạo xung theo cấu hình đã ghi. Python không phải tự bật/tắt chân 1000 lần/giây để duy trì PWM này. Chu kỳ cập nhật PI khoảng 33 ms có thể chứa nhiều chu kỳ xung 1 ms.

## 8. `stop_all_motors()` có vai trò gì?

```python
def stop_all_motors():
    for i in range(4):
        motors_pwm[i][0].duty_cycle = 0
        motors_pwm[i][1].duty_cycle = 0
```

Hàm đưa cả tám đầu điều khiển về duty zero. Vòng chính gọi khi guard khóa; phần xử lý thoát/lỗi cũng cố thực hiện dừng.

Duty zero là trạng thái đầu ra mà chương trình yêu cầu. Xe thực tế có thể còn chuyển động do quán tính; không kết luận vận tốc bánh tức thì bằng zero chỉ từ lần gọi hàm này.

## 9. Tự kiểm tra

1. PWM 1000 Hz có nghĩa bánh quay 1000 vòng/giây không?
2. Tại sao `duty` dùng `abs` mà vẫn quay được hai chiều?
3. Nếu đầu vào +1,2 thì chương trình dùng mức nào với cấu hình hiện tại?
4. `motors_pwm[2][1]` là đầu điều khiển nào?

<details>
<summary>Đối chiếu</summary>

1. Không; đó là nhịp xung điều khiển, không phải vận tốc cơ học.
2. Độ lớn ghi vào duty; dấu còn trong `pwm_val` để chọn đầu A hoặc B.
3. Giới hạn về +0,8, tương ứng duty 52428.
4. Đầu B của motor LB, bánh trái sau.

</details>

[Tiếp bài 12: Encoder biến chuyển động quay thành góc và vận tốc →](15_bai_12_encoder_goc_va_van_toc.md)
