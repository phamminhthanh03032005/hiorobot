# Bài 05 — Giữ W hoặc A thì C# tạo ra giá trị gì?

[← Bài 04](07_bai_04_khoi_dong_he_thong.md) · [Lộ trình học](03_lo_trinh_hoc_xe_that.md) · [Bài 06 →](09_bai_06_websocket_rosbridge.md)

**Câu hỏi của bài:** Một lần nhấn bàn phím biến thành vận tốc tiến/quay như thế nào? Vì sao chương trình còn cần timer sau khi đã bắt được sự kiện phím?

Tình huống xuyên suốt: xe thật, đã nối Pi, các điều kiện cho phép chạy đã đạt. Chọn tốc độ tiến `0.10 m/s`, tốc độ quay `0.60 rad/s`, rồi giữ W, thêm A, thả các phím. Đây là giá trị ví dụ; mặc định UI hiện là `0.25 m/s` và `0.8 rad/s`.

## 1. Mở file nào và nối với bài trước?

- [MainWindow.xaml](../dashboard/HiorobotDashboard/MainWindow.xaml): bố cục, thanh trượt và chỗ gắn sự kiện.
- [MainWindow.xaml.cs](../dashboard/HiorobotDashboard/MainWindow.xaml.cs): các hàm xử lý sự kiện và tính vận tốc.

Bài 04 cho biết các chương trình xe được mở ra sao. Trong ứng dụng Windows, **WPF** là thư viện giao diện đang dùng; XAML mô tả control như nút/slider, còn C# xử lý logic khi người dùng tương tác.

Ở bài 02, callback được ROS gọi khi có bản tin/timer. Trong WPF cũng có ý tương tự: **event** là sự kiện, **event handler** là hàm được gọi để xử lý nó. Không phải handler bàn phím tự chạy mãi trong một vòng lặp.

## 2. XAML nối sự kiện vào hàm C#

Phần khai báo cửa sổ có:

```xml
PreviewKeyDown="Window_KeyDown"
PreviewKeyUp="Window_KeyUp"
```

Đây là hai thuộc tính trích từ thẻ cửa sổ, không phải hai thẻ XML độc lập. Khi nhấn/thả phím, WPF gọi các handler tương ứng trong file `.xaml.cs`.

Thanh trượt tiến có các giá trị:

```xml
<Slider x:Name="LinearSpeed" Minimum="0.03" Maximum="0.35" Value="0.25" SmallChange="0.01" TickFrequency="0.01" IsSnapToTickEnabled="True" Margin="4,8"/>
```

`LinearSpeed` là tên control để C# đọc `.Value`. Các thuộc tính lần lượt đặt mức nhỏ nhất, lớn nhất, ban đầu và bước chỉnh. Số `0.25` ở đây là vận tốc tiến được chọn theo m/s, không phải duty 25%.

Tốc độ quay dùng control `AngularSpeed`, có mặc định `0.8`, trần `2.0`, đơn vị rad/s.

## 3. Handler phím chỉ ghi trạng thái đang giữ

Ở đầu lớp có:

```csharp
private readonly HashSet<Key> keys=[];
```

`HashSet` là tập hợp các giá trị không trùng lặp. Nếu giữ W và hệ điều hành tạo lặp nhiều sự kiện nhấn, tập vẫn chỉ có một giá trị W. Không cộng thêm một đơn vị tốc độ mỗi lần nhận `KeyDown`.

Phần quan trọng của `Window_KeyDown()`:

```csharp
if(Keyboard.FocusedElement is TextBox or ComboBox)return;
```

Nếu đang nhập vào ô chữ/chọn mục, handler không coi W/A/S/D là ý định lái xe. `return` kết thúc lượt xử lý của hàm.

Sau các điều kiện khác, hàm chỉ thêm một trong bốn phím điều khiển khi `DriveControls.IsEnabled`:

```csharp
if(DriveControls.IsEnabled&&e.Key is Key.W or Key.A or Key.S or Key.D)
{keys.Add(e.Key);e.Handled=true;}
```

`e` mang thông tin sự kiện, `e.Key` là phím. `e.Handled=true` đánh dấu đã xử lý sự kiện này trong đường sự kiện giao diện.

Khi thả phím:

```csharp
private void Window_KeyUp(object sender,KeyEventArgs e)
{if(keys.Remove(e.Key))e.Handled=true;}
```

`Remove` bỏ phím khỏi tập. Đến đây mới biết ý định người dùng; chưa tính vận tốc bốn bánh và chưa ghi chân motor.

## 4. `Direction()` đổi tập phím thành hai số có dấu

Trong hàm `Direction()`:

```csharp
int lin=(keys.Contains(Key.W)?1:0)-(keys.Contains(Key.S)?1:0);
int ang=(keys.Contains(Key.A)?1:0)-(keys.Contains(Key.D)?1:0);
```

Cú pháp `điều_kiện ? a : b` nghĩa là: điều kiện đúng thì dùng `a`, sai thì dùng `b`. Vì thế dòng đầu tương đương “W đóng góp +1, S đóng góp −1”.

| Tập phím | `lin` | `ang` |
| --- | ---: | ---: |
| Không giữ | 0 | 0 |
| W | +1 | 0 |
| S | −1 | 0 |
| A | 0 | +1 |
| D | 0 | −1 |
| W + A | +1 | +1 |
| W + S | 0 | 0 |

Sau nhánh xử lý chuột, hàm trả:

```csharp
return(lin*LinearSpeed.Value,ang*AngularSpeed.Value);
```

Đây là một **tuple**, tức nhóm hai giá trị trả về cùng lúc. `lin` và `ang` lúc đầu là dấu hướng, sau phép nhân mới trở thành vận tốc có đơn vị.

Với thanh trượt ví dụ đã chọn:

| Thao tác | Vận tốc tiến yêu cầu | Tốc độ quay yêu cầu |
| --- | ---: | ---: |
| W | +0.10 m/s | 0 rad/s |
| A | 0 m/s | +0.60 rad/s |
| W + A | +0.10 m/s | +0.60 rad/s |
| Thả hết | 0 m/s | 0 rad/s |

Quy ước góc dương ở đây là quay trái. Giữ A không phải yêu cầu “quay đến góc 0,60 rad”, mà là yêu cầu tốc độ quay 0,60 rad mỗi giây.

## 5. Nút chuột tạo cùng loại dữ liệu

Nút tiến có `Tag="forward"` và nối `Move_Down`/`Move_Up`. Khi nhấn, source ghi:

```csharp
mouseDirection=(string)((Button)sender).Tag;
```

`sender` là control gây sự kiện; ép sang `Button` để đọc `Tag`. `mouseDirection` trở thành chuỗi như `forward`, `left`, `right`, `backward`.

Trong `Direction()`, nếu chuỗi này khác rỗng, nó được dùng để đặt dấu `lin/ang`, thay cho phần dấu vừa tính từ bàn phím. Sau đó vẫn nhân với cùng hai thanh trượt. `CaptureMouse()` giữ việc nhận sự kiện chuột cho nút để có thể xử lý thả/mất giữ phù hợp.

## 6. Timer đọc trạng thái và gửi định kỳ

Lớp tạo timer:

```csharp
private readonly DispatcherTimer timer=new(){Interval=TimeSpan.FromMilliseconds(100)};
```

Trong hàm khởi tạo:

```csharp
timer.Tick+=Tick;
timer.Start();
```

`+=` đăng ký handler `Tick` vào sự kiện timer; `Start()` bắt đầu timer. `100 ms = 0.1 s`, tương ứng nhịp mục tiêu 10 lần/giây. `DispatcherTimer` làm việc trong hàng đợi giao diện nên không được coi là đồng hồ thời gian thực cứng. Xem [mô tả DispatcherTimer của Microsoft](https://learn.microsoft.com/en-us/dotnet/api/system.windows.threading.dispatchertimer?view=windowsdesktop-10.0).

Trong nhánh xe thật, `Tick()` chọn:

```csharp
var(lin,ang)=healthy&&!operation&&IsActive?Direction():(0.0,0.0);
```

Đọc: dữ liệu/quyền đủ điều kiện, không có thao tác quản lý đang bận và cửa sổ đang active thì lấy ý định lái; còn lại dùng hai số zero. `var(lin,ang)` tách tuple trả về thành hai biến.

`healthy` ở đây do UI tính từ trạng thái Pi, tuổi trạng thái và yêu cầu thả nút. Nó là một lớp kiểm tra giao diện; Pi vẫn kiểm lại, sẽ học ở bài 07.

Sau đó, nếu socket còn mở, nhánh thật gọi:

```csharp
await SendVelocity(lin,ang,physicalHeld||keys.Count>0||mouseDirection!="");
```

Tham số thứ ba thể hiện trạng thái giữ thao tác, không chỉ kiểm vận tốc có khác zero hay không. Ví dụ W+S có thể cho vận tốc zero nhưng vẫn có phím đang giữ. Điều này quan trọng cho bước mở lại quyền lái.

## 7. Đừng nhầm hai timer cùng 10 Hz

```text
Timer C# trên Windows
  đọc phím/nút → chuẩn bị lệnh mạng
                 │
                 ▼
Gateway Pi nhận và kiểm tra, lưu mục tiêu
                 │
                 ▼
Timer Python trên Pi
  lấy mục tiêu còn hợp lệ → phát /cmd_vel
```

Timer Windows không trực tiếp gọi timer Pi. Hai chương trình độc lập, có truyền mạng ở giữa. Bài 02 đã gặp `create_timer(0.1, self.tick)` trên Pi; bài này giải thích timer còn lại ở C#.

Nhịp điều khiển motor trên Motion khoảng 30 Hz là nhịp khác nữa, không bị đồng nhất với nhịp cập nhật phím.

## 8. Thả nút và dừng được biểu diễn ra sao?

```csharp
private void Stop(){keys.Clear();mouseDirection="";}
```

Hàm này xóa ý định lái đang lưu trên UI. **Riêng `Stop()` không đồng nghĩa một lệnh zero đã được truyền thành công.** Timer tiếp theo thường sẽ lấy hai số zero, còn nút Stop có gọi gửi zero rõ ràng:

```csharp
{Stop();requireRelease=true;try{await SendVelocity(0,0);}catch{}}
```

Mất focus cửa sổ cũng xóa ý định lái và đặt `requireRelease=true`. Cờ này yêu cầu người dùng thả thao tác trước khi cho điều khiển lại, tránh tự dùng trạng thái giữ từ trước.

Nút/phím dừng trên UI chỉ là đầu tiên trong đường dừng. Khi mạng hỏng, cần timeout trên Pi/Motion thay vì trông chờ UI gửi zero đến nơi. Bài 07 và 26 sẽ nối các lớp đó.

## 9. Tình huống đi qua từng bước

```text
Giữ W
  → keys có W
  → timer gọi Tick()
  → Direction(): dấu (+1, 0)
  → nhân thanh trượt: (0.10 m/s, 0.0 rad/s)
  → SendVelocity(..., held=true)

Giữ thêm A
  → keys có W và A
  → lượt timer: (0.10 m/s, +0.60 rad/s)

Thả W và A
  → keys rỗng
  → lượt timer: (0, 0), held=false nếu không còn thao tác giữ khác
```

Đây là giá trị **yêu cầu**. UI không dùng hai dòng `Direction()` để tự biết bánh đã đạt tốc độ hay xe đã quay đúng góc.

## 10. Tự kiểm tra

1. Giữ W lâu hơn có làm giá trị `lin` tăng dần lên 2, 3, 4 không?
2. Chọn quay `0.60` rồi giữ A nghĩa là yêu cầu góc đích hay tốc độ góc?
3. Tại sao có `Tick()` dù đã có `Window_KeyDown()`?
4. Gọi `Stop()` có tự chứng minh USB xuống Motion đã nhận lệnh dừng không?

<details>
<summary>Đối chiếu</summary>

1. Không; W chỉ có một lần trong tập `HashSet`, dấu vẫn +1.
2. Tốc độ góc 0,60 rad/s, không có mục tiêu góc đích trong đoạn này.
3. Handler lưu trạng thái; timer định kỳ đọc, kiểm điều kiện và yêu cầu gửi lệnh mới.
4. Không; cần đường truyền, kiểm tra Pi và xử lý trên Motion. `Stop()` chỉ xóa trạng thái UI.

</details>

Giữ ba ý: **event cập nhật thao tác; `Direction()` tính hai vận tốc thân xe; timer yêu cầu gửi chúng theo trạng thái hiện tại**.

[Tiếp bài 06: Hai số đó đi qua mạng vào ROS thế nào? →](09_bai_06_websocket_rosbridge.md)
