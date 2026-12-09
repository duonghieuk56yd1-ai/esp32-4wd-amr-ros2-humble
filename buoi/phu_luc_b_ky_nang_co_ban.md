# Phụ lục B — Kỹ năng cơ bản

Những kỹ năng các buổi dùng mà không giải thích lại: **terminal Linux**, **sửa file**, **Git**, **đồng
hồ vạn năng**, **hàn**, **đấu dây**. Đọc phần nào bạn chưa quen trước buổi cần dùng.

## B.1. Terminal Linux

### Mở và quản lý terminal

| Việc | Phím tắt |
|---|---|
| Mở terminal mới | `Ctrl+Alt+T` |
| Mở thêm tab trong cùng cửa sổ | `Ctrl+Shift+T` |
| Chuyển tab | `Ctrl+PageUp` / `Ctrl+PageDown` |
| **Dán** vào terminal | `Ctrl+Shift+V` (không phải `Ctrl+V`) |
| **Sao chép** chữ đang bôi đen | `Ctrl+Shift+C` |
| **Dừng** chương trình đang chạy | `Ctrl+C` |
| Xoá màn hình | `Ctrl+L` |
| Gõ lại lệnh trước | phím mũi tên **↑** |
| Tự điền tên file, tên lệnh | phím **Tab** (nhấn 2 lần để xem gợi ý) |

**`Ctrl+C` trong terminal là "dừng chương trình"**, không phải "sao chép". Các lệnh `ros2 launch`,
`pio device monitor`, `ros2 topic echo` chạy mãi cho tới khi bạn nhấn `Ctrl+C`.

### Thư mục và file

| Lệnh | Nghĩa | Ví dụ |
|---|---|---|
| `pwd` | Đang đứng ở thư mục nào | |
| `ls` | Liệt kê file trong thư mục | `ls -la` (cả file ẩn, chi tiết) |
| `cd <thư mục>` | Đi vào thư mục | `cd ~/esp32-4wd-amr-ros2-humble/firmware_esp32` |
| `cd ..` | Lên thư mục cha | |
| `cd ~` hoặc `cd` | Về thư mục nhà (`/home/<tên bạn>`) | |
| `mkdir -p <thư mục>` | Tạo thư mục (cả các thư mục cha nếu thiếu) | `mkdir -p ~/maps` |
| `cat <file>` | In nội dung file | `cat include/secrets_local.h` |
| `less <file>` | Xem file dài, cuộn được (`q` để thoát) | |
| `grep <chữ> <file>` | Tìm dòng chứa chữ | `grep WHEEL include/robot_config.h` |
| `xdg-open <file>` | Mở file bằng ứng dụng mặc định | `xdg-open frames_*.pdf` |

`~` là thư mục nhà của bạn. `*` là "mọi tên": `frames_*.pdf` là mọi file bắt đầu bằng `frames_` và
kết thúc bằng `.pdf`.

### Những thứ hay gặp trong lệnh

| Ký hiệu | Nghĩa |
|---|---|
| `sudo <lệnh>` | Chạy với quyền quản trị. Hỏi mật khẩu của bạn; **khi gõ mật khẩu không hiện dấu gì**, cứ gõ rồi Enter |
| `lệnh1 && lệnh2` | Chạy lệnh 2 **chỉ khi** lệnh 1 thành công |
| `lệnh > file` | Ghi kết quả vào file (xoá nội dung cũ) |
| `lệnh >> file` | **Thêm** kết quả vào cuối file |
| `lệnh \| lệnh2` | Đưa kết quả lệnh 1 vào lệnh 2, ví dụ `ros2 pkg list \| grep amr` |
| `source <file>` | Nạp các thiết lập trong file vào terminal **hiện tại** (dùng cho ROS) |
| `printenv <TÊN>` | In giá trị biến môi trường, ví dụ `printenv ROS_DISTRO` |

**Vì sao phải `source`?** ROS 2 cần biết các chương trình của nó nằm ở đâu. `source
/opt/ros/humble/setup.bash` báo cho terminal **đó** biết. Mở terminal mới là phải nạp lại. Vì vậy
Buổi 01 thêm dòng `source` vào `~/.bashrc`: file này tự chạy mỗi khi mở terminal.

### Đọc thông báo lỗi

* Đọc **dòng lỗi đầu tiên** (thường có chữ `error`, `Error`, `ERROR`, `Lỗi`). Các dòng sau thường là
  hậu quả của nó.
* Lỗi biên dịch C++ có dạng `src/main.cpp:12:3: error: ...`: file, **dòng 12**, cột 3.
* Lỗi Python có dạng `Traceback ...` rồi dòng **cuối cùng** là lỗi chính.
* Khi hỏi, **copy toàn bộ chữ**, không chỉ chụp một phần màn hình.

## B.2. Sửa file

### gedit (có giao diện, dễ nhất)

```bash
gedit ~/esp32-4wd-amr-ros2-humble/firmware_esp32/include/robot_config.h
```

Sửa xong nhấn `Ctrl+S` để lưu. `Ctrl+F` để tìm chữ trong file.

### nano (trong terminal, khi không có giao diện)

```bash
nano tên_file
```

Dùng phím mũi tên để di chuyển. `Ctrl+O` rồi Enter để **lưu**; `Ctrl+X` để **thoát**; `Ctrl+W` để tìm.

### Lưu ý theo loại file

| Loại file | Cẩn thận |
|---|---|
| `.h` (C/C++) | Mỗi `#define TEN gia_tri` một dòng. Số thực có đuôi `f`: `0.0325f`. Chuỗi trong ngoặc kép |
| `.yaml` (Nav2, SLAM) | **Thụt lề bằng dấu cách, không dùng phím Tab**. Thụt sai một dấu cách là sai cấu trúc |
| `.py` (Python) | Thụt lề có nghĩa: các dòng trong cùng khối phải thẳng hàng (4 dấu cách) |
| `.xacro`, `.urdf` (XML) | Mỗi thẻ mở phải có thẻ đóng; giá trị trong ngoặc kép; dùng **dấu chấm** cho số thập phân |

**Luôn dùng dấu chấm** cho số thập phân trong mọi file cấu hình: `0.055`, không phải `0,055`.

## B.3. Git: lấy bản mới của dự án

Xem bạn đang ở nhánh nào, có sửa gì chưa:

```bash
cd ~/esp32-4wd-amr-ros2-humble && git status
```

Lấy bản mới nhất:

```bash
git pull
```

**Nếu báo `Your local changes ... would be overwritten`**: bạn đã sửa một file (thường là
`robot_config.h` hoặc xacro) mà bản mới cũng sửa file đó. Cất tạm thay đổi của bạn, lấy bản mới, rồi
lấy lại thay đổi:

```bash
git stash
```

```bash
git pull
```

```bash
git stash pop
```

Nếu `git stash pop` báo `CONFLICT`, mở file bị báo, tìm đoạn có `<<<<<<<`, `=======`, `>>>>>>>`: phần
trên là của bạn, phần dưới là bản mới. Giữ đúng giá trị bạn muốn, **xoá 3 dòng đánh dấu**, lưu lại.

Xem bạn đã sửa những gì so với bản gốc:

```bash
git diff
```

`secrets_local.h` không bao giờ bị ảnh hưởng: Git bỏ qua file này.

## B.4. Đồng hồ vạn năng

```
        ┌────────────────────┐
        │       12.45        │   màn hình
        │     ╭────────╮     │
        │     │  núm   │     │   núm xoay chọn chế độ
        │     ╰────────╯     │
        │ [10A] [COM] [VΩ]   │   3 lỗ cắm que đo
        └────────────────────┘
   que ĐEN → lỗ COM
   que ĐỎ  → lỗ VΩ   (KHÔNG cắm vào lỗ 10A / mA khi đo áp)
```

| Muốn | Núm xoay | Đặt que | Đọc |
|---|---|---|---|
| **Đo áp một chiều** (pin, mạch hạ áp) | **V⎓** (V có gạch thẳng), thang 20 V nếu phải chọn | đỏ vào điểm +, đen vào điểm GND | Số âm = cắm ngược que, không sao |
| **Kiểm tra thông mạch / chập** | biểu tượng loa **🔊** hoặc **→\|·)))** | 2 que vào 2 điểm cần thử. **Mạch phải tắt điện** | Kêu **bíp** = 2 điểm nối với nhau |
| Đo điện trở | **Ω**. **Mạch phải tắt điện** | | |

**Quy tắc an toàn:**

* **Không bao giờ** đo áp khi que đỏ đang cắm ở lỗ **10A** hoặc **mA**: đồng hồ sẽ làm chập nguồn đang
  đo.
* Đo thông mạch, đo điện trở chỉ khi **mạch đã tắt điện** (rút pin).
* Chạm que vào đúng điểm, đừng để đầu que trượt chạm 2 chân cạnh nhau (gây chập).

**Các phép đo dự án dùng:** áp pin; áp ra 2 mạch hạ áp (5,0 V và 3,3 V); kiểm tra không chập giữa +12 V
và GND trước khi cắm pin; kiểm tra dây nối thông.

## B.5. Hàn

### Dụng cụ và nhiệt độ

* Mỏ hàn **chỉnh nhiệt**: 330–350 °C cho chân linh kiện nhỏ; 350–380 °C cho giắc XT60, dây to.
* Thiếc **có lõi nhựa thông**; thêm **nhựa thông/flux** giúp thiếc chảy đều.
* Giá đỡ mỏ hàn, miếng bọt biển ướt hoặc búi đồng để lau đầu mỏ.

### Hàn một mối

1. **Tráng thiếc** đầu mỏ: chấm thiếc lên đầu mỏ nóng, lau nhẹ, đầu mỏ phải bóng.
2. Đặt đầu mỏ chạm **cùng lúc** vào chân linh kiện **và** miếng đồng (pad) trên mạch, giữ 1–2 giây.
3. Đưa **sợi thiếc vào chỗ tiếp xúc** (không đưa vào đầu mỏ). Thiếc chảy, lan quanh chân.
4. Rút thiếc ra trước, rồi rút mỏ. Không thổi, không lay trong 2–3 giây.
5. Mối tốt: **bóng, hình nón**, ôm quanh chân. Mối xấu: xỉn, vón cục tròn, hoặc thiếc không bám pad.

### Hàn chân header vào module (mạch hạ áp, cảm biến)

Cắm hàng chân vào breadboard, đặt module lên, hàn **một chân đầu** trước, kiểm tra module thẳng, rồi
hàn các chân còn lại. Breadboard giữ các chân thẳng hàng.

### Nối 2 dây

1. Luồn **ống co nhiệt** vào một dây trước.
2. Tuốt mỗi đầu khoảng 8–10 mm, xoắn sợi đồng, **tráng thiếc** từng đầu.
3. Đặt chồng 2 đầu, chạm mỏ hàn cho thiếc chảy dính nhau.
4. Kéo ống co nhiệt trùm mối hàn, hơ nóng cho co lại.

### An toàn khi hàn

* **Rút pin** khỏi mạch đang hàn.
* Đặt mỏ hàn vào giá ngay khi không dùng. Không chạm đầu mỏ (trên 300 °C).
* Hàn nơi thoáng khí; rửa tay sau khi hàn (thiếc có chì).

## B.6. Đấu dây gọn và chắc

* **Màu dây:** đỏ = dương (+), đen = GND. Giữ quy ước này ở mọi chỗ.
* **Dây dupont** dễ tuột khi xe rung: cắm xong chấm một giọt **keo nến** ở chân cắm.
* Bó dây bằng **dây rút**, chừa dây đủ chùng ở chỗ cử động.
* **Dán nhãn** đầu dây (TRÁI/PHẢI, A/B, 5V/3V3) bằng băng dính và bút lông.
* **Cút Wago 221**: mở cần gạt, đút dây đã tuốt khoảng 11 mm vào hết cỡ, đóng cần. Kéo nhẹ thử: không
  tuột là được.

## B.7. Pin 3S (LiPo/Li-ion): thói quen an toàn

* Sạc bằng **sạc cân bằng**, trong **túi chống cháy**, **có người trông**, đặt trên mặt không cháy.
* Không xả dưới **3,3 V/cell**; gắn còi báo pin yếu khi chạy.
* Không để rơi, đâm, đè. Pin **phồng** là phải bỏ (mang tới điểm thu gom pin, không vứt thùng rác).
* Lâu không dùng: cất ở khoảng **3,8 V/cell** (nhiều sạc có chế độ "storage").
* Rút giắc pin khỏi xe khi không dùng.

## B.8. Đọc sơ đồ trong tài liệu

| Ký hiệu | Nghĩa |
|---|---|
| `──` | Dây nối |
| `●` | Điểm nối (các dây gặp nhau và nối với nhau) |
| `[ ~ ]` | Cầu chì |
| `[ / ]` | Công tắc |
| `►` | Hướng dòng điện hoặc hướng dữ liệu |
| `GND` | Mass / cực âm chung |
| `VIN`, `12V`, `VCC` | Chân cấp nguồn (5 V vào ESP32; cọc 12V của L298N cho motor; nguồn logic) |
| `GPIO 18` / `D18` | Chân số 18 của ESP32 (trên board in là `D18` hoặc `18`) |
