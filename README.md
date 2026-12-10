# opensense-ps4-1402

Bản nâng cấp của [opensense](https://codeberg.org/zushi/opensense) (dùng tay DualSense PS5 không dây qua Bluetooth trên PS4 đã jailbreak), phát triển và kiểm thử cho **PS4 firmware 14.02 + GoldHEN**.

## Tính năng đã hoàn thiện

- **Vá allowlist Bluetooth an toàn trên FW 14.02:** khớp ưu tiên theo độ lệch kiến trúc cố định của `bthid` (tránh ghi đè nhầm hằng số `PAGE_SIZE = 0x1000`), khôi phục chính xác 1-1 khi nạp lại qua cổng 9090.
- **Quét chỉ-đọc (`-DOS_CAPSCAN`) & Vá nâng giới hạn gói Bluetooth (`22 → 78 byte`):**
  - Tự động dò `bthid` context theo 3 tầng: địa chỉ `base + 0x2612550` (12.50–13.52), phân tích lệnh `MOV r64, [RIP + disp32]` ngay trong `.text` của `bthid`, và quét vùng lân cận `0x2610000..0x2614000`.
  - Cơ chế **tự lùi an toàn (fail-safe fallback):** nếu không xác minh đủ VID/PID/địa chỉ BT/capacity hợp lệ (`22/49/78`) hoặc nếu `/dev/bt` trả lỗi `0x802F3707`, tự động ngắt chiều gửi output và giữ tay chạy mượt ở chế độ cơ bản 10 byte (`0x01`), không làm đứt kết nối.
- **Rung, Lightbar RGB & Đèn người chơi P1–P4:** đồng bộ màu lightbar PS4 gán cho từng người chơi, hiển thị đúng vạch đèn DualSense cho P1 (`0x04`), P2 (`0x0A`), P3 (`0x15`), P4 (`0x1B`), kèm tự ngắt motor chống kẹt rung sau 4 giây.
- **Cảm biến chuyển động 6 trục (Gyro + Gia tốc kế + Quaternion 3D) & Touchpad đa điểm:**
  - Sửa đúng thứ tự trường ABI `ScePadData` trong `pad.h` của OpenOrbis `v0.5.4` (`vel` ở `0x1C` = gia tốc `g`, `acell` ở `0x28` = vận tốc góc `rad/s`, `quat` ở `0x0C` = hướng quaternion; loại bỏ lỗi tự xoay `-1.0 rad/s` khi đứng yên).
  - Tự động hiệu chuẩn độ trôi điểm 0 của gyro khi tay đặt yên (không gọi feature report `0x05` / ioctl `0x8010622F` gây kẹt `bthid` trên FW 13.x/14.x).
  - Kẹp biên tọa độ Touchpad về khung DS4 (`1920×942`) và chống dính phím `Share` khi nhả phím tắt (`Share + Down` = PS, `Share + Options` = Touchpad).
- **Hỗ trợ tối đa 4 tay DualSense cùng lúc (P1–P4) & Chống văng kết nối:**
  - Mỗi tay giữ một tay ảo DS4 riêng theo địa chỉ Bluetooth.
  - Khi đi xa mất sóng hoặc tắt tay tạm thời (`> 1.5 s`), tự động đưa cần/nút về trung tính và giữ slot người chơi trong `60 s` để bật lại là nhận đúng P1–P4 (tự vá lại capacity khi kết nối lại).
- **Báo mức pin & Trạng thái:** giải mã phần trăm pin (`0..100%`) và trạng thái sạc từ gói `0x31`, báo thông báo trên màn hình PS4 khi kết nối / sạc / pin yếu (`<= 15%`, `<= 5%`) và ghi tóm tắt (đã che 3 byte đầu MAC) vào `/data/GoldHEN/plugins/opensense-status.txt`.
- **Cơ chế bàn giao qua cổng 9090 (`opensense.run`):** nạp bản `.elf` mới đè bản cũ không cần khởi động lại PS4; khôi phục capacity gốc, hủy đăng ký `0x8004622C` và không bao giờ gọi `SYS_exit` làm sập `ScePartyDaemon`.

## 3 biến thể ELF để thử theo đúng quy trình an toàn

| File phát hành | Tác động lên Kernel (Ring 0) | Mục đích thử |
|---|---|---|
| `opensense-safe-noout.elf` / `-debug.elf` | Ghi allowlist VID/PID trong RAM. **Không đọc/ghi** bảng capacity. | Bản an toàn cơ sở (chế độ 10 byte `0x01`, hỗ trợ tới 4 tay, sửa lỗi trôi gyro & xung nút PS `120 ms`). |
| `opensense-capscan.elf` / `-debug.elf` | Ghi allowlist VID/PID; **CHỈ ĐỌC** cấu trúc context/link `bthid`. **Không ghi** capacity. | Dò và xác minh offset capacity trên FW 14.02, xuất `/data/GoldHEN/plugins/opensense-capscan.txt` + thông báo màn hình. |
| `opensense.elf` / `opensense-debug.elf` | Ghi allowlist VID/PID + **Ghi nâng capacity `22 → 78`** khi khớp đủ 4 điều kiện (khôi phục khi đóng). | Bản đầy đủ mọi tính năng: Rung, Lightbar, Đèn P1–P4, Gyro/Accel 3D, Touchpad, 4 tay, Báo pin & Tự lùi an toàn về 10 byte nếu không khớp. |

## Tự kiểm thử tự động không cần máy PS4 (`self-test`)

Cần [OpenOrbis PS4 Toolchain v0.5.4](https://github.com/OpenOrbis/OpenOrbis-PS4-Toolchain/releases/tag/v0.5.4) và LLVM 18 (`clang` + `ld.lld` + `llvm-readobj`):

```powershell
.\scripts\self-test.ps1 -Toolchain C:\path\to\OpenOrbis\PS4Toolchain
```

Script tự động biên dịch và chạy 3 bộ test C native trên máy tính (mô phỏng bộ nhớ kernel 48 MB của Orbis OS, `/dev/bt`, 4 tay ảo DS4, gói `0x01`/`0x31`, Gyro quaternion, pin, mất sóng/kết nối lại, bàn giao instance) đồng thời build cả 6 file `.elf` cho PS4 và kiểm tra bảng relocation bằng `llvm-readobj` (đảm bảo `0` PLT/GOT nhảy qua NULL trên GoldHEN).

## Build thủ công trên Windows

```powershell
# Bản đầy đủ tính năng:
.\scripts\build.ps1 -Toolchain C:\path\to\OpenOrbis\PS4Toolchain -Tag full

# Bản chỉ-đọc quét capacity cho FW 14.02:
.\scripts\build.ps1 -Toolchain C:\path\to\OpenOrbis\PS4Toolchain -Tag capscan -ExtraCFlags "-DOS_CAPSCAN"

# Bản an toàn không gửi output (chế độ cơ bản 10 byte):
.\scripts\build.ps1 -Toolchain C:\path\to\OpenOrbis\PS4Toolchain -Tag safe-noout -ExtraCFlags "-DOS_DIAG_NO_OUTPUT"
```

## Tự động nạp qua LAN sau mỗi lần bật PS4 (tùy chọn)

Do `plugins.ini` của GoldHEN chỉ nạp module `.prx`/`.sprx` (không tự nạp PIE `.elf` của BinLoader), có thể chạy script canh cổng 9090 trên PC cùng mạng LAN:

```powershell
.\scripts\watch-ps4.ps1 -Ip <IP của PS4> -File .\test\opensense.elf
```

## Cách gỡ hoàn toàn

Khởi động lại PS4 là `opensense` và mọi thay đổi trong RAM kernel biến mất hoàn toàn. Nếu muốn dọn sạch các file trạng thái trên ổ cứng PS4, dùng FTP xóa:
- `/data/GoldHEN/plugins.ini` (nếu không dùng plugin `.prx` nào khác)
- `/data/GoldHEN/plugins/opensense.elf`
- `/data/GoldHEN/plugins/opensense.run`
- `/data/GoldHEN/plugins/opensense-capscan.txt`
- `/data/GoldHEN/plugins/opensense-status.txt`
- `/user/temp/payload.*`

## Giấy phép và ghi công

0BSD, giống opensense — xem `opensense/LICENSE`. Ghi công phần lõi thuộc về zushi (opensense) và những người opensense ghi công: Diram1x, ChiricoG (OneFamily), Linux `hid-playstation.c`, shadPS4, OpenOrbis, GoldHEN.
