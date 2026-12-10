# opensense-ps4-1402

Bản sửa của [opensense](https://codeberg.org/zushi/opensense) (tay DualSense qua Bluetooth trên PS4 đã jailbreak), thử trên **PS4 firmware 14.02 + GoldHEN**.

Thư mục `opensense/` là mã nguồn opensense (commit đầu tiên của repo là bản gốc nhánh `master`, chưa sửa gì, để dễ xem diff).

## Đã sửa gì so với bản gốc

| Vấn đề | Nguyên nhân | Sửa |
|---|---|---|
| Hiện màn chọn profile nhưng bấm nút không ăn, ~20 s sau tay ảo bị gỡ | Lệnh rung/đèn (output report 0x31, 78 byte) bị driver Bluetooth của PS4 từ chối (`0x802F3707`) vì giới hạn mỗi kết nối 22 byte; ngay sau đó tay ngừng gửi input | Build với `-DOS_DIAG_NO_OUTPUT`: không gửi output report. Tay chạy ổn ở chế độ cơ bản (report 0x01, 10 byte) |
| Muốn thử bản mới phải khởi động lại PS4 | Bản cũ vẫn giữ `/dev/bt` | Cơ chế bàn giao: mỗi bản ghi id vào `/data/GoldHEN/plugins/opensense.run`; bản cũ thấy id khác thì gỡ tay ảo, đóng `/dev/bt` rồi đứng yên |
| Khó chẩn đoán | Bản DEBUG chỉ log khi lỗi | Bản DEBUG thêm thông báo `OpenSense diag: ...` trên màn hình và thống kê kết nối mỗi 5 s trong klog |

## Hạn chế hiện tại

- **Không có rung, lightbar, gyro, touchpad.** Cần nâng giới hạn 22 → 78 byte trong `bthid` của kernel. OneFamily có bản vá này nhưng chỉ kiểm chứng tới FW 13.52; địa chỉ cho 14.02 chưa tìm ra.
- **GoldHEN không tự nạp `opensense.elf` từ `plugins.ini`** trên máy thử, nên phải gửi qua bộ nạp payload (cổng 9090) sau mỗi lần jailbreak.
- Một tay cầm.

## Build (Windows, không cần make)

Cần [OpenOrbis PS4 Toolchain](https://github.com/OpenOrbis/OpenOrbis-PS4-Toolchain/releases) (đã dùng v0.5.4) và LLVM (đã dùng 18.1.8, `winget install LLVM.LLVM --version 18.1.8`).

```powershell
.\scripts\build.ps1 -Toolchain C:\path\to\OpenOrbis-PS4-Toolchain -Tag stable -ExtraCFlags "-DOS_DIAG_NO_OUTPUT"
```

Ra `build\stable-<thời gian>\opensense.elf` và `opensense-debug.elf`.

## Chạy

1. Bật PS4, chạy jailbreak/GoldHEN, bật BinLoader (cổng 9090) trong cài đặt GoldHEN.
2. Gửi payload:
   ```powershell
   .\scripts\send-payload.ps1 -Ip <IP của PS4> -File .\build\stable-...\opensense.elf
   ```
3. Chờ thông báo *"OpenSense daemon is ready"*, ghép DualSense (giữ PS + Create) trong Settings > Devices > Bluetooth Devices nếu chưa ghép, rồi bấm PS.

Gỡ: khởi động lại PS4 (opensense chỉ chạy trong RAM). Bản vá allowlist kernel cũng mất khi khởi động lại.

## Cảnh báo

Payload này chạy code ring 0 và sửa bộ nhớ kernel (allowlist Bluetooth) cho tới khi khởi động lại. Dùng trên máy của bạn, tự chịu rủi ro.

## Giấy phép và ghi công

0BSD, giống opensense — xem `opensense/LICENSE`. Toàn bộ công lao phần lõi thuộc về zushi (opensense) và những người opensense ghi công: Diram1x, ChiricoG (OneFamily), Linux `hid-playstation.c`, shadPS4, OpenOrbis, GoldHEN.
