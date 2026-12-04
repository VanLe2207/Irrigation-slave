# Irrigation 8OUT slave

ESP32-S3 slave cho master ESP32-P4. S3 giữ liên động bơm và van, lấy mẫu ADS1115
và trả trạng thái I/O qua Modbus RTU. Lịch tưới, kịch bản, hẹn giờ, kết nối mạng
và đồng bộ Demeter thuộc firmware P4.

## Build và nạp

```text
pio run -e irrigation-slave
pio run -e irrigation-slave -t upload
```

Lần đầu chuyển từ firmware cloud, dùng lệnh upload đầy đủ để ghi cả bootloader và
bảng phân vùng factory. Dùng UART0 qua USB–UART để nạp và xem log 115200 baud.
GPIO19 và GPIO20 được dùng cho relay trên board này.

## RS-485

UART2, TX GPIO17, RX GPIO18, 9600 baud, 8N1, slave ID 1. Bản mặc định dùng
transceiver tự đổi chiều. Nếu board điều khiển DE/RE bằng GPIO, xác nhận chân
thực tế và đặt `RS485_DE_RE` trong `main/IrrigationBoardPins.hpp`.

Các địa chỉ bên dưới là offset Modbus bắt đầu từ 0. Mỗi thanh ghi là 16 bit.
Coil và DI được đóng gói theo bit, với địa chỉ đầu tiên ở bit thấp nhất.
Slave nhận yêu cầu unicast. Broadcast được bỏ qua.

| FC | Offset | Giá trị |
| --- | ---: | --- |
| 01 | 0–7 | Đọc ngõ ra van 1–6, bơm và còi. |
| 02 | 0–7 | Đọc mức logic DI1–DI8, tương ứng GPIO 1, 2, 3, 4, 5, 6, 15, 16. |
| 05, 15 | 0–5 | Ghi yêu cầu bật hoặc tắt van 1–6. Bơm và còi chỉ đọc qua FC01. |
| 06 | 1 | Ghi 1 để xóa lỗi khi quá trình dừng đã hoàn tất. |
| 04 | 4 | Đọc 1 thanh ghi áp suất theo đơn vị 0,01 bar. `0xFFFF` khi không có số đo hợp lệ. |

Mặt nạ đầu ra phản ánh mức firmware ghi thành công, chưa có phản hồi tiếp điểm
relay. DI và áp suất hiện dùng để giám sát. Liên động dựa vào mưa, lỗi bơm và
ngưỡng áp suất chỉ được bật sau khi xác nhận dây, mức tác động và ngưỡng.

## Luồng điều khiển cho P4

1. Đọc ngõ ra qua FC01, đầu vào số qua FC02 và áp suất qua FC04. Khi còi báo
   lỗi, xử lý nguyên nhân rồi gửi FC06 ghi 1 vào offset 1 sau khi slave dừng.
2. Dùng FC15 ghi cả 6 coil về OFF từ offset 0 trước lần chạy đầu tiên và sau
   khi khôi phục giao tiếp. Khi chạy, dùng FC15 gửi lại toàn bộ 6 coil mong
   muốn mỗi giây. Lệnh đọc và
   lệnh xóa lỗi không gia hạn lệnh điều khiển.
3. Slave đợi 5 giây sau khi mở van rồi mới bật bơm. Khi đổi vùng đang bơm,
   slave tắt bơm, giữ các van cũ 5 giây, sau đó chuyển sang vùng mới và chờ
   mở van trước khi bật lại. Trong thời gian giữ van, slave nhận mặt nạ đã
   chấp nhận hoặc mặt nạ 0. Yêu cầu vùng khác trả exception `06` (busy).
4. Sau 3 giây không có lệnh ghi coil được chấp nhận, slave hủy lệnh tưới, tắt bơm,
   đóng van sau thời gian giữ và yêu cầu FC15 ghi cả 6 coil OFF trước lệnh chạy mới.
   Nếu bơm chưa bật, slave đóng van ngay.
