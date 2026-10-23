> **LỊCH SỬ — không dùng cho firmware v8.** Cấu hình hiện tại là
> [Grove D3/D4 + TB6612 ngoài](lidar-d3-d4-tb6612.md). Nội dung bên dưới
> ghi lại các lần thử M4/A1 trước khi chuyển dây.

# LDS02RR — ORC M4/A1 (giắc A0–A1)

## Mapping

Nguồn mapping: [variant Yolo Uno chính thức của OhStem](https://github.com/AITT-VN/ohstem_arduino_board/blob/ccd4cfa1b8d610b8a4c8cbb8abafcec8bca2ddda/ohstem_esp32-3.0.4/variants/yolo_uno/pins_arduino.h)
ghi A7=GPIO14, A6=GPIO13; driver MDV2 dùng A7/A6 cho M4. Variant cục bộ cũ
gán sai GPIO8/7, nên feedback trước đây chỉ kiểm tra nhầm hai chân D5/D4.

- TX LiDAR → A1/GPIO2 trong giắc A0–A1, UART1 RX 115200 8N1; LiDAR RX để hở.
- A0 vẫn là GPIO1 theo pinout hãng. Phép nghe song song trên bộ dây thực tế
  nhận 18.085 byte ở A1/GPIO2 và 0 byte ở A0/GPIO1 trong 3 giây. Vì vậy v4
  dùng GPIO2 làm RX chính; GPIO1 chỉ nghe thụ động để chẩn đoán, không phát TX.
- Motor → M4; GPIO14 là chân PWM chiều dương, GPIO13 giữ duty zero khi chạy LiDAR.
- VCC cảm biến dùng 5 V phù hợp và GND chung, không lấy từ đầu ra motor M4.
- I2C GPIO11/12 tiếp tục phục vụ Motor Driver V2, PS4 và MPU6050.
- M3 GPIO5/4: LEDC timer0/channel0/1, 1 kHz/8 bit.
- M4 GPIO14/13: LEDC timer1/channel2/3, 10 kHz/11 bit. Không dùng analogWrite
  hoặc servo allocator trên các channel/timer đã dành riêng.
- PCNT unit0/channel0 chỉ đếm xung pad GPIO14; đây không phải đo RPM cơ học.
  Ở duty cố định 100%, raw LEDC là 2048, GPIO14 luôn HIGH nên PCNT 0 Hz là
  bình thường. Cấu hình hiện hành dùng PID, không ép fixed 100%; feedback PWM
  partial kiểm tần số xung, còn mức full-duty vẫn kiểm GPIO14 HIGH/GPIO13 LOW.

## Nguồn chưa được xác minh

M4 dùng nguồn chung pin danh định 7,4 V; chưa có bằng chứng motor chịu được
điện áp xung lớn nhất khi pin đầy. Calibration `kMeasuredLidarMaxDuty=0` vẫn
chưa được xác minh. `kLidarMotorBenchOverride=true` cho phép START thủ công.
Firmware `orc-lds02rr-7` dùng PID mặc định 5 Hz, khuyến nghị vận hành 5–6 Hz,
trần duty 100%, `motor_control=pid`, `max_duty=1.0` và
`motor_power_validated=false`. Đo fixed-full trước đó làm motor quay nhưng
không tạo đủ packet; lần thử PID 5 Hz trước đó không làm motor quay. V7 cần
xác nhận tốc độ và dữ liệu thật.
Bản diagnostic luôn cấm chạy motor. Không có
lệnh serial nâng trần hoặc probe. Đặt override=false để khóa lại.
Giới hạn 80% trong bench 5 V chỉ là trần phần mềm, không phải calibration ORC.

Để xác minh calibration thực cần ghi lại model/rating motor, điện áp pin lớn nhất, dạng xung
M4, cực tính/cách đấu giắc, dòng và duty thích hợp bằng phép đo/tài liệu phù hợp.
Không kết luận PWM duty nhỏ tự bảo đảm giới hạn điện áp đỉnh.
Nguồn 5 V cảm biến cũng cần được xác nhận
trên cổng cấp thực tế, không suy ra từ màu dây hoặc tên cổng analog.

## Ownership và dừng

Control task sở hữu UART, parser, PID và output motor; đọc tối đa 512 byte mỗi
chu kỳ 20 ms. Communications task nhận lệnh USB và xuất các frame JSON hoàn
chỉnh qua hàng đợi tĩnh. Một frame mới thay frame đang chờ và tăng bộ đếm drop.
STOP có cờ ưu tiên riêng, không bị chặn bởi FIFO đầy; không replay lệnh START cũ.

Đường LiDAR gửi thêm lệnh I2C M4 theo driver hãng: thanh ghi 16, mask 8,
speed 1000 khi START; chỉ bật PWM sau ACK bus. STOP luôn hạ hai chân trước
khi gửi speed 0; lỗi bus khóa RUN. `motor_bus_active` là lệnh đã được ACK,
`motor_bus_ok` là kết quả giao dịch gần nhất, không phải đo điện áp đầu M4.
Full hardware stop luôn thử bus STOP; lỗi STOP chỉ retry định kỳ để tránh
chiếm bus mỗi 20 ms. Đây là sửa tương thích API hãng; chưa chứng minh I2C
là nguyên nhân motor không quay trên board thực tế.

Arduino setup/USB HWCDC và tác vụ giao tiếp cùng chạy ở core0; control task
giữ core1. Cấu hình này tránh flush FIFO từ core khác lúc ISR USB đang ghi
trong Arduino-ESP32 2.0.17. Build có static assertion để giữ hai bên cùng core.

Dừng bánh xe do thiếu PS4/calibration không dừng scan. Full hardware stop,
driver/PWM fault, mất watchdog hoặc trễ control cycle sẽ dừng M4. Reconnect
driver/USB không tự chạy lại LiDAR. Ngưỡng packet/startup/speed từ bench nguồn
được giữ nguyên; lượt chạy USB dùng heartbeat host 4 s.

## Nút tròn PS4

- Bấm tròn một lần để bật; bấm lần nữa để dừng. Giữ nút không lặp lệnh.
- Sau boot hoặc reconnect phải có một packet hợp lệ báo đã thả nút trước
  khi lần bấm tiếp theo được nhận. Giữ nút khi watchdog dừng không tự chạy lại.
- Lượt chạy PS4 không cần USB/dashboard. Khi packet PS4 quá hạn 125 ms,
  control task dừng M4 trong chu kỳ kế tiếp (20 ms); reconnect không tự bật.
- Lượt chạy USB không phụ thuộc kết nối PS4. USB không gia hạn lượt chạy PS4;
  START khi đang RUN không đổi chủ điều khiển.
- STOP từ mọi nguồn ưu tiên hơn START, xóa lệnh khởi động đang chờ. Nút tròn
  cũng dừng được lượt chạy do USB khởi động; START đồng thời ưu tiên PS4.
- `hello/status` thêm `control_source`: `none`, `ps4` hoặc `usb`. Đây là
  nguồn lệnh, không xác nhận motor đã quay. Bản diagnostic vẫn cấm motor.

Nút tròn sử dụng cùng fixed 100%. Bật bằng PS4 không bỏ qua khóa
phần cứng, giao dịch M4, kiểm tra GPIO hoặc watchdog LiDAR. Dashboard giữ nguyên;
bridge USB hiện có vẫn có thể gửi STOP khi kết nối/ngắt kết nối.

## Bench và chế độ thử thủ công

1. Để motor LiDAR rời M4. Xác định đúng board/cổng và kiểm nguồn cảm biến.
2. Kiểm `hello/status` của firmware `orc-lds02rr-7` báo
   ORC_K2, RX2, PWM14, dir13, M4, `motor_power_validated=false`,
   `motor_bench_override=true`, `motor_control=pid`, `target_hz=5`, `max_duty=1.0`.
3. Kiểm M4 đứng yên/đầu ra STOP sau boot (`duty_raw=0`). START hiện có thể
   chạy PID mặc định tới 5 Hz; có thể đặt target 5–6 Hz. Trần PWM 100%.
   Chỉ người dùng chủ động thử sau khi đấu đúng. Đây không phải bảo đảm motor
   chịu được xung pin. Đối chiếu bằng đo điện thật.
4. Lưu ý UART 115200 baud 8N1 truyền tối đa khoảng 11.520 byte/giây. Scan đủ
   cần 90 × 22 byte; 6 Hz cần 11.880 byte/giây nên có thể thiếu packet và không
   bảo đảm đủ 360 điểm. Firmware tự dừng nếu ít nhất ba packet đo mới báo trên
   6,5 Hz trong 300 ms; đây là ngưỡng bảo vệ phần mềm, không phải thông số motor.
   Kiểm đường dừng, polarity, dòng và tương thích nguồn trước calibration.

Firmware v3 sửa mapping M4 từ GPIO8/7 trước đây sang GPIO14/13 đúng chân vật lý.
Firmware v4 dùng RX2/PWM14/DIR13; firmware v5 thử PID mục tiêu 5 Hz; firmware
v6 thử fixed100 và thêm packet diagnostics. Sau đó có yêu cầu thử mục tiêu 7 Hz;
nguồn firmware v7 ban đầu vẫn đặt mặc định 5 Hz. Firmware v1/v2 dùng sai
chân M4; v3 dùng RX1 không khớp dây TX hiện tại, nên đều cần nâng cấp.

Các target đo nguồn/DHT20/ánh sáng cũ đã được bỏ theo yêu cầu. Giữ các log và
artifact lịch sử; chúng không xác minh nguồn phần cứng hiện tại.

## Lịch sử kiểm tra và bản v7 hiện tại

- Ngày 2026-10-16: đã nạp v5 lên COM5 và đọc lại app khớp; bootloader,
  partition, NVS và OTA metadata không đổi. Boot `STOP`, raw duty 0,
  `control_source=none`, `motor_control=pid`, `target_hz=5` đã được xác nhận.
- Kiểm tra phần mềm: native 182/182; ba build `s3_serial`, `s3_diagnostic`,
  `s3_wheel_test`; host 90 pass/1 ROS skip trên Windows; dashboard 97 test,
  lint và build đều đạt.
- Baseline v4 fixed 100% có frame 8,05–9,86 Hz, chỉ 6–27 điểm hợp lệ và
  thiếu 33–46/90 packet. Đây là dữ liệu thật, chưa phải scan ổn định.
- Lần thử v5 trước khi sạc không nhận byte UART; watchdog startup đã dừng
  sau 7 giây. Chưa xác nhận được tốc độ thực hoặc chất lượng scan v5.

- v6 đặt fixed 100% lại theo yêu cầu và bổ sung số đếm raw cờ invalid/strength,
  khoảng cách 0, mẫu đọc dùng được (không cờ, khoảng cách khác 0), chuyển index,
  index sai, trùng và lùi. Các số đếm này chỉ chẩn đoán packet CRC hợp lệ;
  thuật toán CRC, thứ tự packet và lọc điểm không bị nới lỏng.

- Bản sửa v6 cuối đã nạp và đọc lại khớp; boot STOP/raw0 được xác nhận.
  Native 187/187 và ba build firmware đạt; host 96 pass/1 ROS skip trên Windows.
- Packet sai header/index và bốn point callback đi kèm bị bỏ cùng nhau,
  tránh làm hỏng frame đang ghép. `valid_packets` là số packet qua checksum;
  `measurement_packets` còn yêu cầu đủ 22 byte, header FA và index A0–F9.
  Cờ invalid/strength và số mẫu usable chỉ tính trên packet đo đúng index.
- Deadline 20 ms vẫn được kiểm tra ở từng chu kỳ. Sau lỗi, lần START mới có
  thể được nhận khi chu kỳ hiện tại khỏe; tổng số lần lỗi từ lúc boot vẫn
  được giữ để chẩn đoán và không tự khởi động lại LiDAR.
- Lượt thử cuối 10 giây tại pin telemetry khoảng 7,4 V: 80.136 byte UART,
  3.588 packet qua checksum, 3.215 packet đo đúng index, 19 frame và tối đa
  22 điểm hợp lệ/frame. Frame chỉ có 30–51/90 packet, chưa có frame đầy đủ;
  tốc độ báo từ packet đo đúng index lên tới 12,587 Hz. Motor đã được dừng.
- Người dùng sau đó đề nghị thử PID 7 Hz vì 5 Hz không kéo motor. Yêu cầu này
  chưa được xác minh trên hardware; nguồn v7 ban đầu vẫn có mặc định 5 Hz.
- Cập nhật phần mềm hiện tại giữ nguyên nhận diện tương thích `orc-lds02rr-7`,
  đặt mặc định 5 Hz và khuyến nghị target 5–6 Hz. Giới hạn UART vẫn có thể làm
  scan 6 Hz thiếu packet. PID chỉ nhận tốc độ từ packet CRC hợp lệ có index
  `0xA0..0xF9`; parser giữ tối đa hậu tố 21 byte để đồng bộ lại sau packet lỗi.
  Tự dừng sau ba packet đo mới báo trên 6,5 Hz trải qua ít nhất 300 ms. Đây là
  ngưỡng phần mềm, không phải thông số motor. Các thay đổi này chưa được nạp
  hoặc thử trên phần cứng; cấu hình trần duty bench và trạng thái calibration giữ nguyên.
- Đây là cải thiện đường ghép dữ liệu, chưa chứng minh LiDAR lấy đủ dữ liệu.
  [Roborock](https://github.com/Roborock-OpenSource/Cullinan#lds-distance-measurement-system)
  mô tả subsystem LDS ở 5 Hz, 1.800 mẫu/giây, UART 115200 8N1. Thông số của
  board Cullinan không phải xác minh điện áp motor rời hiện tại. Giữ 100%
  liên tục không bảo đảm tốc độ phù hợp; bước đề 100% rồi điều tốc hoặc nguồn
  motor phù hợp cần thử riêng khi người dùng chọn, không tự đổi chế độ.
- `valid_packets` đếm callback qua CRC; `measurement_packets` chỉ đếm packet
  đủ 22 byte, có index tiến hợp lệ và tốc độ dương. `zero_speed_packets` đếm
  packet CRC hợp lệ báo RPM 0; chúng không phải packet checksum lỗi và không
  đổi PID, baseline index, watchdog hoặc điểm scan. Modulo-90 delta 1–44 là tiến;
  delta45 bị coi là mơ hồ, delta46–89 là lùi. Packet invalid/malformed không
  thay baseline index cuối được chấp nhận; baseline chỉ reset ở init/start/stop.
  Bộ đếm raw invalid/strength/zero/usable tiếp tục tính trên packet CRC hợp lệ
  có index trong miền, kể cả packet trùng/lùi. Packet trùng/lùi tăng bộ đếm
  sequence riêng nhưng không cập nhật PID, gia hạn watchdog hoặc đưa điểm vào
  scan. PID dùng mỗi speed sample mới tối đa một lần khi đủ sample period; mất
  packet thì giữ duty khởi động đã giới hạn cho tới watchdog. CRC vẫn nghiêm
  ngặt; gap hợp lệ để unknown, không nội suy.

Sau khi sạc pin và bật nguồn hub:

1. Mở dashboard chính, tab LiDAR, chọn COM5 rồi Kết nối nếu chưa kết nối.
   Kiểm tra firmware `orc-lds02rr-7` và PID mục tiêu mặc định 5 Hz; khuyến nghị
   vận hành 5–6 Hz khi motor phù hợp. Ở 6 Hz có thể nhận scan thiếu packet.
2. Bấm START, quan sát khoảng 10 giây. Trong **Chi tiết kết nối**, RX,
   accepted measurement, usable reading và frame cho biết từng tầng dữ liệu.
   Kiểm tra tốc độ đo được và chất lượng frame; PID đặt mục tiêu 5 Hz.
3. Bấm **Dừng motor** và xác nhận đứng yên. Thử riêng PS4: thả nút tròn
   trước, bấm một lần để bật, một lần nữa để dừng; giữ nút không lặp.
4. Nếu motor quay nhưng RX không tăng, kiểm tra nguồn cảm biến và TX vào
   A1/GPIO2. Nếu RX tăng nhưng nhiều điểm lỗi/thiếu, giữ log để kiểm tra tiếp;
   không coi điểm lỗi là vật cản hoặc nội suy thành điểm hợp lệ.
