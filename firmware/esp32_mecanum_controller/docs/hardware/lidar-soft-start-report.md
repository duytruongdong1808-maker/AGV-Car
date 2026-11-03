# Cơ chế khởi động LiDAR LDS02RR

## Cấu hình

- Target mặc định: 5 Hz (300 RPM).
- START: 50% duty; tăng tuyến tính đến tối đa 80% trong 1000 ms nếu chưa có feedback hợp lệ.
- Packet tốc độ dương hợp lệ đầu tiên kết thúc ramp và seed lại I từ 50% (hoặc trần đã hiệu chuẩn thấp hơn).
- Sau đó dùng PID kín, không giữ cố định 80%. Kp=0.003, Ki=0.001, Kd=0; sample period 20 ms.
- Trần 80% áp dụng trong PID và callback PWM; ramp không tích lũy vào I.
- Conditional anti-windup không cộng I khi sai số đẩy đầu ra sâu hơn vào bão hòa.
- Thiếu feedback mới sau handoff: giữ đầu ra tới khi watchdog dừng; không tự khởi động lại ramp.
- Init/START/STOP reset trạng thái ramp. Các kiểm tra checksum, sequence, watchdog và STOP giữ nguyên.

`hello/status` bổ sung `speed_duty_ceiling`, `startup_duty`, `startup_ramp_ms`.
`max_duty=1.0` vẫn biểu diễn quyền bench để tương thích host; trần profile tốc độ là 0.8.

## Bằng chứng và phục hồi source

Bản triển khai trước đó đã pass 237/237 native test và build `s3_serial`.
Ngày 03/11/2026, người dùng xác nhận firmware đang chạy đúng ý và không yêu cầu thử phần cứng thêm.
Sau thao tác discard, phục hồi đúng nội dung 8 file source/test bằng đối chiếu Git blob hash với diff đã ghi nhận của bản trước; tài liệu wiring/vendor cũng được phục hồi.
Đưa riêng bản sửa lên đầu `origin/lidar-integration`; không mang các thay đổi Ubuntu/dashboard vào commit này.

Không suy ra thời gian ổn định thực tế từ test UART giả. Báo cáo này mô tả cơ chế; không đặt cam kết tốc độ đạt 5 Hz sau một thời gian cố định.
