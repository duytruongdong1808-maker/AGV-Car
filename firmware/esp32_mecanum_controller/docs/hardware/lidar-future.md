# LiDAR future hardware note

LiDAR chưa được coi là phần cứng đã xác nhận của firmware ORC K2. Không
hardcode GPIO dự đoán hoặc khởi tạo LiDAR UART trong runtime cho đến khi wiring
được xác nhận trên phần cứng thật.

Nếu sau này LD19/LD06 được nối vào ORC Hub, một lựa chọn dự kiến là D3
(`GPIO6`) làm UART RX, với TX của LiDAR nối vào RX của ESP32. Đây chỉ là phương
án dự kiến, không phải wiring đã được xác nhận.

Với kiến trúc ROS 2 + SLAM + Nav2, một phương án khác thường sạch hơn là nối
LiDAR qua USB-UART vào SBC/laptop chạy ROS 2. ROS 2 khi đó nhận trực tiếp
`/scan`, còn ESP32 chỉ xử lý motor, encoder, IMU và command interface.

Repository chưa chọn mặc định một trong hai kiến trúc này. Chỉ thêm wiring,
runtime initialization, hoặc thay đổi `hardware_map.h` sau khi phần cứng cụ
thể đã được xác nhận.
