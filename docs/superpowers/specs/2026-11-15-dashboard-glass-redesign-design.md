# Dashboard: giao diện kính và bố cục gọn hơn — Design

Ngày: 2026-11-15 · Nhánh: `feat/dashboard-glass-redesign` · Phạm vi code: `dashboard/src`

## 1. Ý định

Dashboard hiện tại hiển thị quá nhiều thông tin cùng lúc và gây mất tập trung. Người vận hành
chỉ quan tâm hai thứ, theo đúng thứ tự:

1. **Trạng thái hệ thống:** xe đã ổn hết chưa, còn chỗ nào chưa ổn.
2. **Xe đang chạy thế nào.**

Đợt này làm hai việc: sắp xếp lại bố cục để hai thứ trên luôn ở trước mắt và mọi thứ khác lùi
về sau, đồng thời đổi lớp bề mặt sang phong cách kính mờ (glassy).

## 2. Mục tiêu, ngoài phạm vi, điều phải tránh

**Mục tiêu**

- Trang Overview trả lời được hai câu hỏi trên mà không phải cuộn (ở bề rộng ≥ 1160 px).
- Mỗi mẩu thông tin chỉ xuất hiện ở một nơi trong toàn bộ dashboard.
- Menu còn 5 mục: Overview, Manual control, Details, LiDAR, Settings.
- Phong cách kính nhất quán trên mọi trang, ở cả theme tối và theme sáng.
- Không tính năng nào đang chạy bị mất hoặc đổi hành vi.

**Ngoài phạm vi**

- Công cụ điều hướng trên bản đồ (nav goal, đặt pose, lưu bản đồ): là dự án kế tiếp, có design riêng.
- Mọi thứ ngoài `dashboard/src`: gateway ROS, firmware, API, `package.json`, cấu hình build.
- Nội dung bên trong iframe radar LiDAR (do bridge riêng phục vụ).
- Logic của Manual control: interlock, arm/disarm, lease lái xe, MediaPipe.
- Thêm thư viện mới. Kính làm bằng CSS thuần.

**Điều phải tránh (coi là thất bại dù code chạy được)**

- Màu trạng thái (xanh / vàng / đỏ) bị nhạt hoặc khó phân biệt trên nền kính.
- Hiệu ứng blur làm giật bản đồ, mô hình 3D hoặc khung camera.
- Một trường dữ liệu đang hiển thị nay không còn ở đâu cả.
- Thay đổi bất kì điều kiện an toàn nào.

## 3. Ràng buộc

- React 19 + Vite 7, CSS thuần theo token trong `src/styles/` (xem `tokens.css`). Giữ cách tổ chức này.
- Giữ font DM Sans và IBM Plex Mono, giao diện tiếng Anh, cơ chế theme `dark | light | system` trong `useTheme.ts`.
- Giữ các breakpoint hiện có: 1160 px (sidebar thu thành rail), 920 px (drawer), 720 px (điện thoại).
- Chữ trên nền kính đạt tương phản tối thiểu 4.5:1. Giữ `:focus-visible` và `prefers-reduced-motion` hiện có.
- Theo `AGENTS.md`: hai dấu cách, nháy kép, component `PascalCase`, commit theo Conventional Commits.

## 4. Các cách dựng đã cân nhắc

| Cách | Mô tả | Đánh đổi |
| --- | --- | --- |
| **1. Nền móng trước, trang sau (đã chọn)** | Claude dựng token kính, bề mặt kính dùng chung, khung ứng dụng và trang Overview. Sau đó Codex làm trang Details, áp kính cho Manual control, LiDAR, Settings và dọn dẹp, mỗi việc một worktree. | Codex phải chờ nền móng. Bù lại mọi trang theo một mẫu đã chạy thật, ít lệch phong cách và ít xung đột khi gộp. |
| 2. Codex làm hết theo spec | Claude chỉ review. | Phần khó nhất (kính đọc được trên hai theme, tương phản màu cảnh báo, hiệu năng blur) do bên ít ngữ cảnh nhất quyết định; nhiều agent cùng sửa `tokens.css` và `components.css` dễ xung đột. |
| 3. Chuyển sang Tailwind hoặc thư viện UI | Viết lại lớp style. | Loại: CSS hiện tại đã theo token gọn gàng; viết lại là thay đổi lớn mà không giải quyết vấn đề nào được nêu. |

Người dùng chọn cách 1.

## 5. Thiết kế

Trong mục này, **[đã chốt]** là quyết định của người dùng; **[Claude]** là quyết định của Claude,
người dùng có thể sửa khi đọc.

### 5.1 Ngôn ngữ kính

- **[đã chốt]** Theme tối: kính trên nền ánh sáng màu. Nền trang tối, có các vùng sáng mờ màu
  xanh lơ, tím và xanh lục; thẻ trong rõ, viền sáng mảnh, có bóng đổ.
- **[đã chốt]** Theme sáng: cùng ngôn ngữ, nền pastel, thẻ trắng trong.
- **[Claude]** Thêm token mới trong `tokens.css` cho cả hai theme: nền trang nhiều lớp, màu nền
  kính, viền kính, độ blur, bóng đổ, và một màu bề mặt "gần đặc". Các token màu hiện có
  (`--good`, `--warn`, `--bad`, `--series-*`, `--map-*`) giữ nguyên tên; chỉ chỉnh giá trị nếu
  cần để đạt tương phản.
- **[Claude]** Bo góc tăng từ 6 px lên khoảng 12 px cho thẻ, 8 px cho phần tử nhỏ.
- **[Claude]** Bề mặt kính áp cho: `Panel`, sidebar, thanh trạng thái, thông báo (`notice`).
- **[Claude]** Bề mặt gần đặc, không blur, áp cho mọi vùng vẽ liên tục: canvas bản đồ ROS,
  biểu đồ odometry, mô hình 3D, khung camera, iframe radar. Không đặt phần tử có
  `backdrop-filter` chồng lên các vùng này.
- **[Claude]** Không lồng blur: phần tử nằm trong một thẻ kính chỉ dùng lớp phủ màu trong suốt.
- **[Claude]** Dự phòng: khi trình duyệt không hỗ trợ `backdrop-filter`, hoặc người dùng bật
  `prefers-reduced-transparency`, thẻ chuyển sang nền đặc tương đương.

### 5.2 Khung ứng dụng

- **[đã chốt]** Menu 5 mục: Overview, Manual control, Details, LiDAR, Settings.
- **[Claude]** Sidebar giữ vị trí bên trái, giữ hành vi rail và drawer hiện có, giữ khối
  Source / Endpoint / Access ở chân.
- **[Claude]** Thanh trạng thái rút từ 5 ô xuống: tên trang, mô tả, **một viên trạng thái**, nút
  đổi theme. Viên trạng thái gộp kết nối, độ tươi dữ liệu và kết luận sức khoẻ:
  - đỏ khi mất kết nối, hoặc có lỗi/dừng ở mức `bad`;
  - vàng khi dữ liệu cũ, đang kết nối, hoặc có mục cần chú ý / chưa báo cáo; nhãn nêu số mục
    (ví dụ "2 need attention");
  - xanh "All OK" khi kết nối, dữ liệu tươi và mọi kiểm tra đều đạt.
  Bấm vào viên này sẽ mở trang Overview. Chi tiết đầy đủ vẫn có trong `title` và văn bản cho
  trình đọc màn hình như hiện nay.
- **[Claude]** Ở trang LiDAR, viên trạng thái giữ hành vi hiện có: hiển thị "LiDAR USB · Status
  shown in radar" với tông trung tính, vì trạng thái Wi-Fi/ROS không phản ánh kết nối LiDAR.
- `NoticeStack`, cơ chế giữ trang LiDAR sống khi đổi tab, và liên kết "Skip to main content"
  giữ nguyên hành vi.

### 5.3 Trang Overview (bố cục B)

**[đã chốt]** Hai cột:

```
┌──────────────────────┬───────────────────────────────────────┐
│ SYSTEM HEALTH        │                                       │
│ ● 2 of 10 need       │                                       │
│   attention          │         BẢN ĐỒ / VỊ TRÍ ROBOT         │
│ ● IMU   No gyro      │                                       │
│ ● Odom cal. Missing  │                                       │
│ ○ Heartbeat      OK  ├───────────────────────────────────────┤
│ ○ Motor driver   OK  │ Motion         Speed   Heading  Turn  │
│ …                    │ Strafing left  0.42    87°      0.0   │
└──────────────────────┴───────────────────────────────────────┘
```

- **Cột trái — System health [đã chốt]:** kết luận tổng ở trên cùng; mục chưa ổn nổi lên đầu
  và có màu; mục ổn nằm dưới và mờ đi.
  - **[Claude]** Nguồn dữ liệu là `evaluateRobotHealth` (`lib/robotHealth.ts`), không tạo mô
    hình sức khoẻ thứ hai. Thứ tự: mục `ok === false`, rồi `ok === null` (chưa báo cáo), rồi
    `ok === true`. Giá trị từng dòng lấy đúng như `DiagnosticsCard` đang hiển thị, cho cả nguồn
    ESP32 và ROS.
  - **[Claude]** Hai dòng đầu danh sách là kết nối và độ tươi dữ liệu, lấy từ
    `buildOperatorStatus`, vì đây là điều kiện tiên quyết để tin các dòng còn lại.
  - **[Claude]** Cuối danh sách có nhóm thông tin không tính vào kết luận: điện áp pin và tay
    cầm PS4. Hai mục này hiện chỉ có trong `StatusCards` và không được phép mất.
  - **[Claude]** Khi chưa có dữ liệu, giữ các trạng thái chờ hiện có ("Waiting for data",
    "Connecting to telemetry…").
- **Cột phải, trên — Bản đồ [đã chốt]:** `MapLocationCard` giữ nguyên chức năng (bản đồ ROS có
  pan, zoom, Fit, Center, bật/tắt LiDAR; hoặc biểu đồ odometry khi nguồn là ESP32).
- **Cột phải, dưới — dải chuyển động [đã chốt]:** trạng thái chuyển động bằng chữ, tốc độ,
  hướng, tốc độ quay.
  - **[Claude]** Tốc độ là độ lớn của (`vx`, `vy`) theo m/s; hướng là yaw của pose theo độ; tốc
    độ quay là `wz` theo rad/s. Nhãn chuyển động dùng lại `motionDisplayState` và giữ phân biệt
    commanded / measured như `MotionCard` hiện nay.
- **[Claude]** Bỏ khỏi Overview: `StatusCards`, `TelemetryCard`, `SpeedTrendCard`, mô hình 3D.
- **[Claude]** Responsive: dưới 920 px xếp một cột theo thứ tự health → bản đồ → dải chuyển động.

### 5.4 Trang Details

**[đã chốt]** Gộp Telemetry và Hardware thành một trang, chia nhóm rõ ràng.

- **[Claude]** Hai nhóm có tiêu đề, xếp dọc:
  - **Motion:** `MotionCard` (mô hình 3D), `TelemetryCard`, `CommandCard`, `SpeedTrendCard`,
    `PoseDetailCard`.
  - **Hardware:** `ImuCard`, `MotorDutyCard`, `EncoderCard`, `HardwareResourcesCard`.
- **[Claude]** `DiagnosticsCard` và `StatusCards` không còn được dùng ở trang nào: nội dung của
  chúng chuyển vào System health ở Overview. Xoá hai component này cùng CSS riêng của chúng sau
  khi xác nhận không còn nơi nào tham chiếu.
- **[Claude]** Khoá trang `telemetry` và `hardware` trong `navigation.ts` thay bằng `details`.

### 5.5 Manual control, LiDAR, Settings

**[Claude, người dùng đã đồng ý]** Chỉ đổi lớp áo: dùng token và bề mặt kính mới, giữ nguyên bố
cục, nội dung chữ và hành vi. Không sửa file `.ts`/`.tsx` nào của các trang này trừ khi cần đổi
tên class.

## 6. Đảm bảo không hỏng tính năng

- Chỉ sửa style và cách sắp xếp trang. Không sửa `services/`, `hooks/`, `lib/` (trừ khi thêm
  hàm thuần mới cho viên trạng thái hoặc dải chuyển động, có test kèm theo).
- Trước và sau mỗi bước, trong `dashboard/`: `npm test`, `npm run lint`, `npm run typecheck`,
  `npm run build` đều phải qua.
- Test mới: thứ tự sắp xếp và nội dung của System health cho cả hai nguồn; ánh xạ tông và nhãn
  của viên trạng thái; pin và tay cầm PS4 vẫn hiển thị; `NAV_ITEMS` có đúng 5 mục.
- Kiểm tra trong trình duyệt từng trang, cả hai theme, ở 375 / 768 / 1024 / 1440 px: không tràn
  ngang, chữ đọc được, menu drawer hoạt động, bản đồ pan/zoom được, trang LiDAR giữ phiên khi
  đổi tab.
- Đối chiếu danh sách trường dữ liệu trước và sau: mọi trường đang hiển thị vẫn có mặt ở đúng
  một nơi.
- **Chưa kiểm được trên máy phát triển:** chạy với xe thật và với gateway ROS thật. Cần người
  dùng thử sau khi gộp; ghi rõ điều này trong mô tả PR.

## 7. Phân công

- **Claude:** token kính và nền trang cho hai theme; bề mặt kính dùng chung và phương án dự
  phòng; sidebar và thanh trạng thái với viên trạng thái; trang Overview gồm System health và
  dải chuyển động.
- **Codex** (sau khi nền móng đã commit, mỗi việc một worktree): trang Details; áp kính cho
  Manual control; áp kính cho LiDAR và Settings; xoá component và CSS không còn dùng.
- **Claude** review, gộp và kiểm tra lần cuối.

## 8. Để người thực hiện tự quyết

- Tên và giá trị cụ thể của token kính, miễn đạt tương phản và các quy tắc ở 5.1.
- Tên component mới và cách tách file trong `components/` và `styles/`.
- Cách trình bày tiêu đề nhóm ở trang Details.
- Cách có dữ liệu mẫu để chụp ảnh kiểm tra khi không có robot (không commit dữ liệu giả vào
  đường chạy thật).

## 9. Ghi chú hiện trạng

- `OdometryCard` được export trong `components/cards/index.ts` nhưng không trang nào dùng; chỉ
  `useRobotTelemetry.test.ts` tham chiếu tới nó. Đây là code có từ trước; không xoá trong đợt
  này trừ khi người dùng yêu cầu.
