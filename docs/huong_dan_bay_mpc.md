# Hướng dẫn bay thử MPC: setpoint và tracking (solo3)

Hai bài test, làm theo thứ tự:

1. **Setpoint**: MPC đưa Solo tới một điểm cố định (5 m phía trước). Kiểm tra cả chuỗi
   GPS → MPC → lệnh vận tốc trước khi có robot.
2. **Tracking**: MPC bám theo AprilTag (id 1, 17.2 cm) dán trên robot.

Cần 2 người: **pilot** cầm tay khiển (cất cánh, hạ cánh, lấy lại quyền) và **người chạy laptop**
(teleop + script). MPC chỉ điều khiển khi đang bay; cất cánh và hạ cánh luôn do pilot.

---

## 0. Chuẩn bị (cả hai test)

**Ở nhà, trước khi ra sân**
- Nếu có sửa code, deploy rồi kiểm tra: `bash scripts/deploy_pi.sh pi@10.42.0.1`
  (Pi không có internet; deploy chỉ chép code và build lại, không cài gì thêm).
- Sạc pin Solo, pin Pi, tay khiển, laptop.
- Test tracking: tag id 1 (17.2 cm) dán **phẳng, mặt in lên** trên robot, tâm tag ở
  giữa robot. Xoay hướng nào cũng được. Không bọc nilon/giấy bóng (lóa).

**Ở sân**
- Chỗ trống, không vật cản trong ~5 m quanh điểm cất cánh và trên đường bay.
- Bật Solo + tay khiển + Pi. Laptop nối Wi-Fi của Pi (Pi = `10.42.0.1`).
- Container trên Pi tự chạy sensors (LiDAR + camera + apriltag) và bridge khi Pi khởi động.

**Mở teleop trên laptop** (một terminal riêng, để mở suốt buổi):
```bash
bash scripts/teleop_laptop.sh
```
Dòng trạng thái phải có `link=OK`, mode, `alt=`, `obs=` (LiDAR) và `tag=` (camera).
`link=LOST` hoặc `obs=NO-LIDAR` → xem mục 4 trước khi bay.

**Lấy lại quyền điều khiển bất cứ lúc nào** (nhớ trước khi bay):
- Laptop: bấm **SPACE** (hoặc `x`, hoặc phím di chuyển) → MPC tắt ngay, Solo hover.
- Tay khiển: bấm **Fly** (Solo sang LOITER) → MPC tự nhả, pilot lái tay.
- Nếu Wi-Fi rớt quá 0.5 s, bridge tự cho hover.

---

## 1. Test setpoint

### 1.1 Khởi động MPC (Solo dưới đất, DISARM)
1. Đặt Solo trên đất, **mũi hướng về phía muốn làm "phía trước"** (trục +y của bản đồ MPC).
2. Laptop, terminal thứ hai:
   ```bash
   bash scripts/mpc_pi.sh start          # = start setpoint
   bash scripts/bag_pi.sh start          # nên ghi bag
   ```
3. Giữ Solo **đứng yên, disarm** cho tới khi hiện `world origin latched` rồi `ready: ...`
   (cần GPS fix: chỉ được ngoài trời). Lần đầu sau khi bật Pi có thể mất ~1 phút.

### 1.2 Bay
1. Pilot cất cánh bằng tay khiển lên **1.0-3.5 m**, giữ hover ổn định.
2. Teleop: bấm `G` (GUIDED). Kiểm tra dòng trạng thái: `GUIDED ARMED`, `MPC off ...`.
3. Bấm `p`, nhập `0 5` (5 m về phía trước, theo hướng mũi lúc đặt trên đất). `sp=5.0m`.
4. Bấm `m` → `MPC ON tracking`. MPC giữ **đúng độ cao lúc bấm m** và bay tới điểm, tối đa 0.5 m/s.
5. Theo dõi `sp=` giảm dần về ~0; tới nơi Solo hover tại chỗ.
6. (Tuỳ chọn) `p` → `0 0` để giữ tại chỗ, hoặc `p` → `0 5` lần nữa để bay tiếp 5 m.
7. Xong: SPACE (lấy lại quyền) → pilot hạ cánh.

### 1.3 Kết thúc
```bash
bash scripts/bag_pi.sh stop
bash scripts/mpc_pi.sh stop           # sau khi đã hạ cánh
bash scripts/bag_pi.sh fetch          # chép bag về laptop (runs/bags/)
```
Log MPC trên Pi: `~/solo_ros/runs/mpc/<ngày_giờ>/`.

---

## 2. Test tracking (bám robot)

Mở thêm RViz trên laptop (terminal riêng) để nhìn ảnh camera và tag:
```bash
bash scripts/view_laptop.sh
```

Chọn độ cao trước, **phải start đúng loại**:

| Lệnh | Độ cao nên bay | Khi nào dùng |
|---|---|---|
| `start track` | ~2.5 m | thử trước; chịu được robot rẽ gấp |
| `start track2m` | ~2.0 m | robot tăng tốc từ từ, rẽ nhẹ |

Không có điều kiện độ cao để bấm `m` (chỉ cần trên 0.5 m); MPC **giữ nguyên độ cao lúc bấm `m`**
(không tự leo/hạ). Độ cao trong teleop (`alt=`) là từ barometer, ngoài trời có thể trôi vài chục
cm; người chạy laptop tự kiểm tra tag trong RViz (`bash scripts/view_laptop.sh`: ảnh camera có
viền xanh + số id trên tag thấy được, dòng chữ góc trái `TAG ids=1` hoặc `TAG -` màu đỏ
khi mất tag; xử lý trên laptop, không thêm tải cho Pi) và teleop (`TAG ... h=` = độ cao thật từ camera tới mặt tag).

**Phơi sáng camera (ngoài trời, làm trước khi cho robot chạy).** Camera tự động đo sáng theo cả
ảnh (phần lớn là cỏ tối) nên tờ A4 trắng bị cháy sáng, tag nhạt hoặc không nhận (buổi 14/12).
Mặc định giờ là phơi sáng tay **15** (1.5 ms, chọn khi nắng trên cỏ 23/12). Trời râm/mây hoặc ảnh
quá tối thì tăng, trong nhà thì về 0 (tự động). Khi drone đã ở trên robot, chỉnh từ laptop và nhìn RViz:
```bash
bash scripts/camera_exposure.sh 30     # 3.0 ms; nắng 10-30, râm/mây 50-200; 0 = tự động (số âm cũng = tự động)
```
Chọn giá trị mà nền trắng của tag không cháy, ô đen rõ, RViz hiện `TAG ids=1` liên tục (không
chập chờn). Giá trị chỉ giữ tới khi sensors khởi động lại; giá trị tốt thì ghi vào
`ros2_ws/src/solo_bridge/config/camera.yaml` rồi deploy.

Robot: **tối đa 0.3 m/s**, khởi động êm (tăng tốc từ từ), tránh rẽ gắt khi đang chạy nhanh
(nhất là ở 2.0 m).

### 2.1 Khởi động MPC (Solo dưới đất, DISARM)
1. Đặt Solo trên đất, mũi hướng "phía trước". Robot đứng yên cạnh đó.
2. Laptop:
   ```bash
   bash scripts/mpc_pi.sh start track    # hoặc: start track2m
   bash scripts/bag_pi.sh start
   ```
3. Giữ Solo đứng yên tới khi hiện `world origin latched` và `ready: ...`.

### 2.2 Bay
1. Pilot cất cánh lên độ cao bay (~2.5 m, hoặc ~2.0 m với `track2m`).
2. Pilot đưa Solo **lên phía trên robot đang đứng yên**, tới khi teleop hiện
   `TAG fwd=... right=... ids=1` (thấy tag). `fwd`/`right` là vị trí tâm tag so với
   tâm ảnh (m), càng gần 0 càng tốt.
3. **Chỉ khi teleop đang hiện `TAG fwd=...`**: `G` (GUIDED) → `m`. Teleop hiện `MPC ON tracking`.
   Kiểm tra `h=` gần độ cao muốn bay (~2.3 m với `track`, ~1.8 m với `track2m`: `h` tính từ
   thân drone tới mặt tag, robot cao bao nhiêu thì trừ đi bấy nhiêu).
   `m` **không** kiểm tra tag: bấm khi
   chưa thấy tag thì MPC không có mục tiêu và Solo chỉ hover (`expired_command`).
4. **Chờ vài giây** cho drone canh tag vào giữa ảnh (`fwd`, `right` về gần 0), **sau đó mới cho
   robot chạy**.
5. Cho robot chạy chậm, đều (≤ 0.3 m/s). Theo dõi teleop:
   - `TAG - (...)`: đang mất tag. MPC bay về phía vị trí dự đoán của robot vài giây; nếu sau
     **8 s** vẫn không thấy lại, MPC dừng và Solo **hover tại chỗ**. Khi đó dừng robot, SPACE,
     pilot đưa Solo lại phía trên robot rồi bấm `m` lại.
6. Dừng robot, chờ drone đứng yên phía trên. SPACE → pilot hạ cánh.

### 2.3 Kết thúc
Giống setpoint (mục 1.3). Trạng thái tag lúc đang chạy: `bash scripts/mpc_pi.sh status`.

### 2.4 Tracking có vật cản (làm sau khi 2.2 đã chạy ổn không vật cản)

Drone tự né vật cản do LiDAR thấy, trong lúc vẫn bám robot. Không cần lệnh hay config riêng:
vẫn `start track` / `start track2m`, các bước bay như mục 2.2.

**LiDAR chỉ quét một mặt phẳng ngang ở độ cao của drone**, tầm ~3 m. Vì vậy:
- Vật cản phải **cao hơn độ cao bay** (cột, cây, cọc dựng đứng cao ≥ 3 m). Vật thấp (hộp, ghế,
  người ngồi) drone không thấy, mà cũng không cần né vì drone bay qua phía trên.
- Robot tự đi vòng qua vật (drone không lái robot). Drone thấy vật thì vòng sang phía kia,
  giữ cách mặt vật ≥ ~0.6 m, nên trong lúc vòng robot sẽ lệch khỏi tâm ảnh.
- Trước khi cho robot chạy: drone đứng trên robot, teleop `obs=` phải hiện đúng khoảng cách tới
  vật (khi vật trong vòng 3 m).

Kết quả sim (robot chạy thẳng 0.3 m/s, cột bán kính 0.15 m; "lệch" = khoảng cách từ đường robot
chạy tới tâm cột):

| Độ cao | Cột lệch khỏi đường robot | Thấy tag | Drone cách mặt cột | Kết quả |
|---|---|---|---|---|
| 2.5 m | 0.7 m | 100% | 0.78 m | ổn |
| 2.5 m | 0.4 m | 100% | 0.61 m | ổn, robot lệch tới ~0.65 m khỏi tâm ảnh |
| 2.0 m | 0.4 m | 92% | 0.59 m | mất tag ngắn lúc vòng qua cột, qua cột thì bám lại |

Khuyến nghị:
- Bay **2.5 m (`start track`)** khi có vật cản.
- Lần đầu: đặt cột cách đường robot **≥ 0.7 m**, robot chạy thẳng, chậm. Ổn rồi mới đưa gần
  hơn (0.4 m). Với 2.0 m giữ ≥ 0.7 m.
- Không để robot đi ngay sát/chạm cột: drone không thể vừa ở trên robot vừa cách cột 0.6 m,
  sẽ mất tag.
- Trong lúc vòng: `ids=` còn ít tag (ví dụ chỉ 2,3) là bình thường. `TAG -` kéo dài hoặc
  `obs=` < 0.5 m → **SPACE**.
- Mới thử trong sim, chưa bay thật: pilot luôn sẵn sàng bấm Fly.

---

## 3. Khi nào phải lấy lại quyền ngay (SPACE hoặc nút Fly)

- Solo bay về hướng không mong muốn, hoặc lắc mạnh, hoặc xuống thấp bất thường.
- Gió mạnh làm Solo trôi, teleop báo `tracking_error` liên tục.
- Có người/vật đi vào vùng bay. MPC né vật cản từ LiDAR (mới thử trong sim, xem mục 2.4):
  test setpoint / tracking không vật cản: `obs=` < 1.5 m là phải can thiệp; test có vật cản
  (2.4): `obs=` < 0.5 m.
- Tracking: robot sắp ra khỏi sân / sắp đâm vào vật.

MPC tự cho Solo **hover** (teleop vẫn `MPC ON` nhưng lý do khác `tracking`) khi:

| Lý do (`MPC ON <lý do>`) | Ý nghĩa | Làm gì |
|---|---|---|
| `tracking` | Đang chạy bình thường | — |
| `expired_command` | MPC không gửi lệnh mới (mất tag quá 8 s, hoặc controller lỗi) | SPACE, xem `mpc_pi.sh log` |
| `tracking_error` | Solo lệch > 1.5 m so với quỹ đạo MPC (gió, GPS nhảy) | SPACE, pilot giữ |
| `outside_geofence` | Ra ngoài sân 50×50 m quanh điểm cất cánh | SPACE, đưa về |
| `stale_pose` | Mất vị trí GPS từ bridge | SPACE, hạ cánh |
| `disabled_flight_state_changed` | Mode đổi (pilot bấm Fly, LAND, ...) → MPC đã nhả | Pilot đang lái |

---

## 4. Sự cố thường gặp

| Hiện tượng | Nguyên nhân / cách xử lý |
|---|---|
| `mpc_pi.sh start`: "the Solo is armed" | Origin phải lấy khi Solo dưới đất. Hạ cánh, disarm, start lại. |
| Không hiện `world origin latched` | Chưa có GPS fix (trong nhà, gần nhà cao). Ra chỗ thoáng, chờ. |
| "already running" | `bash scripts/mpc_pi.sh stop` rồi start lại. |
| `m` bị từ chối | Đọc thông báo: chưa GUIDED/armed, độ cao ngoài khoảng, chưa có origin. |
| `link=LOST` trong teleop | Laptop mất Wi-Fi Pi, hoặc bridge không chạy. Kiểm tra Wi-Fi; trên Pi: `runs/autostart/bridge.log`. |
| `obs=NO-LIDAR` / `tag=-` | sensors không chạy: xem `runs/autostart/sensors.log` trên Pi. |
| `TAG - (tag not in view)` khi đang ở trên robot | Tag bị lóa/che, hoặc quá thấp/quá cao. Nhìn ảnh: `bash scripts/view_laptop.sh` (RViz). Nền trắng của tag cháy → giảm phơi sáng (`camera_exposure.sh 20`); ảnh tối → tăng. |
| Đổi sang test khác | `mpc_pi.sh stop` → hạ cánh, disarm → `mpc_pi.sh start <test>` (origin lấy lại). |

---

## 5. Sau buổi bay

- `bash scripts/bag_pi.sh fetch` cho mỗi bag cần giữ, rồi `bag_pi.sh rm <tên>` để giải phóng thẻ
  nhớ Pi (~0.6 GB/giờ).
- Chép log MPC: `~/solo_ros/runs/mpc/` trên Pi (mpc.jsonl, solo_link.jsonl, target_observer.jsonl).
- Ghi lại: gió, giờ, độ cao, tốc độ robot, lần nào phải lấy lại quyền và vì sao.
