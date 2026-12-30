# Hướng dẫn bay thử MPC: setpoint và tracking (solo3)

Hai bài test, làm theo thứ tự:

1. **Setpoint**: MPC đưa Solo tới một điểm cố định (5 m phía trước). Kiểm tra cả chuỗi
   GPS → MPC → lệnh vận tốc trước khi có robot.
2. **Tracking**: MPC bám theo AprilTag (id 1, 17.2 cm) dán trên robot.

Thêm (không cần MPC, ~3 phút bay): **mục 6**, đo Solo bám lệnh vận tốc thế nào, để mô phỏng đúng.

Cần 2 người: **pilot** cầm tay khiển (cất cánh, hạ cánh, lấy lại quyền) và **người chạy laptop**
(teleop + script). MPC chỉ điều khiển khi đang bay; cất cánh và hạ cánh luôn do pilot.

---

## 0. Chuẩn bị (cả hai test)

**Ở nhà, trước khi ra sân**
- Nếu có sửa code, deploy rồi kiểm tra: `bash scripts/deploy_pi.sh pi@$(bash scripts/pi_ip.sh)`
  (Pi không có internet; deploy chỉ chép code và build lại, không cài gì thêm).
- Sạc pin Solo, pin Pi, tay khiển, laptop.
- Test tracking: tag id 1 (17.2 cm) dán **phẳng, mặt in lên** trên robot, tâm tag ở
  giữa robot. Xoay hướng nào cũng được. Không bọc nilon/giấy bóng (lóa).

**Ở sân**
- Chỗ trống, không vật cản trong ~5 m quanh điểm cất cánh và trên đường bay.
- Bật **router SOLO_SWARM_5G** trước, rồi Solo + tay khiển + Pi. Pi tự vào router với IP tĩnh
  **192.168.2.103** (solo1 = .101, solo2 = .102). Laptop: Wi-Fi trong máy (`wlo1`) vào
  SOLO_SWARM_5G (IP tĩnh 192.168.2.100, không lấy internet qua router), Wi-Fi USB vào mạng có
  internet. Các script tự tìm Pi (`scripts/pi_ip.sh`: router trước, không thấy thì hotspot).
- Không có router (hoặc Pi khởi động khi router chưa bật): Pi tự phát hotspot `3dr_3`, Pi =
  `10.42.0.1`; nối Wi-Fi USB của laptop vào đó. Bật router sau khi Pi đã phát hotspot thì Pi
  **không tự chuyển** sang router: khởi động lại Pi.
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

Lệnh: `start track`, độ cao nên bay **~3.3 m** (xem mục 2.5), chỉ bay ở sân trống.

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

Robot: **tối đa 0.3 m/s** (nhanh hơn thì dùng `start track fast`, mục 2.7), khởi động êm (tăng tốc từ từ), tránh rẽ gắt khi đang chạy nhanh.

### 2.1 Khởi động MPC (Solo dưới đất, DISARM)
1. Đặt Solo trên đất, mũi hướng "phía trước". Robot đứng yên cạnh đó.
2. Laptop:
   ```bash
   bash scripts/mpc_pi.sh start track
   bash scripts/bag_pi.sh start
   ```
3. Giữ Solo đứng yên tới khi hiện `world origin latched` và `ready: ...`.
4. **Kiểm tra lidar trước khi cất cánh.** Mặc định MPC **cần scan lidar**: không có scan mới
   (< 0.5 s) thì MPC không tính, bấm `m` drone chỉ hover tại chỗ (buổi 23/12 mất cả buổi vì lỗi
   này). Còn dưới đất, nhìn dòng `obs=` của teleop (`bash scripts/teleop_laptop.sh`):
   - `obs=clear` hoặc `obs=2.3m ...` → lidar ổn.
   - `obs=NO-LIDAR` → **không có scan lidar**. Thường do giắc lidar lỏng hoặc vừa cắm lại:
     sửa giắc, rồi `ssh pi@$(bash scripts/pi_ip.sh) 'cd ~/solo_ros && docker compose restart solo'`, chờ ~30 s
     tới khi teleop hiện `obs=clear`, rồi `mpc_pi.sh stop` và start lại từ bước 2.
   - Lidar không sửa được tại sân mà vẫn muốn test bám tag: `mpc_pi.sh stop`, rồi
     `bash scripts/mpc_pi.sh start track nolidar`. MPC dùng scan
     trống (coi xung quanh không có gì): **không tránh vật cản**, chỉ bay ở sân trống.

### 2.2 Bay
1. Pilot cất cánh lên độ cao bay (~3.3 m).
2. Pilot đưa Solo **lên phía trên robot đang đứng yên**, tới khi teleop hiện
   `TAG fwd=... right=... ids=1` (thấy tag). `fwd`/`right` là vị trí tâm tag so với
   tâm ảnh (m), càng gần 0 càng tốt.
3. **Chỉ khi teleop đang hiện `TAG fwd=...`**: `G` (GUIDED) → `m`. Teleop hiện `MPC ON tracking`.
   Kiểm tra `h=` gần độ cao muốn bay (~2.2-2.5 m khi bay ở 3.3 m: `h` tính từ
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

**Chưa bay phần này với `start track` hiện tại:** số liệu sim bên dưới là của MPC cũ (trước 29/12), MPC mới
mới chỉ chạy sim với vật cản. Bay thử với vật cản ảo (mục 2.6) trước khi dùng cột thật.

Drone tự né vật cản do LiDAR thấy, trong lúc vẫn bám robot. Không cần lệnh hay config riêng:
vẫn `start track`, các bước bay như mục 2.2.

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

Khuyến nghị:
- Sim có vật cản chạy ở **2.5 m**.
- Lần đầu: đặt cột cách đường robot **≥ 0.7 m**, robot chạy thẳng, chậm. Ổn rồi mới đưa gần
  hơn (0.4 m).
- Không để robot đi ngay sát/chạm cột: drone không thể vừa ở trên robot vừa cách cột 0.6 m,
  sẽ mất tag.
- Trong lúc vòng: `ids=` còn ít tag (ví dụ chỉ 2,3) là bình thường. `TAG -` kéo dài hoặc
  `obs=` < 0.5 m → **SPACE**.
- Mới thử trong sim, chưa bay thật: pilot luôn sẵn sàng bấm Fly.

### 2.5 `track` dùng MPC mới (từ 29/12)

MPC tính luôn phần chậm và vọt lố vận tốc của Solo, bù độ trễ GPS 0.15 s, và khi mất tag thì coi
robot chạy tiếp 4 s. Cấu hình: `config/mpc_track.yaml`. Đây là bản `track_new` cũ; bản `track`
trước đó và `track2m` đã bỏ.

Bay thật 29/12 (`nolidar`, độ cao ~3.3 m, robot ≤ 0.25 m/s, 2 lượt 158 s và 102 s): lệch trung bình
0.12 m, lớn nhất 0.39 m, thấy tag 98-100%. Ở ~5 m camera không thấy tag.
**Chưa thử tránh vật cản với bản này: chỉ bay ở sân trống.**

- Sau khi bấm `m`, để robot đứng yên vài chục giây; `fwd`/`right` ổn định rồi mới cho robot chạy.
- Lắc rộng dần, hoặc lệch quá ~1 m mà không quay lại: SPACE, pilot lấy lại quyền bằng tay khiển.
- Wi-Fi có lúc trễ vài giây (29/12): phím SPACE có thể tới muộn, pilot luôn sẵn sàng bấm Fly.

### 2.6 Vật cản ảo (bay thật, cột giả định)

Drone bay thật nhưng "thấy" cột ảo thay cho lidar, nên đâm vào cũng không sao. Kiểm tra được việc né
của MPC, **không** kiểm tra lidar thật. Lidar bị bỏ qua: **không tránh vật thật nào, chỉ bay ở sân trống**.

```bash
bash scripts/mpc_pi.sh start track virtual 2.5,-0.85            # 1 cột: phía trước 2.5 m, lệch TRÁI 0.85 m
bash scripts/mpc_pi.sh start track virtual 2.5,-0.85 5,0.85,0.2 # 2 cột; số thứ ba là bán kính (mặc định 0.15 m)
```

- Vị trí `trước,phải[,bán kính]` tính bằng mét **từ chỗ drone đứng lúc bấm `m`**. "Trước" = hướng mũi drone
  **lúc bấm `m`** (từ 30/12; trước đó là hướng lúc start, lệch 20-29° so với mũi thật). Số âm = bên trái (hoặc phía sau). Cột phải cách chỗ bấm `m` ít nhất 1 m.
- Bấm `m` lại thì cột được đặt lại theo chỗ mới.
- Trước khi bấm `m`: đưa drone lên ngay trên robot, robot quay đầu **cùng hướng mũi drone lúc đó**,
  rồi cho robot chạy thẳng.
- RViz (`view_laptop.sh`) vẽ cột ảo màu xanh lá. Dòng `obs=` của teleop vẫn là lidar thật, không có cột ảo.
- Sau khi tắt MPC, `mpc_pi.sh log` hiện `closest approach to a virtual pole ... m`; vị trí cột và khoảng
  cách gần nhất cũng ghi ở `runs/mpc/<ngày_giờ>/virtual_obstacles.jsonl`.

Sim 29/12 (robot 0.2-0.3 m/s, cột bán kính 0.15 m, tâm cột cách đường robot 0.35-0.85 m): tâm drone luôn
cách mặt cột ≥ 0.55 m, robot lệch tối đa ~1 m khi vòng qua cột rồi bám lại. Riêng khi Solo phản ứng chậm
hơn hẳn mô hình thì lệch tới 1.5 m và mất tag 7.5 s. Bắt đầu với cột lệch 0.85 m, ổn rồi mới 0.55 m.

**Đừng đặt cột chắn thẳng đường robot (`2.5,0`).** Robot đi xuyên qua cột ảo còn drone phải vòng, nên dễ mất
tag. Sim 30/12 với `fast`, mỗi ca 1 lần: robot 0.3 m/s mất tag ~4.5 s (cột bán kính 0.15 m) và ~7 s (0.5 m) rồi
bám lại, drone cách mặt cột 0.50-0.54 m; robot **0.5 m/s thì mất hẳn robot**, drone cách mặt cột 0.33 m.
Nếu muốn cột ở giữa thì lái robot vòng qua cột như cột thật.

### 2.7 Robot chạy nhanh (`start track fast`)

Cho robot tới 0.7 m/s: drone được bay tối đa 1.0 m/s (thay vì 0.45) và mô hình Solo trong MPC nhanh hơn
(`FCU_WN` 2.2 thay vì 1.6). Cấu hình: `config/mpc_track_fast.yaml`. **Mới thử trong sim, chưa bay thật.**

```bash
bash scripts/mpc_pi.sh start track fast nolidar             # không vật cản, sân trống
bash scripts/mpc_pi.sh start track fast virtual 3.5,-0.85   # có cột ảo (mục 2.6)
```

1. Bấm `m` khi robot **đứng yên**, chờ ~20 s. Drone lắc rộng dần: SPACE, pilot lấy lại quyền ngay
   (trong sim, ca mất robot đã lắc như vậy từ lúc robot chưa chạy).
2. Robot 0.3 m/s, ổn rồi 0.5, rồi 0.7 m/s, chưa có cột. Tăng tốc từ từ (sim: 0.2 m/s², ~3.5 s để đạt 0.7 m/s).
3. Bám tốt rồi mới thêm cột ảo, bắt đầu lại từ robot 0.3 m/s, cột lệch 0.85 m.

Từ chỗ cất cánh tới biên sân MPC là 25 m: robot 0.7 m/s chạy thẳng hết trong ~36 s, tới gần biên drone hover.

Sim 29/12 (robot 0.7 m/s, 8 ca): lệch trung bình 0.2-0.4 m, lớn nhất 0.86 m. Bám được với cả Solo chậm
hơn và nhanh hơn mô hình.

**Có cột ở 0.7 m/s: né chưa đủ xa.** 1 trong 2 ca, tâm drone chỉ cách mặt cột 0.36 m (thân drone đã tính
bán kính 0.40 m, tức coi như chạm). Chỉ dùng cột **ảo**, không dùng cột thật với `fast`.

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
| `obs=NO-LIDAR` dù sensors đang chạy; bấm `m` drone chỉ hover | Lidar không gửi dữ liệu (`sensors.log`: `ldlidar communication is abnormal` / `get ldlidar data is time out`). Giắc lỏng, hoặc USB lidar vừa rút/cắm lại (Pi đổi `ttyUSB0` → `ttyUSB1`, container vẫn đọc cổng cũ). Sửa giắc → `docker compose restart solo` trên Pi (Solo dưới đất) → start MPC lại. Không sửa được: `start track nolidar` (mục 2.1). |
| `TAG - (tag not in view)` khi đang ở trên robot | Tag bị lóa/che, hoặc quá thấp/quá cao. Nhìn ảnh: `bash scripts/view_laptop.sh` (RViz). Nền trắng của tag cháy → giảm phơi sáng (`camera_exposure.sh 20`); ảnh tối → tăng. |
| Đổi sang test khác | `mpc_pi.sh stop` → hạ cánh, disarm → `mpc_pi.sh start <test>` (origin lấy lại). |

---

## 5. Sau buổi bay

- `bash scripts/bag_pi.sh fetch` cho mỗi bag cần giữ, rồi `bag_pi.sh rm <tên>` để giải phóng thẻ
  nhớ Pi (~0.6 GB/giờ).
- Chép log MPC: `~/solo_ros/runs/mpc/` trên Pi (mpc.jsonl, solo_link.jsonl, target_observer.jsonl).
- Ghi lại: gió, giờ, độ cao, tốc độ robot, lần nào phải lấy lại quyền và vì sao.

---

## 6. Test teleop: đo đáp ứng vận tốc của Solo (không MPC)

**Mục đích.** Bag 24/12 cho thấy Solo bay nhanh hơn lệnh 20-30% (lệnh 0.80 m/s → đo 1.0-1.3 m/s;
vận tốc đo đã kiểm tra lại bằng GPS, là thật). Chưa biết đó là:
- **vọt lố tạm thời** (ArduCopter đuổi kịp điểm đích sau khi tăng tốc, rồi về đúng lệnh), hay
- **thật sự nhanh hơn lệnh** khi đã ổn định (gain > 1).

Hai trường hợp cần chỉnh khác nhau, và bag MPC không trả lời được vì lệnh MPC không bao giờ
giữ đều quá 2 s. Bài này giữ **lệnh không đổi 6 s** để thấy vận tốc ổn định ở đâu.

**Chuẩn bị**
- Sân thoáng, mỗi chiều cần ~4 m. Ghi lại gió (lặng / nhẹ / mạnh).
- Không cần chạy MPC; nếu đang chạy thì **không bấm `m`**.
- Ghi bag trước khi cất cánh: `bash scripts/bag_pi.sh start teleop_step`
- Teleop trên laptop: `bash scripts/teleop_laptop.sh`. Mỗi lần bấm `w/s/a/d` cộng **0.25 m/s**,
  lệnh giữ nguyên tới khi bấm phím khác; SPACE = dừng (0).

**Bay** (pilot cất cánh lên ~2.5 m, chuyển GUIDED bằng `G`, pilot luôn sẵn sàng nút Fly)

Mỗi bước: bấm phím → **giữ tay 6 s, không bấm gì** → SPACE → **hover 4 s** → bước tiếp.
Bay đi rồi bay về cùng trục, để gió triệt tiêu và Solo quay về chỗ cũ.

| # | Phím | Lệnh | Giữ |
|---|---|---|---|
| 1 | `w` `w` | 0.5 m/s tiến | 6 s → SPACE, hover 4 s |
| 2 | `s` `s` | 0.5 m/s lùi | 6 s → SPACE, hover 4 s |
| 3 | `d` `d` | 0.5 m/s phải | 6 s → SPACE, hover 4 s |
| 4 | `a` `a` | 0.5 m/s trái | 6 s → SPACE, hover 4 s |
| 5 | `w` | 0.25 m/s tiến | 6 s → SPACE, hover 4 s |
| 6 | `s` | 0.25 m/s lùi | 6 s → SPACE, hover 4 s |
| 7 | `w` `w` `w` (chỉ khi sân đủ rộng, ~5 m) | 0.75 m/s tiến | 5 s → SPACE, hover 4 s |
| 8 | `s` `s` `s` | 0.75 m/s lùi | 5 s → SPACE, hover 4 s |

Bấm 2-3 phím liên tiếp nhanh (dưới nửa giây) là được. Nếu lỡ bấm sai: SPACE, hover 4 s, làm lại
bước đó. Pilot lấy lại quyền bất cứ lúc nào nếu Solo trôi về phía người/vật.

**Kết thúc:** hạ cánh → `bash scripts/bag_pi.sh stop` → báo tên bag để phân tích.

**Đọc kết quả** (phân tích từ bag `/solo3/cmd_vel`, `/solo3/velocity`, `/solo3/global_position`):
- Vận tốc vọt lên rồi **về lại ~0.5 m/s** trong 6 s → vọt lố tạm thời: giữ cách xử lý hiện tại
  (VMAX thấp, lệnh mượt), không chia lệnh.
- Vận tốc **giữ ~0.6-0.65 m/s** suốt → gain thật ~1.25: solo_link sẽ chia lệnh cho hệ số đó.
- Từ các bước SPACE (lệnh → 0) và bước tăng: đo lại thời gian trễ, wn và ζ cho mô phỏng.

