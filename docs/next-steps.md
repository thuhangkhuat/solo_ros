# Next Steps: Triển khai Swarm 2–3 UAV (3DR Solo + Pi + QGroundControl Multi-Vehicle)

> Checklist hành động đồng bộ với [proposal_3uav_swarm.md](proposal_3uav_swarm.md), đã chốt **quy trình Manual Takeoff -> 1 Terminal bấm 1 phím Start đồng loạt** và **Cách 2: MAVLink 2 chuẩn + `mavlink-router` -> QGroundControl Multi-Vehicle trên 1 Laptop**.

---

## 1. Quy trình vận hành & 7 lưu ý cốt lõi

Quy trình chuẩn: **Khởi động dưới đất (`DISARM`) -> Giám sát Pre-arm trên QGroundControl -> Pilot cất cánh thủ công từng con (`LOITER`) -> Trên 1 terminal Laptop bấm `G` rồi `m` để cả đàn chạy mission đồng loạt (`SPACE` để E-STOP).**

1. **Chốt hệ tọa độ `world` CHUNG khi cả đàn còn `DISARM` dưới đất:** Tất cả drone phải dùng chung **1 gốc GPS `(lat0, lon0)` + 1 góc `field_yaw_deg` cố định** trước khi cất cánh (không để mỗi con tự latch riêng theo `takeoff_heading`).
2. **Tách phím `G` (`GUIDED`) và phím `m` (`START`) có Pre-flight Gate:** Bấm `G` để đưa cả đàn sang `GUIDED` (vẫn hover tại chỗ), chờ bảng trạng thái báo xanh **`ALL READY`**, rồi mới bấm `m` phát `/swarm/mission_cmd` (`RELIABLE` + `t_start = now + 0.5 s`).
3. **Phím `SPACE` (E-STOP toàn đàn) + Graceful Degradation:** `SPACE` tắt MPC + hover toàn đàn ngay lập tức; nút `Fly` (`LOITER`) trên từng tay cầm vẫn cướp quyền cục bộ con đó, các con còn lại tiếp tục bay và tránh vị trí của nó.
4. **Chạy 1 terminal `swarm_commander` qua SSH trên `solo1` (`192.168.2.101`):** Tránh hoàn toàn lỗi NAT/Firewall của WSL2 trên Windows vì `solo1` nằm trực tiếp trên mạng `192.168.2.0/24` với Fast DDS Pure Unicast.
5. **QGroundControl Multi-Vehicle trên 1 Laptop (`192.168.2.100`) — Cách 2 (MAVLink 2 chuẩn):**
   - Đặt **`SYSID_THISMAV` khác nhau** trên ArduPilot của từng Solo (`solo1 = 1`, `solo2 = 2`, `solo3 = 3`).
   - Trên mỗi Pi, `mavlink-router` đọc MAVLink 2 từ `/dev/ttyAMA0` (921600 bps) và chia 2 luồng UDP: `127.0.0.1:14540` (cho `solo_bridge` bản `pymavlink`) và **`192.168.2.100:14550`** (cho 1 cửa sổ QGroundControl trên Laptop Windows).
   - Mở Windows Firewall Inbound cho **UDP `14550`**. Chỉ dùng QGC để giám sát (pin, GPS, EKF, Pre-arm, bản đồ 3 xe); mọi lệnh bay tập trung ở `swarm_commander` + tay cầm RC.
6. **Pin & lệch tầng độ cao khi cất cánh từng con:** Thao tác cất cánh gọn (< 1 phút hoặc 2–3 pilot), cố tình giữ lệch tầng độ cao khi mới test (ví dụ `2.2 m` và `3.0 m`) để loại bỏ rủi ro va chạm vật lý 3D.
7. **Target lúc bấm Start (Tracking):** Đảm bảo ít nhất 1 drone đang thấy AprilTag (`TAG OK`) trước khi bấm `m`.

---

## 2. Trạng thái thực tế trên 2 Pi (`192.168.2.101`, `192.168.2.102`) & Code hiện tại

| Hạng mục | `solo1` (`192.168.2.101`) | `solo2` (`192.168.2.102`) |
|---|---|---|
| **Phần cứng** | **Raspberry Pi 4 Model B Rev 1.5** | **Raspberry Pi 5 Model B Rev 1.1** *(lưu ý bật UART khác Pi 4)* |
| **OS** | Debian 13 (Trixie) 64-bit (`aarch64`) | Debian 13 (Trixie) 64-bit (`aarch64`) |
| **Wi-Fi 5 GHz** | Đã nối `SOLO_SWARM_5G` (5180 MHz, 433 Mbps), IP tĩnh `.101/24` | Đã nối `SOLO_SWARM_5G` (5180 MHz, 433 Mbps), IP tĩnh `.102/24` |
| **Chrony NTP** | **Đã xong** — NTP Master (`local stratum 8`, `allow 192.168.2.0/24`) | **Đã xong** — Client sync từ `.101` (`stratum 9`, offset `~0.08 ms`) |
| **Docker + Rust MPC** | Container `solo` đang chạy, đã có `/opt/mpc/libuav3d_mpc.so` | Container `solo` đang chạy, đã có `/opt/mpc/libuav3d_mpc.so` |
| **Fast DDS Unicast** | **Đã xong** — `/tmp/fastdds_peers.xml` thuần Unicast (`.100..103`) | **Đã xong** — `/tmp/fastdds_peers.xml` thuần Unicast (`.100..103`) |
| **`.env`** | `SOLO_NAME=solo1`, `ROS_DOMAIN_ID=0`, `AUTOSTART=` | `SOLO_NAME=solo2`, `ROS_DOMAIN_ID=0`, `AUTOSTART=` |
| **UART GPIO (`/dev/ttyAMA0`)** | **CHƯA BẬT** (còn `console=serial0,115200`) | **CHƯA BẬT** (chỉ có `/dev/ttyAMA10` debug, chưa bật `uart0`) |
| **`udev` rules** | **CHƯA CÀI** (`99-ld19.rules`, `99-c270.rules`) | **CHƯA CÀI** (`99-ld19.rules`, `99-c270.rules`) |
| **MAVLink 2 + `mavlink-router`** | **CHƯA CÀI** (code hiện đang là text relay `solo_relay.py`) | **CHƯA CÀI** |

**Trạng thái code repo (`feature/rust-mpc-backend`):**
- **Đã có:** Rust solver (`c107924`), Pure Unicast trong `docker/fastdds_profile.sh`, benchmark `scripts/bench_p2p_dds.py`.
- **Đã cập nhật cấu hình:** `rviz` dùng `docker/Dockerfile.viz`. Dockerfile của `solo` đã thêm `mavlink-router` và `pymavlink`. Cả hai Pi đã có `GCS_IP=192.168.2.100` trong `.env`, cần build lại image và tạo lại container để áp dụng.
- **Đã triển khai trong code:** `solo_bridge` hỗ trợ MAVLink 2 và text. Chưa kiểm thử UART và QGroundControl trên hai Pi.
- **Đã có trong code, chờ thử trên Pi** — [gốc XY chung](world_origin.md) và namespace MPC của từng UAV.
- **Đã triển khai và kiểm thử offline** — [controller P2P, START/STOP và swarm_commander](swarm_commander.md). Chưa kiểm thử ROS 2/DDS giữa các Pi hoặc bay thật. Các script đa Pi vẫn còn thiếu.

---

## 3. Các bước cần setup & implement tiếp theo

### Bước 1 — Hoàn thiện OS, MAVLink 2 & phần cứng trên 2 Pi (`.101`, `.102`) và Laptop (`.100`)
- [x] **Sửa typo `rviz`** trong `docker-compose.yml`, thêm `mavlink-router` + `pymavlink` vào `docker/Dockerfile`, thêm biến `GCS_IP=192.168.2.100` vào `.env.example` / `.env` của 2 Pi, rồi commit các file cấu hình Docker/DDS.
- [ ] **Cấu hình ArduPilot trên từng 3DR Solo (làm 1 lần):**
  - Đặt `SYSID_THISMAV = 1` (`solo1`), `2` (`solo2`), `3` (`solo3`).
  - Đảm bảo dây UART từ Solo sang Pi xuất **MAVLink 2 chuẩn ở 921600 bps** (`SERIAL2_PROTOCOL = 2`, `SERIAL2_BAUD = 921` nếu nối trực tiếp TELEM2, hoặc thay `solo_relay.py` trên i.MX6 bằng MAVLink raw forwarder).
- [x] **Laptop Windows (`192.168.2.100`):** Cài QGroundControl và mở Windows Firewall Inbound cho **UDP `14550`**.
- [ ] **Cài `udev` rules lên 2 Pi:** Copy `udev/99-ld19.rules` và `udev/99-c270.rules` vào `/etc/udev/rules.d/`, reload `udevadm`, kiểm tra `/dev/ld19` và `/dev/c270`.
- [ ] **Bật UART GPIO trên 2 Pi & reboot:**
  - `solo1` (Pi 4B): thêm `enable_uart=1` và `dtoverlay=disable-bt` trong `/boot/firmware/config.txt`, xóa `console=serial0,115200` trong `/boot/firmware/cmdline.txt`.
  - `solo2` (Pi 5B): thêm `dtparam=uart0=on` (hoặc `dtoverlay=uart0-pi5`) trong `/boot/firmware/config.txt`, xóa `console=serial0,115200` trong `/boot/firmware/cmdline.txt`.
  - Xác nhận `/dev/ttyAMA0` hoạt động và `mavlink-router` đẩy được `Vehicle 1` + `Vehicle 2` lên QGroundControl trên Laptop.
- [ ] **Đo chất lượng mạng P2P thực tế:** Chạy `scripts/bench_p2p_dds.py` giữa `solo1` và `solo2` qua `SOLO_SWARM_5G` (mục tiêu loss ~0%, latency 1 chiều `< 5–10 ms`).

### Bước 2 — Implement cầu nối MAVLink 2 & đa UAV phân tán trong code ROS 2
- [x] **Nâng cấp `solo_bridge/bridge_node.py` + `docker/autostart.sh`:**
  - Tự chạy `mavlink-routerd` (`/dev/ttyAMA0:921600` -> `127.0.0.1:14540` + `${GCS_IP}:14550`) trước `bridge`.
  - Backend `pymavlink` nhận UDP `127.0.0.1:14540`, giữ nguyên topic/service `/<SOLO_NAME>/*`, thêm `battery_voltage` (Float64, V) và `gps_satellites` (UInt8).
  - Khi `AUTOSTART` có `bridge`, mặc định `BRIDGE_PROTOCOL=mavlink`. Xem log tại `runs/autostart/mavlink-router.log`. Với `solo_relay.py` cũ, đặt `BRIDGE_PROTOCOL=text` trong `.env` để bridge mở UART trực tiếp và bỏ qua router. Khi launch thủ công có thể truyền `protocol:=text` hoặc `protocol:=mavlink` (cần router chạy sẵn).
- [x] **Gốc XY chung trong code** — `solo_link --uav` và `swarm_origin` trên laptop. Mặc định lấy 200 mẫu của `uav1` khi cả đàn DISARM. Chọn `fixed` trong YAML sân để dùng mốc đã đo. Xem [cấu hình và lệnh chạy](world_origin.md).
- [ ] **Kiểm thử trên Pi** — đối chiếu `origin_id`, `origin_ready`, hướng trục, sai số và độ trôi với vị trí thực. Thử cả hai chế độ, mất nguồn GPS và khởi động lại.
- [x] **Đồng bộ lệnh nhiệm vụ**
  - `solo_link` nhận `/swarm/mission_cmd` (`RELIABLE`). `START` hẹn giờ theo `t_start`. `STOP` hủy lịch, tắt MPC và gửi vận tốc 0.
- [x] **Tách namespace `/mpc/*` và bỏ hardcode `uav1`**
  - Fleet nhiều UAV dùng `/<uav>/mpc/{enable,reset_origin,link_status,status,target_status}`. Trong `status`, trường `vehicles` chỉ chứa UAV tương ứng. Log `mpc.jsonl` vẫn ghi cả fleet.
  - `solo.launch.py`, `mpc_setpoint.launch.py` và `mpc_track.launch.py` nhận `uav_name:=uav2` để chọn thành viên trong `fleet` và remap scan. `target_observer` nhận `--uav uav2` hoặc tham số ROS `uav_name`. `SOLO_NAME` vẫn là tên bridge vật lý.
  - Với nhiều UAV, `solo.launch.py` và `mpc_track.launch.py` tự truyền `--local-uav` theo `uav_name`. Chạy một controller trên mỗi Pi. Gọi controller trực tiếp không có `--local-uav` vẫn giữ chế độ tập trung.
  - Fleet một UAV tự lấy tên từ YAML, giữ `/mpc/*`, teleop và setpoint tương đối cũ. Bài `mpc_setpoint.launch.py` và cấu hình `single_takeoff_frame` chỉ dành cho một UAV.
- [x] **Chế độ phân tán P2P trong `controller_node.py`:**
  - Thêm `--local-uav uavX` -> dùng `TeamController(names, cfg, local_names=[uavX])`, chỉ đọc `/<uavX>/scan` cục bộ.
  - Publish & subscribe `/<uav>/mpc/shared_plan` (`BEST_EFFORT`, `KEEP_LAST(1)`) chia sẻ quỹ đạo dự đoán + `StopPlan` -> nạp vào `self.team.predictions[other]` + `prediction_stamps[other]`.
  - Subscribe `/<other>/target/observation` để đồng bộ `TargetTracker` và tập `seers`.
  - Sửa điều kiện `GUIDED + armed`: chỉ bắt buộc chính mình (`local_uav`), hàng xóm thoát `GUIDED` vẫn giữ làm vật cản cần tránh.

### Bước 3 — Implement 1-terminal `swarm_commander` & nâng cấp scripts đa Pi
- [x] **Viết `solo_bridge/swarm_commander.py`** (chạy qua SSH trong container `solo` trên `solo1`, xem [lệnh chạy và Pre-flight Gate](swarm_commander.md)):
  - Hiển thị bảng realtime của cả đàn: `link`, `mode`, `armed`, `alt`, `bat`, `obs`, `tag`, `origin`, `MPC ready/reason`, `leader/slot`.
  - Phím `G` (vào `GUIDED` cả đàn, vẫn hover), `p` (đặt setpoint chung), `m` (Pre-flight Gate -> `START` đồng loạt với `t_start = now + 0.5 s`), `SPACE` (E-STOP tắt MPC + hover toàn đàn), `H` (`LOITER` toàn đàn).
- [x] **Nâng cấp scripts & RViz** — Ba script hỗ trợ `--pis` cho `192.168.2.101..103`. Deploy với `--mounted` bật `AUTOSTART=sensors,bridge` khi lắp lên drone. RViz hiển thị ba UAV trong `world`. Xem [lệnh sử dụng](swarm_commander.md#scripts-trên-laptop). Đã kiểm tra offline, chưa áp dụng lên Pi thật.

### Bước 4 — Kiểm thử từng nấc (2 UAV -> 3 UAV)
- [ ] **Bench test khô (tháo cánh, 2 Pi + 2 Solo trên bàn):** Xác nhận 1 cửa sổ QGroundControl hiện đủ `Vehicle 1` & `Vehicle 2` (pin, GPS, mode), `swarm_commander` hiện đủ 2 con chung gốc `world` (đặt cách nhau 2 m -> chênh tọa độ đúng ~2 m), bấm `G -> m -> SPACE` đồng bộ, kiểm tra tải CPU trên Pi 4B (`solo1`).
- [ ] **Bay thử 2 UAV lệch tầng độ cao** (`solo1` ~2.2 m, `solo2` ~3.0 m): cất cánh thủ công từng con -> bấm `G -> m` trên 1 terminal -> kiểm chứng tránh nhau 2D, chia slot và E-STOP.
- [ ] **Nhân bản sang `solo3` (`192.168.2.103`)** (clone thẻ nhớ, đổi hostname, IP `.103`, `SOLO_NAME=solo3`, `SYSID_THISMAV=3`, Chrony client về `.101`) -> bay thử 3 UAV lệch tầng (`2.0 / 2.7 / 3.4 m`) -> sau khi log `mpc.jsonl` sạch mới hạ về cùng độ cao.
