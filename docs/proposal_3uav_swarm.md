# Proposal & Context Handoff: Hệ thống Swarm 3 UAV (3DR Solo + Raspberry Pi + Wi-Fi 5 GHz)

> Tài liệu tóm gọn kiến trúc hệ thống, **trạng thái thực tế trên code và 2 Pi hiện có (`192.168.2.101`, `192.168.2.102`)**, quy trình vận hành **takeoff thủ công + kích hoạt mission đồng loạt bằng 1 phím từ 1 terminal**, và danh sách các bước cần implement/setup tiếp theo.

---

## 1. Mục tiêu hệ thống

Triển khai thuật toán lập kế hoạch quỹ đạo phân tán **SaVi-MPC** (contingency MPC hai nhánh: nominal + backup dừng an toàn, JPS + hành lang đa giác an toàn, chọn Leader/Follower + chia slot Hungarian, bám mục tiêu mặt đất) lên **đàn 2–3 drone 3DR Solo thật**, mỗi drone gắn **1 Raspberry Pi** chạy độc lập, trao đổi trạng thái bất đồng bộ qua **1 Router Wi-Fi 5 GHz trung tâm (`SOLO_SWARM_5G`)** và điều phối/giám sát tập trung từ **1 màn hình terminal trên Laptop GCS**.

---

## 2. Sơ đồ kiến trúc phần cứng & mạng (theo setup thực tế)

```text
[ Tay cầm 1, 2, 3 ] <=== (3 kênh 2.4 GHz SoloLink độc lập - Cất/hạ cánh & Ngắt khẩn cấp LOITER) ===> [ 3x 3DR Solo (Pixhawk 2 / i.MX6) ]
                                                                                                      SYSID_THISMAV: 1 / 2 / 3
                                                                                                                  ^
                                                                                                                  | Dây UART vật lý (/dev/ttyAMA0, 921600 bps)
                                                                                                                  | MAVLink 2 chuẩn (TX↔RX, RX↔TX, GND; BEC 5V/3A–5A)
                                                                                                                  v
[ Laptop GCS (Windows) ] <=== (Router Wi-Fi 5 GHz: SOLO_SWARM_5G, 5180 MHz) ===> [ solo1 (.101) ]    [ solo2 (.102) ]    [ solo3 (.103) ]
  • IP tĩnh: 192.168.2.100     • Fast DDS Pure Unicast (P2P Swarm)                 Pi 4B Rev 1.5       Pi 5B Rev 1.1       Pi 4B/5B (dự kiến)
  • QGroundControl (UDP 14550) • MAVLink Telemetry -> 192.168.2.100:14550          Chrony NTP Master   Chrony Client       Chrony Client
    Giám sát cả 3 xe 1 màn     • P2P Broadcast (State, Plan/Backup, Target)        mavlink-router ->   mavlink-router ->   mavlink-router ->
  • 1 Terminal duy nhất        • Mission Start đồng loạt & E-STOP                   127.0.0.1:14540     127.0.0.1:14540     127.0.0.1:14540
    (SSH -> swarm_commander)                                                        + .100:14550        + .100:14550        + .100:14550
```

### Quy tắc phần cứng & mạng
- **Tách băng tần RF:** Giữ nguyên sóng `2.4 GHz SoloLink` cho từng tay cầm zin (dùng để Arm, cất cánh/hạ cánh thủ công, và làm công tắc an toàn phần cứng bằng nút `Fly` -> `LOITER`). Mọi giao tiếp P2P giữa các Pi và điều phối từ Laptop đi qua **1 Router Wi-Fi 5 GHz (`SOLO_SWARM_5G`)** với IP tĩnh:
  - Laptop GCS: `192.168.2.100`
  - `solo1` (Pi 4B): `192.168.2.101`
  - `solo2` (Pi 5B): `192.168.2.102`
  - `solo3` (dự kiến): `192.168.2.103`
- **Đồng bộ đồng hồ (Chrony trên Host OS):**
  - Lấy **`solo1` (`192.168.2.101`) làm local NTP Master** (`local stratum 8`, `allow 192.168.2.0/24`), các Pi còn lại (`solo2`, `solo3`) làm Chrony client trỏ về `192.168.2.101` (`offset < 1 ms`). Mô hình này độc lập hoàn toàn với Laptop Windows và không cần Internet ngoài sân.
- **Kết nối Serial MAVLink 2 & QGroundControl Multi-Vehicle (chốt Cách 2):**
  - **Đặt ID ArduPilot riêng cho từng 3DR Solo (bắt buộc làm 1 lần):** Cấu hình tham số **`SYSID_THISMAV`** khác nhau trên Pixhawk của từng drone (`solo1 = 1`, `solo2 = 2`, `solo3 = 3`) để 1 cửa sổ QGroundControl duy nhất trên Laptop tự tách và hiển thị đồng thời cả 3 xe trên cùng bản đồ.
  - **Luồng MAVLink 2 chuẩn trên `/dev/ttyAMA0` @ 921600 bps:** Nối chéo 3 dây `TX ↔ RX`, `RX ↔ TX`, `GND ↔ GND` giữa Solo (cổng TELEM2 của Pixhawk 2 với `SERIAL2_PROTOCOL = 2`, `SERIAL2_BAUD = 921`, hoặc forward MAVLink thô từ i.MX6 ra UART thay cho giao thức text `solo_relay.py`) và GPIO 14/15 của Pi.
  - **Chia luồng bằng `mavlink-router` trên từng Pi:** `mavlink-router` đọc MAVLink 2 từ `/dev/ttyAMA0` (921600 bps) và nhân bản ra 2 cổng UDP (tốn `< 1%` CPU):
    1. `127.0.0.1:14540` <-> `solo_bridge` (nâng cấp sang `pymavlink` UDP, giữ nguyên toàn bộ ROS 2 topic/service `/<SOLO_NAME>/*`; vẫn không cần cài `MAVROS` nặng, chỉ dùng `mavros_msgs`).
    2. **`192.168.2.100:14550`** (UDP Normal qua Wi-Fi `SOLO_SWARM_5G`) -> bắn thẳng về **1 cửa sổ QGroundControl trên Laptop Windows** để xem đầy đủ 100% thông số thật (pin 4S, số vệ tinh GPS/HDOP, EKF, cảnh báo Pre-arm, bản đồ 3 xe, chỉnh Parameter từ xa). Tổng băng thông cả 3 xe chỉ ~`15–30 KB/s`, không ảnh hưởng tới mạng P2P của SaVi-MPC.
  - **Quy tắc dùng QGroundControl trên Laptop Windows:** Mở Windows Firewall Inbound cho **UDP `14550`**. Chỉ dùng QGC để **giám sát & cấu hình dưới đất**; trong lúc bay, mọi lệnh điều khiển đàn (`G`, `m`, `SPACE`) tập trung tại `swarm_commander` và tay cầm RC để tránh xung đột lệnh.
  - **Lưu ý khác biệt bật UART giữa Pi 4 và Pi 5:**
    - **Pi 4 (`solo1`):** thêm `enable_uart=1` và `dtoverlay=disable-bt` trong `/boot/firmware/config.txt`, xóa `console=serial0,115200` trong `/boot/firmware/cmdline.txt` -> mở `/dev/ttyAMA0`.
    - **Pi 5 (`solo2`):** `/dev/ttyAMA10` mặc định là cổng Debug UART 3-pin riêng (không phải GPIO 14/15). Để mở GPIO 14/15 thành `/dev/ttyAMA0`, cần thêm `dtparam=uart0=on` (hoặc `dtoverlay=uart0-pi5`) trong `/boot/firmware/config.txt` và xóa `console=serial0,115200` trong `/boot/firmware/cmdline.txt`.
- **Nguồn riêng cho Pi:** Pin 4S -> mạch BEC hạ áp `5V / 3A–5A` cấp thẳng cho Pi (Pi 5 nên dùng BEC 5V/5A; tuyệt đối không lấy chân 5V từ Accessory Bay của Solo).
- **Cảm biến trên mỗi Pi:** LiDAR 360° **LD19** (`/dev/ld19` qua `udev`) + Camera **Logitech C270** (`/dev/c270`, 640×480 @ 10 Hz, file calibrate riêng từng camera) nhận diện cụm 5 tag **AprilTag `tag36h11`**.

---

## 3. Quy trình vận hành bay đàn (Manual Takeoff -> 1-Key Simultaneous Mission Start)

Quy trình chuẩn được thiết kế để tách biệt hoàn toàn khâu **cất/hạ cánh thủ công an toàn** (do Pilot cầm tay khiển) khỏi khâu **kích hoạt mission tự động đồng loạt** (từ 1 màn hình terminal duy nhất trên Laptop):

### Bước 1 — Chuẩn bị trên mặt đất (tất cả Solo đều `DISARM`)
1. Bật Router `SOLO_SWARM_5G`, bật nguồn các Pi và Solo, bật các tay cầm 2.4 GHz.
2. Container `solo` trên mỗi Pi tự chạy sẵn `mavlink-router` (chia `/dev/ttyAMA0` -> `127.0.0.1:14540` và `192.168.2.100:14550`), `sensors` (LiDAR + Camera + AprilTag), và `bridge` (`AUTOSTART=sensors,bridge`).
3. Trên Laptop (`192.168.2.100`):
   - Mở **QGroundControl** (1 cửa sổ duy nhất) -> kiểm tra cả 3 xe (`Vehicle 1 / 2 / 3`) hiện đủ trên bản đồ, kiểm tra điện áp pin 4S, GPS 3D Fix / số vệ tinh, không còn lỗi Pre-arm.
   - Mở **1 terminal duy nhất**, SSH vào `solo1` (khuyên dùng để giao tiếp ROS 2 trực tiếp trên mạng `192.168.2.0/24`, tránh lỗi NAT/Firewall của WSL2 trên Windows) và mở **`swarm_commander`** + khởi chạy stack MPC ở chế độ chờ (`MPC OFF`) trên các Pi.
4. **Chốt hệ tọa độ `world` chung (khi các xe còn `DISARM` dưới đất):**
   - Cả đàn dùng chung **1 gốc GPS cố định `(lat0, lon0)`** + **1 góc trục sân `field_yaw_deg` cố định** (ví dụ `0.0` ENU chuẩn Đông–Bắc).
   - Kiểm tra trên bảng trạng thái `swarm_commander` (và/hoặc RViz) thấy tọa độ tương đối `(x, y)` giữa các drone khớp với khoảng cách thực tế đặt trên sân.

### Bước 2 — Cất cánh thủ công từng con bằng tay cầm
1. Pilot lần lượt Arm và cất cánh từng con bằng tay cầm 2.4 GHz ở chế độ **`LOITER`**, đưa mỗi con lên độ cao hover ổn định.
   - *Khi mới bay thử 2–3 con đầu tiên:* cố tình giữ **lệch tầng độ cao** (ví dụ `solo1` ~2.2 m, `solo2` ~3.0 m, `solo3` ~3.8 m). `solo_link` sẽ tự giữ nguyên độ cao thực của từng con tại lúc bật MPC (`enable_altitude_range`), loại bỏ nguy cơ va chạm vật lý 3D trong khi vẫn kiểm chứng tránh nhau 2D.
2. Với bài test **Tracking**, đảm bảo ít nhất 1 drone đang nhìn thấy AprilTag trên robot mặt đất (`TAG OK` hiển thị trên terminal).

### Bước 3 — Kích hoạt Mission đồng loạt từ 1 màn hình terminal trên Laptop
Bảng điều khiển **`swarm_commander`** hiển thị trạng thái realtime của cả đàn trên 1 màn hình (`link`, `chrony/age`, `mode`, `armed`, `alt`, `obs`, `tag`, `origin`, `MPC ready/reason`, `leader/slot`) và hỗ trợ các phím điều phối có **Pre-flight Gate**:
- **Phím `G` (Chuẩn bị — Chuyển cả đàn sang `GUIDED`):**
  - Gọi `/<soloX>/set_mode` = `GUIDED` đồng loạt cho các drone đang bay `ARMED`. Các drone vẫn **hover đứng yên tại chỗ** (chưa chạy MPC).
  - Pre-flight Gate kiểm tra toàn bộ điều kiện trên từng con: `link_ok`, `origin_ok`, `armed`, `mode == GUIDED`, `alt >= 0.5 m`, `lidar_ok`, `target_ok` (ít nhất 1 con thấy tag hoặc đã nhập setpoint). Chỉ khi cả đàn báo **`ALL READY`** mới cho phép bấm Start.
- **Phím `m` (Start Mission đồng loạt):**
  - Phát **1 lệnh broadcast `/swarm/mission_cmd`** (`RELIABLE` + gửi lặp 3 lần để chống rớt gói) mang `cmd = START` và `t_start = now + 0.5 s` (hoặc gọi `/<uavX>/mpc/enable = true` song song bằng đa luồng).
  - Nhờ Chrony đã đồng bộ `< 1 ms`, tất cả các Pi bắt đầu giao lệnh vận tốc MPC **cùng một thời điểm** (chênh lệch `< 50 ms`).
- **Phím `SPACE` (E-STOP toàn đàn — ưu tiên cao nhất):**
  - Phát lệnh `STOP` (`RELIABLE`, lặp lại) tắt `/<uavX>/mpc/enable = false`, gửi vận tốc `0` (hover), và tùy chọn chuyển về `LOITER` cho toàn bộ đàn ngay lập tức.
  - Ngoài ra, bấm nút **`Fly` (`LOITER`) trên bất kỳ tay cầm 2.4 GHz nào** sẽ cướp quyền con đó ngay lập tức; các con còn lại thực hiện **graceful degradation** (vẫn bay và coi con đã thoát `GUIDED` là vật cản di động cần tránh, không làm sập cả đàn).

---

## 4. Stack phần mềm & Docker trên mỗi Pi

- **Host OS:** Raspberry Pi OS Lite 64-bit (`Debian 13 Trixie`, `aarch64`) + Docker Engine + Docker Compose + `udev` rules (`99-ld19.rules`, `99-c270.rules`) + Chrony.
- **Container chính `solo`** (`ros:humble-ros-base-jammy`, multi-stage build trong `docker/Dockerfile`):
  - `network_mode: host`, `ipc: host`, `restart: unless-stopped`, `init: true`, `stop_grace_period: 20s` (trap `SIGTERM -> SIGINT` để `solo_bridge` kịp hover + chuyển `LOITER` khi dừng container).
  - Passthrough thiết bị an toàn không cần `privileged: true`: mount `/dev:/dev` + `device_cgroup_rules` (`c 188:* rmw` ttyUSB, `c 204:* rmw` ttyAMA, `c 81:* rmw` video4linux).
  - Fast DDS **Pure Unicast** (`docker/fastdds_profile.sh` mounted read-only -> tự sinh `/tmp/fastdds_peers.xml` bỏ multicast `239.255.0.1` khi `ROS_PEERS` có giá trị).
  - Volume `numba-cache:/var/cache/numba` + bind-mount `./ros2_ws/src` để sửa Python/YAML không cần rebuild image.
  - **Lớp cầu nối MAVLink 2:** tích hợp `mavlink-router` (C++) + `pymavlink` (trong `docker/Dockerfile` và khởi động qua `docker/autostart.sh`), đọc biến môi trường `GCS_IP` trong `.env` (mặc định `192.168.2.100`) để forward telemetry về QGroundControl trên UDP `14550`.
  - **Kiến trúc lai Rust + Python:** lõi solver (`MPCProblem` = NLP + IPOPT + MUMPS) viết bằng Rust thuần (`rust/rmumps`, `rust/ripopt`, `rust/uav3d-mpc`) biên dịch ra `/opt/mpc/libuav3d_mpc.so` (~1.1 MB), gọi qua `ctypes` (`SOLO_MPC_BACKEND=rust-native`).

---

## 5. Trạng thái kiểm chứng thực tế (Code & 2 Pi hiện tại)

### A. Những phần ĐÃ XONG & ĐÃ KIỂM CHỨNG
- **Rust-native MPC Solver (`c107924`):**
  - Độ chính xác toán học so với CasADi + IPOPT gốc: `max|dX, dU, dXb| = 7.11e-15`.
  - Benchmark trên Pi 4B Rev 1.5 (`1800 MHz`, `throttled=0x0`):
    - 1 UAV (`H=8, Hb=8`): solver p95 `33.0–40.8 ms`, tổng chu kỳ p95 `49.6 ms`.
    - 3 UAV (`n_others=2`, `H=8, Hb=8`): solver p95 **`39.1 ms`**, tổng chu kỳ p95 **`56.6 ms`** (nhanh hơn ~7.2× so với CasADi/IPOPT).
    - 3 UAV cỡ paper (`H=20, Hb=25`): solver p95 `100.6 ms`, tổng chu kỳ p95 `119.6 ms`.
  - Giả lập ROS 2 end-to-end (`sim_mpc_setpoint.py` có vật cản cột): **`RESULT: OK`**.
- **Hạ tầng trên 2 Pi (`solo1` = `192.168.2.101`, `solo2` = `192.168.2.102`):**
  - Cả 2 Pi đã cài Debian 13 (64-bit), Docker, kết nối ổn định Wi-Fi 5 GHz **`SOLO_SWARM_5G`** (5180 MHz, IP tĩnh `.101` và `.102`).
  - **Chrony đã hoạt động tốt:** `solo1` chạy `local stratum 8`, `solo2` sync từ `solo1` với `Last offset ~0.08 ms`.
  - **Container `solo` đã build & chạy trên cả 2 Pi:** có sẵn `/opt/mpc/libuav3d_mpc.so`, `.env` chuẩn (`SOLO_NAME=solo1/solo2`, `ROS_DOMAIN_ID=0`, `ROS_PEERS=192.168.2.100..103`, `SOLO_MPC_BACKEND=rust-native`), `/tmp/fastdds_peers.xml` thuần Unicast đã được tạo đúng, đã có sẵn script `scripts/bench_p2p_dds.py`.
- **Lõi thuật toán đa UAV (`solo_mpc_hardware/core/`):** Đã có sẵn `TeamController(..., local_names=[name])`, `FleetGuidance` (Leader + hysteresis + Hungarian slot), `neighbor_predictions()` bù trễ theo `age`, lọc bóng hàng xóm trong LiDAR.

### B. Những phần CHƯA XONG trên 2 Pi & trong Code
- **Trên Host OS của 2 Pi:**
  - Chưa bật UART GPIO (`/boot/firmware/config.txt` và vẫn còn `console=serial0,115200` trong `cmdline.txt` trên cả `solo1` và `solo2`).
  - Chưa copy `udev/99-ld19.rules` và `udev/99-c270.rules` vào `/etc/udev/rules.d/`.
  - `.env` đang để `AUTOSTART=` trống (chưa chuyển sang `AUTOSTART=sensors,bridge` khi lắp lên drone).
- **Trong code `solo_ros`:**
  - `docker-compose.yml` có typo ở service `rviz` (dòng `dockerfile`/`args` bị dính `.viz`).
  - Chưa tích hợp **`mavlink-router` + `pymavlink`** vào Docker/container; `solo_bridge/bridge_node.py` hiện mới hỗ trợ giao thức text (`solo_relay.py`), chưa hỗ trợ đọc/gửi MAVLink 2 qua `127.0.0.1:14540` để dùng song song với QGroundControl.
  - `solo_link_node.py` vẫn hardcode 1 UAV (`len(args.names) != 1`), tự latch gốc GPS riêng từng con và xoay trục theo `takeoff_heading`.
  - Các topic/service `/mpc/enable`, `/mpc/reset_origin`, `/mpc/link_status`, `/mpc/status`, `/mpc/target_status` chưa gắn namespace `/<uav>/...`; `target_observer.py` và các launch file còn hardcode `uav1`.
  - `controller_node.py` chưa có chế độ `--local-uav`, chưa broadcast/subscribe quỹ đạo P2P (`predictions` / `committed_backup`), và vẫn khóa `all(fcu[n].mode == 'GUIDED')` (1 con thoát `GUIDED` là dừng cả đàn).
  - Chưa có màn hình điều phối 1 terminal **`swarm_commander`** (hiển thị trạng thái cả đàn + Pre-flight Gate + phím `G` / `m` đồng loạt / `SPACE` E-STOP) và chưa nâng cấp các script `deploy_pi.sh`, `mpc_pi.sh`, `bag_pi.sh` cho nhiều IP Pi.

---

## 6. Kế hoạch implement & setup tiếp theo (ưu tiên 2 Pi trước, mở rộng 3 Pi chỉ cần thêm `.103`)

### Bước 1 — Hoàn thiện OS, MAVLink & phần cứng trên 2 Pi (`.101`, `.102`) và 2 Solo
1. Sửa typo `rviz` trong `docker-compose.yml`, thêm `mavlink-router` + `pymavlink` vào `docker/Dockerfile`, thêm biến `GCS_IP=192.168.2.100` vào `.env`, và commit các thay đổi Pure Unicast (`docker-compose.yml`, `docker/fastdds_profile.sh`).
2. **Cấu hình trên từng 3DR Solo & Laptop QGC (làm 1 lần):**
   - Đặt `SYSID_THISMAV = 1` (`solo1`), `2` (`solo2`), `3` (`solo3`) trên ArduPilot của từng Solo; đảm bảo luồng MAVLink 2 ra dây UART sang Pi (`SERIAL2_PROTOCOL = 2`, `SERIAL2_BAUD = 921` nếu nối trực tiếp TELEM2, hoặc thay `solo_relay.py` trên i.MX6 bằng MAVLink raw forwarder).
   - Trên Laptop Windows (`192.168.2.100`), cài QGroundControl và mở Windows Firewall Inbound cho **UDP `14550`**.
3. Cài `udev` rules (`99-ld19.rules`, `99-c270.rules`) lên cả 2 Pi và kiểm tra `/dev/ld19`, `/dev/c270` khi cắm cảm biến.
4. Bật UART GPIO trên cả 2 Pi (lưu ý cấu hình riêng cho Pi 4 trên `solo1` và Pi 5 trên `solo2`), xóa `console=serial0,115200`, reboot -> kiểm tra `/dev/ttyAMA0` + kiểm tra `mavlink-router` đẩy telemetry của cả 2 Solo về QGroundControl trên Laptop (`Vehicle 1` & `Vehicle 2`).
5. Chạy `scripts/bench_p2p_dds.py` giữa `solo1` và `solo2` (có tải mô phỏng 3 UAV) để xác nhận packet loss ~0% và latency 1 chiều `< 5–10 ms` qua `SOLO_SWARM_5G`.

### Bước 2 — Implement đa UAV phân tán & cầu nối MAVLink trong code ROS 2
1. **Nâng cấp `solo_bridge/bridge_node.py` hỗ trợ MAVLink 2 qua `mavlink-router`:**
   - Thêm backend `pymavlink` kết nối UDP `127.0.0.1:14540` (có thể giữ tùy chọn `protocol: mavlink | text` để tương thích ngược nếu cần), giữ nguyên toàn bộ ROS 2 topic/service `/<SOLO_NAME>/*` (`global_position`, `rel_alt`, `velocity`, `heading_deg`, `mode`, `armed`, `link_ok`, `cmd_vel`, `set_mode`, `arm`, `takeoff`) và có thể publish thêm điện áp pin / số vệ tinh cho `swarm_commander`.
   - Cấu hình `docker/autostart.sh` tự chạy `mavlink-routerd` (`/dev/ttyAMA0:921600` -> `127.0.0.1:14540` + `${GCS_IP}:14550`) trước khi launch `bridge`.
2. **Hệ tọa độ `world` chung (`solo_link_node.py` + config sân):**
   - Hỗ trợ `--uav uavX` và danh sách nhiều UAV trong `fleet`.
   - Hỗ trợ đọc gốc GPS chung (`origin_lat`, `origin_lon`, `field_yaw_deg`) từ config YAML hoặc nhận từ topic `/swarm/origin` (latch bởi 1 con hoặc laptop khi `DISARM` -> phát chung cho cả đàn).
3. **Tách namespace toàn bộ `/mpc/*` và bỏ hardcode `uav1`:**
   - Đổi `/mpc/enable`, `/mpc/reset_origin`, `/mpc/link_status`, `/mpc/status`, `/mpc/target_status` -> `/<uav>/mpc/...`.
   - Tham số hóa `uav_name` trong `target_observer.py`, `solo.launch.py`, `mpc_setpoint.launch.py`, `mpc_track.launch.py`.
4. **Chế độ phân tán P2P trong `controller_node.py`:**
   - Thêm `--local-uav uavX` -> dùng `TeamController(names, cfg, local_names=[uavX])`, chỉ đọc `/<uavX>/scan` cục bộ.
   - Publish & subscribe `/<uav>/mpc/shared_plan` (nominal + backup `StopPlan` với QoS `BEST_EFFORT`, `KEEP_LAST(1)`), nạp vào `self.team.predictions[other]` + `prediction_stamps[other]`.
   - Subscribe `/<other>/target/observation` của các con còn lại để đồng bộ `TargetTracker` và tập `seers`.
   - Sửa kiểm tra `GUIDED + armed`: chỉ bắt buộc chính mình (`local_uav`); hàng xóm mất `GUIDED` vẫn được giữ làm vật cản tránh va chạm.
   - Thêm subscriber `/swarm/mission_cmd` (`RELIABLE`) để nhận lệnh `START` (kèm `t_start`) và `STOP` (E-STOP) đồng loạt trên `solo_link_node.py`.

### Bước 3 — Viết `swarm_commander` (1 terminal trên Laptop) & nâng cấp scripts
1. Viết node TUI `solo_bridge/swarm_commander.py` (chạy qua SSH trong container `solo1` để tránh vấn đề WSL2 NAT):
   - Hiển thị 1 bảng live trạng thái của `solo1`, `solo2` (và `solo3`): `link`, `mode`, `armed`, `alt`, `obs`, `tag`, `origin`, `MPC state`, `leader/slot`.
   - Phím `G`: đưa cả đàn vào `GUIDED` (vẫn hover).
   - Phím `p`: nhập setpoint chung (cho test setpoint).
   - Phím `m`: kiểm tra Pre-flight Gate -> phát lệnh `START` đồng loạt (`t_start = now + 0.5 s`).
   - Phím `SPACE`: E-STOP toàn đàn (tắt MPC + hover, hoặc `H` đưa cả đàn về `LOITER`).
2. Nâng cấp `deploy_pi.sh`, `mpc_pi.sh`, `bag_pi.sh` hỗ trợ nhiều Pi (`192.168.2.101`, `192.168.2.102`, `192.168.2.103`), bật `AUTOSTART=sensors,bridge` khi sẵn sàng bay, và cập nhật `rviz/laptop.rviz` cho 3 UAV.

### Bước 4 — Lộ trình kiểm thử thực tế (2 UAV -> 3 UAV)
1. **Bench test khô (tháo cánh, 2 Pi + 2 Solo trên bàn):** Kiểm tra 1 cửa sổ QGroundControl trên Laptop hiện đủ `Vehicle 1` & `Vehicle 2` (pin, GPS, mode, không lỗi Pre-arm), `swarm_commander` hiển thị đủ 2 con, cùng gốc `world` (đặt cách nhau 2 m -> chênh tọa độ đúng ~2 m), bấm `G -> m -> SPACE` chạy đồng bộ, đo tải CPU thực khi chạy đồng thời `mavlink-router + LD19 + C270/AprilTag + Rust MPC` trên `solo1` (Pi 4B).
2. **Bay thử 2 UAV lệch tầng độ cao** (`solo1` ~2.2 m, `solo2` ~3.0 m): kiểm chứng cất cánh thủ công từng con -> bấm `G -> m` từ 1 terminal -> kiểm tra tránh nhau 2D, chọn Leader/Follower, chia slot và nút `SPACE` E-STOP.
3. **Nhân bản sang `solo3` (`192.168.2.103`)** (clone thẻ nhớ, đổi hostname, IP tĩnh `.103`, `SOLO_NAME=solo3`, Chrony client về `.101`) -> bay thử 3 UAV lệch tầng (`2.0 m / 2.7 m / 3.4 m`) -> sau khi log `mpc.jsonl` sạch mới hạ về cùng độ cao.
