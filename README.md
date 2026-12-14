# solo_ros - ROS 2 Humble trên Raspberry Pi cho 3DR Solo

Một container `solo` chứa: `solo_bridge` (ROS 2 <-> relay text trên i.MX6 qua `/dev/ttyAMA0`),
driver LiDAR LD19 (`/dev/ld19`) và camera C270 + AprilTag (`/dev/c270`). Image `solo_viz` (tùy chọn) để mở RViz trên màn hình Pi.

## Cài đặt lần đầu
```bash
bash scripts/install_docker.sh                 # rồi đăng xuất / đăng nhập lại
sudo cp udev/99-ld19.rules udev/99-c270.rules /etc/udev/rules.d/ && sudo udevadm control --reload && sudo udevadm trigger
cp .env.example .env                        # sửa ROS_PEERS (xem bên dưới)
docker compose build
docker compose up -d
```

## Tự khởi động
Container tự lên khi Pi bật (`restart: unless-stopped`) và chạy `docker/autostart.sh`:
build lại `solo_bridge` + `solo_mpc_hardware` từ `src/` (~2 s, không cần mạng), rồi launch
những gì `AUTOSTART` trong `.env` liệt kê (mặc định `sensors,bridge`; để trống = không chạy gì).
Log: `runs/autostart/{build,sensors,bridge}.log`.
```bash
docker logs solo                       # autostart đã chạy gì
tail -f runs/autostart/bridge.log
docker compose stop                    # tắt hẳn (không tự lên lại tới khi `docker compose up -d`)
docker compose restart                 # chạy lại sau khi sửa code trong src/
```
Đang bật autostart thì **không** launch lại sensors/bridge bằng tay (trùng thiết bị). Teleop vẫn chạy tay:
`docker exec -it solo bash` -> `ros2 run solo_bridge teleop_key`.

## Chạy node bằng tay (khi AUTOSTART= trống; mỗi node một terminal)
```bash
docker exec -it solo bash
ros2 launch solo_bridge bridge.launch.py    # Solo
ros2 launch solo_bridge ld19.launch.py      # LiDAR (z:= yaw:= cho vị trí lắp)
ros2 launch solo_bridge camera.launch.py    # C270 + AprilTag -> /solo3/camera/detections
```
Đang GUIDED / bay: luôn Ctrl+C bridge trước khi `docker compose down`.

## MPC (solo_mpc_hardware)
MPC chạy trong cùng container `solo`, nói chuyện với Solo chỉ qua các topic `/<SOLO_NAME>/*` của bridge (con này: `/solo3/*`).
Package `ros2_ws/src/solo_mpc_hardware` và `docker/mpc-py310-aarch64.lock` được **sinh tự động** từ repo
mô phỏng (`python3 scripts/export_hardware.py` trong `mpc_gz`), không sửa tay ở đây.
```bash
docker compose build        # lần đầu lâu hơn: pycddlib, pydecomp biên dịch trên Pi
docker exec -it solo bash
ros2 launch solo_mpc_hardware controller.launch.py
```
Log build có dòng `MPC numerical imports OK` và `Rust native MPC solver OK` là thư viện số đã sẵn sàng.
Mặc định MPC dùng backend **Rust thuần** (`SOLO_MPC_BACKEND=rust-native`, chứa `ripopt` + `rmumps` trong `rust/`,
build multi-stage với `-C target-cpu=native` cho Pi 4/Pi 5); đặt `SOLO_MPC_BACKEND=python` trong `.env`
(hoặc `bench_solver ... --backend python`) nếu muốn quay về CasADi + IPOPT để đối chiếu. Log MPC ghi vào `runs/`;
kernel numba biên dịch lần đầu được giữ trong volume `numba-cache`.

Hướng dẫn bay từng bước cho cả 2 test (người lái, lấy lại quyền, sự cố): [docs/huong_dan_bay_mpc.md](docs/huong_dan_bay_mpc.md).

### Test MPC setpoint (bay tới 1 điểm cố định, chưa tracking)
Phần riêng của test nằm trong `solo_bridge` (`mpc_setpoint.py`, `launch/mpc_setpoint.launch.py`,
`config/mpc_setpoint.yaml` kế thừa `solo_mpc_hardware/config/solo.yaml`), vì `solo_mpc_hardware` bị
`export_hardware.py` ghi đè. Khác `solo.yaml`: đích lấy từ `/target/ground_truth`, VMAX 0.5 m/s,
tắt lead pursuit (đích đứng yên), TERMINAL_STOP. Sân 50x50 m, điểm cất cánh ở giữa (25, 25).
```bash
# 1. Solo dưới đất, DISARM, mũi hướng về phía muốn làm "tiến" (world +y)
bash scripts/mpc_pi.sh start          # chờ "world origin latched"
bash scripts/bag_pi.sh start          # nên ghi bag
# 2. cất cánh bằng tay khiển lên 1.0-3.5 m (MPC giữ đúng độ cao lúc bấm m; `solo_link.enable_altitude_range` trong `mpc_setpoint.yaml`), trong teleop (laptop):
#    G (GUIDED) -> p "0 5" (5 m về phía trước) -> m (giao cho MPC)
#    phím di chuyển / SPACE: lấy lại quyền ngay; nút Fly trên tay khiển: MPC tự nhả
bash scripts/mpc_pi.sh status         # lý do của solo_link, khoảng cách tới đích
bash scripts/mpc_pi.sh stop           # sau khi hạ cánh; log: runs/mpc/<date_time>/
```

### Test MPC tracking (bám AprilTag trên robot)
`target_observer` (solo_bridge) đổi detection của apriltag_ros (`/<SOLO_NAME>/camera/detections`,
TF `camera_optical -> tag36h11:<id>`) sang world theo pose của Solo tại thời điểm chụp, rồi phát
`/uav1/target/observation`. Điểm phát ra là vị trí drone cần đứng để camera nhìn thẳng xuống tag
(`target_observer.aim: camera`, trừ độ lệch gắn camera ~10 cm về phía mũi). Config: `mpc_track.yaml` +
`mpc_field_track.yaml` (2.5 m, viewing_radius 0.45, `W_view` 10: drone bám theo quỹ đạo dự đoán của
tag nên không tụt lại khi robot bắt đầu chạy); 2.0 m: `mpc_track_2m.yaml` + `mpc_field_track_2m.yaml`.
Bundle A4 (tag 0 ở giữa + 4 tag nhỏ ở góc): mỗi tag thấy được cho một ước lượng tâm (tag 0) qua
`target_observer.bundle` (offset đo trên giấy) và `tag_frame: [left, down]` (trục x/y của apriltag_ros
so với chữ in, đã kiểm trên Pi); status `spread` (độ lệch giữa các ước lượng) bình thường 1-3 cm.
Sim, robot 0.3 m/s: 2.5 m giữ tag cả khi rẽ 90°; 2.0 m giữ được khi robot tăng tốc từ từ, rẽ nhẹ.
```bash
# 1. Solo dưới đất, DISARM, mũi = "tiến"; camera + apriltag_ros đang chạy
bash scripts/mpc_pi.sh start track    # hoặc: start track2m (2.0 m)
# 2. cất cánh bằng tay lên ~2.5 m (track2m ~2.0 m; không giới hạn độ cao, MPC giữ độ cao lúc bấm m;
#    xem tag trong RViz / teleop "TAG h=" = độ cao thật camera đo tới tag), giữ phía trên robot đứng yên,
#    teleop hiện "TAG fwd=.. right=.." -> G -> m. Drone canh tag vào giữa ảnh, SAU ĐÓ mới cho robot chạy.
#    Mất tag > 8 s: solo_link hover (target_unavailable); phím / SPACE lấy lại quyền như test setpoint
bash scripts/mpc_pi.sh status         # trạng thái solo_link + tag (seen, age, fwd/right so với camera)
```

## Discovery (multicast + unicast)
`ROS_PEERS` trong `.env` liệt kê IP của Pi và các laptop. Entrypoint sinh
`/tmp/fastdds_peers.xml`: giữ multicast LAN + localhost, thêm unicast tới các IP đó.
Đổi `.env` -> `docker compose up -d` -> trong shell: `ros2 daemon stop`.

Laptop (cùng ROS_DOMAIN_ID):
```bash
bash docker/fastdds_profile.sh "100.122.236.5,<ip-laptop>" > ~/fastdds_peers.xml
export FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds_peers.xml
export ROS_DOMAIN_ID=0
ros2 daemon stop && ros2 topic list
```

## RViz trên màn hình Pi
```bash
xhost +local:
docker compose --profile viz build rviz
docker compose --profile viz up rviz
```

## Camera C270 + AprilTag
Mọi topic và frame đều mang tên xe `SOLO_NAME` (con này `solo3`), để nhiều Solo dùng chung một mạng ROS:
Pipeline: `/solo3/camera/image_raw` -> `rectify` -> `/solo3/camera/image_rect` -> `apriltag` ->
`/solo3/camera/detections` + TF `solo3/camera_optical -> solo3/tag36h11:<id>`; TF tĩnh
`solo3/base_link -> solo3/camera_optical`. LiDAR: `/solo3/scan`, TF `solo3/base_link -> solo3/base_laser`.
(mặc định camera nhìn thẳng xuống, mép trên ảnh hướng về mũi).

- Kích thước tag: `config/tag_sizes.yaml` theo id (cạnh ô đen, mét; bundle trên robot: tag 0 = 0.105,
  tag 1-4 = 0.066); id khác dùng `size` trong `config/apriltag.yaml`.
- `decimate: 1.0` (độ phân giải gốc): tag 6.6 cm ở 2-2.5 m mất hẳn với 2.0 (thử bằng bag thu nhỏ ảnh).
  Camera + apriltag ~45% một nhân Pi 5 (2.0: ~25%), vẫn 10 Hz.
- Camera mặc định chạy driver OpenCV `c270_camera` ở 10 Hz (`fps:=` để đổi). Driver v4l2 không đặt được FPS.
- Calibrate lại (cần `ros2 launch solo_bridge camera.launch.py driver:=v4l2` để COMMIT ghi được vào yaml):
```bash
xhost +local:
docker compose --profile viz run --name calib rviz \
  ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
  --ros-args -r image:=/solo3/camera/image_raw -p camera:=/solo3/camera
# CALIBRATE -> COMMIT (ghi vào config/c270_640x480.yaml) hoặc SAVE rồi:
docker cp calib:/tmp/calibrationdata.tar.gz . && docker rm calib
```
