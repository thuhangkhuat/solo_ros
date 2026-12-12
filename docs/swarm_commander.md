# Điều phối MPC phân tán trên 2–3 Pi

Đã thử offline với hai và ba controller dùng solver Rust. Chưa kiểm thử trên ROS 2/DDS giữa các Pi, chưa đo độ lệch START và chưa bay thật. Thử trên bàn, tháo cánh trước. Gate sẽ chặn START nếu thiếu điều kiện bay, kể cả khi thử trên bàn.

## Chuẩn bị

Mỗi Pi chạy một bridge, cảm biến và một launch MPC. Dùng chung ROS domain, DDS peers, đồng hồ Chrony, fleet, sân và cấu hình nhiệm vụ. Kiểm tra `SOLO_NAME` riêng cho mỗi bridge. Trong container `solo`, build lại để cài entry point và các YAML mới.

```bash
cd /ros2_ws
colcon build --symlink-install --packages-select solo_mpc_hardware solo_bridge
source install/setup.bash
```

Trong từng shell ROS đã source, đặt các biến bên dưới. Để chạy hai UAV, dùng bản sao fleet bỏ `uav3` và bản sao sân còn hai `starts` trên mọi máy. Xem [gốc world chung](world_origin.md) để chọn mốc và kiểm tra tọa độ. Mỗi phiên chỉ chọn **một** trong hai dòng `settings`.

```bash
cfg="$(ros2 pkg prefix --share solo_mpc_hardware)/config"
fleet="$cfg/swarm_fleet.yaml"
field="$cfg/swarm_field.yaml"
settings="$cfg/swarm_setpoint.yaml"
# settings="$(ros2 pkg prefix --share solo_bridge)/config/swarm_track.yaml"
common=(--fleet "$fleet" --scenario "$field" --settings "$settings")
```

1. Khi cả đàn còn DISARM, mở đúng **một** tiến trình `ros2 run solo_mpc_hardware swarm_origin "${common[@]}"` trên máy điều phối cùng mạng DDS. Có thể đặt trên `solo1` nếu laptop không kết nối DDS trực tiếp.
2. Trên mỗi Pi, đặt `uav` theo tên logic trong fleet và chạy **một** lệnh launch tương ứng. Launch đã chạy `solo_link`, không mở thêm adapter từ bài thử gốc. Với tracking, launch cũng mở `target_observer`.

   ```bash
   uav=uav1   # uav2 trên solo2, uav3 trên solo3
   opts=(fleet:="$fleet" scenario:="$field" settings:="$settings" uav_name:="$uav")
   # Setpoint chung
   ros2 launch solo_mpc_hardware solo.launch.py "${opts[@]}"
   # Hoặc tracking AprilTag
   # ros2 launch solo_bridge mpc_track.launch.py "${opts[@]}"
   ```

3. Từ laptop, mở `ssh -t pi@192.168.2.101 'docker exec -it solo bash'` (đổi tài khoản nếu cần). Đặt lại các biến dùng chung ở trên rồi chạy trong container.

   ```bash
   ros2 run solo_bridge swarm_commander "${common[@]}"
   ```

## Scripts trên laptop

Chạy Bash từ thư mục repo. `--pis all` chọn cả ba Pi. Có thể thay `all` bằng danh sách IP cách nhau bằng dấu phẩy, ví dụ `192.168.2.101,192.168.2.102`. IP cuối `101/102/103` tương ứng với bridge `solo1/solo2/solo3` và MPC `uav1/uav2/uav3`, kể cả khi đảo thứ tự. Đặt `PI_USER` nếu SSH không dùng tài khoản `pi`. Bỏ `--pis` để dùng cú pháp một UAV cũ.

1. Kiểm tra `.env` của từng Pi có đúng `SOLO_NAME`, cùng domain và `ROS_PEERS=192.168.2.100,192.168.2.101,192.168.2.102,192.168.2.103`. Trên bàn, dùng `bash scripts/deploy_pi.sh --pis 192.168.2.101,192.168.2.102` để giữ nguyên `.env` và build trong container đang chạy. Khi đã lắp lên drone, DISARM và dừng các phiên ghi trước khi chạy `bash scripts/deploy_pi.sh --pis all --mounted`. Lệnh này sửa `AUTOSTART=sensors,bridge` trong từng `.env`, build image và chạy lại dịch vụ `solo`. Build có thể cần Internet. Kiểm tra log trong `runs/autostart/` trên từng Pi.
2. Chạy một `swarm_origin` như bước 1 ở trên. Thay các lệnh launch ở bước 2 bằng `bash scripts/mpc_pi.sh --pis all start setpoint` hoặc `start track`. Với hai Pi, chọn đúng hai IP và đặt `SWARM_FLEET`, `SWARM_FIELD` thành đường dẫn tuyệt đối trong container tới hai YAML đã chỉnh cho hai UAV. Có thể đặt `SWARM_SETTINGS` tương tự. Dùng cùng các file đó cho origin và commander. Danh sách IP chỉ chọn máy chạy lệnh, không sửa fleet.
3. Mở commander như bước 3. Script chỉ khởi chạy lần lượt, không phát START. Kiểm tra `origin_id` và `origin_ready` của cả đàn. Dùng `bash scripts/mpc_pi.sh --pis all status` hoặc thay `status` bằng `log` để xem 40 dòng gần nhất mỗi Pi. Nếu một máy lỗi, script tiếp tục các máy khác và trả mã khác 0. Kiểm tra từng máy trước khi chạy lại.
4. Trên laptop ROS 2 Humble, chạy `bash scripts/view_laptop.sh --swarm`. RViz dùng TF `world → soloN/base_link` từ `solo_link` sau khi chốt gốc. LiDAR lần lượt màu đỏ, xanh lá và xanh dương. Laptop giải nén ba camera riêng. Dùng `bash scripts/view_laptop.sh` cho một UAV ở hotspot cũ.
5. Ghi bằng `bash scripts/bag_pi.sh --pis all start bench01`. Sau khi hạ cánh và DISARM, chạy `bash scripts/bag_pi.sh --pis all stop`, `bash scripts/mpc_pi.sh --pis all stop`, rồi `bash scripts/bag_pi.sh --pis all fetch bench01`. Bag cùng tên được tách vào `runs/bags/soloN/bench01`. Lệnh `rm` xóa bag trên mọi Pi được chọn.

Kiểm tra script offline bằng `bash scripts/test_pi_targets.sh`. SSH, Docker và rsync đều được mô phỏng.

## Bảng và phím

Bảng lấy tên bridge từ `link_status.vehicle`. Các cột hiển thị link, mode, armed, độ cao tương đối (m), điện áp (V), khoảng cách LiDAR gần nhất (m), tag, phần đầu mã gốc và leader/slot. Dòng MPC hiển thị trạng thái, lý do và tuổi bản tin link. Dấu `-` là thiếu dữ liệu. Kiểm tra cùng `origin_id` đầy đủ và `origin_ready` trước khi cất cánh thủ công. Không chạy teleop song song.

| Phím | Thao tác |
|---|---|
| `G` | Phát STOP để hover, gọi `/<vehicle>/set_mode` bất đồng bộ sang GUIDED cho các máy có link mới, đã armed và cao ít nhất 0,5 m. Xem mode thực tế trên bảng. |
| `p` | Trong bài setpoint, khi MPC tắt, nhập **XY tuyệt đối trong world** theo mét, ví dụ `-2.5,4` rồi Enter. Esc hủy. Commander phát một mục tiêu tĩnh trên `/target/ground_truth` ở 10 Hz. MPC chọn leader và chia slot theo thuật toán hiện có. |
| `m` | Chỉ khi `ALL READY`. Phát START với thời điểm ROS hiện tại cộng 0,5 s. Từng máy giữ độ cao tại thời điểm nhận quyền. |
| `SPACE` | Hủy nhập, hủy lịch START, tắt MPC và gửi vận tốc 0 ngay khi link nhận STOP. Giữ nguyên mode. |
| `H` | Phát STOP rồi yêu cầu LOITER trên các bridge đã phát hiện. |
| `q` hoặc Ctrl+C | Phát STOP khi thoát bình thường. Mất SSH đột ngột không bảo đảm phát STOP. |

Gate kiểm tra dữ liệu mới trên từng máy, bridge riêng, cùng gốc đã xác nhận, armed, GUIDED, độ cao, pose, LiDAR, đúng fleet và chế độ, controller sẵn sàng, link đã nhận quỹ đạo mới và MPC chưa bật. Tracking cần ít nhất một UAV vừa thấy tag. Setpoint cần mọi controller đã tính với đúng XY vừa nhập.

Commander phát STOP nếu thiếu xác nhận lịch trước START, một link báo lỗi khi nhận quyền hoặc thiếu xác nhận bật MPC sau 0,3 s. Trong khoảng chờ xác nhận, có thể chỉ một phần đàn bắt đầu di chuyển. Lệnh qua mạng không bảo đảm tới máy bị mất kết nối. Giữ quyền can thiệp bằng RC.

## Giao tiếp và kiểm thử

- `/swarm/mission_cmd` dùng JSON trong `std_msgs/String`, RELIABLE, volatile. Mỗi lệnh phát ba lần. START mang `cmd`, `origin_id`, `t_start` (giây ROS). STOP hủy cả lịch đang chờ. `link_status.t_start` là lịch chờ, `last_start` là mốc lịch đã bật và `mission_error` ghi lý do từ chối.
- `--local-uav` chỉ tạo solver, đọc scan và xuất lệnh cho UAV cục bộ. Các Pi nhận pose, velocity, trạng thái và quan sát mục tiêu của nhau. `/<uav>/mpc/shared_plan` dùng BEST_EFFORT, KEEP_LAST(1), gồm dự đoán và nhánh dừng có timestamp riêng. Khi plan quá ba bước hoặc hàng xóm thoát GUIDED, controller dự đoán từ trạng thái đo. Nếu pose hoặc velocity hàng xóm quá hạn, controller ngừng cấp quỹ đạo mới.
- Từ thư mục repo, với hai package trong `PYTHONPATH`, chạy `python -m unittest discover -s ros2_ws/src/solo_mpc_hardware/test -p test_swarm.py -v`. Các bài tích hợp cần thư viện Rust đã build. Transport, clock và cảm biến được mô phỏng, không kết nối phần cứng.
