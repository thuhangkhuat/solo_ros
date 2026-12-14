# Gốc GPS chung cho nhiều Solo

Mặc định, `swarm_origin` trên laptop lấy trung bình 200 mẫu vị trí GPS/EKF của **uav1** khi cả đàn đứng yên và DISARM. Điểm đó là `(0, 0)` theo mét cho mọi UAV trong phiên. UAV1 bay đi hoặc đổi leader thì gốc vẫn ở chỗ cũ. Mỗi Pi tiếp tục dùng vị trí GPS/EKF của chính nó.

Với `field_yaw_deg: 0.0`, +X hướng Đông và +Y hướng Bắc. Nếu UAV2 ở cách mốc 10 m về Đông thì vị trí lý tưởng là `(10, 0)`. Không cộng thêm `starts[1]`. Trong swarm, `starts` mô tả bố trí dự kiến trong scenario. Góc dương xoay trục +X ngược chiều kim đồng hồ từ hướng Đông. Độ cao vẫn dùng `rel_alt` theo home của từng máy, nên đây mới là gốc chung trên mặt phẳng XY.

## Chọn chế độ trước khi chạy

Dùng cùng một bản [YAML sân](../ros2_ws/src/solo_mpc_hardware/config/swarm_field.yaml) trên laptop và mọi Pi.

| Tham số sân | Mặc định | Khi dùng sân cố định |
|---|---|---|
| `origin_mode` | `from_uav` | `fixed` |
| `origin_uav` | `uav1` trong fleet | Bỏ qua |
| `origin_lat`, `origin_lon` | `null`, không dùng | Điền vĩ độ và kinh độ WGS84 của mốc đã đo, theo độ thập phân |
| `field_yaw_deg` | `0.0` | Góc trục sân đã chọn |

Số mẫu nằm ở `solo_link.origin_samples` trong [solo.yaml](../ros2_ws/src/solo_mpc_hardware/config/solo.yaml). 200 mẫu mất khoảng 20 giây ở 10 Hz, 40 giây ở 5 Hz. Các bản tin lặp cùng timestamp chỉ tính một lần. Giữ UAV1 đứng yên trong suốt thời gian này. Phần mềm chưa tự đánh giá độ trôi, HDOP hay trạng thái đứng yên.

**Chuyển dự phòng thủ công** bằng cách chọn `fixed` và điền đủ hai tọa độ trước khi khởi động cả phiên. Kiểm tra lại giới hạn sân, hướng trục và waypoint theo mốc mới. Chế độ này bỏ bước lấy trung bình, vẫn cần laptop, vị trí hợp lệ và xác nhận DISARM từ mọi thành viên. Nếu mất GPS hoặc thiếu UAV1, hệ thống không tự chuyển mốc.

## Thử trên bàn, tháo cánh

Đây là bài kiểm tra tọa độ. Các lệnh dưới đây chỉ khởi động phần chốt gốc và adapter, chưa chạy controller P2P hay đồng bộ START/STOP. Dùng môi trường ROS 2 đã source trên mỗi máy, cùng ROS domain, DDS kết nối được và đồng hồ đã đồng bộ. Khởi động `solo_bridge` riêng trên các Pi.

1. Trong workspace ROS 2 trên mỗi máy, build lại để cài executable và YAML mới.

   ```bash
   colcon build --symlink-install --packages-select solo_mpc_hardware
   source install/setup.bash
   ```

2. Trong mỗi terminal, đặt các đối số dùng chung. [Fleet mẫu](../ros2_ws/src/solo_mpc_hardware/config/swarm_fleet.yaml) có ba UAV. Nếu chỉ thử hai máy, dùng bản sao fleet bỏ `uav3` trên tất cả các máy và sửa scenario còn hai `starts` tương ứng. Nếu dùng YAML tự chỉnh, trỏ đối số tới bản sao đó.

   ```bash
   cfg="$(ros2 pkg prefix --share solo_mpc_hardware)/config"
   common=(--fleet "$cfg/swarm_fleet.yaml" --scenario "$cfg/swarm_field.yaml" --settings "$cfg/solo.yaml")
   ```

3. Trên laptop, chạy **một** tiến trình điều phối.

   ```bash
   ros2 run solo_mpc_hardware swarm_origin "${common[@]}"
   ```

4. Trên từng Pi, chạy đúng một dòng tương ứng. `SOLO_NAME` phải khớp namespace mà bridge đang phát. `--uav` là tên logic trong fleet.

   ```bash
   SOLO_NAME=solo1 ros2 run solo_mpc_hardware solo_link --uav uav1 "${common[@]}"
   SOLO_NAME=solo2 ros2 run solo_mpc_hardware solo_link --uav uav2 "${common[@]}"
   SOLO_NAME=solo3 ros2 run solo_mpc_hardware solo_link --uav uav3 "${common[@]}"
   ```

5. Kiểm tra từng thành viên, thay `uav1` bằng tên tương ứng.

   ```bash
   ros2 topic echo /swarm/origin --qos-reliability reliable --qos-durability transient_local --once
   ros2 topic echo /uav1/mpc/link_status --once
   ros2 topic echo /uav1/mpc/pose --qos-reliability best_effort --once
   ```

## Đọc kết quả

- Laptop đọc `/<uav>/mpc/link_status`. Mỗi tên phải có namespace bridge riêng, `disarmed: true`, link và fix còn mới. Mất điều kiện trong lúc lấy mẫu sẽ xóa phần mẫu đang tích lũy. Mặc định ngưỡng thời gian là 1,5 giây.
- Laptop phát `/swarm/origin` dạng JSON trong `std_msgs/String`, QoS RELIABLE + TRANSIENT_LOCAL, depth 1. Bản đầu có `ready: false`, mã phiên `id`, mã tiến trình từng Pi trong `members`, nguồn, tọa độ và góc. Pi chỉ nhận khi DISARM, đúng phiên và khớp cấu hình. Mỗi Pi trả lại `origin_id` qua `link_status`.
- Khi đủ xác nhận, laptop phát cùng mốc với `ready: true`. Kiểm tra **mọi Pi** có cùng `origin_id` và `origin_ready: true`. Chỉ thấy log `world origin latched` chưa đủ. Trước xác nhận, `/<uav>/mpc/enable` từ chối bật MPC.
- So sánh chênh lệch XY với khoảng cách và hướng đo trên sân, ghi lại độ trôi khi đứng yên. Dùng chung gốc không loại bỏ sai số GPS riêng của từng máy. Không coi khoảng cách 2 m là độ chính xác được bảo đảm.
- Nếu chưa chốt được, kiểm tra danh sách fleet, `vehicle`, `disarmed`, `fix_stamp`, đồng hồ, mode và góc trên mọi máy. Nếu một Pi khởi động lại sau khi đã phát mốc, mã tiến trình mới sẽ không nhận mốc cũ. Để tạo phiên mới, đưa cả đàn về DISARM rồi khởi động lại toàn bộ `solo_link` và `swarm_origin`. Reset riêng từng Pi bị từ chối trong swarm.

## Một UAV

Fleet một UAV tự chốt tại `solo_link`, giữ các đường dẫn `/mpc/*` và không cần laptop chạy `swarm_origin`. Cấu hình `solo.yaml` + `field.yaml` dùng gốc `(0, 0)`, +Y Bắc, biên mỗi trục từ −1 đến 49 m. Riêng `setpoint`, `track`, `track2m` bật `single_takeoff_frame` để giữ cách đặt mũi và offset cũ trong [hướng dẫn một UAV](huong_dan_bay_mpc.md). Chế độ đó bị từ chối với fleet nhiều UAV.
