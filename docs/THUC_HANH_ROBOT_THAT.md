# Phiếu thực hành: kết nối → quét map → Navigation

Tài liệu dùng cho TurtleBot 4 và ROS 2 Humble, trên laptop có cài/build dự án. Robot thật và mạng mỗi phòng lab có thể khác; đọc [hướng dẫn kết nối chi tiết](KET_NOI_ROBOT3.md) khi cần lấy cấu hình DDS hoặc xử lý lỗi. Phần mềm điều hướng robot thật chưa được xác minh đầy đủ trên phần cứng.

Mở terminal trong **thư mục gốc của repository này** (thư mục có `scripts/start_project.sh`), không phải repository bài tập cũ. Lần đầu cần build theo [README](../README.md).

## 1. Kết nối và kiểm tra chỉ đọc

1. Cấp nguồn robot; cho laptop và robot vào mạng phù hợp. Xem IP trên robot và xác định domain, middleware, Discovery Server, namespace thực tế theo [hướng dẫn chi tiết](KET_NOI_ROBOT3.md).
2. Cấu hình các biến ROS trong terminal như mục kết nối thủ công. Không source `scripts/sim_env.sh`.
3. Đặt namespace thực tế. Ví dụ sau chỉ đúng khi robot thực sự dùng `/robot3`:

   ```bash
   export TB4_NS=/robot3
   ```

   Nếu đã source `scripts/robot3_env.sh` cùng file cấu hình cục bộ, có thể dùng `export TB4_NS="${ROBOT_NAMESPACE:-}"`. Đối chiếu namespace trong `config/profiles/robot.yaml`; sửa profile nếu khác. Nếu không có namespace, đặt `export TB4_NS=''`.
4. Kiểm tra scan và odometry từ robot thật:

   ```bash
   /usr/bin/python3 scripts/lab_project.py doctor \
     --scan-topic "${TB4_NS}/scan" --odom-topic "${TB4_NS}/odom"
   ros2 topic echo --once --qos-reliability best_effort "${TB4_NS}/scan"
   ros2 topic echo --once --qos-reliability best_effort "${TB4_NS}/odom"
   ```

   Hai topic phải có dữ liệu mới. Nếu thiếu dữ liệu, dừng lại và kiểm tra kết nối/namespace thay vì gửi lệnh chạy. Kiểm tra thêm topic ảnh, CameraInfo và TF LiDAR/camera phù hợp profile; kiểm tra đồng hồ robot và laptop đồng bộ vì bộ an toàn kiểm tra thời gian dữ liệu.

## 2. Thử điều khiển tay

Dọn trống vùng thử, cử người giám sát dừng vật lý và bảo đảm không có bộ điều khiển khác đang phát vận tốc. Nếu robot ở dock, xem lệnh rời dock trong hướng dẫn kết nối; lệnh đó làm robot di chuyển.

```bash
/usr/bin/python3 scripts/lab_teleop.py --topic "${TB4_NS}/cmd_vel"
```

Thử W/S/A/D thật ngắn, Space dừng, Q thoát. Đây là teleop trực tiếp để kiểm tra phần cứng; không coi nó là chế độ tự tránh người/vật cản của dự án. Thoát teleop trước bước sau.

## 3. Quét và lưu map phòng thật

Trong terminal đã cấu hình DDS, sau khi đối chiếu `config/profiles/robot.yaml`:

```bash
bash scripts/start_project.sh robot --profile config/profiles/robot.yaml --new-scan
```

Lệnh khởi động phiên robot thật, không mở Gazebo. Chọn **THỦ CÔNG** trên bảng để bắt đầu thử, theo dõi RViz và quét chậm quanh phòng. Khi map đủ dùng: **DỪNG QUÉT** → chờ robot đứng yên → tab **MAP VÀ ĐỊA ĐIỂM** → nhập tên → **LƯU MAP** → xác nhận bằng nút, câu “Xác nhận” hoặc ngón cái. Kiểm tra map trên RViz, đặc biệt tường bị lệch hoặc lặp.

Map đã xác nhận được ghi trong `maps/user_saved/` cùng `destinations.yaml`; xem đường dẫn phiên tại `results/latest_project_session.txt`. Mặc định dừng quét không tự lưu map. Sau lưu, chương trình dự kiến chuyển từ SLAM sang AMCL trong cùng phiên; chờ báo sẵn sàng trước khi lưu địa điểm. Nếu chỉ muốn quét tay và tự bấm lưu, xem [hướng dẫn terminal](CAU_TRUC_DU_AN.md).

Nếu bấm **DỪNG QUÉT** rồi chọn lại **THỦ CÔNG** hoặc **QUÉT TỰ ĐỘNG** trong phiên quét, chương trình chờ robot đứng yên và tạo map SLAM mới từ đầu. Muốn giữ map đang quét thành bản có tên, hãy lưu và xác nhận trước. Map đã lưu có tên không bị ghi đè. Chuyển thẳng giữa hai chế độ mà không bấm dừng sẽ tiếp tục map hiện tại.

Nếu robot không chạy, kiểm tra log trong thư mục phiên ở `log/sessions/`: đặc biệt `robot_sensors.log`, `slam.log`, `nav.log` và `hri.log`. Bộ lọc an toàn yêu cầu LiDAR và dữ liệu nhận diện người hợp lệ; camera, model, TF hoặc thời gian không hợp lệ có thể khiến xe giữ vận tốc 0. Không tắt bộ lọc để ép robot chạy.

## 4. Mở lại map và định vị

Dừng phiên robot bằng Ctrl+C trong terminal phiên. Lần sau mở map đã lưu bằng cấu hình DDS tương tự:

```bash
bash scripts/start_project.sh robot --profile config/profiles/robot.yaml \
  --catalog "maps/user_saved/TEN_THU_MUC_MAP/destinations.yaml"
```

Thay `TEN_THU_MUC_MAP` bằng tên thư mục thực tế. Khi RViz yêu cầu, chọn **2D Pose Estimate**, đặt vị trí và hướng thật của robot; kiểm tra scan khớp tường. Không dùng map hoặc vị trí khởi đầu của Gazebo cho phòng lab thật.

## 5. Dạy địa điểm và thử Navigation

Sau khi đã định vị: đưa robot tới vị trí trống và đứng yên rồi dùng **LƯU VỊ TRÍ XE**, hoặc chọn **Publish Point** trên RViz, chọn điểm trống rồi dùng **LƯU ĐIỂM ĐÃ CHỌN**. Nhập tên và xác nhận. Dùng một đích gần cho lần thử đầu.

Trong terminal thứ hai đã cấu hình cùng DDS, source ROS và `install/setup.bash`, rồi kiểm tra chỉ đọc:

```bash
python3 scripts/robot_preflight.py --profile config/profiles/robot.yaml \
  --catalog "maps/user_saved/TEN_THU_MUC_MAP/destinations.yaml" --seconds 10
```

Chỉ thử tự điều hướng sau khi các kiểm tra báo `passed: true`, TF/scan khớp thực tế và có người giám sát. Kết quả này không chứng minh camera nhận diện đủ mọi người hay robot sẽ tránh được mọi va chạm. Chọn địa điểm trên bảng để đi, hoặc dùng giọng nói/cử chỉ đã kiểm tra. Khi đến đích robot phản hồi, không yêu cầu xác nhận đến nơi.

### Chế độ chỉ dùng LiDAR trong buổi thử

Trong bản profile robot dùng riêng cho phiên thử, có thể đặt `lidar_only_operation: true` để quét và điều hướng không chờ camera. Phiên vẫn khóa khi scan cũ/mất hoặc vật đo được trong ngưỡng LiDAR mặc định 0,30 m, và giới hạn vận tốc tối đa 0,08 m/s, xoay 0,3 rad/s. Kiểm tra `robot_preflight.py` ở chế độ này không yêu cầu ảnh hay TF camera và sẽ ghi `camera_required: false`.

Chế độ này **không phân biệt người với vật**, không thấy vật ngoài mặt phẳng quét và chưa được xác minh chuyển động trên phần cứng. Chỉ thử trong khu vực không có người qua lại, luôn giám sát và sẵn sàng dừng. Muốn thử phần người–robot sau này, tắt cấu hình này, kết nối camera và kiểm thử lại. Robot trên dock hoặc có vật dưới ngưỡng dừng có thể vẫn không điều khiển được.

## 6. Dừng và ghi kết quả

Dùng nút **DỪNG**, lệnh “Dừng”, hoặc Ctrl+C của phiên; nếu robot không dừng, dùng phương tiện dừng vật lý theo quy định phòng lab. Ghi namespace/topic, kết quả `doctor`/`preflight`, đường dẫn map, thời gian và hiện tượng lỗi để chẩn đoán sau. Không đưa mật khẩu, file cấu hình mạng hoặc dữ liệu cá nhân lên GitHub.
