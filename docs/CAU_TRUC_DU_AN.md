# TurtleBot 4 — Cấu trúc dự án và hướng dẫn chạy từng bước

Tài liệu này tách riêng **mô phỏng**, **robot thật dùng Fast DDS Discovery Server**, và **robot khác**. Mỗi khối `bash` có thể sao chép vào terminal. Hãy đọc dòng mô tả phía trên khối trước khi chạy và chờ lệnh trước kết thúc hoặc sẵn sàng.

Máy cần Ubuntu 22.04, ROS 2 Humble, các phụ thuộc và dự án đã build. Máy mới clone làm theo [hướng dẫn cài đặt](../README.md) trước. Các lệnh dưới mặc định dùng bản clone tại `~/turtlebot4-hri-multimodal`. Nếu dự án nằm ở nơi khác, mở terminal tại thư mục gốc của dự án rồi chạy `export TB4_PROJECT_DIR="$PWD"` trước khi sao chép các bước.

## 1. Cấu trúc dự án

```text
TurtleBot 4_cuoiky_ttn_robot/
├── README.md, package.xml, CMakeLists.txt
├── config/                Cấu hình Nav2, SLAM, RViz và profile robot
├── docs/                  Hướng dẫn và tài liệu
├── launch/                Các thành phần ROS 2 được khởi chạy
├── maps/                  Map mẫu và map đã lưu trên máy
├── models/                Model cử chỉ và nhận diện người
├── scripts/               Bảng điều khiển, giọng nói, camera, điều hướng
├── tests/                 Kiểm thử
├── urdf/, worlds/         Mô hình robot và môi trường mô phỏng
├── build/, install/       Kết quả build trên máy này
└── log/, results/         Nhật ký và chỉ mục map trên máy này
```

- `scripts/start_saved_map_sim.sh`: mô phỏng từ bản sao map robot đã lưu.
- `scripts/start_project.sh`: phiên đầy đủ quét map hoặc mở map đã lưu.
- `scripts/start_manual_mapping.sh`: bảng quét tay gọn cho robot thật.
- `scripts/offline_places_panel.py`: thêm/xóa địa điểm trên map thật khi không kết nối xe.
- `config/profiles/robot_gd2_camera.yaml`: profile robot không namespace, có camera và nhận diện người.
- `config/profiles/robot_gd2_lidar.yaml`: profile chỉ LiDAR, **không nhận diện người**.

Map tự lưu, model, môi trường ảo và kết quả build có thể không có trong bản clone GitHub. Đặc biệt, GD2 là dữ liệu lưu cục bộ trên laptop này; máy khác cần được chuyển đủ thư mục map và cài phụ thuộc riêng.

Nếu backend micro `sounddevice` báo thiếu PortAudio, cài gói Ubuntu trong terminal:

```bash
sudo apt install libportaudio2
```

Gói này dành cho Ubuntu 22.04 amd64. Chế độ micro liên tục mặc định dùng PulseAudio; máy khác có thể cài phụ thuộc qua `rosdep` theo README.

## 2. Mô phỏng — không kết nối robot thật

Chỉ mở **một** phiên mô phỏng của dự án tại một thời điểm. Các launcher mô phỏng dùng ROS domain 98 và cấu hình cục bộ; không dùng terminal đó để điều khiển robot thật.

### 2.1. Map mê cung có sẵn

**Bước 1 — mở terminal, vào dự án:**

```bash
cd "${TB4_PROJECT_DIR:-$HOME/turtlebot4-hri-multimodal}"
```

**Bước 2 — mở map mê cung, RViz, bảng điều khiển và Navigation:**

```bash
bash scripts/run_maze.sh
```

Chờ dòng `READY` và giữ terminal mở để xem phản hồi nhận lệnh, đến đích và cảnh báo. RViz hiển thị map. Cửa sổ **TurtleBot 4 - Robot camera** hiển thị góc nhìn của camera gắn trên xe ảo. Bảng điều khiển mở ở tab **MAP VÀ ĐỊA ĐIỂM**.

- Để dạy điểm trên map, bấm **Publish Point** trong RViz rồi chọn một ô trắng đủ xa vật cản. Nhập tên trên bảng, bấm **LƯU ĐIỂM ĐÃ CHỌN**, rồi bấm **XÁC NHẬN LƯU**. Nếu muốn lấy vị trí hiện tại của xe, dùng **LƯU VỊ TRÍ XE**.
- Để dời một địa điểm đã lưu, dùng **Publish Point** chọn vị trí mới, chọn tên cũ trong danh sách, bấm **DỜI ĐỊA ĐIỂM ĐÃ CHỌN** rồi **XÁC NHẬN LƯU**.
- Trong tab **ĐIỀU KHIỂN**, thanh tiến/lùi mặc định là **0,22 m/s** và chỉnh được đến **0,26 m/s**. Thanh xoay tay mặc định là **0,50 rad/s**. Bật micro hoặc webcam cử chỉ tại đây nếu cần.
- Để chạy tới một điểm đã lưu, chọn tên và bấm **ĐI ĐẾN ĐỊA ĐIỂM ĐÃ CHỌN**. Bạn cũng có thể dùng **Nav2 Goal** để chạy tới một điểm trên RViz.

**Bước 3 — tùy chọn mở thêm cửa sổ Gazebo:** mở **terminal thứ hai**, dán:

```bash
export IGN_PARTITION=tb4_cuoiky_maze_98
ign gazebo -g
```

Đóng cửa sổ Gazebo hoặc nhấn `Ctrl+C` trong terminal thứ hai để đóng riêng cửa sổ này. Dừng toàn bộ phiên bằng `Ctrl+C` tại terminal thứ nhất; chờ các tiến trình đóng trước khi chọn mục khác.

### 2.2. Mô phỏng Navigation trên GD2 đã lưu

**Bước 1 — vào dự án:**

```bash
cd "${TB4_PROJECT_DIR:-$HOME/turtlebot4-hri-multimodal}"
```

**Bước 2 — nhập đường dẫn đến GD2 hoặc map thật đã lưu:**

```bash
read -r -p 'Đường dẫn đến destinations.yaml của map đã lưu: ' TB4_CATALOG
test -f "$TB4_CATALOG" && echo 'Đã tìm thấy catalog' || echo 'Kiểm tra lại đường dẫn catalog'
```

Cần chép đủ thư mục bản đồ, gồm tệp YAML, ảnh map và catalog địa điểm. Bản clone GitHub có map mê cung ở mục 2.1.

**Bước 3 — mở GD2 trong mô phỏng:**

```bash
bash scripts/start_saved_map_sim.sh --catalog "$TB4_CATALOG"
```

Chờ `SẴN SÀNG`. RViz, bảng điều khiển và cửa sổ camera robot mô phỏng mở; Gazebo chạy nền. Trên bảng, chọn tab **MAP VÀ ĐỊA ĐIỂM** → chọn địa điểm → **ĐI ĐẾN ĐỊA ĐIỂM ĐÃ CHỌN**. Thanh tiến/lùi đặt tốc độ tối đa; thanh xoay dùng khi lái tay. Micro và webcam cử chỉ ban đầu tắt trong phiên này, bấm bật nếu muốn thử.

**Bước 4 — tùy chọn mở cửa sổ Gazebo:** mở **terminal thứ hai**:

```bash
export IGN_PARTITION=tb4_cuoiky_saved_map_98
ign gazebo -g
```

GD2 mô phỏng dùng **bản sao tạm** của map và địa điểm. Địa điểm thêm/xóa trong phiên này không ghi vào GD2 gốc. Tường Gazebo được dựng gần đúng từ map 2D, và người mô phỏng dùng dữ liệu Gazebo; đây không phải kiểm chứng phòng lab hay camera thật. Đóng bảng hoặc nhấn `Ctrl+C` tại terminal phiên để dừng.

### 2.3. Thêm hoặc xóa địa điểm GD2 khi không có xe

Đóng phiên mô phỏng GD2 trước, rồi mở terminal:

```bash
cd "${TB4_PROJECT_DIR:-$HOME/turtlebot4-hri-multimodal}"
```

```bash
read -r -p 'Đường dẫn đến destinations.yaml của map đã lưu: ' TB4_CATALOG
/usr/bin/python3 scripts/offline_places_panel.py --catalog "$TB4_CATALOG"
```

Bấm vùng trắng trên map → nhập tên → **LƯU ĐỊA ĐIỂM**. Chọn tên trong danh sách → **XÓA ĐỊA ĐIỂM ĐÃ CHỌN** nếu muốn xóa. Bảng này ghi trực tiếp vào catalog GD2 thật trên laptop. Mở lại mục 2.2 để mô phỏng với danh sách mới.

### 2.4. Quét map mới trong mô phỏng

Đóng phiên cũ, rồi chạy:

```bash
cd "${TB4_PROJECT_DIR:-$HOME/turtlebot4-hri-multimodal}"
```

```bash
bash scripts/start_project.sh sim --scene maze --new-scan
```

Chờ bảng và RViz. Chọn **QUÉT TỰ ĐỘNG** hoặc **THỦ CÔNG**. Khi đủ map: **DỪNG QUÉT** → đặt tên → **LƯU MAP** → xác nhận lưu. Có thể thêm địa điểm sau khi lưu map. Map mô phỏng mới là dữ liệu riêng; không dùng tọa độ của nó cho lab thật. Nhấn `Ctrl+C` ở terminal phiên để kết thúc.

## 3. Robot thật dùng Fast DDS Discovery Server

Các lệnh dưới áp dụng cho ROS 2 Humble, domain 0, Fast DDS Discovery Server ID 0 ở cổng 11811 và namespace rỗng. Nhập IP đang hiện trên màn hình robot. Nếu robot dùng cấu hình DDS khác, làm theo mục 4.

Bật robot, nối laptop vào mạng có thể liên lạc với robot, chuẩn bị khu vực thử, bảo đảm không còn phiên điều khiển/SLAM/Nav2 khác trên cùng robot. Mỗi khối dưới đây dùng **cùng terminal A** trừ khi ghi rõ terminal B.

### 3.1. Kết nối và kiểm tra

**Bước 1 — terminal A, vào dự án:**

```bash
cd "${TB4_PROJECT_DIR:-$HOME/turtlebot4-hri-multimodal}"
```

**Bước 2 — đặt IP đã thấy trên robot:**

```bash
read -r -p 'IP hiển thị trên robot: ' TB4_ROBOT_IP
export TB4_ROBOT_IP
```

**Bước 3 — cấu hình ROS trong terminal A:**

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE ROBOT_NAMESPACE
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DISCOVERY_SERVER="${TB4_ROBOT_IP}:11811"
export TB4_NS=''
```

**Bước 4 — thử mạng:**

```bash
ping -c 3 -W 2 "$TB4_ROBOT_IP"
```

**Bước 5 — kiểm tra LiDAR và odometry, không làm xe chạy:**

```bash
/usr/bin/python3 scripts/lab_project.py doctor --seconds 12 --scan-topic /scan --odom-topic /odom
```

Chờ dòng **Đã nhận scan và odom**. Nếu không có, kiểm tra lại IP, Wi‑Fi, DDS/domain và topic; chưa chuyển sang điều khiển. Ping thành công không đủ chứng minh ROS đã kết nối đúng robot.

### 3.2. Mở GD2, camera và Navigation

Không cần quét lại nếu đang ở đúng khu vực GD2 và map còn phù hợp. Trong **terminal A đã hoàn tất mục 3.1**:

**Bước 1 — chọn chính GD2:**

```bash
read -r -p 'Đường dẫn đến destinations.yaml của map đã lưu: ' TB4_CATALOG
test -f "$TB4_CATALOG" && echo 'Đã tìm thấy catalog' || echo 'Kiểm tra lại đường dẫn catalog'
```

**Bước 2 — mở map, RViz, bảng điều khiển, camera và Navigation:**

```bash
bash scripts/start_project.sh robot --profile config/profiles/robot_gd2_camera.yaml --catalog "$TB4_CATALOG"
```

Giữ terminal A mở. Camera trên robot sẽ hiện trong cửa sổ **TurtleBot 4 - Robot camera** khi topic ảnh có dữ liệu; nếu hiện chờ, kiểm tra camera/topic/kết nối. Webcam laptop cho cử chỉ là cửa sổ riêng. Profile này cần `models/yolov8n.pt`, phụ thuộc nhận diện người, RGB, CameraInfo, LiDAR và TF đúng. Chưa kiểm chứng khả năng nhận người và khoảng cách trên robot thật.

**Bước 3 — định vị:** trong RViz chọn **2D Pose Estimate**, kéo mũi tên tại vị trí và hướng thật của xe trên GD2. Đối chiếu tia LiDAR với tường trên map. AMCL cập nhật vị trí sau đó, nhưng hệ thống **chưa tự xác định chắc chắn vị trí khởi đầu bất kỳ**. Nếu xe bị đưa sang chỗ khác hoặc định vị sai, đặt lại.

**Bước 4 — kiểm tra trước Navigation:** mở **terminal B** và dán lần lượt hai khối:

```bash
cd "${TB4_PROJECT_DIR:-$HOME/turtlebot4-hri-multimodal}"
source /opt/ros/humble/setup.bash
source install/setup.bash
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE ROBOT_NAMESPACE
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
read -r -p 'IP robot đã dùng ở terminal A: ' TB4_ROBOT_IP
export ROS_DISCOVERY_SERVER="${TB4_ROBOT_IP}:11811"
read -r -p 'Đường dẫn catalog đã dùng ở terminal A: ' TB4_CATALOG
```

```bash
/usr/bin/python3 scripts/robot_preflight.py --profile config/profiles/robot_gd2_camera.yaml --catalog "$TB4_CATALOG" --seconds 10
```

Cần xem kết quả `"passed": true`, đồng thời tự kiểm tra định vị, hướng xe, camera và khu vực trước khi thử một đích gần ở tốc độ thấp. `passed` chỉ là kiểm tra kỹ thuật, không bảo đảm nhận người hay chuyển động thật chính xác.

**Bước 5 — thử điều hướng:** trên bảng chọn địa điểm đã lưu và bấm **ĐI ĐẾN ĐỊA ĐIỂM ĐÃ CHỌN**, hoặc dùng giọng nói/cử chỉ khi các kênh đó hoạt động. Thanh tốc độ tiến/lùi đặt giới hạn cho Navigation và lái tay; chế độ chỉ LiDAR có thể giới hạn thấp hơn. Đến nơi hệ thống thông báo, không yêu cầu xác nhận đến đích.

**Bước 6 — kết thúc:** bấm **DỪNG / HỦY HÀNH TRÌNH**, chờ xe dừng, rồi nhấn `Ctrl+C` tại terminal A. Đóng terminal B khi không cần kiểm tra nữa.

### 3.3. Quét map thật mới và lưu địa điểm trong lúc quét

Chỉ quét khi cần map mới hoặc môi trường thay đổi nhiều; không mở đồng thời phiên Navigation của mục 3.2. Hoàn tất **mục 3.1 trong terminal A**, sau đó:

```bash
bash scripts/start_manual_mapping.sh --namespace "$TB4_NS"
```

RViz và bảng quét tay mở. Robot phải rời dock và có LiDAR/odom/trạng thái dock mới. Chọn tốc độ, giữ W/A/S/D hoặc nút trên bảng; thả phím hoặc Space để dừng. Bảng này chỉ dùng LiDAR, không có nhận diện người; ngưỡng dừng riêng là 0,35 m theo phép đo.

Khi đang quét, dừng xe → nhập tên → **LƯU ĐỊA ĐIỂM** để lưu điểm tạm của phiên. Sau khi quét: dừng xe → đặt tên → **LƯU MAP**. Chờ thông báo thành công và ghi lại đường dẫn map. Các điểm tạm chỉ dùng được cho Navigation khi map cùng phiên được lưu thành công; kiểm tra lại điểm sau khi map thay đổi. Không bấm lưu thì không tạo map mới.

Đóng bảng hoặc nhấn `Ctrl+C` ở terminal A. Lần sau có thể mở map mới nhất của robot không namespace bằng cách chạy lại mục 3.1, rồi trong terminal A:

```bash
TB4_CATALOG="$(/usr/bin/python3 -c 'import sys; from pathlib import Path; sys.path.insert(0,"scripts"); import session_storage as s; print(s.latest(Path.cwd(),s.context("robot","","")) or "")')"
if [ -n "$TB4_CATALOG" ] && [ -f "$TB4_CATALOG" ]; then
  bash scripts/start_project.sh robot --profile config/profiles/robot_gd2_camera.yaml --catalog "$TB4_CATALOG"
else
  echo 'Chưa có map robot đã lưu; kiểm tra maps/user_saved.'
fi
```

Lệnh này chọn **map mới lưu gần nhất**, có thể không còn là GD2. Nếu muốn đúng GD2, dùng mục 3.2. Định vị và kiểm tra lại trước khi điều hướng.

## 4. Kết nối robot khác

Không lấy IP, domain, namespace hoặc vị trí dấu `;` trong Discovery Server của robot cũ làm mặc định cho robot khác. Ví dụ SSH dưới đây cần tài khoản hợp lệ của robot; không đưa mật khẩu vào tài liệu/chat. Các bước này chưa được thử với mọi robot/namespace.

### 4.1. Lấy thông tin robot mới

Xem IP trên màn hình robot, nối laptop vào mạng phù hợp. Trên laptop:

```bash
read -r -p 'IP robot mới: ' TB4_ROBOT_IP
read -r -p 'Tên tài khoản SSH trên robot: ' TB4_SSH_USER
ssh "${TB4_SSH_USER}@${TB4_ROBOT_IP}"
```

Sau khi đăng nhập, các lệnh sau chạy **trên robot**:

```bash
source /opt/ros/humble/setup.bash
if [ -f /etc/turtlebot4/setup.bash ]; then source /etc/turtlebot4/setup.bash; fi
printf 'ROS_DOMAIN_ID=%s\n' "${ROS_DOMAIN_ID:-<không đặt>}"
printf 'RMW_IMPLEMENTATION=%s\n' "${RMW_IMPLEMENTATION:-<không đặt>}"
printf 'ROS_DISCOVERY_SERVER=%s\n' "${ROS_DISCOVERY_SERVER:-<không đặt>}"
printf 'ROBOT_NAMESPACE=%s\n' "${ROBOT_NAMESPACE:-<không đặt>}"
ros2 topic list
```

Ghi lại domain, middleware, discovery, namespace và tên topic scan/odom/RGB/CameraInfo. Biến trong phiên SSH có thể không phản ánh cấu hình của dịch vụ đang chạy: nếu để trống hoặc khác thực tế, kiểm tra cấu hình robot/người quản trị, đừng đoán. Với Discovery Server, thay địa chỉ loopback của server bằng IP robot có thể truy cập, giữ nguyên **thứ tự, dấu `;`, Server ID và cổng** theo cấu hình thật.

Thoát SSH về laptop:

```bash
exit
```

### 4.2. Cấu hình terminal laptop theo robot mới

Mở terminal laptop mới và vào dự án:

```bash
cd "${TB4_PROJECT_DIR:-$HOME/turtlebot4-hri-multimodal}"
source /opt/ros/humble/setup.bash
source install/setup.bash
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER ROBOT_NAMESPACE
export ROS_LOCALHOST_ONLY=0
```

Nhập **giá trị đã xác minh ở bước 4.1** khi được hỏi. Với namespace rỗng, nhấn Enter; với Simple Discovery, để trống Discovery Server rồi nhấn Enter:

```bash
read -r -p 'IP robot: ' TB4_ROBOT_IP
read -r -p 'ROS_DOMAIN_ID: ' ROS_DOMAIN_ID
read -r -p 'RMW_IMPLEMENTATION: ' RMW_IMPLEMENTATION
read -r -p 'Namespace, ví dụ /robot4; Enter nếu rỗng: ' TB4_NS
read -r -p 'ROS_DISCOVERY_SERVER chính xác; Enter nếu không dùng: ' TB4_DISCOVERY
TB4_NS="${TB4_NS#/}"
if [ -n "$TB4_NS" ]; then TB4_NS="/$TB4_NS"; fi
export TB4_ROBOT_IP ROS_DOMAIN_ID RMW_IMPLEMENTATION TB4_NS
if [ -n "$TB4_DISCOVERY" ]; then export ROS_DISCOVERY_SERVER="$TB4_DISCOVERY"; else unset ROS_DISCOVERY_SERVER; fi
```

Không dùng domain 98 cho robot thật. Với Fast DDS Discovery Server, giá trị nhập phải thay IP loopback bằng IP mạng thực và giữ đúng các dấu phân cách. Với CycloneDDS hoặc cấu hình mạng đặc biệt, cần đúng profile/discovery của robot; không mặc định lệnh ID 0 của robot cũ.

**Kiểm tra mạng và cảm biến:**

```bash
ping -c 3 -W 2 "$TB4_ROBOT_IP"
```

```bash
/usr/bin/python3 scripts/lab_project.py doctor --seconds 12 --scan-topic "${TB4_NS}/scan" --odom-topic "${TB4_NS}/odom"
```

Nếu topic thật không phải `scan`/`odom` dưới namespace đã nhập, thay bằng tên topic chính xác. Không điều khiển nếu chưa nhận đủ dữ liệu hoặc chưa xác định đúng robot. Các biến chỉ có hiệu lực trong terminal hiện tại.

### 4.3. Quét map mới với robot khác

Sau mục 4.2, trong cùng terminal:

```bash
bash scripts/start_manual_mapping.sh --namespace "$TB4_NS"
```

Quét, đánh dấu địa điểm và lưu như mục 3.3. Đóng phiên sau khi lưu. Map/địa điểm theo hệ tọa độ của map đã quét; không tự ghép GD2 hay map khác vào môi trường mới.

### 4.4. Mở map mới của robot khác bằng camera

Sau khi đóng phiên quét, giữ terminal đã cấu hình ở mục 4.2. Kiểm tra topic camera thực tế. Hai giá trị sau chỉ là tên mặc định tương đối; sửa nếu robot dùng tên khác:

```bash
export TB4_RGB_TOPIC='oakd/rgb/preview/image_raw'
export TB4_INFO_TOPIC='oakd/rgb/preview/camera_info'
```

Tạo profile cục bộ trong `/tmp` từ profile camera, với namespace và topic đã kiểm tra:

```bash
/usr/bin/python3 - <<'PY'
import os
from pathlib import Path
import yaml
data = yaml.safe_load(Path('config/profiles/robot_gd2_camera.yaml').read_text())
data['namespace'] = os.environ.get('TB4_NS', '').strip('/')
data['rgb_topic'] = os.environ['TB4_RGB_TOPIC']
data['info_topic'] = os.environ['TB4_INFO_TOPIC']
path = Path('/tmp/tb4_robot_moi_profile.yaml')
path.write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False))
print('Profile:', path)
PY
```

Chọn map robot mới nhất tương ứng namespace và mở:

```bash
TB4_CATALOG="$(/usr/bin/python3 -c 'import os,sys; from pathlib import Path; sys.path.insert(0,"scripts"); import session_storage as s; print(s.latest(Path.cwd(),s.context("robot","",os.environ.get("TB4_NS",""))) or "")')"
if [ -n "$TB4_CATALOG" ] && [ -f "$TB4_CATALOG" ]; then
  bash scripts/start_project.sh robot --profile /tmp/tb4_robot_moi_profile.yaml --catalog "$TB4_CATALOG"
else
  echo 'Chưa tìm thấy map của namespace này; quét và lưu map trước.'
fi
```

Định vị bằng **2D Pose Estimate**, đối chiếu scan với map và thử theo quy trình mục 3.2. Trong terminal thứ hai cấu hình **cùng DDS và namespace**, dùng đúng profile và catalog thực tế để chạy `robot_preflight.py`. Profile `/tmp` có thể mất sau khi khởi động lại; tạo lại khi cần. Tên namespace/topic trên robot khác chưa được kiểm chứng với mọi cấu hình.

## 5. Tùy chọn: quét thật bằng từng tiến trình terminal

Đây là cách thay cho `start_manual_mapping.sh`, không chạy song song hai cách. Mở bốn terminal, mỗi terminal đều phải thực hiện mục 3.1 (hoặc 4.2 nếu robot khác), rồi chạy từng khối dưới đây. Cách này cần tự xác minh dock/trạng thái xe trước khi điều khiển; dùng bảng gọn ở mục 3.3 nếu chưa quen.

**Terminal 1 — SLAM:**

```bash
if [ -n "$TB4_NS" ]; then
  ros2 launch turtlebot4_navigation slam.launch.py use_sim_time:=false sync:=false namespace:="${TB4_NS#/}" params:="$PWD/config/slam.yaml"
else
  ros2 launch turtlebot4_navigation slam.launch.py use_sim_time:=false sync:=false params:="$PWD/config/slam.yaml"
fi
```

**Terminal 2 — bộ dừng LiDAR:**

```bash
/usr/bin/python3 scripts/safety_node.py --ros-args \
  -r "__ns:=${TB4_NS:-/}" -p lidar_only_operation:=true \
  -p lidar_stop_distance:=0.35 -p lidar_max_linear:=0.10 -p lidar_max_angular:=0.35 \
  -r "/mapping/mode:=${TB4_NS}/mapping/mode" \
  -r "/hri/safety:=${TB4_NS}/hri/safety" \
  -r "/perception/people:=${TB4_NS}/perception/people"
```

**Terminal 3 — RViz:**

```bash
rviz2 -d config/manual_mapping.rviz --ros-args -p use_sim_time:=false \
  -r "/map:=${TB4_NS}/map" -r "/scan:=${TB4_NS}/scan" \
  -r "/robot_description:=${TB4_NS}/robot_description" \
  -r "/tf:=${TB4_NS}/tf" -r "/tf_static:=${TB4_NS}/tf_static"
```

**Terminal 4 — bảng lái và lưu:**

```bash
/usr/bin/python3 scripts/manual_mapping_panel.py --namespace "$TB4_NS"
```

Lưu map bằng **LƯU MAP**, dừng xe, đóng bảng và lần lượt nhấn `Ctrl+C` ở các terminal. Không dừng bộ LiDAR trong khi còn điều khiển xe.

## 6. Điều cần nhớ khi thử

- Camera nhìn thấy người nhưng không ghép được khoảng cách: hệ thống cảnh báo và tiếp tục nếu các dữ liệu cần thiết còn mới; điều này không chứng minh người ở xa. Khi đo được người dưới 0,8 m thì dừng. Mất dữ liệu cảm biến cần thiết thì dừng.
- Camera chỉ thấy trong góc nhìn; model không bảo đảm nhận được chỉ một phần chân. LiDAR không phân biệt chắc người với đồ vật. Các ngưỡng và phần cứng thật cần được kiểm tra có giám sát.
- Trong Navigation ngưỡng dừng LiDAR mặc định là 0,30 m theo phép đo; cấu hình quét tay gọn dùng 0,35 m. Nav2 chọn đường khả thi theo chi phí, không cam kết đường ngắn nhất tuyệt đối.
- Không chạy hai nguồn điều khiển cùng lúc. Khi có vấn đề, dừng lệnh/xe bằng nút trên bảng hoặc phương tiện dừng vật lý theo quy định của lab.
- Tài liệu kết nối sâu hơn: [Kết nối robot](KET_NOI_ROBOT3.md), [Thực hành robot thật](THUC_HANH_ROBOT_THAT.md), [Tài liệu dự án](DU_AN_HRI_LAB.md).
