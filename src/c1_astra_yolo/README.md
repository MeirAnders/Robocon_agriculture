# V2 · 黑色水杯与保温瓶追踪 · C1 + Astra Pro + YOLOX

适用 Ubuntu 22.04、ROS 2 Humble、Python 3.10。程序用彩色图识别黑杯，用 C1 测量杯身可见表面的方位和距离，用 Astra 原始深度核验。只发布观测和移动建议。工程不接管电机、不发布 `/cmd_vel`，不依赖地图、VIO 或底盘。

## 从旧版切换到实时画面

**已经看到 `/rgb/image_raw` 时，保留传感器驱动和现有图像窗口。** 用 Ctrl+C 停止旧的 `preview`、`live` 或 `sample` 跟踪进程。确保只运行一个实机 tracker，以免两个节点同时发布同一话题。

将新压缩包放在 Ubuntu 桌面，直接执行以下几行。它使用新的目录，旧版目录保留。若曾解压 V2，确认使用的是本次下载的文件。

```bash
cd ~/Desktop
test ! -e C1_Astra_Cup_ws_v2 && python3 -m zipfile -e C1_Astra_Cup_ws_v2.zip .
cd ~/Desktop/C1_Astra_Cup_ws_v2
bash start.sh build
bash start.sh preview
```

图像窗口中选择 **`/cup/overlay`**。如果没有窗口，最后一行改为 `bash start.sh preview show:=true` 即可自动打开。当前版本只要有真实彩色帧就可显示识别框，默认同时找 `cup` 和 `bottle`。先试着把黑色保温瓶放在画面中央，杯盖、杯身和底部都入镜。黄框表示满足黑色阈值，灰框表示类别符合但杯身颜色未通过。没有检测框时也应看到相机实时画面。

在另一个终端运行以下命令，约 5 秒后自动结束。

```bash
cd ~/Desktop/C1_Astra_Cup_ws_v2
bash start.sh diagnose
```

- 出现 `RGB ONLY | STOP | OUT_OF_SYNC` 表示彩色识别可以继续，三路时间未对上，距离无效。只收到 RGB 时可能显示 `WAIT_SCAN_DEPTH`。
- `RIG_UNSET` 表示本次时间已配上，但未提供外参。第 3 节介绍标定方法。健康的 RGB 预览不意味着已有测距能力。
- `preview` 默认不加载外参，仅做预览与诊断。`live`、`tf` 通过校验后才给出有效的 C1 引导，失配时会退回独立预览。RGB 预览只使用最近的待处理图像，默认限速 10 Hz，实际速度取决于 CPU 和输入。
- 若只想单测彩色流，先确保没有其他程序占用 UVC。在一个终端运行 `bash start.sh sensors c1:=false depth:=false`，另一个终端用 `bash start.sh preview show:=true`。
- 终端启动命令如果提示找不到 `start.sh`，进入同时含 `src` 和 `start.sh` 的目录。压缩包已有顶层目录，不需要另建同名文件夹。

**要使用 C1 测距，先确认安装高度。** 让杯身中部与 C1 的水平扫描面相交，两个相机镜头都能看到这一段。雷达在地面、杯子在桌上时，抬高雷达或把杯子移到同一平台。首测建议用空的哑光黑杯、浅色背景，背景离杯子至少 30 cm。先在距 C1 约 1.2 m 处静止测试。用手挪动杯子时避开雷达扫描线。

## 1　解压与启动

把 `C1_Astra_Cup_ws_v2.zip` 放进虚拟机的 Ubuntu 桌面。以下均在 Ubuntu Bash 下执行。若已有同名目录，先使用另一个解压位置，避免覆盖。

```bash
cd ~/Desktop
test ! -e C1_Astra_Cup_ws_v2 && python3 -m zipfile -e C1_Astra_Cup_ws_v2.zip .
cd ~/Desktop/C1_Astra_Cup_ws_v2
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-opencv python3-numpy python3-yaml \
  ros-humble-rosidl-default-generators ros-humble-tf2-ros-py \
  ros-humble-usb-cam ros-humble-rqt-image-view v4l-utils
bash start.sh offline
bash start.sh build
bash start.sh check
```

- `offline` 只运行算法测试。内置照片经过真实 YOLOX 推理。可选的 CDR 消息测试在未装 rosbags 时会显示 1 个 skipped，不影响运行。
- `build` 加载 Humble，只编译本工程两个包并执行模型自测。初次运行其他 ROS 模式时也会自动编译。模型已内置，无需安装 PyTorch、CUDA、Ultralytics 或额外下载权重。建议用系统 Python，不要启用 Conda。
- `check` 在本机独立的 ROS 域 87 启动模拟输入、跟踪节点和接收端，检查正常、深度不符、深度缺失、墙面、恢复、相机时间偏移、只剩 RGB 和全部断流。域已占用时可以用 `CUP_TEST_DOMAIN=88 bash start.sh check`。

若直接在 Windows 项目源码对应的 Ubuntu 工作空间使用，根目录下的 `bash start.sh` 可换成 `bash src/c1_astra_yolo/start.sh`。压缩包仅包含这两个新包和配套材料。

### 先不接设备

每个命令单独占一个终端，每次新开终端均先 `cd ~/Desktop/C1_Astra_Cup_ws_v2`。

| 终端 | 命令 | 观察内容 |
|---|---|---|
| A | `bash start.sh sample` | 真实黑杯照片与合成的 C1、深度、内外参，10 Hz 输入 |
| B | `bash start.sh watch-sample` | 等待连续 3 次匹配后看 `/demo/cup/guidance` |
| C | `bash start.sh view-sample` | 查看 `/demo/cup/overlay`，也可以在 RViz2 中添加 Image |

应看到 `simulated=true`、`valid=true`、`direction=FORWARD`、`range_m≈1.20` 和 `move_m≈0.30`。距离为模拟值，未测量照片中的物体。模拟数据与实机使用不同话题，模拟节点不发布 TF。按 Ctrl+C 结束。将终端 A 的命令换成下列任一行可以演示拒绝错误数据。

```bash
bash start.sh sample sample_fault:=missing
bash start.sh sample sample_fault:=mismatch
bash start.sh sample sample_fault:=wall
bash start.sh sample sample_fault:=skew
bash start.sh sample sample_fault:=lag show:=true
bash start.sh sample sample_fault:=rgb show:=true
```

前四种演示依次模拟深度空洞、深度与 C1 不一致、只扫到墙、RGB 与深度时间错位。`lag` 令彩色和深度时间戳比当前时刻早 640 和 644 ms，C1 中点早 50 ms，复现约 590 ms 的时间差。`rgb` 只发 RGB，不发雷达、深度或内参。后两种模式下，图像继续发布，`valid=false`、`direction=STOP`，坐标话题不应收到新的点。模拟图片本身静止，用 `bash start.sh diagnose --sample` 看状态。

## 2　连接真实设备

### 终端 A · 驱动

将 C1 串口及 Astra Pro 的深度设备和 HD 彩色设备都透传给 VMware。确认已有的雷达和相机驱动可用。脚本会自动加载 `~/Desktop/LIDAR_ws` 和 `~/Desktop/orbb_ws` 下的驱动。

```bash
cd ~/Desktop/C1_Astra_Cup_ws_v2
lsusb | grep -i 2bc5
ls -l /dev/ttyUSB* /dev/video*
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext
bash start.sh sensors port:=/dev/ttyUSB0 video:=/dev/video0
```

默认 C1 速率 460800，Astra 深度开启，Astra 自带彩色流、红外、点云和硬件配准关闭，独立 `usb_cam` 负责 640×480 RGB。深度节点和 RGB 节点共用机身，仍有不同的光心和内参。

- 若已经在跑驱动，避免重复占用设备。只缺 RGB 时使用 `bash start.sh sensors c1:=false depth:=false`，三路都在跑时跳过终端 A。
- 设备号不同就替换。格式报错时，按设备和本机 usb_cam 支持的名称指定 `pixel_format:=mjpeg2rgb` 等。独立彩色驱动需要真实视频采集节点。
- 有现成的 RGB 标定文件可加 `rgb_yaml:="$HOME/其他目录/标定.yaml"`。默认读取 `~/Desktop/camera_info/astra_pro_rgb_640x480.yaml`。

### 终端 B · 检查数据与预览

```bash
cd ~/Desktop/C1_Astra_Cup_ws_v2
source /opt/ros/humble/setup.bash
for t in /scan /rgb/image_raw /rgb/camera_info /camera/depth/image_raw /camera/depth/camera_info; do
  echo "$t"
  timeout 6s ros2 topic echo "$t" --once --field header --qos-reliability best_effort
done
for t in /rgb/camera_info /camera/depth/camera_info; do
  timeout 6s ros2 topic echo "$t" --once --field k --qos-reliability best_effort
done
bash start.sh preview
```

预览会做配对和识别，缺少外参时输出 `RIG_UNSET`。终端 C 用 `bash start.sh sync` 查看配对统计，终端 D 用 `bash start.sh view` 看 `/cup/overlay`。内参有效时，两路 K 的第 1、5 个数（下标 0 和 4）均为正。若缺失，先看第 3 节。已有内外参可直接到第 4 节。

### 输入约定

| 话题 | 类型 | 条件 |
|---|---|---|
| `/scan` | LaserScan | C1 原始扫描，坐标原点为雷达光心，+X 前、+Y 左 |
| `/rgb/image_raw` | Image | RGB8、BGR8、RGBA8、BGRA8 或支持的 YUV422 |
| `/rgb/camera_info` | CameraInfo | 与原始 RGB 的光学帧、分辨率相符 |
| `/camera/depth/image_raw` | Image | 16UC1 毫米或 32FC1 米，未配准到彩色图 |
| `/camera/depth/camera_info` | CameraInfo | 与原始深度的光学帧、分辨率相符 |

输入订阅采用 Sensor Data QoS。内参按固定镜头缓存。图像输入按原始 K 和畸变 D 处理，支持 plumb_bob 和 rational_polynomial。若驱动输出的是已经去畸变的图，请提供对应的新 K 和零畸变。不能把原始深度图直接当作对齐图，也不要给配准过的深度图重复套用原始深度外参。

## 3　一次性标定

### 3.1　核对 RGB 内参

若 `/rgb/camera_info` 的 K 为零，使用压缩包根目录的 `ASTRA_RGB_A4_9x6_20mm.pdf`。按 100% 横向打印，10 格横向应为 200 mm。保持终端 A 运行。

```bash
source /opt/ros/humble/setup.bash
sudo apt install -y ros-humble-camera-calibration ros-humble-cv-bridge
mkdir -p ~/Desktop/camera_info
if [ -f /tmp/calibrationdata.tar.gz ]; then
  cp -n /tmp/calibrationdata.tar.gz "$HOME/Desktop/camera_info/old_$(date +%s).tar.gz"
fi
ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.020 \
  --camera_name astra_pro_rgb --no-service-check --ros-args -r image:=/rgb/image_raw
```

移动棋盘到四角、中心、不同远近和倾斜角度。完成后点击 **CALIBRATE** 和 **SAVE**。确认 `/tmp/calibrationdata.tar.gz` 是新保存的标定包，然后执行下列命令。

```bash
cd ~/Desktop/C1_Astra_Cup_ws_v2
python3 src/c1_astra_yolo/scripts/save_rgb.py
```

保存工具检查名称、分辨率和焦距，默认拒绝覆盖旧文件。需要另存时使用 `--out "$HOME/Desktop/camera_info/rgb_new.yaml"`，重启终端 A 时加对应的 `rgb_yaml:=` 参数。重新检查两路 K。深度 K 要使用 Astra 自身的内参。

### 3.2　外参二选一

**有准确的静态 TF** 时，先检查雷达到两个真实图像光学帧的链路。下列帧名以本机消息头为准。

```bash
source /opt/ros/humble/setup.bash
ros2 run tf2_ros tf2_echo astra_rgb_optical_frame laser
ros2 run tf2_ros tf2_echo camera_depth_optical_frame laser
```

两个命令分别运行，按 Ctrl+C 结束。已有 `laser → camera_link` 只说明相机根帧已连接。独立 usb_cam 的光学帧还需要真实的外参。不要把深度光心或空的单位变换代替 RGB 光心。若两条链都正确，第 4 节用 `bash start.sh tf`。

**没有完整 TF** 时，使用同一刚性支架实测两台相机相对 C1 的位姿。先在终端 B 按 Ctrl+C 停预览。

```bash
cd ~/Desktop/C1_Astra_Cup_ws_v2
bash start.sh rig
```

按提示依次填入雷达、RGB、深度消息的 frame_id。再分别输入两个光心的六个数字。前三个数的单位是**毫米**，后三个是**度**。

| 顺序 | 读数含义 |
|---|---|
| 1、2、3 | 从雷达扫描中心指向该镜头光心，沿前、左、上分别量取，反方向为负 |
| 4、5、6 | 绕前向轴的右手滚转角、向下为正的俯仰角、向左为正的偏航角 |

平行正装时后三项才近似为零。两镜头横向间距要单独测。工具生成 `~/cup_rig.yaml`，角度保留度，距离自动换算为米。工具不会自动求解外参。重复录入用 `bash start.sh rig --out "$HOME/cup_rig_2.yaml"`，之后用 `CUP_RIG="$HOME/cup_rig_2.yaml" bash start.sh live`。不要使用示例或模拟外参驱动实机。

**复核外参。** 在近、中、远三处，把杯子分别放到左、中、右。叠加图中蓝点是候选激光簇投影，绿点是通过深度检查的回波。核对点是否落在杯身上，并用尺量雷达中心到杯子前表面的距离。若点在整张图上朝同一方向偏，优先检查角度、光心、帧名和 RGB 内参。手工量取只适合初调，追求精度时需做刚性标定和独立复测。

## 4　实时追踪与话题

保持终端 A 的驱动运行，停止旧的 preview 或 tracker。每条命令在不同终端执行。

```bash
cd ~/Desktop/C1_Astra_Cup_ws_v2
bash start.sh live
```

```bash
cd ~/Desktop/C1_Astra_Cup_ws_v2
bash start.sh watch
```

```bash
cd ~/Desktop/C1_Astra_Cup_ws_v2
bash start.sh view
```

如使用 TF，第一条启动命令换成 `bash start.sh tf`。V2 默认允许 `cup` 和 `bottle`。需要排除瓶子时用 `bash start.sh live allow_bottle:=false`。旧版自定义参数文件可能带有 `allow_bottle: false`，升级后请先使用随包默认值。修改希望保持的距离可用 `bash start.sh live standoff_m:=1.1`。

| 输出话题 | 消息类型 | 用法 |
|---|---|---|
| `/cup/guidance` | `c1_astra_msgs/msg/CupGuidance` | 同一条消息包含有效位、方向、观测距离、建议移动量、角度、跟踪编号、匹配质量 |
| `/cup/position` | `geometry_msgs/msg/PointStamped` | 只发有效目标，雷达帧下 x 前、y 左、z 为扫描面 0。未提供杯子高度、杯心或地图坐标 |
| `/cup/overlay` | `sensor_msgs/msg/Image` | 同步失败时显示 RGB 识别与停止提示。融合完成时显示该帧的激光投影与状态。有订阅者时发布 |
| `/cup/sync` | `std_msgs/msg/String` | 每秒一条 JSON，含接收数、配对数、两组时间差、流年龄、最新状态和帧名 |

模拟模式的四个话题都加 `/demo` 前缀。若要在其他终端读取自定义消息，先运行下面几行。

```bash
cd ~/Desktop/C1_Astra_Cup_ws_v2
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 interface show c1_astra_msgs/msg/CupGuidance
ros2 topic echo /cup/guidance
```

### 下位机怎样解读

`range_m` 是 C1 有效回波平面坐标中位点到雷达原点的距离。只有 `valid=true` 且 `simulated=false` 的新消息才可作为实机参考。`bearing_deg` 左正右负。保持距离默认 0.90 m，`range_error_m = range_m - standoff_m`。示例条件如下。

| 观测 | direction | move_m | 含义 |
|---|---|---:|---|
| 左前 12°、1.40 m | LEFT | 0 | 建议先左转，转完重新测量 |
| 右前 8°、1.20 m | RIGHT | 0 | 建议先右转 |
| 正前 1.20 m | FORWARD | 0.30 | 沿当前对准方向的剩余距离 |
| 正前 0.92 m 或太近 | HOLD | 0 | 保持，无自动后退 |
| 未确认、失配或断流 | STOP | 0 | 观测无效，禁止沿用旧位置 |

默认方向死区 ±3°，距离容许带 4 cm，先判断是否已足够近。雷达 +X 要与底盘前向一致才可直接套用方向。目标被遮挡或匹配失败时立即作废，流中断时按 350 ms 超时作废。进程崩溃时可能没有最后一条 STOP，接收端也要检查时间戳和接收超时。不要把 `move_m` 当作速度、累计里程或可以直接执行的无障碍路径。此 Demo 不做避障、刹停控制和机械臂抓取。

## 5　同步和识别原理

1. 按 `LaserScan.header.stamp + (N−1)×time_increment/2` 估算扫描中点，缺少有效增量时用 `scan_time/2`。保留最近 20 帧 RGB 和深度，默认等 65 ms 再联合选择时间差最小的一组。两道门限分别为扫描与 RGB 55 ms、RGB 与深度 32 ms。已用图像不会重复配对。过载时优先处理最新可用扫描。
2. 这是同一时钟下的**软件近似同步**。参数不代表曝光精度。驱动时间戳、USB 延迟、VMware 调度和扫描顺序都会影响结果。未进行逐束去畸变或快速运动补偿。初次测试建议停稳、慢移杯子。输出频率取决于 C1 扫描频率、相机和 CPU。
3. 在完整扫描上先聚类，再投影到原始 RGB 图。这样可以避免把检测框中的一小截连续墙面当作杯子。默认候选宽 2.5–17 cm，距离 0.65–2.5 m，至少 3 个有效回波。阈值是调试起点，不代表传感器在整个区间都能测到黑色小目标。
4. 使用内置 COCO YOLOX-Nano 416×416 检测 cup 与 bottle，保留全图候选。融合时对最多两个雷达候选局部放大复检。若仍无高分黑色候选，再对图像中央正方形复检并把框变换回原图。关闭此步骤可在参数文件将 `center_retry` 改为 false。取杯身区域的暗色和低色差像素比例，默认至少 45%。这是通用类别加颜色规则，暗背景、反光杯、黑色瓶子及遮挡可能造成错误。
5. 用各自内参、畸变和刚性外参将同一激光点分别投影到 RGB、深度图。检查杯身命中和局部 5×5 深度中位数。比较的是深度相机光轴 Z 和已变换到深度光学帧的 C1 点 Z，相差超过 6.5 cm 的点不通过。至少 55% 且不少于 3 个命中点通过。深度不会替代或修正最终的 C1 测量值。
6. 首次只锁定唯一候选，连续 3 次才发布有效建议。随后根据前一位置、平面速度和时间差匹配。短暂丢失时保留编号但立即停止建议，重新确认后再输出。超过 0.55 s 丢失后重新分配编号。两个黑杯相近或交叉时无法保证身份连续。

### 观察与排查

```bash
cd ~/Desktop/C1_Astra_Cup_ws_v2
bash start.sh sync
```

先用 `bash start.sh diagnose` 看简短摘要，或用上面的命令查看详细 JSON。每条 JSON 每秒更新一次。正负号的含义如下。

| 字段 | 含义 |
|---|---|
| `signed_nearest_ms` | 第一个数为雷达扫描中点时间减 RGB 时间。第二个数为 RGB 时间减深度时间。正数表示前者的时间戳更晚，负数表示更早 |
| `header_age_ms` | 节点收到消息时的 ROS 时间减原始消息头时间，雷达按首束时间计算 |
| `stamp_age_ms`、`stamp_age_p50_ms` | 接收时刻减用于匹配的时间戳，雷达用扫描中点。分别为最新值和各路最近最多 60 条有效时间戳的中位数。负数表示时间戳领先接收时的 ROS 时钟 |
| `scan_midpoint_offset_ms` | 首束到估计扫描中点的偏移 |
| `last_rx_ms` | 从上次该路消息成功进入缓存到报告时刻的时间，采用单调时钟 |
| `overlay_mode`、`labels` | 画面来源和通过黑色筛选的候选类别。`RGB_ONLY` 不含激光距离，`FUSED` 仅指完成融合处理，有效性以 guidance.valid 为准 |
| `rgb_only_frames`、`overlay_frames` | 独立预览完成数与实际向订阅者发出的叠加帧数 |
| `invalid_stamps`、`nonincreasing_stamps` | 时间戳无效和停滞或回退的计数。若 `preview_error` 有值，检查彩色图像编码 |

例如三路中位数为 `[50,640,644]` 时，摄像头两路的有效时间戳比接收时刻早约 640 ms，雷达约 50 ms。反过来仅雷达一项很大，就应先检查雷达时间戳与消息排队。时间差能定位异常集中在哪一路，单靠这些数值无法区分设备时钟偏移、驱动缓存与 USB 传输延迟。若时间戳为未来时间，检查各节点是否使用同一个 ROS 时钟、是否混用 `use_sim_time`。若偏差随时间增大，先排查虚拟机与驱动的时钟、负载和缓存。

**不要将 55 ms 放宽到 600 ms，也不要根据一次绝对差值直接加减 590 ms。** 这样可能把历史图像与当前扫描误配。350 ms 的过期检查也会拒绝过旧的数据。V2 的接收时间只用于诊断和控制预览刷新，融合沿用原始时间戳。

`counts.paired` 只统计成功时间配对，不能当识别成功数。`nearest_ms` 是最近一次尝试的两组偏差，`paired_p95_ms` 是最近最多 100 次成功配对的 95 分位，顺序均为扫描与 RGB、RGB 与深度。检查 `last_rx_ms` 是否持续增大，`superseded` 是否过多。

| reason | 优先检查 |
|---|---|
| WAIT_*、NO_RGB、NO_DEPTH | USB 透传、重复驱动、话题名称、是否有实际帧、设备号 |
| BAD_SCAN_TIME、OUT_OF_SYNC、CLOCK_FUTURE、STALE | 时间源和帧率，关闭多余点云或预览，减少 USB 负担，检查虚拟机延迟 |
| RGB_BAD_INTRINSICS、DEPTH_BAD_INTRINSICS、*_NO_INFO | 查两路 CameraInfo。焦距为零时先标定或恢复原厂内参 |
| RIG_UNSET、RIG_FRAME、NO_TF、*_INFO_FRAME | 核对光学帧、测量值和 TF。preview 未加载外参时 RIG_UNSET 属正常提示 |
| NO_CUP、NOT_BLACK、HIT_NOT_BLACK | 确认彩色图曝光，移开暗背景，核对 allow_bottle 是否为 true、尝试将保温杯置于画面中央 |
| NO_CLUSTER、NO_BODY_HIT、WIDTH_MISMATCH | 确认 C1 扫描高度与杯身相交。查看 /scan，排除玻璃、边沿、支架和背景 |
| DEPTH_MISSING、DEPTH_MISMATCH | 看原始深度是否有孔洞。先用纸盒确认距离单位，再检查杯身反光、外参和后墙 |
| CONFIRMING、TRACK_JUMP、AMBIGUOUS | 等待连续确认，先只放一只杯子，减少移动速度 |

参数文件在 `src/c1_astra_yolo/config/tracker.yaml`。建议复制后修改并在启动时传入副本，避免混淆源码和安装目录。

```bash
cp -n src/c1_astra_yolo/config/tracker.yaml "$HOME/cup_params.yaml"
# 修改副本后重启跟踪节点
bash start.sh live params_file:="$HOME/cup_params.yaml"
```

### 台架验收顺序

先尺量正前方杯身距离，核对 `range_m` 和 `move_m`。将杯子移向机器人左侧和右侧，确认角度符号、方向、跟踪编号。拿走杯子、遮挡深度、让杯子离开扫描高度，各自验证 STOP。最后测试另一只白杯和两只黑杯，记录误检、拒绝、时间差和有效输出频率。完成这些检查前不要连接运动执行端。

模型和照片来源见 `src/c1_astra_yolo/NOTICE.md`。本工程没有修改原有雷达、相机驱动或竞赛状态机。
