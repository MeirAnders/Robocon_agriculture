# Orbbec Astra Pro 从接线到 ROS 2 实战

**Windows 11 · VMware Workstation · Ubuntu 22.04 x86_64 · ROS 2 Humble · Bash**

这份手册沿用 `scurry` 的工作空间 `~/Desktop/orbb_ws`。相机单独工作时不需要底盘、雷达、地图或 YOLO。所有终端命令在 **VMware 中的 Ubuntu** 执行。先做单项测试，再保存布局和使用一键启动。

[接线](#s1) · [安装](#s2) · [开相机](#s3) · [RViz](#s4) · [RGB](#s5) · [标定](#s6) · [一键启动](#s7) · [读数与录制](#s8) · [C1 联调](#s9) · [查错](#s10) · [仓库](#s11) · [插件源码](#source)

| 目的 | 阅读顺序 | 通过标准 |
| --- | --- | --- |
| 新机器第一次接相机 | 1 → 2 → 3 → 4 | 深度图能随手势变化，转动视角能看见点云 |
| 驱动已装好，日常使用 | 3 → 4，彩色可加 5 | A 开深度、B 开 RViz、C 开 RGB |
| 需要真实彩色图和相机内参 | 5 → 6 | RGB 有实拍画面，重新启动后能读回标定参数 |
| 减少每天重复输入 | 7 | 一个 launch 启动深度、可选 RGB 与 RViz |
| 自己写程序、录制与回放 | 8 | 终端打印深度值，可用录制文件离线查看 |
| 选做黑杯、保温瓶识别与 C1 联调 | 9 | 先验证画面与时间，再检查距离有效标志 |
| 查错、记录版本、找仓库和源码 | 10 → 11 → 附录 A | 可复现环境，能从本文重建点击测距插件 |

**本机记录**　已看到深度图、白色三维点云和独立 RGB 实拍图，DepthPicker 已编译成功。此前深度图为 640×480，约 16～25 Hz，点云约 12～17 Hz。帧率只作本机对照。RGB 曾出现内参全零，三路联调曾出现 `OUT_OF_SYNC`。RGB 标定结果、真彩点云和融合测距尚未完成实机验收。本文新增的一键 launch 与 Python 读数示例需在虚拟机上试运行。

> **运行规则**　长时间运行的命令单独占一个终端。切换方案时，回到旧驱动终端按 `Ctrl+C` 并等进程退出。独立启动、组合 launch、V2 的 `sensors` 三种方式只能有一套占用同一硬件。命令块按顺序执行，遇到报错先解决当前步骤。

<a id="s1"></a>

## 1. 接线与准备系统

### 1.1 把相机交给虚拟机

1. 用可传数据的 USB 线将 Astra Pro 直接接到电脑。初次调试避开无源扩展坞。关闭 Windows 相机、会议软件及其他预览工具。
2. 启动 Ubuntu。检查 VMware 虚拟机有 USB 控制器。在 **虚拟机 → 可移动设备** 中找到 Orbbec 深度和彩色设备，分别选 **连接（断开与主机的连接）**。有些环境会显示为相机名称或 USB 设备。
3. 在 Ubuntu 按 `Ctrl+Alt+T` 开终端。确认系统与架构，查看 USB 枚举。

```bash
. /etc/os-release
echo "$PRETTY_NAME"
dpkg --print-architecture
locale charmap
sudo apt update
sudo apt install -y usbutils v4l-utils
lsusb | grep -i 2bc5
lsusb -t
v4l2-ctl --list-devices
id -nG
```

| 本机 USB ID | 名称 | 在系统里的作用 |
| --- | --- | --- |
| `2bc5:0403` | Astra Pro | 深度和红外，Astra 驱动用它计算点云 |
| `2bc5:0501` | Astra Pro HD Camera | 独立 UVC 彩色摄像头，关联 `/dev/video*` |

只看深度先确认 `0403`。只有 `0501` 时 RGB 可能正常，深度驱动仍会等待设备。重新插拔后总线号、设备号、video 编号都可能变化。若两项都没有，先回 VMware 菜单重新连接，再检查线材和端口。

### 1.2 确认或安装 Humble

```bash
if [ -r /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
  echo "$ROS_DISTRO"
  command -v ros2
else
  echo '需要先安装 ROS 2 Humble'
fi
```

若显示 `humble` 和 ros2 路径，直接进入第 2 节。下方仅用于 **全新 Ubuntu 22.04 Jammy**。若 `locale charmap` 未输出 UTF-8，先按 [Humble 官方安装文档](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 设置 UTF-8。已有 ROS 软件源的系统不要重复添加。

```bash
(
  set -e
  . /etc/os-release
  [ "$VERSION_CODENAME" = jammy ] || { echo '此步骤只适用于 Ubuntu 22.04'; exit 1; }
  sudo apt update
  sudo apt install -y curl ca-certificates software-properties-common
  sudo add-apt-repository -y universe
  ver=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest |
    python3 -c 'import json,sys; print(json.load(sys.stdin)["tag_name"])')
  deb=$(mktemp --suffix=.deb)
  curl -fL "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$ver/ros2-apt-source_${ver}.jammy_all.deb" -o "$deb"
  sudo dpkg -i "$deb"
  sudo apt update
  sudo apt install ros-humble-desktop ros-dev-tools
)
source /opt/ros/humble/setup.bash
echo "$ROS_DISTRO"
```

若下载失败，先检查虚拟机联网与软件源。`ros-humble-desktop` 包含 RViz。后续统一使用系统 Python 3，退出 Conda 和其他虚拟环境。

<a id="s2"></a>

## 2. 安装驱动、配置权限和测距插件

已经能看见深度图的机器无需重装驱动。新机器在普通用户终端依次执行。`sudo` 仅用于系统级安装、配置权限等操作。

### 2.1 依赖和源码

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y git cmake build-essential pkg-config unzip \
  python3-colcon-common-extensions python3-yaml python3-numpy python3-opencv \
  libgflags-dev libgoogle-glog-dev libusb-1.0-0-dev libeigen3-dev libjpeg-dev \
  libopencv-dev qtbase5-dev ros-humble-image-geometry ros-humble-camera-info-manager \
  ros-humble-image-transport ros-humble-image-publisher ros-humble-cv-bridge \
  ros-humble-rviz2 ros-humble-rviz-common ros-humble-pluginlib \
  ros-humble-usb-cam ros-humble-camera-calibration ros-humble-rqt-image-view

mkdir -p ~/Desktop/orbb_ws/src
cd ~/Desktop/orbb_ws/src
if [ ! -e ros2_astra_camera ]; then
  git clone --branch master https://github.com/orbbec/ros2_astra_camera.git
fi
ls ros2_astra_camera/astra_camera/package.xml ros2_astra_camera/astra_camera_msgs/package.xml
```

### 2.2 安装 libuvc

已存在能用的 libuvc 可跳过。这里把 libuvc 放在工作空间外，系统安装使用默认前缀。`build-ros2` 与之前的 `build` 分开，以免复用旧 CMake 路径。

```bash
(
  set -e
  cd ~/Desktop
  if [ ! -e libuvc ]; then
    git clone https://github.com/libuvc/libuvc.git
  fi
  cmake -S libuvc -B libuvc/build-ros2 -DCMAKE_BUILD_TYPE=Release
  cmake --build libuvc/build-ros2 -j2
  sudo cmake --install libuvc/build-ros2
  sudo ldconfig
  ldconfig -p | grep libuvc
)
```

之前桌面还有一个 `libuvc-installed`，若保留了原有自定义安装，先按第 10 节核对实际位置。不要凭文件夹名额外拼接 `/lib`。

### 2.3 安装 udev 规则

```bash
cd ~/Desktop/orbb_ws/src/ros2_astra_camera/astra_camera/scripts &&
sudo bash install.sh &&
sudo udevadm control --reload-rules &&
sudo udevadm trigger
ls -l /etc/udev/rules.d/56-orbbec-usb.rules
```

拔插相机，再在 VMware 菜单将两项设备连回 Ubuntu。若 RGB 设备提示权限不足，先检查 `ls -l /dev/video*` 和 `id -nG`。当设备属组是 `video`，且当前用户缺少访问权限时，执行 `sudo usermod -aG video "$USER"`，注销并重新登录 Ubuntu。无需开放全局写权限。

### 2.4 编译 Astra

```bash
source /opt/ros/humble/setup.bash
cd ~/Desktop/orbb_ws
colcon list
colcon build --packages-up-to astra_camera --cmake-args -DCMAKE_BUILD_TYPE=Release
```

编译成功后新开终端验证。`--packages-up-to` 会带上依赖的消息包。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
ros2 pkg prefix astra_camera
ros2 pkg executables astra_camera
ros2 launch astra_camera astra.launch.xml --show-args
```

应能看到工作空间中的包路径和启动参数。若没有 `astra.launch.xml`，用 `ls "$(ros2 pkg prefix astra_camera)/share/astra_camera/launch"` 查看当前分支安装出的文件名。先核对仓库和版本，再运行后面的命令。

### 2.5 编译点击测距插件

普通深度图、点云、RGB 不依赖这个插件。需要点选像素时，**任选一种来源**。

- 已有 [astra_depth_picker.zip](https://chatgpt.com/library?file_id=libfile_317916a39f588191aa157040d2c8620e&account_id=27956ca1-5e17-482d-9216-f3f0f33a3a33)，把它放入 Ubuntu 的 `~/Downloads/`。下方会自动解压。
- 仅持有这份 Markdown，先执行附录 A 的代码块生成完整包，再回到这里。已有源码会保留。

```bash
(
  set -e
  source /opt/ros/humble/setup.bash
  cd ~/Desktop/orbb_ws
  if [ ! -f src/astra_depth_picker/package.xml ]; then
    unzip -n ~/Downloads/astra_depth_picker.zip -d src/
  fi
  test -f src/astra_depth_picker/src/picker.cpp
  colcon build --packages-select astra_depth_picker
)
```

出现 `Finished <<< astra_depth_picker` 后关闭旧 RViz。重新加载环境再打开，见第 4 节。

<a id="s3"></a>

## 3. 启动深度与 3D 点云

### 终端 A · 启动深度和点云

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash

ros2 launch astra_camera astra.launch.xml \
  enable_depth:=true \
  enable_color:=false \
  enable_ir:=false \
  enable_point_cloud:=true \
  enable_colored_point_cloud:=false \
  depth_registration:=false
```

看到 `device started` 后保持终端运行。这里关闭 Astra 节点的彩色流，给第 5 节的独立 RGB 驱动留出设备。只看深度图时可把 `enable_point_cloud` 改为 `false`，减少计算量。

### 终端 D · 验收深度数据

在另一个终端运行。`--once` 收到一条就退出。`timeout -s INT` 给测频命令留出观察时间，结束时可能返回 124。以实际打印的消息和频率为准。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
ros2 node list
ros2 topic list -t | grep '^/camera/'
ros2 param get /camera/camera enable_depth
ros2 param get /camera/camera enable_point_cloud
ros2 param get /camera/camera enable_colored_point_cloud
timeout -s INT 10s ros2 topic echo /camera/depth/image_raw --once --field encoding
timeout -s INT 10s ros2 topic echo /camera/depth/camera_info --once
timeout -s INT 10s ros2 topic hz /camera/depth/image_raw
timeout -s INT 10s ros2 topic hz /camera/depth/points
```

- 三个参数依次应为 `True`、`True`、`False`。`ros2 topic list` 只说明话题被发现，连续刷出的 `average rate` 才能说明收到消息。
- 本机深度内参曾为 `fx = fy ≈ 580.141`、`cx ≈ 323.102`、`cy ≈ 249.757`。这些只是核对用的历史读数，不能套到 RGB 或另一台相机上。
- Astra Pro 将红外图样投到物体表面，利用投射器和红外相机的视差估计深度。黑色区域可能是测量无效，普通 Image 也可能把近处画得很暗。测试时先让手停在约 1 米处，背景放在约 2 米处，再用第 4 节插件比较读数。

### 选做 · 查看红外图

先结束终端 A 的深度命令。以下为单独验证红外流的配置，需当前型号与驱动支持。用 `--show-args` 核对 `enable_ir`，在 RViz 中添加 `/camera/ir/image_raw` 的 Image。完成后停掉此命令，再按第 3 节开头恢复深度模式。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
ros2 launch astra_camera astra.launch.xml \
  enable_ir:=true enable_color:=false enable_depth:=false \
  enable_point_cloud:=false enable_colored_point_cloud:=false
```

<a id="s4"></a>

## 4. 在 RViz 中测距和显示 3D 点云

### 4.1 终端 B · 加载插件并打开 RViz

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash

ros2 pkg prefix astra_depth_picker || echo '没有测距插件也可查看普通图像和点云'
rviz2
```

正常情况下，查询插件会输出安装目录，例如 `/home/scurry/Desktop/orbb_ws/install/astra_depth_picker`。若出现 `Package not found`，仍可看普通深度图，测距插件按第 2 节检查。

### 4.2 查看深度图和点击测距

| 目标 | 在 RViz 中操作 |
| --- | --- |
| 灰度深度图 | 左下角 **Add → By topic → /camera/depth/image_raw → Image → OK**，勾选 **Normalize Range** |
| 鼠标点击测距 | 顶部 **Panels → Add New Panel → astra_depth_picker → DepthPicker → OK** |
| 三维点云 | **Add → By topic → /camera/depth/points → PointCloud2 → OK** |
| 保存布局 | **File → Save Config As**，保存为 `/home/scurry/Desktop/orbb_ws/astra.rviz` |

**请在 DepthPicker 面板里的伪彩色深度图上点击。** 普通 Image 面板只用于查看图像。拖动面板标题栏可以把它移出主窗口并放大。

- **左键**选点并定格。再次左键可比较同一帧里的其他点。
- **右键**或点击 **恢复实时画面**，继续实时采集显示。
- **深度 Z** 是目标沿相机光轴方向的深度，**直线距离** 是相机光心到该点的距离，单位均为米。离画面中心越远，两者的差别通常越明显。
- 面板提示 **无有效深度** 时，换到物体内部再点。只有 Z 时，按第 3 节检查内参。

### 4.3 在 RViz 显示 3D 点云

只看点云时，先用第 3 节启动相机，再用第 4.1 节打开 RViz。可以跳过测距插件和 RGB 相机。已经看见一片白色点云时，直接做步骤 3。

#### 步骤 1 · 确认点云坐标系

保持终端 A 和 B 运行，另开一个检查终端。读取一帧点云的消息头，避免打印整帧坐标。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash

ros2 topic list -t | grep PointCloud2
ros2 topic echo /camera/depth/points --once --field header
```

记录输出中的 `frame_id`。例如，若返回 `camera_depth_optical_frame`，就把这个值填入 RViz 左侧最上方的 **Global Options → Fixed Frame**。以点云消息头为准。若等待 10 秒仍无输出，按 `Ctrl+C`，按第 4.4 节检查。

#### 步骤 2 · 添加正确的话题

1. 在左侧 **Displays** 中取消勾选旧的 PointCloud2，尤其是订阅 `/camera_sensor/points` 的那一项。
2. 点击左下角 **Add → By topic → /camera/depth/points → PointCloud2 → OK**。如果已有该话题，保留一项并勾选即可。
3. 展开新添加的 **PointCloud2 → Topic**。本机实测发布端为 `RELIABLE`、`VOLATILE`，可将 **Reliability Policy** 设为 `Reliable`，**Durability Policy** 设为 `Volatile`。
4. 展开 **Status**，检查接收的消息数是否在增长。将相机对准约 1～2 米外的墙面，在前方放一个纸箱。拖动鼠标左键旋转视角，滚轮缩放，从侧面观察纸箱与墙之间的距离。

#### 步骤 3 · 把白色点云改为按深度上色

展开 **PointCloud2**，确认当前选中的显示项是点云。先改 **Style** 和 **Color Transformer**，再设置随之出现的子选项。

| RViz 属性 | 建议值 | 用途 |
| --- | --- | --- |
| Style | `Points` | 以屏幕像素显示点 |
| Size (Pixels) | `2`，偏细可改 `3` | 避免相邻点覆盖成一整片 |
| Alpha / Decay Time | `1` / `0` | 不透明，仅保留当前帧 |
| Position Transformer | `XYZ` | 读取三维坐标 |
| Color Transformer | `AxisColor` | 按指定坐标轴的数值着色 |
| Axis | `Z` | 在深度相机光学坐标系中按前后深度上色 |
| Use Fixed Frame | 取消勾选（若有） | 按点云自身坐标系着色 |
| Auto Compute Bounds | 勾选（若有） | 根据当前点云自动确定色带范围 |

当点云的 `frame_id` 为 `camera_depth_optical_frame` 时，Z 轴朝相机前方。把纸箱前后移动，观察它和墙面的颜色差异。若整面墙深度接近，颜色相似是正常的。

> **白色点云已经是三维数据。** `FlatColor` 可以让所有点显示成同一种颜色。`AxisColor` 用颜色表示坐标值。若要还原物体真实颜色，还需将 RGB 图与深度图配准，生成含 `rgb` 或 `rgba` 字段的点云。第 5 节单独打开彩色相机不会自动给现有点云上色。

### 4.4 点云不显示时怎么查

保持 RViz 中的 PointCloud2 已勾选。在检查终端逐条执行，最后一条持续测频，看到几次 `average rate` 后按 `Ctrl+C` 停止。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash

ros2 param get /camera/camera enable_depth
ros2 param get /camera/camera enable_point_cloud
ros2 param get /camera/camera enable_colored_point_cloud
ros2 topic info -v /camera/depth/points
ros2 topic hz /camera/depth/points
```

按第 3 节启动时，三个参数依次应为 `True`、`True`、`False`。本机此前点云实测速率约 12～17 Hz，深度图约 16～25 Hz。两者不必完全相同，重点看数据能否持续到达。

| 现象 | 下一步 |
| --- | --- |
| 找不到点云话题或未开启点云 | 回到终端 A，按 `Ctrl+C` 停止旧驱动，再执行第 3 节命令。 |
| 有发布者，但 `hz` 一直没有输出 | 先按第 3 节检查深度图和内参。如果深度图也没有帧，检查 VMware USB 连接与驱动日志。 |
| `hz` 有数据，RViz 中没有点 | 退出测频后再执行 `ros2 topic info -v /camera/depth/points`。保持 RViz 打开，检查订阅端是否有 RViz 节点。若 `Subscription count` 为 0，重新检查话题和勾选状态。 |
| 两个 Transformer 下拉框为空 | 展开 PointCloud2 的 **Status** 检查是否收到消息、是否有 TF 错误。将 Fixed Frame 设为步骤 1 查到的点云坐标系，再检查下方字段。 |
| 消息数增长但画面仍为空 | 在 **Views** 选 `Orbit`，尝试 `Distance = 5`。若使用光学坐标系，将 `Focal Point` 设为 `(0, 0, 1.5)`。同时检查深度图是否有有效目标。 |
| 所有点都是白色 | 回到第 4.3 节步骤 3，确认修改的是当前勾选的 PointCloud2，并暂时关闭重复的显示项。 |

检查点云字段时，下面的命令只打印字段定义。正常的空间坐标应包含 `x`、`y`、`z`。本配置关闭了真彩点云，因此不要求有 `rgb` 字段。

```bash
ros2 topic echo /camera/depth/points --once --field fields
```

### 4.5 保存点云布局并再次打开

点云显示正常后，在 RViz 选择 **File → Save Config As**，将配置保存到 `/home/scurry/Desktop/orbb_ws/astra.rviz`。如果已有同名配置且希望保留，请另取文件名，并相应修改下方路径。保存的是显示布局，重新打开时仍需启动相机。

**保存过布局后**，下次可在终端 B 用下面的命令直接打开配置。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
rviz2 -d ~/Desktop/orbb_ws/astra.rviz
```

<a id="s5"></a>

## 5. 查看真实 RGB 彩色画面

DepthPicker 的颜色代表距离。真实颜色来自独立的 Astra Pro HD Camera。下面使用 `usb_cam` 打开它，可与第 3 节的深度节点同时运行。不要再启动另一个占用同一彩色设备的程序。

### 第一次使用 · 识别视频设备

```bash
lsusb | grep -i 2bc5
ls -l /dev/video*
v4l2-ctl --list-devices
```

找到 **Astra Pro HD Camera** 名下的视频设备。之前出现过 `/dev/video0` 和 `/dev/video1`，其中可能有一个仅输出元数据。检查实际支持的图像格式。

```bash
for dev in /dev/video*; do
  [ -c "$dev" ] || continue
  echo "===== $dev ====="
  v4l2-ctl -d "$dev" --list-formats-ext
done
```

### 终端 C · 启动 RGB

以下示例假设 `/dev/video0` 是彩色采集设备，支持 640×480、30 帧/秒，并兼容驱动默认像素格式。按上一步结果修改设备路径和分辨率。若只列出 MJPG 或启动时报告格式不支持，先看第 10 节。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash

ros2 run usb_cam usb_cam_node_exe --ros-args \
  -p camera_name:=astra_pro_rgb -p frame_id:=astra_rgb_optical_frame \
  -p video_device:=/dev/video0 \
  -p image_width:=640 \
  -p image_height:=480 \
  -p framerate:=30.0 \
  -r __ns:=/rgb
```

保持终端 C 运行。在 RViz 中选择 **Add → By topic → /rgb/image_raw → Image → OK**。如果只想看彩色画面，启动终端 C 后直接打开 RViz 即可。

| 话题 | 对应内容 |
| --- | --- |
| `/rgb/image_raw` | 本节独立 USB 驱动的真实彩色图 |
| `/camera/color/image_raw` | Astra 驱动自带的彩色话题，之前有发布者但没有收到帧，第 3 节已关闭此流 |
| `/camera/depth/image_raw` | 原始深度图，供测距面板读取 |
| `/camera/depth/camera_info` | 深度相机内参 |
| `/camera/depth/points` | 三维点云 |

> **在真实彩色图上测距**需要先标定并对齐 RGB 与深度相机、匹配采集时间，再让面板读取对齐后的深度。当前插件仅在深度图上取值。即使两幅图分辨率相同，也不能直接用相同像素坐标代替对齐。

### 终端 D · 确认拍到的是真实彩色画面

```bash
source /opt/ros/humble/setup.bash
ros2 topic info -v /rgb/image_raw
timeout -s INT 8s ros2 topic hz /rgb/image_raw
timeout -s INT 8s ros2 topic echo /rgb/image_raw --once --field encoding
timeout -s INT 8s ros2 topic echo /rgb/camera_info --once
ros2 run rqt_image_view rqt_image_view
```

在下拉框选择 `/rgb/image_raw`。让一件彩色物品进入视野，确认画面随其移动。若 RViz 或 rqt 不能解码，先核对相机格式与驱动转换选项。`/rgb/camera_info` 中焦距为零时仍可能看到画面，但无法直接用于几何投影。

<a id="s6"></a>

## 6. 标定 RGB 并重新加载

这里只标定 RGB 镜头的内参。V2 工程默认读取 `~/Desktop/camera_info/astra_pro_rgb_640x480.yaml`，下文统一使用该位置。若已在 `~/.ros/camera_info/` 保存过同一镜头、同一采集模式的标定文件，可在加载时改成已有路径。

### 6.1 采集棋盘

保留终端 C 的 RGB 驱动。使用 **10×7 个方格、9×6 个内角点** 的平整棋盘。用尺量打印后单格的实际边长。以下示例的 20 mm 对应 `0.020` 米。打印时用实际尺寸，避免自适应缩放。在终端 D 执行。

```bash
source /opt/ros/humble/setup.bash
mkdir -p "$HOME/Desktop/camera_info"
if [ -f /tmp/calibrationdata.tar.gz ]; then
  cp -n /tmp/calibrationdata.tar.gz "$HOME/Desktop/camera_info/previous_$(date +%Y%m%d_%H%M%S).tar.gz"
fi
ros2 run camera_calibration cameracalibrator \
  --size 9x6 --square 0.020 --camera_name astra_pro_rgb \
  --no-service-check --ros-args -r image:=/rgb/image_raw
```

1. 选择针孔模型，保证整板和白边完整入镜。将棋盘移到画面中央、四边和四角，改变远近，再绕不同方向倾斜。换姿态后停稳一下。
2. 观察 **X、Y、Size、Skew** 的覆盖。等 **CALIBRATE** 可点再计算。观察校正后直线是否自然，点 **SAVE**，终端应出现新写入的 `/tmp/calibrationdata.tar.gz`。
3. 按下方命令先核对日期。若出现旧时间，暂停提取，重新保存本次结果。此流程从压缩包提取 YAML，无需 COMMIT。

```bash
ls -lh --full-time /tmp/calibrationdata.tar.gz
tar -tzf /tmp/calibrationdata.tar.gz | grep 'ost.yaml'
```

### 6.2 检查矩阵并保存

以下脚本只读取压缩包内的 `ost.yaml`，验证尺寸、名称、矩阵长度和焦距，备份旧文件。它不能替代标定精度测试。

```bash
python3 - <<'PY'
import datetime, math, pathlib, shutil, tarfile, yaml
archive = pathlib.Path('/tmp/calibrationdata.tar.gz')
with tarfile.open(archive, 'r:gz') as f:
    raw = f.extractfile(next(m for m in f.getmembers() if m.isfile() and pathlib.PurePosixPath(m.name).name=='ost.yaml')).read()
cal = yaml.safe_load(raw)
if (cal['image_width'],cal['image_height']) != (640,480):
    raise SystemExit('分辨率错误，未保存')
if cal['camera_name'] != 'astra_pro_rgb':
    raise SystemExit('相机名称不一致，请核对标定命令与文件日期')
for field, count, idx in [('camera_matrix',9,4),('projection_matrix',12,5)]:
    a = cal[field]['data']
    if len(a)!=count or not all(map(math.isfinite,a)) or min(a[0],a[idx])<=0:
        raise SystemExit('无效矩阵 '+field)
    print(field,a)
out = pathlib.Path.home()/'Desktop/camera_info/astra_pro_rgb_640x480.yaml'
out.parent.mkdir(exist_ok=True,parents=True)
tag = datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
if out.exists():
    shutil.copy2(out, out.with_suffix('.'+tag+'.yaml'))
shutil.copy2(archive,out.parent/('astra_rgb_'+tag+'.tar.gz'))
temp = out.with_suffix('.'+tag+'.tmp')
temp.write_bytes(raw)
temp.replace(out)
print('已保存',out)
PY
```

### 6.3 仅重启终端 C 的 RGB 驱动

保留第 5 节已确认的设备、帧率、像素格式。如使用 `mjpeg2rgb` 等转换，请保留相同参数。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
CAL="$HOME/Desktop/camera_info/astra_pro_rgb_640x480.yaml"
test -s "$CAL" && ros2 run usb_cam usb_cam_node_exe --ros-args \
  -p video_device:=/dev/video0 \
  -p image_width:=640 -p image_height:=480 -p framerate:=30.0 \
  -p camera_name:=astra_pro_rgb -p frame_id:=astra_rgb_optical_frame \
  -p camera_info_url:="file://$CAL" \
  -r __ns:=/rgb
```

在终端 D 对照 YAML 检查消息中的 `k[0]`、`k[4]`、`p[0]`、`p[5]` 是否均为正且与文件相符。图像与内参应同分辨率、同光学坐标系。

```bash
source /opt/ros/humble/setup.bash
ros2 topic info /rgb/camera_info
timeout -s INT 8s ros2 topic echo /rgb/camera_info --once --qos-reliability best_effort
```

**要在真实彩色图上点选距离或显示真彩点云**，还需要两镜头的外参、正确 TF、去畸变及时间配对。将深度像素反投影到深度相机三维坐标系，用实测外参变换到 RGB 光学系，再投影到彩色画面。可参考 `depth_image_proc` 的 `RegisterNode` 和 `PointCloudXyzrgbNode`。在输出点云确实有 `rgb` 字段时，才选 RViz 的 `RGB8`。现有 DepthPicker 使用原始深度图，不会自动完成此配准。

<a id="s7"></a>

## 7. 一键启动相机和 RViz

这是新增的独立 Python launch 示例。它调用第 3 节的 Astra 启动文件，默认开启点云和 RViz，可选开启 RGB。若第 4.5 节的布局存在则自动加载，若第 6 节的标定文件存在则传给 RGB 驱动。无需把文件注册成新的 ROS 包。

### 7.1 一次性创建

将整个代码块粘贴到 Ubuntu Bash。文件已有同名版本时会保留时间戳备份。

```bash
(
  set -e
  cd ~/Desktop/orbb_ws
  f=astra_all.launch.py
  if [ -f "$f" ]; then cp -p "$f" "$f.$(date +%s).bak"; fi
  cat > "$f" <<'PY'
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def setup(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    desktop = Path.home() / 'Desktop'
    source = Path(get_package_share_directory('astra_camera')) / 'launch' / 'astra.launch.xml'
    opts = dict(enable_depth='true', enable_color='false', enable_ir='false',
                enable_point_cloud=arg('points'), enable_colored_point_cloud='false',
                depth_registration='false')
    actions = [IncludeLaunchDescription(AnyLaunchDescriptionSource(str(source)),
                                        launch_arguments=opts.items())]
    if arg('rgb') == 'true':
        params = dict(video_device=arg('video'), image_width=640, image_height=480,
                      framerate=30.0, frame_id='astra_rgb_optical_frame',
                      camera_name='astra_pro_rgb')
        calibration = desktop / 'camera_info' / 'astra_pro_rgb_640x480.yaml'
        if calibration.is_file():
            params['camera_info_url'] = calibration.as_uri()
        if arg('pixel_format'):
            params['pixel_format'] = arg('pixel_format')
        actions.append(Node(package='usb_cam', executable='usb_cam_node_exe',
                            namespace='rgb', parameters=[params], output='screen'))
    if arg('rviz') == 'true':
        config = desktop / 'orbb_ws' / 'astra.rviz'
        actions.append(Node(package='rviz2', executable='rviz2', output='screen',
                            arguments=['-d', str(config)] if config.is_file() else []))
    return actions

def generate_launch_description():
    flags = [DeclareLaunchArgument(k, default_value=v, choices=['true','false'])
             for k,v in [('points','true'), ('rgb','false'), ('rviz','true')]]
    return LaunchDescription(flags + [
        DeclareLaunchArgument('video', default_value='/dev/video0'),
        DeclareLaunchArgument('pixel_format', default_value=''),
        OpaqueFunction(function=setup)])
PY
  python3 -m py_compile "$f"
)
```

### 7.2 每天开机后选一个方案

先退出单独运行的驱动和旧 RViz。启动后，在此终端按 `Ctrl+C` 可一起结束所有子进程。单独关 RViz 窗口后驱动可能仍在运行。

**只看深度、测距和 3D 点云**

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
ros2 launch ~/Desktop/orbb_ws/astra_all.launch.py
```

**再加上真实 RGB 画面**

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
ros2 launch ~/Desktop/orbb_ws/astra_all.launch.py rgb:=true video:=/dev/video0
```

按需在末尾添加 `points:=false` 降低负载，或 `rviz:=false` 只启动驱动。若第 5 节确认必须使用特定转换格式，则再加相同的 `pixel_format:=mjpeg2rgb` 等参数。首次打开若只有网格，按第 4、5 节添加显示项并保存。

<a id="s8"></a>

## 8. 读取深度、保存数据和回放

### 8.1 用 Python 读取中心像素

相机运行时，在新终端粘贴整段。它从 ROS 话题订阅图像，不额外占用 USB。默认取图像中心，可将 `u, v` 改为范围内的整数像素坐标。程序读取一帧后退出，最多等 10 秒。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
python3 - <<'PY'
import math, struct, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

def read_z(m, u, v):
    if not (0 <= u < m.width and 0 <= v < m.height):
        raise IndexError('pixel outside image')
    fmt, scale = {'16UC1': ('H', 0.001), 'mono16': ('H', 0.001),
                  '32FC1': ('f', 1.0)}[m.encoding]
    offset = v*m.step + u*struct.calcsize(fmt)
    z = struct.unpack_from(('>' if m.is_bigendian else '<') + fmt, m.data, offset)[0]*scale
    return z if math.isfinite(z) and z > 0 else None

rclpy.init()
node = rclpy.create_node('astra_read_once')
frames = []
sub = node.create_subscription(Image, '/camera/depth/image_raw',
                               frames.append, qos_profile_sensor_data)
try:
    deadline = time.monotonic() + 10
    while not frames and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    if not frames:
        raise SystemExit('未收到深度帧，请检查第 3 节')
    m = frames[-1]
    u, v = m.width // 2, m.height // 2
    z = read_z(m, u, v)
    print(m.header.frame_id, (u,v), m.encoding,
          '无有效深度' if z is None else f'Z = {z:.3f} m')
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
```

对本机 Astra 的毫米原始流按 `16UC1` 或 `mono16` 处理，`32FC1` 按米处理。对于去畸变图像或零畸变模型，由深度内参得到空间坐标。`u` 向右，`v` 向下，光学系 Z 朝前。

- `X = (u − cx) × Z / fx`
- `Y = (v − cy) × Z / fy`
- `直线距离 = sqrt(X² + Y² + Z²)`

有畸变时要先校正像素。DepthPicker 会检查图像尺寸和坐标系、按支持的畸变模型求射线。若只显示 Z，检查 `ros2 topic echo /camera/depth/camera_info --once` 里的焦距、尺寸及 `frame_id`。显示到小数点后三位只表示单位换算精度。

### 8.2 录制和回放 ROS 数据

先确认需要的流已启动。下方录制深度、RGB、内参和 TF。只录深度可去掉两个 RGB 话题。若要回放原始点云，在末尾加 `/camera/depth/points`，注意磁盘占用。建议先录 10 秒，按 `Ctrl+C` 等待写盘结束。

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/Desktop/astra_bags
cd ~/Desktop/astra_bags
df -h .
BAG="astra_$(date +%Y%m%d_%H%M%S)"
echo "$BAG"
ros2 bag record -o "$BAG" /camera/depth/image_raw /camera/depth/camera_info \
  /rgb/image_raw /rgb/camera_info /tf /tf_static
```

在**同一终端**检查记录。先结束实机驱动和其他同名发布者，另开第 4 节的独立 RViz，再播放。回放只会发布实际录入的话题。若未录点云，RViz 不会自动把深度图转成 PointCloud2。

```bash
ros2 bag info "$BAG"
ros2 bag play "$BAG"
```

<a id="s9"></a>

## 9. 可选扩展 · 识别黑杯、保温瓶并联调 C1

仅使用 Astra 时可完全跳过。这里用独立 V2 工作空间，RGB 用于 YOLOX 识别，C1 给出距离和方向，深度图用于核验。V2 的 `sensors` 默认关闭点云来减少负载。需要再次查看点云时先退出该方案，再按第 3 或 7 节启动。

### 9.1 编译并验证预览

把 [C1_Astra_Cup_ws_v2.zip](https://chatgpt.com/library?file_id=libfile_2e5e460354c8819189587bee615f25ab&account_id=27956ca1-5e17-482d-9216-f3f0f33a3a33) 放进 Ubuntu 桌面。压缩包内含模型与两个 ROS 包。已有同名目录时下方不覆盖，请自行确认其版本。首次测试让底盘和机械臂保持静止。

```bash
(
  set -e
  source /opt/ros/humble/setup.bash
  cd ~/Desktop
  if [ ! -e C1_Astra_Cup_ws_v2 ]; then
    python3 -m zipfile -e C1_Astra_Cup_ws_v2.zip .
  fi
  cd C1_Astra_Cup_ws_v2
  sudo apt update
  sudo apt install -y python3-opencv python3-numpy python3-yaml \
    ros-humble-rosidl-default-generators ros-humble-tf2-ros-py \
    ros-humble-usb-cam ros-humble-rqt-image-view
  bash start.sh offline
  bash start.sh build
  bash start.sh check
)
```

如果第 5 或第 7 节已经有 `/rgb/image_raw`，直接执行预览。只看识别框可不接 C1。没有相机运行时，可单独开终端执行 `cd ~/Desktop/C1_Astra_Cup_ws_v2 && bash start.sh sensors c1:=false depth:=false`。

```bash
cd ~/Desktop/C1_Astra_Cup_ws_v2 && bash start.sh preview show:=true
```

选择 `/cup/overlay` 查看实拍识别框。预览识别 `cup` 和 `bottle`，黑色阈值会进一步筛选，不能保证所有保温瓶都被识别。单独预览不提供有效运动引导。

### 9.2 三路联调

前提是 `~/Desktop/LIDAR_ws` 已安装 C1 的 `sllidar_ros2`，`~/Desktop/orbb_ws` 已安装 Astra 驱动。若缺少 C1 包，参考第 11 节的官方仓库。确认 `/dev/ttyUSB0` 和 `/dev/video0` 后再运行。把杯身放在雷达扫描面和两个镜头视野的交集内。

**终端 A**　停止旧驱动后统一启动。如果三路已在运行，不执行此块。

```bash
cd ~/Desktop/C1_Astra_Cup_ws_v2 &&
bash start.sh sensors port:=/dev/ttyUSB0 video:=/dev/video0
```

**终端 B**　保留或重新打开 9.1 的唯一一份 preview。**终端 C**　执行诊断。

```bash
source /opt/ros/humble/setup.bash
cd ~/Desktop/C1_Astra_Cup_ws_v2 && bash start.sh diagnose
timeout -s INT 8s ros2 topic echo /cup/sync
```

| 输出 | 意义和处理 |
| --- | --- |
| `WAIT_SCAN_DEPTH` | 检查 `/scan`、`/camera/depth/image_raw` 是否都有帧。单 RGB 时预期会等待。 |
| `OUT_OF_SYNC` / `STALE` | 比较消息头时间、到达时间和新增配对数量。曾出现约 0.59 秒的偏差，远大于默认 55 ms 的雷达与 RGB 配对上限。 |
| `RIG_UNSET` | 本次时间配对已通过，但预览没有加载实测外参。 |
| `valid=false` 或 `STOP` | 不使用该次距离驱动底盘或机械臂。保留默认的时间与测距检查。 |

只有在两路相机内参、时间同步、实测安装外参都具备后，才进行引导验证。停止 preview，在 V2 目录运行 `bash start.sh rig`，依照包内 README 和实际测量录入，检查 `~/cup_rig.yaml`。随后运行 `bash start.sh live`，另开终端在相同目录执行 `bash start.sh watch`。已提供经核对的真实 TF 时可按 README 改用 `bash start.sh tf`。不要同时启动两个跟踪节点。`/cup/guidance` 是观测和建议，不能证明机器人已经具备自动抓取能力。

### 9.3 仅在疑似 usb_cam 时间戳异常时检查

把 [C1_Astra_USBTimeFix.zip](https://chatgpt.com/library?file_id=libfile_1b61f9e1c96c81918bc9a5fc50b108b3&account_id=27956ca1-5e17-482d-9216-f3f0f33a3a33) 放入 Ubuntu 桌面。该包针对特定 `usb_cam 0.8.1` 源码，先检查匹配程度。不要从时间差的大小直接判断根因。

```bash
cd ~/Desktop
if [ ! -e C1_Astra_USBTimeFix ]; then
  python3 -m zipfile -e C1_Astra_USBTimeFix.zip .
fi
cd ~/Desktop/C1_Astra_USBTimeFix && bash fix.sh check
```

- 只有 `MATCH` 才在该目录执行 `bash fix.sh build`。遇到 `FIXED` 或 `UNKNOWN` 保留当前驱动，检查缓冲、系统时钟和虚拟机负载。
- 只有 `BUILD_OK` 后才关闭原 preview 和 sensors。开三个终端，都先执行 `cd ~/Desktop/C1_Astra_USBTimeFix`，然后分别执行 `bash fix.sh sensors`、`bash fix.sh preview`、`bash fix.sh verify`。
- `LIB_OK` 只表示加载了目标驱动。还要检查新增配对、时间戳年龄和拒绝原因。V2 默认 RGB 与深度容差为 32 ms，过期门限 350 ms。不要靠固定减去 590 ms 或随意放宽容差消除 STOP。
- 回退时退出修复版 preview 和 sensors，再执行 `bash fix.sh original`，另开终端按 9.1 启动原预览。不要把修复库写入全局环境。

<a id="s10"></a>

## 10. 常见问题

| 现象 | 优先检查 |
| --- | --- |
| `Waiting for device connection` 或 `Found 0 devices` | 先看 `lsusb`。缺少 `2bc5:0403` 时，先在 VMware 中连接深度设备。 |
| `Resource busy!` | 同一设备可能已被占用。先停掉重复启动的驱动，按下方命令检查进程。 |
| `Package not found` 或看不到 DepthPicker | 确认插件编译成功。在启动 RViz 的终端重新加载工作空间，关闭旧 RViz 再打开。 |
| `No Image` 或 `Status: Ok` 但没有画面 | 先用第 3、5 节检查实际帧率。有发布者不保证有图像。核对 Topic，必要时展开 Topic 将 Reliability Policy 设为 Best Effort。 |
| `USB events thread - failed to set priority` | 先检查帧率和卡顿情况。若丢帧明显，尝试关闭点云或降低彩色流分辨率。 |
| `Got invalid type identifier 'string'` | 之前的自定义 `astra_pro_uvc.launch.xml` 无法解析。先按第 3 节使用 `astra.launch.xml`。 |
| `No executable found` | 当前安装没有找到 `cleanup_shm_node`，不要把它加入日常启动步骤。 |
| `ros2 topic hz` 报 `unrecognized arguments` | 当前 Humble 环境的 `hz` 不支持 `--qos-reliability`，直接使用第 3 节命令。 |
| 深度图像出现两个手的轮廓 | 手挡住结构光可能形成无效深度区域。保持静止，分别点选两处，再将手移近背景比较。单张截图无法确定原因。 |

### 检查进程占用和插件安装位置

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
pgrep -af 'astra_camera_node|ros2 launch astra_camera|usb_cam_node_exe'
fuser -v /dev/video* 2>/dev/null
ros2 pkg executables astra_camera
ros2 pkg prefix astra_camera
ros2 pkg prefix astra_depth_picker
```

`fuser` 这里只检查视频设备。深度相机占用还需检查 Astra 进程。回到对应终端按 `Ctrl+C` 结束重复进程。之前 `list_devices_node` 曾在枚举后崩溃，日常检查优先使用 `lsusb` 和话题帧率。

### 核对 RGB 格式

如果 `usb_cam` 启动失败，先停掉终端 C 的驱动。把下方视频设备路径改为第 5 节识别出的设备。第二条命令使用测试格式查询驱动支持的格式名，可能提示格式无效并退出。

```bash
source /opt/ros/humble/setup.bash
v4l2-ctl -d /dev/video0 --list-formats-ext
ros2 run usb_cam usb_cam_node_exe --ros-args -p video_device:=/dev/video0 -p pixel_format:=test
```

根据相机和驱动共同支持的格式设置 `pixel_format`。例如相机支持 MJPG 且驱动列出了 `mjpeg2rgb` 时，可在第 5 节启动命令的 `--ros-args` 后加入 `-p pixel_format:=mjpeg2rgb`。

### 排查 libuvc 路径

之前截图中 `libuvc.so` 直接位于 `~/Desktop/libuvc-installed/`。只有遇到找不到动态库的报错时，才需要检查实际目录。

```bash
find ~/Desktop/libuvc-installed -name 'libuvc.so*' -print
ldconfig -p | grep libuvc
```

如果确认库文件就在该目录下，在启动相机的同一终端执行下方命令，随后重新启动节点。这个设置只对当前终端及其子进程生效。

```bash
export LD_LIBRARY_PATH="$HOME/Desktop/libuvc-installed${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

### 原彩色流没有图像时

仅排查旧版 Astra 自带彩色配置时使用。第 3 节已主动关闭内置彩色，所以平时检查 `/rgb/image_raw` 即可。不要在 `usb_cam` 正在采集同一设备时开启另一份 UVC 驱动。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
ros2 node list
ros2 param get /camera/camera enable_color
ros2 param get /camera/camera use_uvc_camera
ros2 service list | grep -E 'toggle_color|toggle_uvc_camera'
ros2 topic info -v /camera/color/image_raw
timeout -s INT 8s ros2 topic hz /camera/color/image_raw
```

以前 `use_uvc_camera` 返回 `False`，且 `toggle_color` 虽返回成功，彩色话题仍没有帧。XML 中单独声明 `<arg>` 不会自动将值传给节点。日常使用保留独立 RGB 路线。若在限时命令退出时看到 `wait set` 报错，改用不带 timeout 的 `ros2 topic hz` 手动等待，看是否有数据后再按 `Ctrl+C`。

<a id="s11"></a>

## 11. 仓库、资料与复现记录

| 来源 | 作用 | 获取方式 |
| --- | --- | --- |
| [orbbec/ros2_astra_camera](https://github.com/orbbec/ros2_astra_camera/tree/master) | `astra_camera`、`astra_camera_msgs`、udev 规则与 launch | 第 2 节克隆 |
| [libuvc/libuvc](https://github.com/libuvc/libuvc) | 原驱动使用的 UVC 库 | 第 2 节源码安装 |
| [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) · [ros-apt-source](https://github.com/ros-infrastructure/ros-apt-source) | 桌面版 ROS 与软件源 | 第 1 节 |
| [ros2/rviz](https://github.com/ros2/rviz) · [pluginlib](https://github.com/ros/pluginlib) | 点云显示、加载自定义面板 | apt 安装，无需另行编译仓库 |
| [ros-drivers/usb_cam](https://github.com/ros-drivers/usb_cam) | 真实彩色图 | `ros-humble-usb-cam` |
| [ros-perception/image_pipeline](https://github.com/ros-perception/image_pipeline/tree/humble) | `camera_calibration` 和后续 `depth_image_proc` 配准 | 单目标定见第 6 节 |
| [ros2/rosbag2](https://github.com/ros2/rosbag2) | 数据记录与回放 | 第 8 节 |
| [Slamtec/sllidar_ros2](https://github.com/Slamtec/sllidar_ros2) · [Megvii-BaseDetection/YOLOX](https://github.com/Megvii-BaseDetection/YOLOX) | 选做 C1 和 YOLOX-Nano | 第 9 节。V2 已带 ONNX 权重 |
| [usb_cam 0.8.1](https://github.com/ros-drivers/usb_cam/tree/0.8.1) · [上游 PR 338](https://github.com/ros-drivers/usb_cam/pull/338) | 对照时间戳修复包来源 | 仅在 9.3 的检查匹配时使用 |

测距插件、V2 和时间修复包是项目配套代码。压缩包链接使用原账户文件权限，给队友时一并传递第 9 节需要的包。附录 A 已包含完整插件文件，无需借助压缩包。第三方库和 ROS 软件包仍需从上方来源安装。

**记录本机版本**　上游分支会变。装好后保存源码提交号、未提交改动标记、USB ID 和软件包版本，方便下一台机器核对。以下命令创建一个带时间戳的文本文件。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
{
  date -Iseconds
  uname -m
  echo "$ROS_DISTRO"
  lsusb | grep -i 2bc5
  for repo in ~/Desktop/orbb_ws/src/ros2_astra_camera ~/Desktop/libuvc; do
    if [ -d "$repo/.git" ]; then
      echo "$repo"
      git -C "$repo" rev-parse HEAD
      git -C "$repo" status --short
    fi
  done
  dpkg-query -W ros-humble-usb-cam ros-humble-rviz2 ros-humble-camera-calibration
  ros2 pkg prefix astra_camera
} | tee "$HOME/Desktop/orbb_ws/astra_versions_$(date +%Y%m%d_%H%M%S).txt"
```

<a id="source"></a>

## 附录 A · 从本文重建完整 DepthPicker 插件

下方一个 Bash 块按文件写入原插件包中的 C++、CMake、包描述、插件注册与许可。已存在同名目录时自动退出，避免覆盖本地修改。把从左括号到最后右括号的内容一次性复制进 Bash，完成后回到第 2.5 节编译。若需先阅读实现，可直接在下方搜索 `rayLength`、`mousePressEvent` 或 `create_subscription`。

```bash
(
  set -e
  pkg="$HOME/Desktop/orbb_ws/src/astra_depth_picker"
  if [ -e "$pkg" ]; then
    echo "目录已存在，保留原文件并退出 $pkg"
    exit 0
  fi
  mkdir -p "$pkg/src"
  cd "$pkg"
cat > 'CMakeLists.txt' <<'END_CMAKELISTS_TXT'
cmake_minimum_required(VERSION 3.8)
project(astra_depth_picker)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rviz_common REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(OpenCV REQUIRED COMPONENTS core calib3d)
add_library(${PROJECT_NAME} SHARED src/picker.cpp)
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_17)
target_include_directories(${PROJECT_NAME} PRIVATE ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(${PROJECT_NAME} rviz_common pluginlib rclcpp sensor_msgs)
target_link_libraries(${PROJECT_NAME} Qt5::Widgets ${OpenCV_LIBS})
pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_package()
END_CMAKELISTS_TXT

cat > 'package.xml' <<'END_PACKAGE_XML'
<?xml version="1.0"?>
<package format="3">
  <name>astra_depth_picker</name>
  <version>1.0.0</version>
  <description>Pick raw depth pixels in a dockable RViz2 panel.</description>
  <maintainer email="maintainer@example.org">Depth Picker</maintainer>
  <license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <depend>rclcpp</depend>
  <depend>sensor_msgs</depend>
  <depend>pluginlib</depend>
  <depend>rviz_common</depend>
  <depend>libopencv-dev</depend>
  <build_depend>qtbase5-dev</build_depend>
  <export><build_type>ament_cmake</build_type></export>
</package>
END_PACKAGE_XML

cat > 'plugin_description.xml' <<'END_PLUGIN_DESCRIPTION_XML'
<library path="astra_depth_picker">
  <class name="astra_depth_picker/DepthPicker" type="astra_depth_picker::DepthPicker" base_class_type="rviz_common::Panel">
    <description>Click the Astra depth image to measure range from the depth camera.</description>
  </class>
</library>
END_PLUGIN_DESCRIPTION_XML

cat > 'LICENSE' <<'END_LICENSE'
MIT License

Copyright (c) 2026 Depth Picker contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
END_LICENSE

cat > 'src/picker.cpp' <<'END_SRC_PICKER_CPP'
// SPDX-License-Identifier: MIT
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>
#include <opencv2/calib3d.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/panel.hpp>
#include <QElapsedTimer>
#include <QImage>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

namespace astra_depth_picker {
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;

// Return the length of a viewing ray scaled so that its optical Z is 1.
double rayLength(const Info & c, int u, int v) {
  if (!(c.k[0] > 0 && c.k[4] > 0) || c.binning_x > 1 || c.binning_y > 1 ||
      c.roi.x_offset || c.roi.y_offset) return NAN;
  if (c.d.empty() || std::all_of(c.d.begin(), c.d.end(), [](double d){return d == 0;})) {
    return std::hypot(1., (u-c.k[2])/c.k[0], (v-c.k[5])/c.k[4]);
  }
  const cv::Matx33d K(c.k.data());
  std::vector<cv::Point2d> pixel{cv::Point2d(u, v)}, ray;
  try {
    if (c.distortion_model == "plumb_bob" || c.distortion_model == "rational_polynomial")
      cv::undistortPoints(pixel, ray, K, c.d);
    else if (c.distortion_model == "equidistant" && c.d.size() == 4)
      cv::fisheye::undistortPoints(pixel, ray, K, c.d);
    else return NAN;
  } catch (const cv::Exception &) { return NAN; }
  if (ray.empty()) return NAN;
  return std::hypot(1., ray[0].x, ray[0].y);
}

class Canvas final : public QWidget {
public:
  explicit Canvas(QWidget * parent) : QWidget(parent) {
    setMinimumSize(210, 155);
    setCursor(Qt::CrossCursor);
    for (int i=0; i<256; ++i) {
      // Near: warm. Far: blue. Invalid pixels are drawn separately.
      palette_[i] = QColor::fromHsv(215*i/255, 185, 240).rgb();
    }
  }
  QLabel * readout = nullptr;
  QPushButton * resume = nullptr;
  bool frozen = false;
  Info::ConstSharedPtr info;
  QString warning;

  void clearPick() {
    frozen = false;
    pick_ = QPoint(-1,-1);
    resume->setEnabled(false);
    readout->setText("左键点选并定格，右键恢复实时画面");
    update();
  }

  void showFrame(Image::ConstSharedPtr m) {
    if (frozen) return;
    const bool mm = m->encoding == "16UC1" || m->encoding == "mono16";
    const auto w = m->width, h = m->height;
    if (!mm && m->encoding != "32FC1") {
      warning = "不支持的编码 " + QString::fromStdString(m->encoding);
      return;
    }
    if (!w || !h || w>8192 || h>8192 || m->step < w*(mm ? 2u : 4u) ||
        m->data.size() < size_t(h)*m->step) {
      warning = "深度帧尺寸异常";
      return;
    }
    if (image_.size() != QSize(int(w),int(h))) {
      image_ = QImage(int(w),int(h),QImage::Format_RGB32);
      depth_.resize(size_t(w)*h);
    }
    if (image_.isNull()) { warning = "图像内存不足"; return; }
    const uint16_t one = 1;
    const bool swap = bool(m->is_bigendian) != (*reinterpret_cast<const uint8_t*>(&one) == 0);
    for (unsigned y=0; y<h; ++y) {
      const uint8_t * src = m->data.data() + size_t(y)*m->step;
      auto * dst = reinterpret_cast<QRgb *>(image_.scanLine(int(y)));
      for (unsigned x=0; x<w; ++x) {
        float z;
        if (mm) {
          uint16_t n;
          std::memcpy(&n, src + 2*x, 2);
          if (swap) n = uint16_t((n>>8)|(n<<8));
          z = n*0.001f;
        } else {
          std::memcpy(&z, src + 4*x, 4);
          if (swap) {
            auto * b = reinterpret_cast<uint8_t*>(&z);
            std::reverse(b,b+4);
          }
        }
        depth_[size_t(y)*w+x] = z;
        dst[x] = (std::isfinite(z) && z>0) ?
          palette_[int(std::clamp((z-0.4f)/4.6f,0.f,1.f)*255)] : qRgb(17,22,30);
      }
    }
    frame_ = m->header.frame_id;
    warning.clear();
    age.start();
    repaint();
  }
  QElapsedTimer age;

protected:
  QRect area() const {
    const QSize s = image_.size().scaled(size(),Qt::KeepAspectRatio);
    return QRect((width()-s.width())/2,(height()-s.height())/2,s.width(),s.height());
  }
  void paintEvent(QPaintEvent *) override {
    QPainter p(this);
    p.fillRect(rect(),QColor("#10151d"));
    if (image_.isNull()) {
      p.setPen(Qt::white);
      p.drawText(rect(),Qt::AlignCenter,"等待深度图…");
      return;
    }
    const QRect a = area();
    p.drawImage(a,image_);
    if (pick_.x()<0) return;
    const QPointF center(a.x()+(pick_.x()+0.5)*a.width()/image_.width(),
                         a.y()+(pick_.y()+0.5)*a.height()/image_.height());
    p.setRenderHint(QPainter::Antialiasing);
    for (int i=0;i<2;++i) {
      p.setPen(QPen(i ? Qt::white : Qt::black,i ? 1.6 : 4.0));
      p.drawEllipse(center,7.,7.);
      p.drawPoint(center);
    }
  }
  void mousePressEvent(QMouseEvent * e) override {
    if (e->button() == Qt::RightButton) {clearPick();return;}
    if (image_.isNull() || e->button()!=Qt::LeftButton) return;
    const QRect a = area();
    if (!a.contains(e->pos()) || a.isEmpty()) return;
    const int u = std::min(image_.width()-1,int((e->x()-a.x()+0.5)*image_.width()/a.width()));
    const int v = std::min(image_.height()-1,int((e->y()-a.y()+0.5)*image_.height()/a.height()));
    if (!frozen) saved_info_ = info;
    frozen = true;
    resume->setEnabled(true);
    pick_ = QPoint(u,v);
    const double z = depth_[size_t(v)*image_.width()+u];
    const QString pos = QString("像素 (%1, %2)").arg(u).arg(v);
    if (!(z>0 && std::isfinite(z))) {
      readout->setText(pos+"   无有效深度，请点其他位置");
    } else {
      double factor = NAN;
      if (saved_info_ && int(saved_info_->width)==image_.width() &&
          int(saved_info_->height)==image_.height() &&
          saved_info_->header.frame_id == frame_)
        factor = rayLength(*saved_info_,u,v);
      const QString range = std::isfinite(factor) ?
        QString("直线距离  %1 m").arg(z*factor,0,'f',3) : "直线距离不可用，检查深度内参";
      readout->setText(range+"\n"+pos+QString("   深度 Z  %1 m").arg(z,0,'f',3));
    }
    update();
  }
private:
  Info::ConstSharedPtr saved_info_;
  QImage image_;
  QRgb palette_[256];
  std::string frame_;
  std::vector<float> depth_;
  QPoint pick_{-1,-1};
};

// The executor runs on the Qt timer. No background callback accesses QWidget.
class DepthPicker final : public rviz_common::Panel {
public:
  explicit DepthPicker(QWidget * parent = nullptr) : rviz_common::Panel(parent) {
    auto * layout = new QVBoxLayout(this);
    auto * status = new QLabel("等待 /camera/depth/image_raw",this);
    status->setWordWrap(true);
    status->setTextFormat(Qt::PlainText);
    canvas_ = new Canvas(this);
    canvas_->readout = new QLabel(this);
    canvas_->readout->setWordWrap(true);
    canvas_->readout->setMinimumHeight(54);
    canvas_->readout->setStyleSheet("font-size: 14px; font-weight: bold;");
    canvas_->resume = new QPushButton("恢复实时画面",this);
    auto * legend = new QLabel("近 0.4 m   →   远 5 m     /     黑色无效",this);
    legend->setWordWrap(true);
    legend->setStyleSheet("background: qlineargradient(x1:0,y1:0,x2:1,y2:0,stop:0 #fead93,stop:0.5 #aff1b4,stop:1 #87b7ff); color:#112436; padding:4px;");
    layout->addWidget(status);
    layout->addWidget(canvas_,1);
    layout->addWidget(legend);
    layout->addWidget(canvas_->readout);
    layout->addWidget(canvas_->resume);
    canvas_->clearPick();
    connect(canvas_->resume,&QPushButton::clicked,this,[this](){canvas_->clearPick();});

    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    node_ = std::make_shared<rclcpp::Node>(
      "astra_depth_picker_"+std::to_string(reinterpret_cast<std::uintptr_t>(this)),options);
    auto qos = rclcpp::SensorDataQoS();
    qos.keep_last(1);
    calibration_ = node_->create_subscription<Info>("/camera/depth/camera_info",qos,
      [this](Info::ConstSharedPtr c){canvas_->info=c;});
    images_ = node_->create_subscription<Image>("/camera/depth/image_raw",qos,
      [this](Image::ConstSharedPtr m){latest_=m;});
    executor_.add_node(node_);
    auto * timer = new QTimer(this);
    connect(timer,&QTimer::timeout,this,[this,status](){
      if (!rclcpp::ok()) return;
      executor_.spin_some(std::chrono::milliseconds(8));
      if (latest_ && !canvas_->frozen) {
        canvas_->showFrame(latest_);
        latest_.reset();
      }
      QString msg;
      if (canvas_->frozen) msg = "已定格 · 可继续点选";
      else if (!canvas_->warning.isEmpty()) msg = canvas_->warning;
      else if (!canvas_->age.isValid()) msg = "等待 /camera/depth/image_raw";
      else if (canvas_->age.elapsed()>1500) msg = "数据中断 · 显示最后一帧";
      else msg = canvas_->info ? "实时深度图 · 单位为米" : "实时深度图 · 等待相机内参";
      if (msg!=status->text()) status->setText(msg);
    });
    timer->start(66);
  }
private:
  Canvas * canvas_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<Image>::SharedPtr images_;
  rclcpp::Subscription<Info>::SharedPtr calibration_;
  Image::ConstSharedPtr latest_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};
}  // namespace astra_depth_picker

PLUGINLIB_EXPORT_CLASS(astra_depth_picker::DepthPicker, rviz_common::Panel)
END_SRC_PICKER_CPP

  echo "插件源码已就绪 $pkg"
)
```

**下一步**　回到第 2.5 节执行 `colcon build --packages-select astra_depth_picker` 所在的整段命令。编译成功后按第 4.1 节重启 RViz，从顶部 Panels 添加面板。
