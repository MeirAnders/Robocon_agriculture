# 从重启 C1 雷达到标定 ASTRA Pro RGB 内参

Ubuntu 22.04 · ROS 2 Humble · VMware · 所有命令在 Ubuntu 的 Bash 终端运行

**上次进度**　地图已经发布并在 RViz 显示。独立 RGB 驱动已出图，联测收到四路消息，100 次扫描里有 37 次配对成功。RGB 的 K、R、P 全为零，深度相机有独立内参。第 1–6 步整理自这轮操作，重复命令已合并。第 7–10 步是标定、保存、重载、复查流程，尚未收到标定完成结果。

| 终端 | 运行内容 | 何时关闭 |
|---|---|---|
| A | C1 + RF2O + SLAM Toolbox | 看地图和联测期间保持运行 |
| B | 深度与点云 | 联测期间保持运行 |
| C | usb_cam 独立 RGB | 采集标定图时保持运行，第 9 步重启 |
| D | RViz | 可按需关闭 |
| E | 检查、bench.py、标定 | 一次运行一组，长命令结束后复用 |

### 从哪一步开始

| 当前情况 | 执行顺序 |
|---|---|
| 首次从头启动 | 依次执行第 1–10 步 |
| 已有 RGB 画面，准备标定 | 从第 6 步开始，保持终端 C 运行至第 9 步 |
| 已保存内参，日常重启 | 1 → 2 → 3.1–3.3 → 9 → 4 → 5。跳过 3.4，避免两个 RGB 驱动占用同一设备 |

**标定文件**统一保存到 `~/Desktop/camera_info/astra_pro_rgb_640x480.yaml`。每次按一个代码块复制，保持标有“终端 A、B、C”的驱动进程运行。

如果 Ubuntu 桌面还没有 [C1_FieldKit](C1_FieldKit.zip) 或 [C1_ASTRA_Lab](C1_ASTRA_Lab.zip)，先把缺少的压缩包放到 Ubuntu 桌面，再执行下面的命令。已有目录会跳过。

```bash
cd ~/Desktop && for kit in C1_FieldKit C1_ASTRA_Lab; do
  if [ ! -e "$kit" ]; then
    python3 -m zipfile -e "$kit.zip" .
  fi
done
ls -l ~/Desktop/C1_FieldKit/{c1_lab.launch.py,lab_mapper.yaml} ~/Desktop/C1_ASTRA_Lab/bench.py
```

## 1　终端 A｜一键重启雷达建图

如有旧建图进程，在旧终端按 Ctrl+C，等待退出。若有尚未保存的地图，先用附录的保存命令。下面这一条已经包含 C1 驱动、静态 TF、RF2O 和 SLAM Toolbox。台架把 base_link 与 laser 原点重合，装车要改用实测外参。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/LIDAR_ws/install/setup.bash
cd ~/Desktop/C1_FieldKit && ros2 launch ./c1_lab.launch.py \
  mode:=mapping \
  port:=/dev/ttyUSB0 \
  mapper:="$PWD/lab_mapper.yaml"
```

`$PWD` 保持原样，进入目录后会自动展开。雷达端口按实物修改。出现 `Waiting for laser_scans` 时先等 10–15 秒。如果持续打印 `Laser odom` 和 `Robot-base odom`，保持运行，另开终端检查地图。

## 2　终端 E｜确认地图有数据

```bash
source /opt/ros/humble/setup.bash
ros2 node list
ros2 topic list
ros2 topic info /map
timeout 10s ros2 topic echo /map --once --field info --qos-durability transient_local
```

上次结果为 `nav_msgs/msg/OccupancyGrid`、1 个发布者、分辨率 0.05 m、66 × 47 个栅格。尺寸会随建图变化。若没有地图，检查附录 A。

## 3　终端 D、B、C｜打开 RViz，分别启动深度与 RGB

### 3.1　终端 D 打开 RViz

```bash
source /opt/ros/humble/setup.bash
rviz2
```

Global Options → Fixed Frame 选 `map`。Add → Map 选 `/map`，Durability Policy 选 Transient Local。Add → LaserScan 选 `/scan`，Reliability Policy 选 Best Effort。Add → TF 用于检查坐标树。后面相机启动后再添加两项 Image。

### 3.2　终端 E 检查 USB，首次缺包时安装

```bash
lsusb | grep -i 2bc5
ls -l /dev/ttyUSB* /dev/video* 2>/dev/null
```

历史记录中 `2bc5:0403` 为深度设备，`2bc5:0501` 为 Astra Pro HD Camera。需要时到 VMware → 虚拟机 → 可移动设备检查 USB 连接。下面的安装只需在缺包时执行。

```bash
sudo apt update
sudo apt install -y ros-humble-usb-cam v4l-utils
```

```bash
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext
```

确认彩色设备支持 640 × 480。若实际设备不是 /dev/video0，在 3.4 和 9 两处使用相同的正确路径。只有元数据的视频节点不能用于采集。

### 3.3　终端 B 启动 ASTRA 深度和点云

之前用 Astra 自带彩色话题时没有收到彩色帧。若它还在运行，只在旧相机终端按 Ctrl+C，避免占用设备。当前方案让 ASTRA 负责深度，颜色交给 usb_cam。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
ros2 launch astra_camera astra.launch.xml \
  enable_depth:=true \
  enable_color:=false \
  enable_ir:=false \
  enable_point_cloud:=true
```

### 3.4　终端 C 首次启动独立 RGB

已经有标定文件时直接用第 9 步替代本段。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
ros2 run usb_cam usb_cam_node_exe --ros-args \
  -p video_device:=/dev/video0 \
  -p image_width:=640 \
  -p image_height:=480 \
  -p framerate:=30.0 \
  -r __ns:=/rgb
```

## 4　终端 E｜确认话题、频率和图像

```bash
source /opt/ros/humble/setup.bash
ros2 topic list -t | grep -E 'scan|rgb|color|depth|points|map|tf'
ros2 topic info /rgb/image_raw -v
ros2 topic info /rgb/camera_info -v
timeout 8s ros2 topic echo /rgb/image_raw --once --field encoding --qos-reliability best_effort
timeout 8s ros2 topic echo /camera/depth/image_raw --once --field encoding --qos-reliability best_effort
```

```bash
for t in /scan /rgb/image_raw /camera/depth/image_raw /camera/depth/points; do
  echo "===== $t ====="
  timeout -s INT 8s ros2 topic hz "$t"
done
```

回到 RViz，用 Add → Image 两次，分别选 `/rgb/image_raw` 与 `/camera/depth/image_raw`。深度图打开 Normalize Range。点云可加 PointCloud2 → `/camera/depth/points`。未标定相机到雷达的 TF 时，可单独用点云的 header.frame_id 作 Fixed Frame 查看，切回 map 才看地图。

## 5　终端 E｜联测雷达、RGB、深度和 RGB 内参

```bash
source /opt/ros/humble/setup.bash
cd ~/Desktop/C1_ASTRA_Lab && python3 bench.py \
  --scan /scan \
  --color /rgb/image_raw \
  --depth /camera/depth/image_raw \
  --info /rgb/camera_info \
  --frames 100
```

上次 `scan=100, info=243, color=128, depth=208`，其中 `paired=37, missing_image=22, out_of_sync=41`。四路有数据，时间配对仍需排查。不要省略 --color 和 --info，否则脚本会回到 /camera/color 下的默认话题。

## 6　终端 E｜读取内参，查找历史标定文件

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /rgb/camera_info --once --qos-reliability best_effort
ros2 topic echo /camera/depth/camera_info --once --qos-reliability best_effort
ls -lah ~/.ros/camera_info/
find ~/Desktop/orbb_ws -iname "*.yaml"
mkdir -p ~/Desktop/camera_info
ls -lah ~/Desktop/camera_info/
```

`~/.ros/camera_info/` 是上次查找的旧默认位置，目录不存在可跳过。之后统一保存到 `~/Desktop/camera_info/`。深度相机 fx、fy 约为 580.141，不能复制到 RGB。RGB 内参仍为零时继续第 7 步。

## 7　终端 E｜启动 RGB 单目标定

首次缺依赖时执行。安装完成后，最后一条命令应显示标定工具的安装目录。

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y ros-humble-camera-calibration ros-humble-cv-bridge python3-yaml
ros2 pkg prefix camera_calibration
```

使用 [A4 棋盘格](../output/pdf/ASTRA_RGB_A4_9x6_20mm.pdf)。A4 横向，100% 实际尺寸，不缩放。10 × 7 个方格，9 × 6 个内角点，单格 20 mm。实测棋盘整体应为 200 × 140 mm。保持原来的 RGB 设备、分辨率和镜头设置。若 /tmp 有旧标定包，先备份。

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/Desktop/camera_info
if [ -f /tmp/calibrationdata.tar.gz ]; then
  cp -n /tmp/calibrationdata.tar.gz "$HOME/Desktop/camera_info/previous_$(date +%Y%m%d_%H%M%S).tar.gz"
fi
ros2 run camera_calibration cameracalibrator \
  --size 9x6 \
  --square 0.020 \
  --camera_name astra_pro_rgb \
  --no-service-check \
  --ros-args -r image:=/rgb/image_raw
```

选 pinhole，固定相机，每次让整板入镜并停稳约 1 秒。根据进度条调整棋盘姿态。

| 进度条 | 操作 |
|---|---|
| X、Y | 将棋盘从中央移动到左右、上下和画面四角 |
| Size | 改变棋盘到相机的距离，保持角点清晰 |
| Skew | 让棋盘向左、右、上、下倾斜，分别采集不同角度 |

点击 **CALIBRATE**，计算结束后点 **SAVE**，确认终端提示写入 `/tmp/calibrationdata.tar.gz`。此流程不用 COMMIT。

## 8　终端 E｜把本次标定结果保存到 Ubuntu 桌面

先退出标定窗口或另开终端，确认时间是刚刚保存的，且包含 ost.yaml。

```bash
ls -lh --full-time /tmp/calibrationdata.tar.gz
tar -tzf /tmp/calibrationdata.tar.gz | grep 'ost.yaml'
```

以下代码先检查相机名、分辨率及焦距，再备份旧文件并保存，避免提取失败时覆盖原文件。

```bash
python3 - <<'PY'
import datetime, math, pathlib, shutil, tarfile, yaml
archive = pathlib.Path('/tmp/calibrationdata.tar.gz')
with tarfile.open(archive, 'r:gz') as f:
    raw = f.extractfile('ost.yaml').read()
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

```bash
cat ~/Desktop/camera_info/astra_pro_rgb_640x480.yaml
```

## 9　终端 C｜停止旧 RGB 驱动并加载新内参

只在运行 usb_cam 的终端 C 按 Ctrl+C，其他终端保留。以后启动 RGB 直接使用这一段。若原来还有特殊的像素格式参数，也要保留。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
CAL="$HOME/Desktop/camera_info/astra_pro_rgb_640x480.yaml"
test -s "$CAL" && ros2 run usb_cam usb_cam_node_exe --ros-args \
  -p video_device:=/dev/video0 \
  -p image_width:=640 \
  -p image_height:=480 \
  -p framerate:=30.0 \
  -p camera_name:=astra_pro_rgb \
  -p camera_info_url:="file://$CAL" \
  -r __ns:=/rgb
```

## 10　终端 E｜验证是否成功加载

```bash
source /opt/ros/humble/setup.bash
ros2 topic info /rgb/camera_info
timeout 8s ros2 topic echo /rgb/camera_info --once --qos-reliability best_effort
```

确认分辨率为 640 × 480，发布者数量为 1，`k[0]`、`k[4]`、`p[0]`、`p[5]` 为正且与保存的文件一致。若仍为零，查看终端 C 的 YAML 路径和相机名是否与文件一致。

如果雷达和深度相机也在运行，用相同话题复测并保存 CSV。内参加载成功后，仍需独立验证时间同步、RGB 与深度配准以及雷达外参。

```bash
source /opt/ros/humble/setup.bash
cd ~/Desktop/C1_ASTRA_Lab && python3 bench.py \
  --scan /scan --color /rgb/image_raw \
  --depth /camera/depth/image_raw --info /rgb/camera_info \
  --frames 100 --csv "sync_after_calibration_$(date +%Y%m%d_%H%M%S).csv"
```

---

## 附录 A　地图或 TF 异常时

```bash
source /opt/ros/humble/setup.bash
ros2 topic info /scan
ros2 topic info /odom_rf2o
ros2 topic info /map
timeout -s INT 5s ros2 run tf2_ros tf2_echo base_link laser
timeout -s INT 5s ros2 run tf2_ros tf2_echo odom base_link
timeout -s INT 5s ros2 run tf2_ros tf2_echo map odom
timeout -s INT 5s ros2 run tf2_ros tf2_echo map base_link
timeout -s INT 5s ros2 run tf2_ros tf2_echo base_link camera_link
timeout -s INT 5s ros2 run tf2_ros tf2_echo laser camera_depth_optical_frame
```

```bash
source /opt/ros/humble/setup.bash
cd ~
ros2 run tf2_tools view_frames
ls -lt ~/frames*.pdf
xdg-open "$(ls -t ~/frames*.pdf | head -n 1)"
```

保存地图，仅在 /map 仍有数据时执行。

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/Desktop/LIDAR_ws/maps
ros2 run nav2_map_server map_saver_cli -f "$HOME/Desktop/LIDAR_ws/maps/map_$(date +%Y%m%d_%H%M%S)"
```

## 附录 B　先前的 RGB 排错与旧命令

这些只用于复盘和排错，正常流程跳过。使用 usb_cam 后，旧的 /camera/color 话题可能没有数据。上次直接运行 `python3 bench.py --frames 100` 时得到 missing_image 100 次，切换到第 5 步的 /rgb 参数后四路均有数据。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
lsusb
lsusb -t
ls -l /dev/video* 2>/dev/null
v4l2-ctl --list-devices
for dev in /dev/video*; do
  [ -c "$dev" ] || continue
  v4l2-ctl -d "$dev" --list-formats-ext
done
pgrep -af 'astra_camera_node|ros2 launch astra_camera|usb_cam_node_exe'
fuser -v /dev/video* 2>/dev/null
ros2 launch astra_camera astra.launch.xml --show-args
ros2 param list | grep -E 'color|depth|uvc|ir'
ros2 topic info /camera/color/image_raw -v
ros2 topic info /camera/color/camera_info -v
timeout 8s ros2 topic echo /camera/color/image_raw --once --field header --qos-reliability best_effort
timeout 8s ros2 topic echo /camera/color/camera_info --once --qos-reliability best_effort
timeout -s INT 8s ros2 topic hz /camera/color/image_raw
```

此前尝试过的单驱动彩色方案如下。仅用于复现旧问题，先关闭现有两个相机驱动。标定流程用 3.3 和 3.4。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
export LD_LIBRARY_PATH="$HOME/Desktop/libuvc-installed/lib:${LD_LIBRARY_PATH:-}"
ros2 launch astra_camera astra.launch.xml \
  enable_color:=true enable_depth:=true enable_ir:=false \
  enable_point_cloud:=true enable_colored_point_cloud:=false depth_registration:=false
```

## 附录 C　可选时间配对对照试验

先把 [astra_sync_check.py](astra_sync_check.py) 复制到 Ubuntu 桌面。仅在雷达、深度与独立 RGB 都运行时执行。使用相同一批消息对比立即配对和多等 100 ms 的结果。

```bash
source /opt/ros/humble/setup.bash
cd ~/Desktop && python3 astra_sync_check.py --frames 200
```
