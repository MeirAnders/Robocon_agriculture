# C1 雷达与 ASTRA 相机命令速查表

适用 Ubuntu 22.04、ROS 2 Humble、Bash。按当前机器路径编写。每个长时间运行的节点独占一个终端，按 Ctrl+C 结束该终端的程序。命令按用途选择，不要整页一起执行。

| 想做什么 | 运行顺序 |
|---|---|
| 恢复上一次缺失的 RGB | 保留已工作的雷达 → 2A → 3 → 5 |
| 从关机状态开始联测 | 0 → 1A → 2A → 3 → 5 |
| 看彩色、深度、点云 | 2B → 4 |
| 单独测距、测 5 mm 细杆 | 1A 或 2A → 6 |
| 手持建图、保存与重定位 | 8 或 9，两种方法选一种 |
| 保存原始数据 | 1A + 2A → 10 |

## 0　检查 USB、工作空间和 ROS 环境

```bash
source /opt/ros/humble/setup.bash
echo "ROS_DISTRO=$ROS_DISTRO ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
lsusb
ls -l /dev/serial/by-id/ /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
id -nG
ls -l ~/Desktop/{LIDAR_ws,orbb_ws}/install/setup.bash
ros2 node list
ros2 topic list -t
```

虚拟机中确认雷达和相机都连接给 Ubuntu。若有多个串口，可拔插雷达对比列表。若串口属于 dialout 且用户缺权限才运行下一段，随后注销并重新登录 Ubuntu。

```bash
sudo usermod -aG dialout "$USER"
```

## 1　终端 A，C1 雷达，二选一

### 1A　仅雷达驱动

端口示例为 /dev/ttyUSB0，实际是 ttyUSB1 就改 PORT 那一行。已有 /scan 且持续收到数据时跳过启动。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/LIDAR_ws/install/setup.bash
PORT=/dev/ttyUSB0
ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:="$PORT" serial_baudrate:=460800 frame_id:=laser
```

### 1B　雷达驱动和自带 RViz 一起启动

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/LIDAR_ws/install/setup.bash
ros2 launch sllidar_ros2 view_sllidar_c1_launch.py serial_port:=/dev/ttyUSB0 serial_baudrate:=460800 frame_id:=laser
```

只需要看已有数据时运行第 4 节的 rviz2。检查本地驱动和参数可另开终端执行下列命令。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/LIDAR_ws/install/setup.bash
ros2 pkg prefix sllidar_ros2
ros2 launch sllidar_ros2 sllidar_c1_launch.py --show-args
ros2 topic info /scan -v
timeout 6s ros2 topic echo /scan --once --field header --qos-reliability best_effort
timeout -s INT 10s ros2 topic hz /scan
```

## 2　终端 B，ASTRA 相机，选择一种模式

每次切换模式先在旧相机终端按 Ctrl+C，等进程退出。相机内参通常由驱动随相应图像流发布，没有单独的 RGB 内参启动命令。打开 RViz 显示与驱动启动是两件事。

### 2A　RGB + 深度，联测优先使用

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
export LD_LIBRARY_PATH="$HOME/Desktop/libuvc-installed/lib:${LD_LIBRARY_PATH:-}"
ros2 launch astra_camera astra.launch.xml \
  enable_color:=true enable_depth:=true enable_ir:=false \
  enable_point_cloud:=false enable_colored_point_cloud:=false \
  color_width:=640 color_height:=480 color_fps:=30 \
  depth_width:=640 depth_height:=480 depth_fps:=30
```

### 2B　RGB + 深度 + 普通三维点云

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
export LD_LIBRARY_PATH="$HOME/Desktop/libuvc-installed/lib:${LD_LIBRARY_PATH:-}"
ros2 launch astra_camera astra.launch.xml enable_color:=true enable_depth:=true enable_ir:=false enable_point_cloud:=true
```

### 2C　其他模式与参数检查

以下命令在已加载相机环境的终端内选择执行。先检查本地驱动实际支持的参数。设备是否支持单流、硬件配准与彩色点云取决于子型号和驱动。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
export LD_LIBRARY_PATH="$HOME/Desktop/libuvc-installed/lib:${LD_LIBRARY_PATH:-}"
ros2 pkg prefix astra_camera
ros2 launch astra_camera astra.launch.xml --show-args
```

默认启动

```bash
ros2 launch astra_camera astra.launch.xml
```

仅 RGB 排查

```bash
ros2 launch astra_camera astra.launch.xml enable_color:=true enable_depth:=false enable_ir:=false enable_point_cloud:=false enable_colored_point_cloud:=false
```

仅深度排查

```bash
ros2 launch astra_camera astra.launch.xml enable_color:=false enable_depth:=true enable_ir:=false enable_point_cloud:=false
```

红外测试，关闭 RGB

```bash
ros2 launch astra_camera astra.launch.xml enable_color:=false enable_depth:=false enable_ir:=true enable_point_cloud:=false
```

硬件配准和彩色点云试验。先确认设备支持，不与软件配准叠加。用前后两块板验证边缘能否对应。

```bash
ros2 launch astra_camera astra.launch.xml enable_color:=true enable_depth:=true enable_ir:=false depth_registration:=true enable_colored_point_cloud:=true
```

仅在相机驱动已完全停止、提示共享内存残留或异常退出后无法重启时执行，之后重新选择 2A 或 2B。

```bash
ros2 run astra_camera cleanup_shm_node
```

## 3　终端 C，检查发布者、实际消息、频率和内参

优先用这一段诊断 missing_image。每个话题最多等待 6 秒。使用 header 避免把整幅图像输出到终端。

```bash
source /opt/ros/humble/setup.bash
ros2 topic list -t | grep -E 'scan|camera|rgb|depth|color|points|tf|odom|map'
for t in /scan /camera/color/image_raw /camera/color/camera_info /camera/depth/image_raw /camera/depth/camera_info; do
  echo "===== $t ====="
  ros2 topic info "$t"
  timeout 6s ros2 topic echo "$t" --once --field header --qos-reliability best_effort || echo "未收到消息或命令失败，检查上方输出"
done
```

正常时每个话题应有一个预期发布者且能读到 header。若仅彩色与彩色内参无消息，检查下面的发布者和节点，尝试 2C 的仅 RGB 模式，再核对虚拟机 USB 连接。若使用其他命名空间，以实际话题替换。上次测试只收到 scan 与 depth，无法据此确定具体故障。

```bash
source /opt/ros/humble/setup.bash
ros2 node list
ros2 topic info /camera/color/image_raw -v
ros2 topic info /camera/color/camera_info -v
ros2 param list | grep -E 'camera|color|depth|ir'
lsusb -t
ls -l /dev/video* 2>/dev/null
```

依次测频。2A 关闭点云时没有点云输出是预期现象。单独持续测频可用 `ros2 topic hz /scan` 等，Ctrl+C 退出。

```bash
source /opt/ros/humble/setup.bash
for t in /scan /camera/color/image_raw /camera/depth/image_raw /camera/color/camera_info /camera/depth/camera_info /camera/depth/points; do
  echo "===== $t ====="
  timeout -s INT 8s ros2 topic hz "$t"
done
```

查看图像编码、完整相机内参与点云帧名。内参 K 的第 1、5 项应为正数。点云仅在相应模式下检查。

```bash
source /opt/ros/humble/setup.bash
for stream in color depth; do
  timeout 8s ros2 topic echo "/camera/$stream/image_raw" --once --field encoding --qos-reliability best_effort
  timeout 8s ros2 topic echo "/camera/$stream/camera_info" --once --qos-reliability best_effort
done
ros2 topic list -t | grep PointCloud2
timeout 8s ros2 topic echo /camera/depth/points --once --field header --qos-reliability best_effort
```

## 4　图像和 RViz

两个窗口分别运行一次以下命令，分别选 /camera/color/image_raw 和 /camera/depth/image_raw。可在下拉框切换。

```bash
source /opt/ros/humble/setup.bash
ros2 run rqt_image_view rqt_image_view
```

```bash
source /opt/ros/humble/setup.bash
rviz2
```

| 想看什么 | RViz 操作 |
|---|---|
| 雷达 | Global Options → Fixed Frame = laser，Add → LaserScan → Topic = /scan，Reliability = Best Effort |
| RGB、深度 | Add → Image 两次，分别选择上面的两个图像话题。深度图勾选 Normalize Range |
| 点云 | 用 2B，Fixed Frame 先选点云 header.frame_id，Add → PointCloud2 → /camera/depth/points，Reliability = Best Effort，Views → Orbit |
| 地图 | 建图或定位已启动后 Fixed Frame = map，Add → Map → /map，Add → TF |
| 一起看 | 传感器到 base_link 的实测 TF 连通后，Fixed Frame 选 base_link。要选 map 还需要 map 到 base_link 连通 |

## 5　雷达 + RGB + 深度时间配对

按你当前已运行过的路径。脚本无需 colcon build，无需点云、TF 或 SLAM。保持 1A 或 1B 与 2A 或 2B 运行。

```bash
source /opt/ros/humble/setup.bash
cd ~/Desktop/C1_ASTRA_Fusion && python3 bench.py --frames 100 --timeout 35 --csv "sync_$(date +%Y%m%d_%H%M%S).csv"
```

若话题名不同，调整下面四项为实际值。

```bash
source /opt/ros/humble/setup.bash
cd ~/Desktop/C1_ASTRA_Fusion && python3 bench.py \
  --scan /scan --color /camera/color/image_raw \
  --depth /camera/depth/image_raw --info /camera/color/camera_info \
  --frames 100 --timeout 35
```

- `received` 中需要有 scan、color、depth、info 四项。`missing_image` 表示缺少可配对的彩色或深度图。`missing_camera_info` 表示未收到彩色内参。
- `out_of_sync` 表示时间差超过脚本测试门限。`paired` 只说明通过时间检查，不代表已完成空间标定。
- 真正的主茎三维试验还需要外参和校正配准。详见同目录 BENCH.md 第 3、4 节。

## 6　单独测距与细杆对照

需要新版 C1_ASTRA_Lab.zip 中的 measure.py。旧版 Desktop/C1_ASTRA_Fusion 若没有此脚本，先把新版 zip 放进 Ubuntu 主目录再解压。

```bash
cd ~
if [ ! -e "$HOME/C1_ASTRA_Lab" ]; then python3 -m zipfile -e C1_ASTRA_Lab.zip .; fi
source /opt/ros/humble/setup.bash
cd ~/C1_ASTRA_Lab && python3 -B -m unittest -v
```

用宽纸板正对设备，分别从激光中心或深度相机参考面量 0.80 m。两次可以移动板，每组采集时保持不动。按实际值改 --ref，单位米。

```bash
source /opt/ros/humble/setup.bash
cd ~/C1_ASTRA_Lab && python3 measure.py laser --ref 0.80 --frames 100 --csv "laser_$(date +%s).csv"
```

```bash
source /opt/ros/humble/setup.bash
cd ~/C1_ASTRA_Lab && python3 measure.py depth --ref 0.80 --frames 100 --csv "depth_$(date +%s).csv"
```

细杆放在深度图中央，示例背景 1.10 m，目标 0.80 m。先无杆，再插入 5 mm 直杆。比较有杆与空场回波，不把回波当作自动识别。

```bash
source /opt/ros/humble/setup.bash
cd ~/C1_ASTRA_Lab && python3 measure.py rod --ref 0.80 --csv "empty_$(date +%s).csv"
```

```bash
source /opt/ros/humble/setup.bash
cd ~/C1_ASTRA_Lab && python3 measure.py rod --ref 0.80 --csv "rod_$(date +%s).csv"
```

## 7　TF 坐标树与坐标变换

```bash
source /opt/ros/humble/setup.bash
TFDIR=$(mktemp -d "$HOME/tf_check_XXXXXX")
cd "$TFDIR" && ros2 run tf2_tools view_frames
ls -lh "$TFDIR"
for f in "$TFDIR"/*.pdf; do [ -f "$f" ] && xdg-open "$f"; done
```

以下检查按需执行，帧名以实际 header 为准。没有启动里程计或地图时，对应变换缺失是预期现象。仅做图像时间配对时无需补 TF。

```bash
source /opt/ros/humble/setup.bash
timeout -s INT 5s ros2 run tf2_ros tf2_echo base_link laser
timeout -s INT 5s ros2 run tf2_ros tf2_echo base_link camera_depth_optical_frame
timeout -s INT 5s ros2 run tf2_ros tf2_echo camera_color_optical_frame camera_depth_optical_frame
timeout -s INT 5s ros2 run tf2_ros tf2_echo odom base_link
timeout -s INT 5s ros2 run tf2_ros tf2_echo map odom
timeout -s INT 5s ros2 run tf2_ros tf2_echo map base_link
```

## 8　手动运行 RF2O 与 SLAM Toolbox

仅建图时需要。先启动 1A 或 1B。下列三段分别开终端。如果已经有 URDF 或节点发布 base_link → laser，跳过第一段。**零外参只适用于手持实验中人为将 base_link 与激光原点重合的情况。装车、相机融合必须用实测外参。**

```bash
source /opt/ros/humble/setup.bash
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 \
  --frame-id base_link --child-frame-id laser
```

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/LIDAR_ws/install/setup.bash
ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py
```

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/LIDAR_ws/install/setup.bash
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:="$HOME/Desktop/LIDAR_ws/mapper_handheld.yaml" use_sim_time:=false
```

确认地图并保存。保存的是 AMCL 可用的栅格图。记录输出的 YAML 路径。

```bash
source /opt/ros/humble/setup.bash
ros2 topic info /map
ros2 param get /slam_toolbox base_frame
mkdir -p ~/Desktop/LIDAR_ws/maps
MAP="$HOME/Desktop/LIDAR_ws/maps/field_$(date +%Y%m%d_%H%M%S)"
ros2 run nav2_map_server map_saver_cli -f "$MAP" && ls -lh "$MAP".*
```

## 9　已有 C1_FieldKit 的手持建图或重定位

与 1、8 的手动雷达链路互斥。默认自带雷达、手持零外参和 RF2O。切换前用 Ctrl+C 停掉旧链路，保持每种 TF 只有一个发布者。把 C1_FieldKit.zip 放到 Ubuntu 主目录后首次解压。

```bash
cd ~
if [ ! -e "$HOME/C1_FieldKit" ]; then python3 -m zipfile -e C1_FieldKit.zip .; fi
```

一键手持建图，保存命令见第 8 节末尾。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/LIDAR_ws/install/setup.bash
cd ~/C1_FieldKit && ros2 launch ./c1_lab.launch.py mode:=mapping port:=/dev/ttyUSB0
```

固定地图重定位，先停止建图。按提示粘贴已保存的地图 YAML 绝对路径，不加引号。启动后在 RViz 用 2D Pose Estimate 指定实际初始位置和朝向。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/LIDAR_ws/install/setup.bash
ls -t ~/Desktop/LIDAR_ws/maps/*.yaml
read -r -p "地图 YAML 的绝对路径 " MAP_YAML
cd ~/C1_FieldKit && ros2 launch ./c1_lab.launch.py mode:=localize port:=/dev/ttyUSB0 map:="$MAP_YAML"
```

## 10　录包、回放与停止

先检查磁盘空间。640×480 的原始图像占用较大，先录 10 秒，按实际话题名修改。点云若必须保存，可在录制列表末尾追加 /camera/depth/points。

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/sensor_bags
cd ~/sensor_bags
df -h .
BAG="trial_$(date +%Y%m%d_%H%M%S)"
timeout -s INT 10s ros2 bag record -o "$BAG" \
  /scan /camera/color/image_raw /camera/color/camera_info \
  /camera/depth/image_raw /camera/depth/camera_info /tf /tf_static
ros2 bag info "$BAG"
```

回放前先停止同话题的实物驱动和 TF 发布者，避免新旧数据混合。用 ros2 bag info 确认有实际记录，先开订阅程序，再在刚才的录包终端执行。

```bash
ros2 bag play "$BAG"
```

结束时先停录包，等待写完。随后在各终端 Ctrl+C 停止联测、建图或定位、里程计、相机与雷达。检查剩余节点。

```bash
source /opt/ros/humble/setup.bash
ros2 node list
ros2 topic list
```

## 11　缺少系统工具时按需安装

```bash
sudo apt update
sudo apt install python3-numpy ros-humble-rqt-image-view ros-humble-rviz2 \
  ros-humble-tf2-tools ros-humble-tf2-ros ros-humble-ros2bag \
  ros-humble-rosbag2-storage-default-plugins ros-humble-slam-toolbox \
  ros-humble-nav2-map-server ros-humble-nav2-amcl ros-humble-nav2-lifecycle-manager
```

本机的 sllidar_ros2、rf2o_laser_odometry、astra_camera 仍使用原有工作空间。启动参数以本机 --show-args 为准。

参考 [思岚 C1 启动文件](https://github.com/Slamtec/sllidar_ros2/blob/main/launch/sllidar_c1_launch.py) · [Orbbec ASTRA 启动文件](https://github.com/orbbec/ros2_astra_camera/blob/master/astra_camera/launch/astra.launch.xml) · [ROS 2 Humble topic echo](https://github.com/ros2/ros2cli/blob/humble/ros2topic/ros2topic/verb/echo.py)。
