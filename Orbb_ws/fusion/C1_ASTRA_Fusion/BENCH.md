# 静止台架 | 先测一根主茎

配套 [总体方案](README.md)。用于 Ubuntu 22.04 / ROS 2 Humble。工具只订阅数据，不启动驱动、不发布 TF 或速度、不控制夹爪。所有示例尺寸必须换成台架实测值。新终端先加载 ROS 环境。

## 1　离线检查

把 `C1_ASTRA_Fusion.zip` 放入 Ubuntu 主目录，解压到未使用的目录。工具依赖 Python 3 和 NumPy，在线运行另需 ROS 2 的 rclpy、sensor_msgs 和 tf2_ros。

```bash
cd ~
python3 -m zipfile -e C1_ASTRA_Fusion.zip .
cd ~/C1_ASTRA_Fusion
python3 -B -m unittest -v
python3 bench.py --help
```

测试覆盖斜围栏、异常回波、主茎几何、空洞、背景、两根候选、外参错误、图像编码和时间匹配。它们不验证硬件、ROS 通信或比赛识别率。

## 2　启动并检查数据

**终端 A，C1**　如果 `/scan` 已有驱动，跳过本段。先确认实际串口。只启驱动，避免手持实验的零外参被带上车。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/LIDAR_ws/install/setup.bash
ls -l /dev/serial/by-id/
ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:=/dev/ttyUSB0 serial_baudrate:=460800 frame_id:=laser
```

**终端 B，ASTRA**　按已有启动记录加载环境。先检查本地驱动参数。相机已有进程就不要重复启动。只有在设备已停止且需要清理共享内存时，才按已有启动记录运行 `ros2 run astra_camera cleanup_shm_node`。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
export LD_LIBRARY_PATH="$HOME/Desktop/libuvc-installed/lib:$LD_LIBRARY_PATH"
ros2 launch astra_camera astra.launch.xml --show-args
ros2 launch astra_camera astra.launch.xml
```

**终端 C，检查**　如果 topic 名称不同，修改后续命令的相应参数。

```bash
source /opt/ros/humble/setup.bash
cd ~/C1_ASTRA_Fusion
ros2 topic list -t | grep -E 'scan|camera|depth|tf'
ros2 topic info /scan -v
ros2 topic echo /scan --once --field header
ros2 topic echo /camera/color/camera_info --once
ros2 topic echo /camera/depth/camera_info --once
ros2 topic echo /camera/depth/image_raw --once --field encoding
python3 bench.py --frames 100 --csv timing_01.csv
```

检查 `received` 中 scan、color、depth、info 是否都有数据。`paired` 仅表示时间接近且收到过内参。扫描时刻按扫描中点近似，`time_increment` 缺失时按首束戳。每次扫描到达时从最近 12 帧缓存中匹配，扫描与彩色时间差上限 60 ms，彩色与深度 20 ms。P95 包括超限配对。此处不能证明曝光同步，不能用于运动补偿。换新 CSV 文件名复测，原文件不会覆盖。

## 3　校正、配准和外参

1. 检查内参 K、P 的焦距为正，固定分辨率，使用真实内参。检查相机两光学帧间 TF 有实测或可靠出厂基线。确认深度值是否遵循 16UC1 毫米或 32FC1 米，先用已知距离平板核验。
2. **二选一**。若设备能直接提供校正后的彩色图及同一投影下的对齐深度，可直接传给工具。若使用原始 RGB 与原始深度，且厂家配准已关闭，可参考下方软件路径。`depth_registration:=true` 的可用性和输出因设备而异。仅开启该参数不会自动证明输出已满足台架输入条件。
3. 从 URDF 或独立静态 TF 发布**实测**底盘到雷达、底盘到相机根帧的变换。相机内部 TF 由驱动管理。不要用手持套件的单位变换冒充车载外参。台架工具假设激光 +Z 向上，扫描面近水平，底盘正前方有一段位于地面以上扫描高度的直围栏。
4. 在 RViz 中 Fixed Frame 选 `base_link`。添加 TF、LaserScan、Image。实物向左移时，底盘 y 应增大。用阶梯板在中心和四角核对 RGB 边缘与深度跳变。对 5 px 宽主茎，建议先把工作区配准偏差 P95 控制到 1 px 内，达不到则重新标定和评估可用距离。

**软件配准示例**　使用已安装的 Humble [image_proc](https://github.com/ros-perception/image_pipeline/blob/humble/image_proc/src/rectify.cpp) 与 [depth_image_proc](https://github.com/ros-perception/image_pipeline/blob/humble/depth_image_proc/src/register.cpp)。运行前检查 `ros2 pkg executables image_proc` 和 `ros2 pkg executables depth_image_proc`。缺包可安装 `sudo apt install ros-humble-image-proc ros-humble-depth-image-proc`。以下三段各用新终端。前提是原始图和对应 CameraInfo 话题匹配，原始深度尚未配准。深度取最近邻插值，减少前景与背景混合。

```bash
source /opt/ros/humble/setup.bash
ros2 run image_proc rectify_node --ros-args -r __node:=rect_color -r image:=/camera/color/image_raw -r camera_info:=/camera/color/camera_info -r image_rect:=/fusion/color_rect
```

```bash
source /opt/ros/humble/setup.bash
ros2 run image_proc rectify_node --ros-args -r __node:=rect_depth -p interpolation:=0 -r image:=/camera/depth/image_raw -r camera_info:=/camera/depth/camera_info -r image_rect:=/fusion/depth_rect
```

```bash
source /opt/ros/humble/setup.bash
ros2 run depth_image_proc register_node --ros-args -r depth/image_rect:=/fusion/depth_rect -r depth/camera_info:=/camera/depth/camera_info -r rgb/camera_info:=/camera/color/camera_info -r depth_registered/image_rect:=/fusion/depth_aligned
```

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /fusion/depth_aligned --once --field header
ros2 topic echo /fusion/color_rect --once --field header
ros2 run tf2_ros tf2_echo base_link laser
```

最后一条持续运行，Ctrl+C 退出。将 laser 换成彩色图的 `header.frame_id` 再测一次。若没有输出，检查各节点 `ros2 node info`、话题发布与订阅的 QoS、对应图像和内参时间戳、光学帧之间 TF。`D` 全零时驱动可能已校正，也可能缺少标定，须用标定板确认。图像不能被额外缩放或裁切。工具使用最新一份固定内参。

## 4　实测围栏与主茎

**先搭一个可重复的场景**。水平放置一段高 80 mm、宽至少 0.8 m 的模拟围栏，底盘正对围栏。激光扫描高度先取 50 mm。在围栏后方放绿色竖直 5 mm 试杆，后方放有稳定深度的非绿色背景，离杆至少 100 mm。保持机器人静止，将清晰无叶的一小段主茎放到彩色图像中心。先用裸杆，之后加入叶片、空场、支柱和两根近邻作反例。

示例中 `--fence 0.40` 指 **base_link 原点到围栏前表面**的垂距。`--gap 0.20` 指从该围栏面沿法向量到**观测高度处主茎近表面**的距离。两项均独立用尺量取，切勿从当前传感器读数反填。`--tol 0.025` 是允许的间距残差 25 mm，仅用于排查几何矛盾。示例不代表赛场固定偏距。

```bash
source /opt/ros/humble/setup.bash
cd ~/C1_ASTRA_Fusion
python3 bench.py --rectified-registered --color /fusion/color_rect --depth /fusion/depth_aligned --info /camera/color/camera_info --fence 0.40 --gap 0.20 --tol 0.025 --frames 100 --csv stem_01.csv
```

需要指定搜索中心时加 `--u 320 --v 240`，单位为校正彩色图像像素。工具支持 rgb8、bgr8、16UC1 和 32FC1。**它不会自动寻找全场藤位**。只在给定中心附近约 ±16 px 找单根绿色窄条，使用 41 行局部窗口，要求至少 20 行有效且中央有实际深度，左右背景较远。工具适用于验证当前几何条件，不能推断藤蔓完整性或队伍归属。

| 结果 | 含义与下一步 |
|---|---|
| `candidate` | 通过单次几何核验。CSV 中 x/y/z 为底盘坐标下的可见表面点，fence 为垂距，normal 为法向相对底盘 +X 的角度，gap_error 为实测估计减尺量间距 |
| `weak_fence / bad_fence_fit` | 正前方预计距离 ±90 mm 内无足够直线点、左右跨度不足、噪声大或角度过大。检查安装高度、朝向和遮挡 |
| `weak_stem_or_depth / missing_center` | 检查绿色阈值、背景深度、主茎像素宽度、光照、孔洞和配准。用平板替换细杆做深度对照，区分相机无深度和细杆无深度 |
| `fence_stem_mismatch` | 排查取到背景、外参、单位、距离参考面和弯曲。不通过扩大容差解决系统偏差 |
| `out_of_sync / reused_or_old_frame` | 比对源时间戳、帧率、USB 带宽和主机时钟，确认使用同一时基 |
| `missing_tf / optical_frame_mismatch` | 查消息对应时刻的 TF 以及是否真为同一光学帧。不要直接改字符串冒充配准 |

**结果记录**　每次记录照明、相机到试杆距离、实测三维位置、总扫描数、候选数和各类拒绝数。零候选时程序返回非零状态，空场对照预期就是拒绝。程序显示的 P95 只统计已接受的围栏间距残差，受门限筛选影响。它无法说明沿栏方向、竖直误差或整套识别精度。用独立治具测量三轴真值，按主方案进行重新停车与负样本试验。

## 5　保存可回放的数据

采集前检查磁盘空间。下面是保存原始数据的示例，按实际话题修改，短录 10–20 秒后 Ctrl+C，注意未经压缩的图像数据量很大。车上若有里程计和定位输出，也应录制对应话题。

```bash
source /opt/ros/humble/setup.bash
ros2 bag record -o vine_trial_01 /scan /camera/color/image_raw /camera/color/camera_info /camera/depth/image_raw /camera/depth/camera_info /tf /tf_static
ros2 bag info vine_trial_01
```

同时保存安装尺寸、相机启动参数、试验编号、目标真值、光照与遮挡说明。分别保留裸杆、带叶、空场、纯叶片和掉落样本。回放前停止同话题的实机发布者，先运行测试订阅者和必要的校正节点，再用 `ros2 bag play vine_trial_01`。不要接入运动或夹爪执行节点。
