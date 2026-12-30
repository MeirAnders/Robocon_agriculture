# C1 + ASTRA 从通电到联测 | Ubuntu 22.04 / ROS 2 Humble

先拿一块哑光纸板和卷尺，验证两台设备单独测距。再将它们固定好，做时间配对、细杆对照。最后再做外参和三维定位。前五项都不用设置 base_link，不启动导航、底盘和夹爪。测试期间保持传感器和目标静止。所有命令在 Ubuntu 的 Bash 中执行，不能在 Windows PowerShell 里执行。

## 准备

把新文件 `C1_ASTRA_Lab.zip` 放到 Ubuntu 主目录。只需解压一次。终端 A 用于雷达，B 用于相机，C 用于测量，D 用于看图。不要把已有的同名目录覆盖掉。

```bash
cd ~
if [ ! -e "$HOME/C1_ASTRA_Lab" ]; then
  python3 -m zipfile -e C1_ASTRA_Lab.zip .
fi
source /opt/ros/humble/setup.bash
cd ~/C1_ASTRA_Lab
python3 -B -m unittest -v
python3 -c 'import rclpy, numpy, sensor_msgs.msg, tf2_ros; print("ROS Python OK")'
lsusb
ls -l /dev/serial/by-id/ /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
id -nG
```

正常情况下看到 13 个测试通过、ROS Python OK、USB 设备和雷达串口。没有独立的 ASTRA 串口也可能正常。使用虚拟机时，逐个插拔，确认 USB 设备连接到 Ubuntu。Windows 上关掉占用硬件的查看软件。ASTRA 若枚举为多个接口，确认相关接口都交给虚拟机。缺依赖才安装以下包，之后重新加载 ROS。

```bash
sudo apt update
sudo apt install python3-numpy ros-humble-rclpy ros-humble-sensor-msgs ros-humble-tf2-ros ros-humble-rviz2
```

串口属于 dialout 且当前用户没有权限时才执行以下命令，随后注销 Ubuntu 桌面并重新登录，再检查 `id -nG`。

```bash
sudo usermod -aG dialout "$USER"
```

## 实验 1　C1 测距与方向

终端 A。按本地启动记录用思岚 C1。若端口不同，改 PORT 那一行。若已有正常的 /scan，保留原驱动，直接去终端 C 检查。若为 EAI 雷达，使用它原来的驱动和波特率，不套用 C1 启动命令。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/LIDAR_ws/install/setup.bash
ros2 pkg prefix sllidar_ros2
PORT=/dev/ttyUSB0
ls -l "$PORT"
ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:="$PORT" serial_baudrate:=460800 frame_id:=laser
```

终端 A 保持运行。终端 C 检查发布者和频率。下文 timeout 到时自动结束单条检查，若没输出则查看实际话题名与发布者。hz 输出是当前订阅端观察到的频率。

```bash
source /opt/ros/humble/setup.bash
cd ~/C1_ASTRA_Lab
ros2 topic info /scan -v
timeout 8s ros2 topic echo /scan --once --field header --qos-reliability best_effort
timeout -s INT 8s ros2 topic hz /scan
```

应有一个发布者，类型为 sensor_msgs/msg/LaserScan，时间戳非零。C1 可先参考约 10 Hz，观察是否连续。终端 D 看图。

```bash
source /opt/ros/humble/setup.bash
rviz2
```

在左侧 Displays → Global Options → Fixed Frame 填 `laser` 或刚才实际 frame_id，Add → By display type → LaserScan → OK。展开 LaserScan，Topic 选 `/scan`，Reliability Policy 选 Best Effort。Add → Axes 用于辨认红色 +X 正前方、绿色 +Y 左方。纸板左右移动时，相应点列应左右移动。缺整个点列时先检查板是否穿过扫描高度。

将至少 40 cm 宽的平直板面垂直于雷达 +X，从扫描中心量到板的近表面 0.80 m，板中心对准 +X。静置后在终端 C 运行。推荐每次保持文件名唯一。

```bash
source /opt/ros/humble/setup.bash
cd ~/C1_ASTRA_Lab
python3 measure.py laser --ref 0.80 --csv "laser_080_$(date +%s).csv"
```

脚本每帧取正前方 ±3° 内有效点前向坐标的中位数，有效点少于一半则该帧作废。把板移到 1.20 m，再运行。

```bash
python3 measure.py laser --ref 1.20 --csv "laser_120_$(date +%s).csv"
```

应增加约 0.40 m。若读数不变，查方向、桌沿、近处支架和固定遮挡。先记录偏差与抖动。可在此时到终端 A 按 Ctrl+C 停驱动，以便单测相机。不要关闭终端 C。

## 实验 2　ASTRA 彩色图、深度图与内参

终端 B 按已有 orbb_ws 的方式启动。若已经启动不要再开第二个实例。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
export LD_LIBRARY_PATH="$HOME/Desktop/libuvc-installed/lib:$LD_LIBRARY_PATH"
ros2 pkg prefix astra_camera
ros2 launch astra_camera astra.launch.xml
```

B 保持运行。C 运行以下检查。

```bash
source /opt/ros/humble/setup.bash
cd ~/C1_ASTRA_Lab
ros2 topic list -t | grep -E 'color|rgb|depth|camera_info|points'
for t in /camera/color/image_raw /camera/depth/image_raw; do
  ros2 topic info "$t" -v
  timeout 8s ros2 topic echo "$t" --once --field encoding --qos-reliability best_effort
  timeout -s INT 8s ros2 topic hz "$t"
done
for t in /camera/color/camera_info /camera/depth/camera_info; do
  timeout 8s ros2 topic echo "$t" --once --qos-reliability best_effort
done
```

两个图像话题都要有实际消息。内参 K 中第 1、5 项 fx、fy 要大于零。16UC1 按毫米、32FC1 按米转换，须通过纸板实测核对。若名称不同，按实际话题替换。单测深度可用 `python3 measure.py depth --topic /实际深度话题 --ref 0.80`。深度图有数据即可做本次测距，无需启动点云。

RViz 添加两个 Image，各选一个话题。Reliability Policy 用 Best Effort。深度显示启用 Normalize Range，若当前显示插件不支持编码，可用 `ros2 run rqt_image_view rqt_image_view`（需安装 ros-humble-rqt-image-view）。单测时可将 Fixed Frame 改为相机彩色 CameraInfo 的 frame_id，并取消勾选 LaserScan。未做外参时不要求雷达和相机处于同一 TF 树。

## 实验 3　深度是否真的测对距离

从深度镜头参考位置沿光轴量到板面 0.80 m。让板占满深度图中央 21×21 像素，垂直于光轴。镜头参考面无法精确确定时，记录使用的外壳基准，优先比较两次距离变化。终端 C 执行。

```bash
cd ~/C1_ASTRA_Lab
python3 measure.py depth --ref 0.80 --csv "depth_080_$(date +%s).csv"
```

再逐次移动纸板，从远到近测试。以下循环每到一个距离会等你按回车再采样，请实际移动纸板。若 0.8 m 也没有深度，先试 1.2 m。

```bash
for d in 1.20 0.70 0.55 0.45 0.35; do
  read -r -p "把纸板移到 $d m，静止后按回车 " answer
  python3 measure.py depth --ref "$d" --csv "depth_${d}_$(date +%s).csv"
done
```

近处没有深度、远处正常时，记录最近稳定距离，不假设所有 ASTRA 型号都能近距离测量。脚本将 0、NaN、无穷及负值算作无效。窗口中过半无效则该帧无效。P95 表示在有读数的帧中约 95% 的绝对偏差不大于该值。必须同时看有效帧数。

## 实验 4　同时开机和时间配对

若之前关闭了雷达，在 A 重新运行实验 1 启动段。相机保持开启。放一块能横跨激光平面和相机中心视野的高板，两传感器朝向同一侧。两个设备各量一次自己的距离，它们的原点可能相差数厘米。终端 C 运行。

```bash
source /opt/ros/humble/setup.bash
cd ~/C1_ASTRA_Lab
python3 measure.py laser
python3 measure.py depth
python3 bench.py --frames 100 --csv "timing_$(date +%s).csv"
```

先比较同时开机时的测距情况与单机结果。`paired` 为通过时间检查的扫描数，`missing_image` 为缺图像，`missing_camera_info` 为无彩色内参，`out_of_sync` 为超时差。统计扫描中点与彩色图、彩色与深度的最近时间差，脚本门限为 60 ms 与 20 ms。少数启动瞬间失败可待稳定后复测。若大量失败，关闭 RViz 与录制，复查 hz、USB 控制器负载和源时间戳。连续 100 帧配对只说明数据流可用，不代表已完成几何标定或曝光同步。

## 实验 5　5 mm 细杆与背景对照

从前面选一个真实可用的距离。示例 0.80 m。让非反光背景板在 1.10 m，正中间不要有别的物体。试杆用竖直的 5 mm PVC 或同直径实物，挑没有叶片的一段。先在深度图中用宽纸条确定试杆将出现的位置，再移去纸条。默认窗口为深度图中心 81×41 像素。若需要用 `--u 数值 --v 数值` 指定窗口中心，两组用相同值。

**两条命令分开运行。** 第一组无杆，ref 保持目标距离。

```bash
cd ~/C1_ASTRA_Lab
python3 measure.py rod --ref 0.80 --csv "empty_080_$(date +%s).csv"
```

第二组在 0.80 m 插入竖直试杆，背景和视角不动。

```bash
python3 measure.py rod --ref 0.80 --csv "rod_080_$(date +%s).csv"
```

脚本统计窗口内至少 15 行有目标距离 ±25 mm 回波的帧数。例，空场 1/100、插杆 92/100 说明该距离具有区分潜力。两者都高时查背景、支撑和遮挡，两者都低则检查深度视野、最近工作距离和细杆成像。此项不做颜色分类或完整性判断。按相同方式复测带叶藤、纯叶片、不同距离及光照，控制其他变量。

## 实验 6　可选录包与真正的三维联测

检查磁盘。终端 C 运行，约 10 秒自动停止，若需要更早结束按 Ctrl+C。不要同时开启所有图像查看工具。目录名自动带时间。

```bash
source /opt/ros/humble/setup.bash
cd ~/C1_ASTRA_Lab
df -h .
BAG="trial_$(date +%Y%m%d_%H%M%S)"
timeout -s INT 10s ros2 bag record -o "$BAG" /scan /camera/color/image_raw /camera/color/camera_info /camera/depth/image_raw /camera/depth/camera_info /tf /tf_static
ros2 bag info "$BAG"
```

核对每类传感器的 Count。尚无外参时可没有 /tf 或 /tf_static。记录目标距离、视角和是否有杆。比较试验每种摆放单独录一个包。若只想分享结果，优先提供 CSV 和终端摘要。

进入 [BENCH.md 第 3、4 节](BENCH.md) 之前，先实测底盘到激光、相机的外参，并完成 RGB 与深度配准。新包中其命令的目录 `~/C1_ASTRA_Fusion` 统一改用 `~/C1_ASTRA_Lab`。原始深度像素与彩色像素不可直接对应。确认 TF 和配准后才运行 `bench.py --rectified-registered` 的围栏与主茎测量。结束时在驱动终端分别 Ctrl+C。

## 常见故障

- `Package not found` 时先检查工作空间名称及 install/setup.bash。若自定义驱动没有安装，先恢复已有驱动工作空间再测试。
- 设备占用或驱动异常退出时，先停止重复实例，检查 USB 直通。仅当 ASTRA 驱动完全停止且确有共享内存残留问题时，在已加载相机环境的 B 运行 `ros2 run astra_camera cleanup_shm_node`，再重启。
- 两个设备同时开才掉帧，可先关显示和录包，换到不同 USB 控制器，再检查虚拟机资源。不要靠扩大容差来消除系统性偏差。
- 传感器静态筛查可暂用有效帧 ≥95/100、配对 ≥90/100、平板中位偏差绝对值 ≤20 mm 作初查参考。这些是排查起点，不能代替厂家指标、独立标定或夹爪精度验收。

驱动参考：[C1 启动参数](https://github.com/Slamtec/sllidar_ros2/blob/main/launch/sllidar_c1_launch.py) · [ASTRA 启动参数](https://github.com/orbbec/ros2_astra_camera/blob/master/astra_camera/launch/astra.launch.xml) · [Humble topic echo](https://github.com/ros2/ros2cli/blob/humble/ros2topic/ros2topic/verb/echo.py)。
