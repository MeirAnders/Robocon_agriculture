# C1 和 ASTRA 外参调试 | 静止平板法

目的为估计 `laser ← camera_link`，即把相机根帧中的点变换到雷达帧，TF 父帧 laser、子帧 camera_link。只订阅激光和普通深度点云，读取驱动内部 TF，不发布变换、不修改 URDF。无需 RGB、地图、里程计或运动。整个过程只移动板，两台传感器须刚性固定，勿用手分别拿着。

## 1　准备

将 C1_ASTRA_TF.zip 复制到 Ubuntu 主目录，在终端 C 中执行。第一次解压到空目录。若没有 RGB，当前单独使用深度即可。

```bash
cd ~
if [ ! -e C1_ASTRA_TF ]; then python3 -m zipfile -e C1_ASTRA_TF.zip .; fi
source /opt/ros/humble/setup.bash
cd ~/C1_ASTRA_TF
python3 -B -m unittest -v
python3 -c 'import rclpy,numpy,sensor_msgs.msg,tf2_ros; print("ROS Python OK")'
```

先看当前数据。已有两个数据流时跳过启动部分。

```bash
source /opt/ros/humble/setup.bash
ros2 topic list -t | grep -E 'LaserScan|PointCloud2'
ros2 topic info /scan
ros2 topic info /camera/depth/points
timeout 6s ros2 topic echo /scan --once --field header --qos-reliability best_effort
timeout 6s ros2 topic echo /camera/depth/points --once --field header --qos-reliability best_effort
timeout -s INT 5s ros2 run tf2_ros tf2_echo camera_link camera_depth_optical_frame
timeout -s INT 5s ros2 run tf2_ros tf2_echo laser camera_link
```

第一条 TF 应可用，若点云 header 不同，改为实际点云帧。最后一条在未连接两棵 TF 树时查不到很正常。若已有连接，先查来源，后续只改现有发布者。单独运行 `ros2 run tf2_tools view_frames` 可查看树。普通 ASTRA 深度点云用 /camera/depth/points，不能把仿真或其他相机的点云替换进来。

仅在没有 /scan 时启动终端 A。若使用已有 C1_FieldKit，勿重复开雷达。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/LIDAR_ws/install/setup.bash
ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:=/dev/ttyUSB0 serial_baudrate:=460800 frame_id:=laser
```

仅在需要恢复普通深度点云时用终端 B，先停止旧相机驱动，避免设备 busy。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
export LD_LIBRARY_PATH="$HOME/Desktop/libuvc-installed/lib:${LD_LIBRARY_PATH:-}"
ros2 launch astra_camera astra.launch.xml enable_depth:=true enable_color:=false enable_ir:=false enable_point_cloud:=true enable_colored_point_cloud:=false depth_registration:=false
```

## 2　记录初值

确认雷达 +X 指向板，+Y 为左。以激光扫描中心作原点。相机根帧原点请核对内部 TF 和设备图纸，通常可用深度光心附近做初值，不能用外壳底面代替精确光心。测相机相对于雷达的前、左、上偏移，负值表示后、右、下。脚本使用毫米和度，打印的 ROS 命令已转成米和弧度。根帧采用 x 前、y 左、z 上时，向左转 yaw 正，向下俯视 pitch 正，左侧抬高 roll 正。光学帧的轴不同，不向 optical_frame 再挂一条 TF。

例如前 60 mm，居中，高 400 mm，下俯 10°。仅为语法示例，请将数值替换成实测值。

```bash
source /opt/ros/humble/setup.bash
cd ~/C1_ASTRA_TF
python3 extrinsic.py init 60 0 400 0 10 0
python3 extrinsic.py show
```

打印的命令仅供查看。无需提前发布。默认保存于 session，重复 init 不会覆盖。若重新装支架，每条命令都加 `--folder session2`。若实际帧名不同，每条命令都附加 `--laser 实际雷达帧 --camera 实际相机根帧`。点云话题不同则采集时附加 `--cloud /实际话题`。

## 3　用大平板测残差

选一块平整、硬挺且不透光的哑光板，建议宽 0.9 m、高 1 m 起。下缘贴地，确保遮住激光正前方 ±10° 和深度图中央约 24% 宽高。两者看到同一板面即可，激光线可在相机视野下方。支架不能遮住两台传感器。先用平墙检查两者都能测到正确距离。

在终端 C 中执行一次，运行时保持完全静止。等待采集完成后才移动板。

```bash
cd ~/C1_ASTRA_TF
python3 extrinsic.py sample
```

每次取 8 帧扫描与 8 帧点云，拟合相机所见平面，把激光点与同一平面作比较。两者不必是同一时刻，所以只能用于静止场景。点云需含 float32 的 x/y/z，支持二维有序点云及光学帧下的单行点云。

- 有符号中位数为正，表示激光点在估计板平面的更远侧。正对板、角度已准且深度偏差已校验时，尝试增大相机 x 初值。不要仅凭一个板姿得出平移量。
- 绝对误差 P95 表示板面法向残差。近处和远处、左斜与右斜都要看。单组小残差不证明所有自由度准确。脚本筛掉严重异常的组，不把同一帧的许多点当作独立试验次数。
- 若板后背景进入采样区，应换更大板或调整板的位置。斜放时保持板下部与上部都覆盖视野，板边不能露出背墙。方向正确但误差过大时用卷尺核对各自深度单位与系统偏差。

## 4　多姿态求解

左右转板表示绕竖直方向转，前后倾斜表示绕水平横轴倾斜。**旋转板本身，不是将板平移到画面边缘。** 每个角度大致达到即可，无需把角度输入程序。保持传感器静止、板覆盖中央。正面只测一次，后续在同一个终端按下面步骤补采。若一次失败，摆好后重新执行该次 sample。

| 组 | 板距雷达大致距离 | 摆法 | 次数 |
|---|---|---|---|
| 1 | 0.9 m、1.2 m | 每个距离正放、向左转约 25°、向右转约 25° | 6 |
| 2 | 0.9 m、1.2 m | 每个距离分别让板上沿靠近、远离传感器约 15–20° | 4 |
| 3 | 约 1 m | 左转并前倾、右转并后倾、左转并后倾、右转并前倾 | 4 |

每个板姿只执行一次 sample，第 3 节采到的正面板可以算在内。板的斜度要足够多样，所有板都竖直会使高度难以确定。板倾斜时要固定牢靠。以下可逐个执行。

```bash
python3 extrinsic.py sample
```

另外选择至少三种未用过的摆法做独立复测，如 1.05 m 正面、1.1 m 左斜 15° 并前倾 10°、1.15 m 右斜 15° 并后倾 10°。每摆好一次执行一条 check，其数据不会用于求解。

```bash
python3 extrinsic.py check
```

计算并对比初值。

```bash
python3 extrinsic.py solve
```

程序优化所有训练板姿的点到面距离，对大残差降权，至少需要 8 组训练姿态。若报告约束不足，增加倾斜和不同距离的板姿，不反复采同一张平板。少于 3 个留出姿态、留出 P95 中位数未改善或任一组留出 P95 大于 25 mm 时不推荐更新。25 mm 只是防止直接采纳差结果的初筛线。需进一步看每一组、物理安装尺寸与实物误差，不能据此宣布 5 mm 夹取精度。选定最终值后再拿新的独立目标验证。

## 5　应用和目视复核

若 camera_link 已有父帧，请修改原有 URDF 或发布者。若想在底盘上保存外参，使用 `T_base_camera = T_base_laser × T_laser_camera`。仅当没有其他发布者连接 camera_link、且决定采用候选值时，新终端先 source ROS，再粘贴 solve 打印的整条 static_transform_publisher 命令并保持运行。撤销时 Ctrl+C 停止该命令，必要时重新打开 RViz 清除旧静态变换缓存。

```bash
source /opt/ros/humble/setup.bash
ros2 run tf2_ros tf2_echo laser camera_link
```

另开 RViz，Fixed Frame 选 laser，加入 /scan 的 LaserScan 和 /camera/depth/points 的 PointCloud2，可靠性选 Best Effort。先看竖直平板的俯视图，再换角度看点云。倾斜平板比较的是到平面的距离，不能要求不同高度的点俯视后重合。若要继续建图，保证 base_link 到 laser 与 map 到 odom 各自只有一个发布者。

参考 [REP 103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst) · [ASTRA 驱动内部坐标系](https://github.com/orbbec/ros2_astra_camera/blob/master/astra_camera/src/ob_camera_node.cpp) · [Humble 静态 TF 参数](https://github.com/ros2/geometry2/blob/humble/tf2_ros/src/static_transform_broadcaster_program.cpp)。
