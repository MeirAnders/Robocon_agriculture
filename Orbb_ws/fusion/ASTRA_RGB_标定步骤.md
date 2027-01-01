# ASTRA Pro｜给 /rgb/image_raw 标定 640 × 480 内参

本机用 usb_cam 采集 RGB，astra_camera 采集深度。只标定 RGB，保留已经工作的深度、雷达和地图。以下命令在 Ubuntu 22.04 Bash 执行。标定使用原始彩色流，保持同一设备、分辨率、焦距及图像裁切方式。当前 camera_info 使用的 default_cam 是帧名，不能靠改名解决缺失的内参。

## 1　准备板和相机

用随附的 ASTRA_RGB_A4_9x6_20mm.pdf，A4 横向，选择实际大小 100%，关闭适应页面。量取横向 10 格应为 200 mm、纵向 7 格应为 140 mm，偏差明显时重印。将纸平贴在不反光的硬板上，保留白边。板有 9 × 6 个内角点。

保持已有的 RGB 驱动运行，不再启动另一个进程占用视频设备。在新终端确认话题有数据，记录正在用的视频设备和格式。下一节的标定工具只用 RGB。

```bash
source /opt/ros/humble/setup.bash
pgrep -af '[u]sb_cam_node_exe'
ros2 topic info /rgb/image_raw -v
timeout 8s ros2 topic echo /rgb/image_raw --once --field encoding --qos-reliability best_effort
timeout 8s ros2 topic echo /rgb/camera_info --once --qos-reliability best_effort
```

## 2　安装并启动标定工具

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y ros-humble-camera-calibration ros-humble-cv-bridge python3-yaml
```

Humble 的 SAVE 会写入同一临时文件。如已有文件，先备份。标定启动后，在终端看到打印的图像订阅地址或 GUI 出现画面再采集。

```bash
source /opt/ros/humble/setup.bash
mkdir -p "$HOME/.ros/camera_info"
if [ -f /tmp/calibrationdata.tar.gz ]; then
  cp -n /tmp/calibrationdata.tar.gz "$HOME/.ros/camera_info/previous_$(date +%Y%m%d_%H%M%S).tar.gz"
fi
ros2 run camera_calibration cameracalibrator \
  --size 9x6 --square 0.020 --camera_name astra_pro_rgb \
  --no-service-check --ros-args -r image:=/rgb/image_raw
```

- 选择 pinhole。先让整块棋盘正对相机，所有内角点可见。若没有检测标记，检查内角点数量、反光、清晰度、白边和板是否完整入镜。
- 将板从中央移到画面左、右、上、下和四角，保持整板入镜。再前后移动改变大小，绕水平和竖直方向各倾斜约 15–35°。每次换姿态后停稳约一秒。观察 X、Y、Size、Skew 的覆盖。
- 当 CALIBRATE 可用且已有不同位置、距离和角度的清晰样本后，点 CALIBRATE。计算完成后，移动棋盘看校正效果，点 SAVE。在终端确认出现 Wrote calibration data to /tmp/calibrationdata.tar.gz。此流程无需 COMMIT。
- 如果没有画面，先用第 1 节确认 RGB 确实到达。若出现 YUY2 编码错误，检查本机 cv_bridge 版本和驱动支持的转换格式。不能只改消息的 encoding 字符串。

## 3　保存本次结果

在另一终端执行。先用日期确认刚刚生成的是本次文件。不要用以前其他相机的输出。下面先检查相机名、图像尺寸和矩阵，再备份旧结果并保存。该检查只验证文件格式和基本数值。

```bash
ls -lh --full-time /tmp/calibrationdata.tar.gz
tar -tzf /tmp/calibrationdata.tar.gz | grep 'ost.yaml'
```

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
out = pathlib.Path.home()/'.ros/camera_info/astra_pro_rgb_640x480.yaml'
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

## 4　让 usb_cam 加载标定

只在旧 usb_cam 的终端按 Ctrl+C 停止 RGB。保留雷达、深度和地图。沿用原来能看到彩色画面的所有设备、像素格式和帧率选项，在该命令 --ros-args 后增加 camera_name 与 camera_info_url 两项。下面以原来的 /dev/video0、默认像素格式为例，设备若不同要改。

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/orbb_ws/install/setup.bash
CAL="$HOME/.ros/camera_info/astra_pro_rgb_640x480.yaml"
test -s "$CAL" && ros2 run usb_cam usb_cam_node_exe --ros-args \
  -p video_device:=/dev/video0 \
  -p image_width:=640 -p image_height:=480 -p framerate:=30.0 \
  -p camera_name:=astra_pro_rgb \
  -p camera_info_url:="file://$CAL" \
  -r __ns:=/rgb
```

以后启动 RGB 也要沿用这条带标定文件路径的命令。

## 5　验证与联测

新终端检查分辨率、K、P 和畸变参数。对照上一步保存值，k[0]、k[4]、p[0]、p[5] 应为正。检查 /rgb/camera_info 只有一个预期发布者。若仍为零，查看 usb_cam 终端的相机名、文件加载路径和报错。

```bash
source /opt/ros/humble/setup.bash
ros2 topic info /rgb/camera_info
timeout 8s ros2 topic echo /rgb/camera_info --once --qos-reliability best_effort
```

若雷达和深度也在运行，可另测时间配对。标定不会直接改善时间差。

```bash
source /opt/ros/humble/setup.bash
cd ~/Desktop/C1_ASTRA_Lab && python3 bench.py --scan /scan --color /rgb/image_raw --info /rgb/camera_info --depth /camera/depth/image_raw --frames 100
```

RGB 内参有效后，仍需独立确认 RGB 与深度间的外参、图像配准以及时间误差。不能用深度相机的焦距填 RGB，也不能用同像素直接查未对齐深度。现有 bench.py 的几何模式还要求校正后的 rgb8 或 bgr8 输入。零内参不影响时间配对计数。

参考 [Humble 标定器选项](https://github.com/ros-perception/image_pipeline/blob/humble/camera_calibration/src/camera_calibration/nodes/cameracalibrator.py) · [标定文件格式和保存位置](https://github.com/ros-perception/image_pipeline/blob/humble/camera_calibration/src/camera_calibration/calibrator.py) · [usb_cam 相机配置](https://github.com/ros-drivers/usb_cam/blob/main/src/usb_cam_node.cpp)
