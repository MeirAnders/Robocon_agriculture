# 第三方资源与来源

工程的跟踪、同步、投影、ROS 2 接口和演示代码按 Apache-2.0 提供，参见 LICENSE。下列第三方资料保留各自的许可。

- YOLOX-Nano，Megvii-BaseDetection / YOLOX，Copyright (c) Megvii, Inc. and its affiliates. [官方项目](https://github.com/Megvii-BaseDetection/YOLOX)（Apache-2.0）。随包的 [官方 ONNX 文件](https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.onnx) 未改动，SHA-256 为 `c789161ed43c8269fcd4e67c67eeeb4e80c622da2eb296a20bc6007bd18a0b7d`。推理实现参照官方 [ONNX 说明](https://github.com/Megvii-BaseDetection/YOLOX/tree/main/demo/ONNXRuntime) 的输入和输出约定，使用 COCO 类别。模型权重和数据相关权利归原权利人所有。
- 示例相片为 Pixel Senses 的 [Black Ceramic Mug on Round Table](https://www.pexels.com/photo/black-ceramic-mug-on-round-table-12912647/)，使用 [Pexels License](https://www.pexels.com/license/)，作为工程内的静态演示场景。相片不属于 Apache-2.0 代码。没有用此照片训练模型。配套深度图、激光、内外参和时间戳由程序构造，与拍摄参数无关。
- 校准用棋盘格来自本工程原有的 `output/pdf/ASTRA_RGB_A4_9x6_20mm.pdf`，随压缩包附送，未改动。
- ROS 2 参考资料包括 [LaserScan](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/LaserScan.msg)、[CameraInfo](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/CameraInfo.msg)、[思岚 C1](https://github.com/Slamtec/sllidar_ros2/blob/main/launch/sllidar_c1_launch.py)、[Astra](https://github.com/orbbec/ros2_astra_camera/blob/master/astra_camera/launch/astra.launch.xml) 和 [usb_cam](https://github.com/ros-drivers/usb_cam)。三个硬件驱动由用户现有工作空间或 apt 提供。
