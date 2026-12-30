# C1 与 Astra Pro 的 RGB 时间戳修复包

适用于 Ubuntu 22.04、ROS 2 Humble 和已经编译过的 C1_Astra_Cup_ws_v2。请在虚拟机里使用。运行命令时保持底盘和机械臂静止，先用预览核对时间。这个包只在单独启动的进程里替换 RGB 驱动，不发送运动指令。

## 先了解这次故障

你最新一组记录中，三路输入都在更新。C1 中点、RGB、深度的时间戳分别比接收时刻早约 50.4、629、0.6 毫秒。候选 C1 与 RGB 的差距约 391～422 毫秒，超过 V2 的 55 毫秒上限。RGB 的时间戳年龄本身也超过了 350 毫秒过期门限。这个读数包含驱动打戳偏差和传输耗时，不能直接当成图像延迟。

Humble 的 usb_cam 0.8.1 发布源码在相机初始化时计算一次时钟差，误把已是微秒的 tv_usec 除以 1000。这个错误能造成近一秒的偏差，并且每次启动后可能不同。修复对齐上游 PR #338。它保留每帧 V4L2 时间戳，不按到达时刻重打戳，不减去固定的 629 毫秒。

## 第一次使用

把压缩包的顶层目录解压到 Ubuntu 桌面。应存在以下两个文件，两个目录互为同级。

- `~/Desktop/C1_Astra_USBTimeFix/fix.sh`
- `~/Desktop/C1_Astra_Cup_ws_v2/start.sh`

如果实际 V2 路径不同，在每个使用本包的终端先执行 `export CUP_WS="/实际的/V2工作空间绝对路径"`。路径末尾应是含有 start.sh 和 install 的目录。不要把修复包放进 V2 的 src。以下命令都用普通用户执行，使用 bash 启动脚本，不要 source 它，也不需要修改 .bashrc。

### 1　保留原来的驱动运行，先核对和编译

新开一个终端。可以先只运行第一条检查命令。build 会自动再次核对。

```bash
cd ~/Desktop/C1_Astra_USBTimeFix
bash fix.sh check && bash fix.sh build
```

| 输出 | 含义和操作 |
| --- | --- |
| MATCH | 版本是 0.8.1，时间戳头文件与已知受影响的发布版一致。若检测到运行中的驱动，脚本还会比对进程实际加载的 libusb_cam.so 路径。 |
| FIXED | 已经使用正确公式，脚本停止。保留当前驱动，检查实际图像延迟和虚拟机时钟。 |
| UNKNOWN 或无法核对 | 版本、头文件、路径或进程情况不明确，脚本停止。保留整段输出，不要强制覆盖。 |
| 缺少编译依赖 | 脚本会显示缺少的包和可选安装命令。依赖齐备时编译无需联网。缺包时需要可用的 Ubuntu 或 ROS 软件源，也可自行离线安装。 |
| BUILD_OK | 新库已经编译，链接和时间换算自检通过。现有进程仍在使用旧库。 |

随包提供编译所需的驱动源码。脚本不会运行 sudo、apt 或 git，不写 /opt/ros、原 V2 工程或 shell 配置。编译使用本目录的 work/ws-随机后缀，每次构建新建目录。仅成功后更新本包的 work/active.json。移动整个目录后请重新构建。

### 2　只在看到 BUILD_OK 后切换驱动

在原 preview 和原 sensors 各自的终端按 Ctrl+C。等它们退出。不要同时运行新旧 sensors，也不要启动两份 tracker。分别在下列三个终端执行命令。

**终端 A 启动硬件，保持运行**

```bash
cd ~/Desktop/C1_Astra_USBTimeFix
bash fix.sh sensors
```

沿用 V2 的 sensors.launch.py、原 C1 驱动和原 Astra 深度驱动。默认是 /dev/ttyUSB0 和 /dev/video0。若原来手动指定端口，用相同参数，例如 `bash fix.sh sensors port:=/dev/ttyUSB0 video:=/dev/video2`。先确认 VMware 已把设备接入 Ubuntu。

**终端 B 启动原 V2 的识别预览，保持运行**

```bash
cd ~/Desktop/C1_Astra_USBTimeFix
bash fix.sh preview
```

这一步等价于在 V2 目录运行 `bash start.sh preview show:=true`。不要再传上轮临时试验的 params_file。原版 V2 默认等待 65 毫秒，C1 与 RGB 允许 55 毫秒，RGB 与深度允许 32 毫秒，过期门限 350 毫秒。脚本尊重 V2 当前配置，不会重写本地修改。

**终端 C 核对实际加载的驱动和同步效果**

```bash
cd ~/Desktop/C1_Astra_USBTimeFix
bash fix.sh verify
```

先检查相机进程实际加载的动态库。看到 LIB_OK 表示运行库与本次构建相符。随后只读订阅 /cup/sync 约 10 秒，检查四个相关话题的发布者数量并计算该段的配对增量。

- 优先看新增配对是否持续增长，以及 RGB 时间戳年龄是否明显减小。新扫描数与新配对数在采样边界可能略有差别。
- RIG_UNSET 表示配对已通过，预览尚未加载外参。此时继续 STOP 是预期行为。RGB 或 DEPTH 的 INFO 报错还需检查相机内参。时间配对成功并不等于测距和抓取验证完成。
- 若仍是 OUT_OF_SYNC、STALE 或 CLOCK_FUTURE，保留 verify 的整段输出。检查相机缓存、虚拟机时间和负载。不要增大同步容差、强行替换时间戳或绕开 STOP。
- 如需复核，执行 `cd ~/Desktop/C1_Astra_Cup_ws_v2`，再运行 `bash start.sh diagnose`。可以在静止状态下重新启动修复版 sensors 后再测一次，确认不同启动时刻效果一致。

## 回退

在终端 B 和 A 分别按 Ctrl+C 退出预览和修复版驱动。新开一个普通终端执行原来的启动命令。

```bash
cd ~/Desktop/C1_Astra_Cup_ws_v2
bash start.sh sensors
```

也可以在修复包目录单独运行 `bash fix.sh original`，两种启动方式选一种。另开终端执行原来的 `bash start.sh preview show:=true`。在修复包目录运行 `bash fix.sh check` 时，加载库应恢复成原驱动路径。回退不需要卸载驱动或删除任何目录。脚本没有把修复库写入全局环境。

## 技术核对

- `bash fix.sh test` 运行离线回归测试，无需连接传感器。
- `driver/338.patch` 为实际的一行差异。`driver/usb_cam` 保留发布版原始源码。只在独立工作空间的副本中应用修复。复制前校验源码清单，修复后再次核对目标头文件与上游版本一致。
- `tools/clock_test.cpp` 在 Ubuntu 编译后测试实际安装的时间换算函数和跨秒进位，不打开摄像头。`tools/monitor.py` 仅读取 ROS 话题，不修改传感器消息。
- 适用范围限定为 V2 默认的独立 usb_cam_node_exe 和 V4L2 mmap 采集链路。其他版本、用组件容器装载的相机、定制驱动或不同传感器话题需要另行核对。
- 原始目录没有系统安装操作。停止后保留工作目录即可。已安装的软件依赖由 Ubuntu 管理，切换驱动不需要卸载它们。

[受影响的发布版源码](https://github.com/ros-drivers/usb_cam/blob/0.8.1/include/usb_cam/utils.hpp#L97) · [上游问题 #327](https://github.com/ros-drivers/usb_cam/issues/327) · [修复 #338](https://github.com/ros-drivers/usb_cam/pull/338) · [源码来源与许可](NOTICE.md)
