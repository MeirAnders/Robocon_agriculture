"""Conditional, process-local backport of ros-drivers/usb_cam PR 338 for Humble."""
from pathlib import Path
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

KIT = Path(__file__).resolve().parents[1]
BUNDLE = KIT / "driver" / "usb_cam"
WORK = KIT / "work"
INDEX = WORK / "active.json"
OLD_HASH = "aa758d0dbe8703bb12545dc3c6d114e00d17e436aaa3e8dc37c8a278560b1ae4"
NEW_HASH = "e3db0bea1927081ff95387794e576fcd9f394a7bd70be92bdf40bec88acaf121"
BAD = b"epoch_time.tv_usec / 1000.0;"
GOOD = b"epoch_time.tv_usec;"
CAM = "usb_cam_node_exe"
SENSORS = {CAM, "sllidar_node", "astra_camera_node"}
LIB = Path("lib/libusb_cam.so")
NODE = Path("lib/libusb_cam_node.so")
EXEC = Path("lib/usb_cam/usb_cam_node_exe")


class Blocked(RuntimeError):
    pass


def require(ok, message):
    if not ok:
        raise Blocked(message)


def sha(blob):
    return hashlib.sha256(blob).hexdigest()


def clean_header(path):
    return path.read_bytes().replace(b"\r\n", b"\n")


def run(args, **kw):
    return subprocess.run([str(a) for a in args], check=True, **kw)


def capture(args, **kw):
    return run(args, text=True, stdout=subprocess.PIPE, **kw).stdout.strip()


def selected():
    return Path(capture(["ros2", "pkg", "prefix", "usb_cam"])).resolve()


def profiles(prefix):
    """Recognise only the exact ROS 2 0.8.1 header, allowing CRLF."""
    xml = prefix / "share/usb_cam/package.xml"
    require(xml.is_file(), f"没有找到 {xml}")
    root = ET.parse(xml).getroot()
    require(root.findtext("name") == "usb_cam", f"包名不匹配 {xml}")
    ver = root.findtext("version", "").strip()
    headers = [p for p in (prefix / "include").glob("usb_cam/**/utils.hpp")
               if b"get_epoch_time_shift_us" in clean_header(p)]
    require(len(headers) == 1, f"无法唯一确认 {prefix}/include/usb_cam 下的时间戳头文件。")
    header = headers[0]
    raw = clean_header(header)
    sign = sha(raw)
    line = next((l.strip() for l in raw.decode("utf-8", "replace").splitlines()
                 if "epoch_time.tv_usec" in l), "无法读取换算公式")
    state = "UNKNOWN"
    if sign == NEW_HASH or (GOOD in raw and BAD not in raw):
        state = "FIXED"
    elif ver == "0.8.1" and sign == OLD_HASH:
        state = "MATCH"
    return state, ver, header, line


def processes(proc=Path("/proc")):
    """Read only local executable names. Include only this user's nodes."""
    rows = []
    for d in proc.glob("[0-9]*"):
        try:
            if d.stat().st_uid != os.getuid():
                continue
            argv = (d / "cmdline").read_bytes().decode(errors="replace").split("\0")
            name = Path(argv[0]).name
            if name in SENSORS:
                rows.append((d, name))
            elif any(a.endswith("/c1_astra_yolo/tracker") for a in argv[:3]):
                rows.append((d, "tracker"))
        except (OSError, ValueError):
            continue
    return rows


def mapped(pid):
    paths = set()
    for line in (pid / "maps").read_text(errors="replace").splitlines():
        parts = line.split(None, 5)
        if len(parts) != 6:
            continue
        f = parts[5]
        require(not ("libusb_cam.so" in f and f.endswith(" (deleted)")),
                "运行库已被替换。请用 Ctrl+C 停止 sensors，重新打开终端检查。")
        if Path(f).name == "libusb_cam.so":
            paths.add(Path(f).resolve())
    require(len(paths) == 1, f"无法确认进程 {pid.name} 的 libusb_cam.so，请稍后重试。")
    return paths.pop()


def check_running(prefix, needed=False):
    cams = [pid for pid, name in processes() if name == CAM]
    require(len(cams) <= 1, "检测到多个 usb_cam 进程，请只保留本次实机使用的驱动。")
    if not cams:
        require(not needed, "没有发现运行中的 usb_cam_node_exe，先启动 bash fix.sh sensors。")
        print("未发现运行中的 usb_cam_node_exe。本次只核对已安装驱动。")
        return
    path = mapped(cams[0])
    print(f"实际加载的库  PID {cams[0].name}  {path}")
    require(path == (prefix / LIB).resolve(),
            "运行库与选定的包不一致。若修复版正在运行，请改用 bash fix.sh verify。"
            "否则请核对终端是否加载了另一个工作空间。")


def no_conflict(tracker=False):
    names = {"tracker"} if tracker else SENSORS
    active = [f"{n} (PID {p.name})" for p, n in processes() if n in names]
    require(not active, "已有进程 " + ", ".join(active) +
            "。请在它的启动终端按 Ctrl+C 后重试，避免重复发布。")


def inspect_base(runtime=True):
    p = selected()
    print(f"原驱动路径  {p}")
    state, version, header, line = profiles(p)
    print(f"usb_cam {version}    {header}\n{line}")
    require((p / LIB).is_file(), f"缺少驱动动态库 {p / LIB}")
    if runtime:
        check_running(p)
    if state == "FIXED":
        raise Blocked("[FIXED] 已使用正确的微秒公式，不重复修复。请检查实际图像缓存或时钟。")
    require(state == "MATCH",
            "[UNKNOWN] 与受影响的 Humble 0.8.1 源码不完全匹配，已跳过编译。请保留输出。")
    print("[MATCH] 0.8.1 头文件与已知有误的发布版一致，适用本修复。")
    return p


def verify_bundle():
    manifest = json.loads((BUNDLE.parent / "usb_cam-0.8.1-sha256.json").read_text())
    paths = {p.relative_to(BUNDLE).as_posix() for p in BUNDLE.rglob("*") if p.is_file()}
    require(paths == set(manifest), "随包源码文件清单有变化，请在一个新目录重新解压。")
    for name, digest in manifest.items():
        f = BUNDLE / name
        require(not f.is_symlink() and sha(f.read_bytes()) == digest, f"随包源码校验不符 {name}")


def patch_copy(ws):
    """Always copy into a newly created workspace. Never write to the underlay."""
    verify_bundle()
    target = ws / "src/usb_cam"
    require(not target.exists(), f"目标目录已存在，拒绝覆盖 {target}")
    shutil.copytree(BUNDLE, target)
    h = target / "include/usb_cam/utils.hpp"
    old = h.read_bytes()
    require(sha(old) == OLD_HASH and old.count(BAD) == 1, "源文件不匹配，停止。")
    new = old.replace(BAD, GOOD)
    require(sha(new) == NEW_HASH, "修正结果与上游 #338 不一致，停止。")
    h.write_bytes(new)
    return h


def deps():
    tools = {"colcon": "python3-colcon-common-extensions", "g++": "build-essential",
             "cmake": "cmake", "make": "build-essential", "pkg-config": "pkg-config"}
    missing = {pkg for exe, pkg in tools.items() if not shutil.which(exe)}
    for lib, pkg in (("libavcodec", "libavcodec-dev"), ("libavutil", "libavutil-dev"),
                     ("libswscale", "libswscale-dev"), ("opencv4", "libopencv-dev")):
        if not shutil.which("pkg-config") or subprocess.call(["pkg-config", "--exists", lib]):
            missing.add(pkg)
    for dep in ("ament_cmake_auto", "rclcpp_components", "cv_bridge", "image_transport",
                "camera_info_manager", "std_srvs", "sensor_msgs"):
        if not (Path("/opt/ros/humble/share") / dep / "package.xml").is_file():
            missing.add("ros-humble-" + dep.replace("_", "-"))
    if missing:
        raise Blocked("缺少编译依赖。可在虚拟机自行运行以下命令后重试，本脚本不会自动安装。\n"
                      "sudo apt update\nsudo apt install " + " ".join(sorted(missing)))


def test_install(prefix, ws):
    state, ver, header, _ = profiles(prefix)
    require(ver == "0.8.1" and state == "FIXED" and sha(clean_header(header)) == NEW_HASH,
            "新安装的时间戳公式未通过核对。")
    require(all((prefix / f).is_file() for f in (LIB, NODE, EXEC)), "编译结果不完整。")
    env = os.environ.copy()
    env["LD_LIBRARY_PATH"] = str(prefix / "lib") + ":" + env.get("LD_LIBRARY_PATH", "")
    linkage = capture(["ldd", prefix / NODE], env=env)
    require("not found" not in linkage and str(prefix / LIB) in linkage,
            "新节点没有正确链接本地驱动，请检查依赖。\n" + linkage)
    probe = ws / "check_clock"
    run(["g++", "-std=c++17", "-I", header.parents[1], KIT / "tools/clock_test.cpp",
         "-o", probe])
    run([probe])


def record(ws, p):
    prefix = ws / "install/usb_cam"
    data = {"workspace": ws.name, "base": str(p),
            "artifacts": {str(f): sha((prefix / f).read_bytes()) for f in (LIB, NODE, EXEC)}}
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=WORK, delete=False) as f:
        json.dump(data, f)
    os.replace(f.name, INDEX)


def current():
    require(INDEX.is_file(), "修复版尚未构建完成，请先运行 bash fix.sh build。")
    data = json.loads(INDEX.read_text(encoding="utf-8"))
    key = data["workspace"]
    require(re.fullmatch(r"ws-[A-Za-z0-9_-]+", key), "工作空间记录无效。")
    ws = (WORK / key).resolve()
    require(ws.parent == WORK.resolve() and (ws / "install/local_setup.bash").is_file(),
            "工作空间已移动或不完整，请重新构建。")
    prefix = ws / "install/usb_cam"
    for item in (LIB, NODE, EXEC):
        path = prefix / item
        require(path.is_file() and sha(path.read_bytes()) == data["artifacts"].get(str(item)),
                f"构建产物发生了变化，请重新构建 {item}")
    return ws, data["base"]


def build():
    p = inspect_base()
    verify_bundle()
    deps()
    require(not WORK.is_symlink(), "拒绝在符号链接的 work 目录内编译。")
    WORK.mkdir(exist_ok=True)
    ws = Path(tempfile.mkdtemp(prefix="ws-", dir=WORK))
    print(f"独立工作空间  {ws}", flush=True)
    patch_copy(ws)
    env = os.environ.copy()
    env.update(CMAKE_BUILD_PARALLEL_LEVEL="2", MAKEFLAGS="-j2")
    cmd = ["colcon", "build", "--base-paths", "src", "--executor", "sequential",
           "--packages-select", "usb_cam"]
    if "--allow-overriding" in capture(["colcon", "build", "--help"], cwd=ws):
        cmd += ["--allow-overriding", "usb_cam"]
    cmd += ["--cmake-args", "-DCMAKE_BUILD_TYPE=Release", "-DBUILD_TESTING=OFF"]
    run(cmd, cwd=ws, env=env)
    test_install(ws / "install/usb_cam", ws)
    record(ws, p)
    print("[BUILD_OK] 本地驱动通过换算与链接检查。原运行进程未改变。"
          "\n按 Ctrl+C 停止旧 preview 和 sensors，再运行 bash fix.sh sensors。")


def main(command):
    if command == "check":
        inspect_base()
        verify_bundle()
        print("源码包校验通过。可以执行 bash fix.sh build。")
    elif command == "build":
        build()
    elif command == "ready":
        no_conflict()
        ws, base = current()
        require(str(inspect_base(False)) == base, "当前底层包与编译时不同，请重新检查。")
    elif command == "path":
        print(current()[0])
    elif command == "loaded":
        prefix = current()[0] / "install/usb_cam"
        require(selected() == prefix, "ROS 2 没有选中修复版，已取消启动。")
        print(f"本次选用  {prefix}")
    elif command == "verify":
        check_running(current()[0] / "install/usb_cam", needed=True)
        print("[LIB_OK] 正在运行的进程已加载本包的修复库。", flush=True)
    elif command == "no-tracker":
        no_conflict(tracker=True)
    elif command == "original":
        no_conflict()
        require(not any(str(WORK) in os.environ.get(k, "") for k in
                        ("AMENT_PREFIX_PATH", "LD_LIBRARY_PATH", "COLCON_PREFIX_PATH")),
                "当前终端手动加载过修复环境，请在全新终端回退。")
        print("使用原 V2 启动脚本，不加载修复库。")
    else:
        raise Blocked("请用 bash fix.sh help 查看支持的命令。")


if __name__ == "__main__":
    try:
        main(sys.argv[1])
    except (Blocked, OSError, ValueError, KeyError, ET.ParseError, subprocess.CalledProcessError) as exc:
        print(f"[STOP] {exc}", file=sys.stderr)
        sys.exit(2)
