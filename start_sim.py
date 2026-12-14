#!/usr/bin/env python3
"""RoboMaster 哨兵雷达仿真 —— 启动脚本 (只管启动/停止节点, 构建见 build.sh).

用法:
    python3 start_sim.py                     # 图形控制台 (默认, 推荐)
    python3 start_sim.py --gui               # 同上, 打开图形控制台
    python3 start_sim.py sim                 # 命令行: 只启动 Gazebo 仿真
    python3 start_sim.py slam                # 命令行: 仿真 + 点云转 Scan + SLAM 建图
    python3 start_sim.py nav  [地图yaml]     # 命令行: 仿真 + Nav2 导航 (默认 maps/sentry_map.yaml)
    python3 start_sim.py save [地图名]       # 命令行: 另开终端, 把当前 SLAM 地图保存到 maps/

图形界面与命令行两种方式共用同一套启动逻辑, 命令行用法示例:
    python3 start_sim.py slam                # 建图 (默认开启自动巡航, 哨兵自行移动)
    python3 start_sim.py slam --no-explore   # 建图但手动遥控 (另开终端 teleop_twist_keyboard)
    python3 start_sim.py save my_map         # 另开终端保存地图
    python3 start_sim.py nav maps/my_map.yaml

说明:
    仿真本身只发布点云 /livox/lidar, 没有 odom 和 /scan。
    slam/nav 模式下本脚本自动补齐:
      * pose -> odom 桥接 (用 /model/sentry_bot/pose 发布 odom->base_link 的 TF 与 /odom)
      * pointcloud_to_laserscan (/livox/lidar -> /scan)
    所需配置文件由 build.sh 生成, 本脚本不负责构建。
"""

import argparse
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

WS = Path(__file__).resolve().parent
CONFIG = WS / "config"
MAPS = WS / "maps"
ROS_SETUP = "/opt/ros/jazzy/setup.bash"
WS_SETUP = WS / "install" / "setup.bash"

PROCS = []


def log(msg):
    print(f"[start_sim] {msg}", flush=True)


def check_env():
    if not Path(ROS_SETUP).exists():
        log(f"错误: 找不到 ROS 环境 {ROS_SETUP}")
        sys.exit(1)
    if not WS_SETUP.exists():
        log(f"错误: 找不到工作空间环境 {WS_SETUP}, 请先运行 ./build.sh")
        sys.exit(1)


def check_configs(mode):
    need = {"slam": ["slam_toolbox.yaml", "pointcloud_to_laserscan.yaml"],
            "nav": ["nav2_params.yaml", "pointcloud_to_laserscan.yaml"]}.get(mode, [])
    for name in need:
        if not (CONFIG / name).exists():
            log(f"错误: 缺少配置 {CONFIG / name}, 请先运行 ./build.sh")
            sys.exit(1)


def shell_source_cmd(cmd):
    """在已 source ROS + 工作空间环境的 bash 里运行命令."""
    full = f"source {ROS_SETUP} && source {WS_SETUP} && {cmd}"
    p = subprocess.Popen(
        ["bash", "-c", full],
        cwd=str(WS),
        start_new_session=True,
    )
    PROCS.append(p)
    return p


def spawn(cmd, name):
    log(f"启动 {name}: {cmd}")
    return shell_source_cmd(cmd)


def cleanup(signum=None, frame=None):
    log("正在停止所有子进程 ...")
    for p in reversed(PROCS):
        if p.poll() is None:
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGINT)
            except (ProcessLookupError, PermissionError):
                pass
    time.sleep(1.5)
    for p in reversed(PROCS):
        if p.poll() is None:
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGTERM)
            except (ProcessLookupError, PermissionError):
                pass
    log("已全部停止")


def wait_all():
    signal.signal(signal.SIGINT, cleanup)
    signal.signal(signal.SIGTERM, cleanup)
    try:
        while any(p.poll() is None for p in PROCS):
            time.sleep(0.5)
    except KeyboardInterrupt:
        cleanup()
    for p in PROCS:
        if p.poll() is not None and p.poll() != 0:
            log(f"注意: 有子进程以退出码 {p.poll()} 结束")


def start_simulator():
    spawn("ros2 launch rm_sim_26 rmuc_2025_sim.launch.py", "Gazebo 仿真")
    time.sleep(5)  # 等 Gazebo 与桥接起来


def start_teleop():
    if not sys.stdin.isatty():
        log("跳过键盘遥控 (当前无交互终端); 可另开终端运行: "
            "ros2 run teleop_twist_keyboard teleop_twist_keyboard")
        return
    spawn("ros2 run teleop_twist_keyboard teleop_twist_keyboard", "键盘遥控")


def start_odom_bridge():
    spawn("ros2 run rm_sim_26 pose_to_odom.py", "pose->odom 桥接")


def start_scan():
    cfg = CONFIG / "pointcloud_to_laserscan.yaml"
    spawn(
        f"ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node "
        f"--ros-args --params-file {cfg} "
        f"-r cloud_in:=/livox/lidar -r scan:=/scan",
        "点云转 Scan",
    )


def start_slam():
    cfg = CONFIG / "slam_toolbox.yaml"
    spawn(
        f"ros2 launch slam_toolbox online_async_launch.py "
        f"slam_params_file:={cfg} use_sim_time:=true",
        "SLAM 建图",
    )


def start_nav2(map_file):
    if not Path(map_file).exists():
        log(f"错误: 地图文件不存在 {map_file}")
        log("请先用 slam 模式建图, 再执行: python3 start_sim.py save 地图名")
        sys.exit(1)
    cfg = CONFIG / "nav2_params.yaml"
    params = f"params_file:={cfg}" if cfg.exists() else ""
    spawn(
        f"ros2 launch nav2_bringup navigation_launch.py "
        f"map:={map_file} use_sim_time:=true {params}",
        "Nav2 导航",
    )


def main():
    parser = argparse.ArgumentParser(
        description="RoboMaster 哨兵雷达仿真启动脚本",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument(
        "mode",
        nargs="?",
        choices=["sim", "slam", "nav", "save", "gui"],
        help="sim=纯仿真, slam=建图, nav=导航, save=保存地图, gui=图形界面; 省略时默认打开图形界面",
    )
    parser.add_argument("map", nargs="?", help="nav 模式的地图 yaml 路径; save 模式的地图名")
    parser.add_argument("--gui", "-g", action="store_true", help="打开图形控制台 (等价于 gui 模式)")
    parser.add_argument("--no-explore", action="store_true",
                        help="slam 建图时不自动巡航 (改用手动遥控 /cmd_vel)")
    args = parser.parse_args()

    if args.gui or args.mode in ("gui", None):
        if args.mode is None and not args.gui:
            log("未指定模式，默认打开图形控制台（命令行用法见 --help）")
        # 让 GUI 复用本模块作为 core, 避免 start_sim 被重复导入成两个实例
        sys.modules.setdefault("start_sim", sys.modules["__main__"])
        try:
            from start_sim_gui import main as gui_main
        except ImportError as exc:
            log(f"图形界面依赖缺失: {exc}")
            log("可执行 sudo apt install python3-pyqt5 安装, 或改用命令行: python3 start_sim.py sim")
            sys.exit(1)
        gui_main()
        return

    check_env()
    check_configs(args.mode)

    if args.mode == "save":
        name = args.map or "sentry_map"
        MAPS.mkdir(exist_ok=True)
        out = MAPS / name
        cmd = (
            f"source {ROS_SETUP} && source {WS_SETUP} && "
            f"ros2 run nav2_map_server map_saver_cli -f {out} --ros-args -p use_sim_time:=true"
        )
        log(f"保存地图到 {out}.yaml / {out}.pgm (需 SLAM 正在运行)")
        subprocess.run(["bash", "-c", cmd], cwd=str(WS))
        return

    if args.mode == "sim":
        log("模式: 纯仿真")
        start_simulator()
        start_teleop()
    elif args.mode == "slam":
        log("模式: SLAM 建图")
        start_simulator()
        start_odom_bridge()
        start_scan()
        time.sleep(2)
        start_slam()
        if not args.no_explore:
            spawn("ros2 run rm_sim_26 auto_explore.py", "自动巡航")
            log("自动巡航已开启: 哨兵会边走边转建图; 手动遥控请加 --no-explore")
        start_teleop()
        log("建图进行中。跑完后另开终端执行: python3 start_sim.py save 地图名")
    elif args.mode == "nav":
        map_file = args.map or str(MAPS / "sentry_map.yaml")
        log(f"模式: Nav2 导航 (地图: {map_file})")
        start_simulator()
        start_odom_bridge()
        start_scan()
        time.sleep(2)
        start_nav2(map_file)
        start_teleop()

    log("全部启动。按 Ctrl+C 统一停止。")
    wait_all()


if __name__ == "__main__":
    main()
