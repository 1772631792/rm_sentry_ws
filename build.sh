#!/usr/bin/env bash
# RoboMaster 哨兵仿真 —— 编译脚本
# 职责: 检查环境 -> 安装依赖 -> 生成运行配置 -> colcon build
# 用法: ./build.sh
set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP="/opt/ros/jazzy/setup.bash"
CONFIG="$WS/config"
MAPS="$WS/maps"

echo "[build] 工作空间: $WS"

if [ ! -f "$ROS_SETUP" ]; then
    echo "[build] 错误: 找不到 ROS 环境 $ROS_SETUP"
    exit 1
fi
# shellcheck disable=SC1090
source "$ROS_SETUP"
echo "[build] ROS_DISTRO=$ROS_DISTRO"

# 1. 安装 rosdep 声明的依赖 (失败不致命, 多数已装)
if command -v rosdep >/dev/null 2>&1; then
    echo "[build] 检查/安装源码依赖 ..."
    rosdep install -r --from-paths "$WS/src" --ignore-src --rosdistro "$ROS_DISTRO" -y \
        || echo "[build] 警告: rosdep 未全部成功, 继续构建"
else
    echo "[build] 跳过 rosdep (未安装)"
fi

# 2. 生成运行期配置 (scan 转换 / slam / nav2)
mkdir -p "$CONFIG" "$MAPS"
python3 - "$CONFIG" <<'PY'
import sys
from pathlib import Path

config = Path(sys.argv[1])

scan = config / "pointcloud_to_laserscan.yaml"
if not scan.exists():
    scan.write_text("""pointcloud_to_laserscan_node:
  ros__parameters:
    use_sim_time: true
    target_frame: base_link
    transform_tolerance: 0.05
    min_height: -0.30
    max_height: 0.35
    angle_min: -3.14159
    angle_max: 3.14159
    angle_increment: 0.0087
    range_min: 0.15
    range_max: 30.0
    scan_time: 0.1
    inf_epsilon: 1.0
""", encoding="utf-8")
    print("[build] 已生成", scan)

slam = config / "slam_toolbox.yaml"
if not slam.exists():
    slam.write_text("""slam_toolbox:
  ros__parameters:
    use_sim_time: true
    odom_frame: odom
    map_frame: map
    base_frame: base_link
    scan_topic: /scan
    mode: mapping
    debug_logging: false
    throttle_scans: 1
    transform_timeout: 0.2
    minimum_travel_distance: 0.1
    minimum_travel_heading: 0.1
    scan_buffer_size: 20
    scan_buffer_maximum_scan_distance: 10.0
    link_match_minimum_response_fine: 0.1
    link_scan_maximum_distance: 5.0
    loop_search_maximum_distance: 3.0
    do_loop_closing: true
    loop_match_minimum_chain_size: 3
    loop_match_maximum_variance_coarse: 3.0
    loop_match_minimum_response_coarse: 0.35
    loop_match_minimum_response_fine: 0.45
    correlation_search_space_dimension: 0.5
    correlation_search_space_resolution: 0.01
    correlation_search_space_smear_deviation: 0.1
    distance_variance_penalty: 0.3
    angle_variance_penalty: 0.3
    fine_search_angle_offset: 0.00349
    coarse_search_angle_offset: 0.349
    coarse_angle_resolution: 0.0349
    minimum_angle_penalty: 0.9
    minimum_distance_penalty: 0.5
    use_response_expansion: true
""", encoding="utf-8")
    print("[build] 已生成", slam)

nav = config / "nav2_params.yaml"
default_nav = Path("/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml")
if not nav.exists() and default_nav.exists():
    text = default_nav.read_text(encoding="utf-8")
    text = text.replace("use_sim_time: False", "use_sim_time: True")
    nav.write_text(text, encoding="utf-8")
    print("[build] 已生成", nav)
PY

# 3. 构建
echo "[build] 开始 colcon build ..."
cd "$WS"
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

echo "[build] 完成。图形界面: python3 start_sim.py (或 --gui); 命令行: python3 start_sim.py {sim|slam|nav|save}"
