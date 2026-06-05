#!/usr/bin/env bash
# ─────────────────────────────────────────────────────────────────────────────
# launch_grasp.sh
# 启动 AnyGrasp 真机抓取主控节点（ROS2 环境）
#
# 用法：
#   bash launch_grasp.sh                   # 交互式（推理后确认再执行）
#   bash launch_grasp.sh --dry-run         # 只推理+变换，不动臂
#   bash launch_grasp.sh --no-confirm      # 直接执行最优抓取
#   bash launch_grasp.sh --config /path    # 指定配置目录
# ─────────────────────────────────────────────────────────────────────────────

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ── ROS2 环境 ──────────────────────────────────────────────────────────────
ROS2_SETUP="/opt/ros/humble/setup.bash"
if [ ! -f "${ROS2_SETUP}" ]; then
    echo "[Error] 找不到 ROS2 setup.bash: ${ROS2_SETUP}"
    echo "  如果使用其他 ROS2 版本（如 Foxy/Iron），请修改本脚本中的 ROS2_SETUP"
    exit 1
fi
source "${ROS2_SETUP}"

# ── Franka ROS2 工作空间（如有，source 此处）─────────────────────────────
# 如果 franka_ros2 安装在自定义工作空间，取消注释并修改路径：
# source /home/xzl/franka_ros2_ws/install/setup.bash

# ── vlm_nbv 工作空间（如果需要用到其中依赖，取消注释）──────────────────
# source /home/data/xzl/vlm_nbv/install/setup.bash

# ── 目标分割依赖（GroundingDINO + SAM，来自 vlm_nbv venv）──────────────────
VLM_NBV_ROOT="/home/data/xzl/vlm_nbv"
VLM_VENV_SITE="/home/data/xzl/vlm_nbv/venv/lib/python3.10/site-packages"
if [ -d "${VLM_VENV_SITE}" ]; then
    export VLM_NBV_ROOT="${VLM_NBV_ROOT}"
    export PYTHONPATH="${VLM_VENV_SITE}:${VLM_NBV_ROOT}/src:${PYTHONPATH}"
fi

echo "============================================================"
echo " AnyGrasp 真机抓取节点启动"
echo " 工作目录: ${SCRIPT_DIR}"
echo " 参数: $*"
echo "============================================================"

cd "${SCRIPT_DIR}"
exec python3 robot_grasp.py "$@"
