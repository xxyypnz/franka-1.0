#!/usr/bin/env bash
# ─────────────────────────────────────────────────────────────────────────────
# launch_server.sh
# 启动 AnyGrasp ZMQ 推理服务（在 anygrasp11 conda 环境中运行）
#
# 用法：
#   bash launch_server.sh                   # 默认端口 5560
#   bash launch_server.sh --port 5561       # 自定义端口
#   bash launch_server.sh --top-down        # 只输出俯抓姿态
# ─────────────────────────────────────────────────────────────────────────────

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ANYGRASP_ENV="anygrasp11"
PYTHON_BIN="/home/xzl/anaconda3/envs/${ANYGRASP_ENV}/bin/python"

# 检查 Python 解释器存在
if [ ! -f "${PYTHON_BIN}" ]; then
    echo "[Error] 找不到 conda 环境 ${ANYGRASP_ENV} 的 Python: ${PYTHON_BIN}"
    echo "  请确认 anygrasp11 conda 环境已创建，或修改本脚本中的 PYTHON_BIN"
    exit 1
fi

# 检查 .so 库是否就位（给出提示，不强制退出）
GRASP_DET_DIR="${SCRIPT_DIR}/../grasp_detection"
if [ ! -f "${GRASP_DET_DIR}/gsnet.so" ]; then
    echo "[Warning] 未找到 ${GRASP_DET_DIR}/gsnet.so"
    echo "  请先复制对应 Python 版本的 .so 文件（以 Python 3.10 为例）："
    echo "    cd ${GRASP_DET_DIR}"
    echo "    cp gsnet_versions/gsnet.cpython-310-x86_64-linux-gnu.so gsnet.so"
    echo "    cp ../license_registration/lib_cxx_versions/lib_cxx.cpython-310-x86_64-linux-gnu.so lib_cxx.so"
fi

echo "============================================================"
echo " AnyGrasp 推理服务启动"
echo " Python: ${PYTHON_BIN}"
echo " 脚本:   ${SCRIPT_DIR}/anygrasp_server.py"
echo " 参数:   $*"
echo "============================================================"

export PYTHONNOUSERSITE=1
export OMP_NUM_THREADS=8

exec "${PYTHON_BIN}" "${SCRIPT_DIR}/anygrasp_server.py" "$@"
