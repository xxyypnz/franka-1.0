#!/usr/bin/env python3
"""
AnyGrasp ZMQ 推理服务

运行环境：anygrasp11 conda 环境（含 gsnet、torch、open3d 等）
启动方式：见 launch_server.sh

协议：ZMQ REQ/REP（pickle 序列化）
  请求：{'points': np.ndarray (N,3) float32,
         'colors': np.ndarray (N,3) float32,
         'lims':   [xmin, xmax, ymin, ymax, zmin, zmax]}
  响应：{'grasps': [{'translation':    [x, y, z],
                      'rotation_matrix': [[...], [...], [...]],
                      'width':           float,
                      'score':           float}, ...],
          'error': str | None}
"""

import argparse
import os
import pickle
import sys
import time
import traceback

import numpy as np

# ── 路径设置：gsnet 在 grasp_detection/ 目录 ──────────────────────────────────
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
GRASP_DETECTION_DIR = os.path.join(SCRIPT_DIR, '..', 'grasp_detection')
GRASP_DETECTION_DIR = os.path.realpath(GRASP_DETECTION_DIR)

if GRASP_DETECTION_DIR not in sys.path:
    sys.path.insert(0, GRASP_DETECTION_DIR)

# 必须先 chdir 到 grasp_detection/，让 gsnet 能找到 license/ 和 lib_cxx.so
os.chdir(GRASP_DETECTION_DIR)

import zmq

try:
    from gsnet import AnyGrasp
except ImportError as e:
    print(f"[Error] 无法导入 gsnet：{e}")
    print(f"  请确认：")
    print(f"  1) 已激活 anygrasp11 conda 环境")
    print(f"  2) gsnet.so 和 lib_cxx.so 已复制到 {GRASP_DETECTION_DIR}/")
    print(f"     cp gsnet_versions/gsnet.cpython-310-x86_64-linux-gnu.so gsnet.so")
    print(f"     cp ../license_registration/lib_cxx_versions/lib_cxx.cpython-310-x86_64-linux-gnu.so lib_cxx.so")
    sys.exit(1)


def parse_args():
    parser = argparse.ArgumentParser(description='AnyGrasp ZMQ 推理服务')
    parser.add_argument('--port', type=int, default=5560,
                        help='ZMQ 监听端口（默认 5560）')
    parser.add_argument('--checkpoint', type=str,
                        default='log/checkpoint_detection.tar',
                        help='模型权重路径（相对于 grasp_detection/）')
    parser.add_argument('--max-gripper-width', type=float, default=0.08,
                        help='最大夹爪宽度，米（默认 0.08）')
    parser.add_argument('--gripper-height', type=float, default=0.03,
                        help='夹爪高度，米（默认 0.03）')
    parser.add_argument('--top-k', type=int, default=50,
                        help='返回最多 top_k 个抓取（默认 50）')
    parser.add_argument('--top-down', action='store_true',
                        help='只返回俯抓姿态')
    return parser.parse_args()


def load_model(args) -> 'AnyGrasp':
    """加载 AnyGrasp 模型并返回实例。"""
    cfgs = argparse.Namespace(
        checkpoint_path=args.checkpoint,
        max_gripper_width=max(0.0, min(0.1, args.max_gripper_width)),
        gripper_height=args.gripper_height,
        top_down_grasp=args.top_down,
        debug=False,
    )
    print(f"[Server] 正在加载 AnyGrasp 模型: {args.checkpoint}")
    t0 = time.time()
    model = AnyGrasp(cfgs)
    model.load_net()
    print(f"[Server] 模型加载完成 ({time.time()-t0:.1f}s)")
    return model


def run_inference(model, points: np.ndarray, colors: np.ndarray,
                  lims: list, top_k: int) -> list:
    """
    调用 AnyGrasp 推理，返回最多 top_k 个抓取字典列表。

    Args:
        model:  已加载的 AnyGrasp 实例
        points: (N, 3) float32，相机坐标系，米
        colors: (N, 3) float32，RGB 归一化 [0, 1]
        lims:   [xmin, xmax, ymin, ymax, zmin, zmax]，相机系工作空间
        top_k:  最多返回的抓取数量

    Returns:
        抓取字典列表，每个字典含 translation, rotation_matrix, width, score
    """
    gg, _ = model.get_grasp(
        points,
        colors,
        lims=lims,
        apply_object_mask=True,
        dense_grasp=False,
        collision_detection=True,
    )

    if len(gg) == 0:
        return []

    gg = gg.nms().sort_by_score()
    gg_top = gg[:top_k]

    grasps = []
    for g in gg_top:
        grasps.append({
            'translation':    g.translation.tolist(),       # [x, y, z]
            'rotation_matrix': g.rotation_matrix.tolist(),  # [[...],[...],[...]]
            'width':           float(g.width),
            'score':           float(g.score),
        })
    return grasps


def main():
    args = parse_args()

    # ── 加载模型 ────────────────────────────────────────────────────────────────
    model = load_model(args)

    # ── 启动 ZMQ 服务 ────────────────────────────────────────────────────────────
    context = zmq.Context()
    socket = context.socket(zmq.REP)
    socket.bind(f"tcp://*:{args.port}")
    print(f"[Server] AnyGrasp 服务已就绪，监听 tcp://*:{args.port}")
    print(f"[Server] 按 Ctrl+C 退出")

    req_count = 0
    while True:
        try:
            # 阻塞等待请求
            raw = socket.recv()
            req_count += 1
            t_start = time.time()

            try:
                data = pickle.loads(raw)
            except Exception as e:
                socket.send(pickle.dumps({'grasps': [], 'error': f'反序列化失败: {e}'}))
                continue

            # 客户端探活包：仅校验服务可达，不触发推理
            if data.get('ping', False):
                socket.send(pickle.dumps({'pong': True, 'error': None}))
                continue

            points = np.asarray(data['points'], dtype=np.float32)
            colors = np.asarray(data['colors'], dtype=np.float32)
            lims   = data.get('lims', [-0.5, 0.5, -0.5, 0.5, 0.1, 1.5])

            print(f"[Server] 请求 #{req_count}: points={points.shape}, "
                  f"lims=[{', '.join(f'{v:.2f}' for v in lims)}]")

            if points.shape[0] == 0:
                socket.send(pickle.dumps({'grasps': [], 'error': '点云为空'}))
                continue

            grasps = run_inference(model, points, colors, lims, args.top_k)
            elapsed = time.time() - t_start

            print(f"[Server] 推理完成: {len(grasps)} 个抓取 ({elapsed:.2f}s)")
            if grasps:
                print(f"[Server] 最优抓取: score={grasps[0]['score']:.3f}, "
                      f"pos={grasps[0]['translation']}")

            socket.send(pickle.dumps({'grasps': grasps, 'error': None}))

        except KeyboardInterrupt:
            print("\n[Server] 收到中断信号，退出。")
            break
        except Exception as e:
            err_msg = f"推理异常: {e}\n{traceback.format_exc()}"
            print(f"[Server] {err_msg}")
            try:
                socket.send(pickle.dumps({'grasps': [], 'error': err_msg}))
            except Exception:
                pass

    socket.close()
    context.term()


if __name__ == '__main__':
    main()
