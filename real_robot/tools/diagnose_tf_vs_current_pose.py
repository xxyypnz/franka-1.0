#!/usr/bin/env python3
"""
在真机 + ROS2 已运行时，对比：
  - TF: fr3_link0 → fr3_link8（或 camera.yaml 里 base_frame / ee_frame）
  - /franka_robot_state_broadcaster/current_pose

若两者差异明显（平移厘米级或旋转明显），说明用手眼链时不应用 current_pose 覆盖 TF。

用法（在已 source ROS2 与工作空间的终端）:
  python3 diagnose_tf_vs_current_pose.py
  python3 diagnose_tf_vs_current_pose.py --config ../config
"""
from __future__ import annotations

import argparse
import gc
import sys
import time
from pathlib import Path

import numpy as np

# 与 robot_grasp 中 quaternion_to_matrix 一致
def quaternion_to_matrix(w: float, x: float, y: float, z: float) -> np.ndarray:
    mat = np.eye(4)
    mat[0, 0] = 1 - 2 * (y * y + z * z)
    mat[0, 1] = 2 * (x * y - z * w)
    mat[0, 2] = 2 * (x * z + y * w)
    mat[1, 0] = 2 * (x * y + z * w)
    mat[1, 1] = 1 - 2 * (x * x + z * z)
    mat[1, 2] = 2 * (y * z - x * w)
    mat[2, 0] = 2 * (x * z - y * w)
    mat[2, 1] = 2 * (y * z + x * w)
    mat[2, 2] = 1 - 2 * (x * x + y * y)
    return mat


def transform_stamped_to_matrix(ts) -> np.ndarray:
    t = ts.transform.translation
    q = ts.transform.rotation
    mat = quaternion_to_matrix(q.w, q.x, q.y, q.z)
    mat[0, 3] = t.x
    mat[1, 3] = t.y
    mat[2, 3] = t.z
    return mat


def rot_angle_error_deg(R_a: np.ndarray, R_b: np.ndarray) -> float:
    R = R_a.T @ R_b
    tr = np.clip((np.trace(R) - 1.0) * 0.5, -1.0, 1.0)
    return float(np.rad2deg(np.arccos(tr)))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", type=str, default=str(Path(__file__).resolve().parent.parent / "config"))
    args = ap.parse_args()

    try:
        import yaml
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import PoseStamped
        import tf2_ros
    except ImportError as e:
        print(f"缺少依赖: {e}\n请先 source /opt/ros/humble/setup.bash 并安装依赖。")
        return 1

    cfg_path = Path(args.config) / "camera.yaml"
    raw = yaml.safe_load(cfg_path.read_text())
    robot = raw.get("robot", {})
    base = robot.get("base_frame", "fr3_link0")
    ee = robot.get("ee_frame", "fr3_link8")

    rclpy.init()
    node = Node("diagnose_tf_vs_pose")
    buf = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buf, node, spin_thread=True)

    pose_msg: list[PoseStamped | None] = [None]

    def cb(msg: PoseStamped):
        pose_msg[0] = msg

    sub = node.create_subscription(
        PoseStamped,
        "/franka_robot_state_broadcaster/current_pose",
        cb,
        10,
    )

    print(f"base_frame={base} ee_frame={ee}")
    print("等待 TF 与 current_pose（最多 15s）…")

    T_tf = None
    T_pose = None
    for _ in range(150):
        rclpy.spin_once(node, timeout_sec=0.05)
        try:
            ts = buf.lookup_transform(base, ee, rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=0.2))
            T_tf = transform_stamped_to_matrix(ts)
        except Exception:
            pass
        if pose_msg[0] is not None:
            ps = pose_msg[0]
            fid = (ps.header.frame_id or "").strip()
            if fid in ("base", "fr3_link0", base):
                p = ps.pose.position
                q = ps.pose.orientation
                T = quaternion_to_matrix(float(q.w), float(q.x), float(q.y), float(q.z))
                T[0, 3] = float(p.x)
                T[1, 3] = float(p.y)
                T[2, 3] = float(p.z)
                T_pose = T
        if T_tf is not None and T_pose is not None:
            break
        time.sleep(0.05)

    def _shutdown():
        try:
            sub.destroy()
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass

    if T_tf is None:
        print(f"错误: 无法从 TF 获取 {base}→{ee}。请确认 TF 树已发布。")
        _shutdown()
        return 2

    if T_pose is None:
        print("错误: 未收到 /franka_robot_state_broadcaster/current_pose（或 frame_id 不是 base/fr3_link0）。")
        _shutdown()
        return 3

    dt = T_pose[:3, 3] - T_tf[:3, 3]
    dist = float(np.linalg.norm(dt))
    ang = rot_angle_error_deg(T_tf[:3, :3], T_pose[:3, :3])

    print("\n── 对比结果 ──")
    print(f"平移差 ||t_pose - t_tf|| = {dist*1000:.2f} mm")
    print(f"旋转差（近似）           = {ang:.3f} deg")
    print(f"Δt (pose - tf) m = [{dt[0]:.5f}, {dt[1]:.5f}, {dt[2]:.5f}]")

    if dist > 0.02 or ang > 2.0:
        print(
            "\n结论: 驱动 current_pose 与 TF 的 fr3_link0→fr3_link8 差异较大。\n"
            "      手眼若相对 link8 标定，请保持 camera.yaml 中\n"
            "      use_current_pose_for_hand_eye_transform: false（仅用 TF）。"
        )
    else:
        print("\n结论: 两者接近，用 TF 或 current_pose 对手眼链影响应较小。")

    # 先停 TF listener 线程，避免 shutdown 时子线程抛 ExternalShutdownException
    try:
        listener.unregister()
    except Exception:
        pass
    gc.collect()
    time.sleep(0.05)
    _shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
