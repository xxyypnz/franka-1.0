#!/usr/bin/env python3
"""
AnyGrasp 真机抓取主控节点

运行环境：ROS2 环境（含 rclpy、moveit_msgs、franka_msgs、tf2_ros 等）
前置服务：anygrasp_server.py 须已在端口 5560 运行

流程：
  拍一帧 RGBD → 生成点云 → 发送给 AnyGrasp 服务 →
  坐标变换（相机系 → 基座系）→ 展示候选抓取 →
  用户确认 → 机械臂执行（开夹→预抓取→接近→闭夹→提升）

用法：
  python robot_grasp.py [--config CONFIG_DIR] [--dry-run] [--no-confirm]

  --dry-run      只推理 + 坐标变换，不执行机械臂（检查结果用）
  --no-confirm   跳过人工确认，直接执行最优抓取
  --config DIR   配置目录，默认 ./config
"""

import argparse
import os
import pickle
import sys
import uuid
import threading
import time
import traceback
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np
import yaml
import cv2

# ── ROS2 依赖 ─────────────────────────────────────────────────────────────────
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from geometry_msgs.msg import PoseStamped, Point
from sensor_msgs.msg import Image, CameraInfo, JointState
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA

from cv_bridge import CvBridge

import tf2_ros

from rclpy.duration import Duration

from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import (
    MotionPlanRequest, Constraints, PositionConstraint,
    OrientationConstraint, JointConstraint, BoundingVolume,
    RobotState,
)
from moveit_msgs.srv import GetCartesianPath
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

try:
    from franka_msgs.action import Grasp as GraspAction, Move as MoveAction
    FRANKA_GRIPPER_AVAILABLE = True
except ImportError:
    FRANKA_GRIPPER_AVAILABLE = False
    print("[警告] franka_msgs 不可用，夹爪将在模拟模式下运行")

import zmq


def _dispose_tf_listener_pair(listener, tf_node) -> None:
    """
    先停 TransformListener 的专用 executor 再 unregister/destroy node。
    若直接 rclpy.shutdown()，spin 线程会收到 ExternalShutdownException 并打印栈（流程已成功也会吓人）。
    """
    if listener is not None:
        ex = getattr(listener, 'executor', None)
        if ex is not None:
            try:
                ex.shutdown()
            except Exception:
                pass
        thr = getattr(listener, 'dedicated_listener_thread', None)
        if thr is not None and thr.is_alive():
            try:
                thr.join(timeout=3.0)
            except Exception:
                pass
        try:
            listener.unregister()
        except Exception:
            pass
    if tf_node is not None:
        try:
            tf_node.destroy_node()
        except Exception:
            pass


# ═══════════════════════════════════════════════════════════════════════════════
# 工具函数：四元数 ↔ 旋转矩阵
# ═══════════════════════════════════════════════════════════════════════════════

def quaternion_to_matrix(w: float, x: float, y: float, z: float) -> np.ndarray:
    """单位四元数 (w, x, y, z) → 4×4 旋转矩阵。"""
    mat = np.eye(4)
    mat[0, 0] = 1 - 2*(y*y + z*z)
    mat[0, 1] = 2*(x*y - z*w)
    mat[0, 2] = 2*(x*z + y*w)
    mat[1, 0] = 2*(x*y + z*w)
    mat[1, 1] = 1 - 2*(x*x + z*z)
    mat[1, 2] = 2*(y*z - x*w)
    mat[2, 0] = 2*(x*z - y*w)
    mat[2, 1] = 2*(y*z + x*w)
    mat[2, 2] = 1 - 2*(x*x + y*y)
    return mat


def matrix_to_quaternion(mat: np.ndarray) -> Tuple[float, float, float, float]:
    """4×4 旋转矩阵 → (w, x, y, z) 四元数。"""
    R = mat[:3, :3]
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return (w, x, y, z)


def transform_stamped_to_matrix(ts) -> np.ndarray:
    """TransformStamped → 4×4 齐次矩阵。"""
    t = ts.transform.translation
    q = ts.transform.rotation
    mat = quaternion_to_matrix(q.w, q.x, q.y, q.z)
    mat[0, 3] = t.x
    mat[1, 3] = t.y
    mat[2, 3] = t.z
    return mat


# ═══════════════════════════════════════════════════════════════════════════════
# 配置加载
# ═══════════════════════════════════════════════════════════════════════════════

def load_config(config_dir: str) -> dict:
    """从 config/camera.yaml 加载所有配置，返回扁平化字典。"""
    yaml_path = Path(config_dir) / 'camera.yaml'
    if not yaml_path.exists():
        raise FileNotFoundError(f"配置文件不存在: {yaml_path}")
    with open(yaml_path) as f:
        raw = yaml.safe_load(f)

    # 可选安全配置（速度上限等）
    safety_path = Path(config_dir) / 'safety.yaml'
    if safety_path.exists():
        with open(safety_path) as f:
            safety_raw = yaml.safe_load(f) or {}
    else:
        safety_raw = {}

    cam    = raw.get('camera', {})
    calib  = raw.get('hand_eye_calibration', {})
    grasp  = raw.get('grasp', {})
    wsb    = raw.get('workspace_base', {})
    robot  = raw.get('robot', {})
    safety = safety_raw.get('safety', {})
    motion_limits = safety.get('motion_limits', {})
    approach_limits = safety.get('approach_limits', {})

    # 手眼标定矩阵
    flat = calib.get('T_ee_cam') or calib.get('Tee_cam')
    if flat is None:
        print("[Config] 未找到 T_ee_cam，使用单位矩阵（请先完成手眼标定！）")
        T_ee_cam = np.eye(4)
    else:
        T_ee_cam = np.array(flat, dtype=np.float64)
        if T_ee_cam.shape == (16,):
            T_ee_cam = T_ee_cam.reshape(4, 4)
        if calib.get('use_inverse', False):
            T_ee_cam = np.linalg.inv(T_ee_cam)
            print("[Config] use_inverse=true，已取逆得到 T_ee_cam")

    return {
        # 相机话题
        'color_topic':      cam.get('color_topic',      '/camera/camera/color/image_raw'),
        'depth_topic':      cam.get('depth_topic',      '/camera/camera/depth/image_rect_raw'),
        'color_info_topic': cam.get('color_info_topic', '/camera/camera/color/camera_info'),
        'depth_info_topic': cam.get('depth_info_topic', '/camera/camera/depth/camera_info'),
        'min_depth':        cam.get('min_depth', 0.05),
        'max_depth':        cam.get('max_depth', 1.50),
        # uint16 深度：米 = raw * 系数（D435 常见 0.001）；键名可为 depth_scale_mm_to_m 或 depth_scale
        'depth_scale_mm_to_m': float(
            cam.get('depth_scale_mm_to_m', cam.get('depth_scale', 0.001))
        ),
        # 手眼标定
        'T_ee_cam': T_ee_cam,
        # AnyGrasp 参数
        'workspace_cam':    grasp.get('workspace_cam', [-0.4, 0.4, -0.4, 0.4, 0.05, 1.2]),
        'zmq_port':         grasp.get('zmq_port', 5560),
        'zmq_timeout_ms':   grasp.get('zmq_timeout_ms', 30000),
        'top_k':                    grasp.get('top_k', 5),
        'max_approach_tilt_deg':    grasp.get('max_approach_tilt_deg', 90.0),
        'pre_grasp_offset': grasp.get('pre_grasp_offset', 0.10),
        'lift_height':      grasp.get('lift_height', 0.15),
        'grasp_width':      grasp.get('grasp_width', 0.00),
        'grasp_force':      grasp.get('grasp_force', 30.0),
        # 变换到基座后、对抓取点平移的微调 [dx,dy,dz]（米），用于排查系统性偏差
        'grasp_position_correction_base': np.array(
            grasp.get('grasp_position_correction_base', [0.0, 0.0, 0.0]),
            dtype=np.float64,
        ).reshape(3),
        # 基座系工作空间
        'ws_x_min': wsb.get('x_min', 0.10), 'ws_x_max': wsb.get('x_max', 0.85),
        'ws_y_min': wsb.get('y_min', -0.55), 'ws_y_max': wsb.get('y_max',  0.55),
        'ws_z_min': wsb.get('z_min',  0.00), 'ws_z_max': wsb.get('z_max',  0.80),
        # 机器人
        'robot_ip':            robot.get('robot_ip', '172.16.0.2'),
        'base_frame':          robot.get('base_frame', 'fr3_link0'),
        'ee_frame':            robot.get('ee_frame', 'fr3_link8'),
        'move_group':          robot.get('move_group', 'fr3_arm'),
        'velocity_scaling':    robot.get('velocity_scaling', 0.05),
        'accel_scaling':       robot.get('acceleration_scaling', 0.05),
        'max_velocity_scaling': motion_limits.get('max_velocity_scaling', 0.12),
        'max_accel_scaling': motion_limits.get('max_acceleration_scaling', 0.12),
        'approach_velocity_scaling': approach_limits.get('max_velocity_scaling', 0.02),
        'home_joints':         robot.get('home_joints',
                                         [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]),
        'tcp_offset':          robot.get('tcp_offset', 0.11),
        # MoveIt 规划连杆 vs 网络输出的 TCP 帧（见 camera.yaml 注释）
        'tcp_frame':           robot.get('tcp_frame', 'fr3_hand_tcp'),
        # 预抓取最低安全高度（fr3_link8 低于此值时拒绝执行，单位米）
        'min_pregrasp_link8_z': robot.get('min_pregrasp_link8_z', 0.30),
        # 手眼链 T_base_cam = T_base_ee @ T_ee_cam 中 T_base_ee 的来源。
        # False（默认）：仅用 TF 的 base_frame→ee_frame，与当前 T_ee_cam 语义一致。
        # True：用 /franka_robot_state_broadcaster/current_pose（若与 ee_frame 不一致会导致系统性偏差）。
        'use_current_pose_for_hand_eye_transform': robot.get(
            'use_current_pose_for_hand_eye_transform', False),
        # TF 查询 T_base_ee 时依次尝试的基座帧（手眼 T_ee_cam 相对 ee_frame，与 TCP 无关）
        'base_frame_tf_candidates': robot.get('base_frame_tf_candidates'),
    }


# ═══════════════════════════════════════════════════════════════════════════════
# 相机数据订阅
# ═══════════════════════════════════════════════════════════════════════════════

@dataclass
class RGBDFrame:
    color:   np.ndarray   # (H, W, 3) uint8
    depth:   np.ndarray   # (H, W) float32，单位米
    K:       np.ndarray   # (3, 3) 内参矩阵


class CameraSubscriber:
    """订阅 RealSense 相机话题，提供同步 RGBD 帧。"""

    def __init__(self, node: Node, cfg: dict):
        self._lock = threading.Lock()
        self._color: Optional[np.ndarray] = None
        self._depth: Optional[np.ndarray] = None
        self._K:     Optional[np.ndarray] = None
        self._color_ts = 0.0
        self._depth_ts = 0.0
        self._last_sync_warn_ts = 0.0
        self._bridge = CvBridge()
        self._min_depth = cfg['min_depth']
        self._max_depth = cfg['max_depth']
        self._depth_scale_mm_to_m = float(
            cfg.get('depth_scale_mm_to_m', cfg.get('depth_scale', 0.001))
        )

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        # 必须保存 Subscription 引用；否则 Python 可能回收对象，导致订阅失效。
        self._sub_color = node.create_subscription(
            Image, cfg['color_topic'], self._cb_color, sensor_qos
        )
        self._sub_depth = node.create_subscription(
            Image, cfg['depth_topic'], self._cb_depth, sensor_qos
        )
        self._sub_color_info = node.create_subscription(
            CameraInfo, cfg['color_info_topic'], self._cb_color_info, sensor_qos
        )
        self._sub_depth_info = node.create_subscription(
            CameraInfo, cfg['depth_info_topic'], self._cb_depth_info, sensor_qos
        )
        node.get_logger().info(
            f"订阅相机话题:\n"
            f"  彩色: {cfg['color_topic']}\n"
            f"  深度: {cfg['depth_topic']}"
        )

    def _cb_color(self, msg: Image):
        try:
            img = self._bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
            with self._lock:
                self._color = img.copy()
                self._color_ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        except Exception as e:
            print(f"[Camera] 彩色回调异常: {e}")

    def _cb_depth(self, msg: Image):
        try:
            depth_raw = self._bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            # D435 常见深度编码: uint16(mm) 或 float32(m)
            if depth_raw.dtype == np.uint16:
                depth_m = depth_raw.astype(np.float32) * self._depth_scale_mm_to_m
            else:
                depth_m = depth_raw.astype(np.float32)
            with self._lock:
                self._depth = depth_m
                self._depth_ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        except Exception as e:
            print(f"[Camera] 深度回调异常: {e}")

    def _cb_color_info(self, msg: CameraInfo):
        K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        with self._lock:
            # 深度内参优先；若暂未收到深度内参，则先用彩色内参兜底
            if self._K is None:
                self._K = K

    def _cb_depth_info(self, msg: CameraInfo):
        K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        with self._lock:
            self._K = K

    def get_frame(self, timeout: float = 5.0) -> Optional[RGBDFrame]:
        """等待并返回一帧同步 RGBD 数据。"""
        # 非阻塞模式：timeout<=0 时只检查一次当前缓存。
        if timeout <= 0:
            with self._lock:
                if (self._color is not None and
                        self._depth is not None and
                        self._K is not None):
                    return RGBDFrame(
                        color=self._color.copy(),
                        depth=self._depth.copy(),
                        K=self._K.copy(),
                    )
            return None

        deadline = time.time() + timeout
        while time.time() < deadline:
            with self._lock:
                if (self._color is not None and
                        self._depth is not None and
                        self._K is not None):
                    dt = abs(self._color_ts - self._depth_ts)
                    if dt < 0.2:  # 时间戳差距 < 200ms 视为同步
                        return RGBDFrame(
                            color=self._color.copy(),
                            depth=self._depth.copy(),
                            K=self._K.copy(),
                        )
                    # 某些驱动时间戳抖动较大，放宽到 1s 先保证流程可运行
                    if dt < 1.0:
                        now = time.time()
                        if now - self._last_sync_warn_ts > 2.0:
                            print(f"[Camera] 警告：彩色/深度时间戳差 {dt:.3f}s，使用最近帧继续")
                            self._last_sync_warn_ts = now
                        return RGBDFrame(
                            color=self._color.copy(),
                            depth=self._depth.copy(),
                            K=self._K.copy(),
                        )
            time.sleep(0.05)
        return None


# ═══════════════════════════════════════════════════════════════════════════════
# AnyGrasp ZMQ 客户端
# ═══════════════════════════════════════════════════════════════════════════════

@dataclass
class GraspCandidate:
    translation:     np.ndarray   # (3,)，相机系，米
    rotation_matrix: np.ndarray   # (3, 3)
    width:           float
    score:           float

    @property
    def grasp_matrix_cam(self) -> np.ndarray:
        """4×4 齐次变换矩阵（相机系）。"""
        mat = np.eye(4)
        mat[:3, :3] = self.rotation_matrix
        mat[:3, 3]  = self.translation
        return mat


class TargetMaskSelector:
    """基于 GroundingDINO + SAM 的文本目标掩码生成器。"""

    def __init__(self, vlm_nbv_root: str, device: Optional[str] = None):
        self.vlm_nbv_root = str(Path(vlm_nbv_root).expanduser())
        self.device = device or ('cuda' if self._has_cuda() else 'cpu')
        self.detector = None
        self.segmenter = None
        self._init_ok = False
        self._init_modules()

    @staticmethod
    def _has_cuda() -> bool:
        try:
            import torch
            return bool(torch.cuda.is_available())
        except Exception:
            return False

    def _init_modules(self):
        try:
            src_dir = str(Path(self.vlm_nbv_root) / 'src')
            if src_dir not in sys.path:
                sys.path.insert(0, src_dir)
            # 复用 vlm_nbv 的 venv 依赖（torch / groundingdino / segment_anything）
            venv_lib = Path(self.vlm_nbv_root) / 'venv' / 'lib'
            if venv_lib.exists():
                for py_dir in sorted(venv_lib.glob('python*/site-packages')):
                    p = str(py_dir)
                    if p not in sys.path:
                        sys.path.insert(0, p)
            os.environ.setdefault("VLM_NBV_ROOT", self.vlm_nbv_root)

            from vlm_nbv.detection_node import GroundingDINODetector
            from vlm_nbv.segmentation_node import SAMSegmenter

            self.detector = GroundingDINODetector(
                device=self.device,
                box_threshold=0.30,
                text_threshold=0.20,
            )
            self.segmenter = SAMSegmenter(
                model_type="vit_h",
                checkpoint_path=str(Path(self.vlm_nbv_root) / 'models' / 'sam' / 'sam_vit_h_4b8939.pth'),
                device=self.device,
            )
            self._init_ok = True
        except Exception as e:
            print(f"[Mask] 初始化 GroundingDINO/SAM 失败: {e}")
            self._init_ok = False

    def is_ready(self) -> bool:
        return self._init_ok and self.detector is not None and self.segmenter is not None

    def build_mask(self, image_rgb: np.ndarray, target_text: str) -> Tuple[Optional[np.ndarray], Optional[Tuple[int, int, int, int]], str]:
        """
        输入 RGB 图与目标文本，返回 (mask, bbox, message)。
        mask 为 bool(H,W)，bbox 为检测框。
        """
        if not self.is_ready():
            return None, None, "分割模块未就绪"

        prompt = target_text.strip()
        if not prompt:
            return None, None, "目标文本为空"
        if not prompt.endswith('.'):
            prompt = prompt + '.'

        dets = self.detector.detect(image_rgb, prompt)
        if not dets:
            return None, None, f"GroundingDINO 未检出目标: {target_text}"

        # 与 vlm_nbv 类似：优先大目标，兼顾置信度
        best = max(dets, key=lambda d: (d.area, d.confidence))
        self.segmenter.set_image(image_rgb)
        seg = self.segmenter.segment_box(best.bbox)
        if seg is None or seg.mask is None or int(seg.area) <= 0:
            return None, best.bbox, f"SAM 分割失败: {target_text}"
        return seg.mask.astype(bool), best.bbox, "ok"


def filter_grasps_by_mask(
    grasps_cam: List[GraspCandidate],
    mask: np.ndarray,
    K: np.ndarray,
    dilation_px: int = 12,
) -> List[GraspCandidate]:
    """将抓取中心投影到图像，保留落在目标掩码内的候选。"""
    if mask is None or mask.ndim != 2:
        return grasps_cam
    if dilation_px > 0:
        kernel = np.ones((dilation_px, dilation_px), np.uint8)
        mask_u8 = cv2.dilate(mask.astype(np.uint8), kernel, iterations=1)
        mask_eff = mask_u8.astype(bool)
    else:
        mask_eff = mask

    H, W = mask_eff.shape
    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]

    kept = []
    for g in grasps_cam:
        x, y, z = float(g.translation[0]), float(g.translation[1]), float(g.translation[2])
        if z <= 1e-6:
            continue
        u = int(round(fx * x / z + cx))
        v = int(round(fy * y / z + cy))
        if 0 <= u < W and 0 <= v < H and bool(mask_eff[v, u]):
            kept.append(g)
    return kept


def save_target_mask_overlay(
    image_rgb: np.ndarray,
    mask: np.ndarray,
    bbox: Optional[Tuple[int, int, int, int]],
    target_text: str,
    out_dir: str,
    run_ts: str,
) -> Optional[str]:
    """保存目标检测+分割可视化叠加图。"""
    try:
        os.makedirs(out_dir, exist_ok=True)
        canvas = cv2.cvtColor(image_rgb.copy(), cv2.COLOR_RGB2BGR)
        if mask is not None:
            green = np.zeros_like(canvas, dtype=np.uint8)
            green[:, :, 1] = 180
            canvas[mask] = cv2.addWeighted(canvas[mask], 0.45, green[mask], 0.55, 0)
        if bbox is not None:
            x1, y1, x2, y2 = bbox
            cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 255, 255), 2)
        cv2.putText(canvas, f"target: {target_text}", (10, 26),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
        out = os.path.join(out_dir, f"target_mask_{run_ts}.jpg")
        cv2.imwrite(out, canvas)
        return out
    except Exception:
        return None


class AnyGraspClient:
    """ZMQ REQ 客户端，与 anygrasp_server.py 通信。"""

    def __init__(self, port: int = 5560, timeout_ms: int = 30000):
        self._port = port
        self._timeout_ms = timeout_ms
        self._ctx = zmq.Context()
        self._socket: Optional[zmq.Socket] = None
        self._connect()

    def _connect(self):
        if self._socket:
            self._socket.close()
        self._socket = self._ctx.socket(zmq.REQ)
        self._socket.setsockopt(zmq.RCVTIMEO, self._timeout_ms)
        self._socket.setsockopt(zmq.SNDTIMEO, 5000)
        self._socket.connect(f"tcp://localhost:{self._port}")

    def is_reachable(self) -> bool:
        """快速探测服务是否可达（发一个空 ping 包）。"""
        try:
            ctx = zmq.Context()
            sock = ctx.socket(zmq.REQ)
            sock.setsockopt(zmq.RCVTIMEO, 2000)
            sock.setsockopt(zmq.SNDTIMEO, 2000)
            sock.connect(f"tcp://localhost:{self._port}")
            sock.send(pickle.dumps({'ping': True}))
            resp = pickle.loads(sock.recv())
            sock.close()
            ctx.term()
            return True
        except Exception:
            try:
                sock.close()
                ctx.term()
            except Exception:
                pass
            return False

    def get_grasps(self, points: np.ndarray, colors: np.ndarray,
                   lims: list) -> List[GraspCandidate]:
        """
        发送点云到 AnyGrasp 服务，返回候选抓取列表。

        Args:
            points: (N, 3) float32，相机系
            colors: (N, 3) float32，RGB in [0, 1]
            lims:   [xmin, xmax, ymin, ymax, zmin, zmax]

        Returns:
            GraspCandidate 列表，按 score 降序
        """
        payload = {
            'points': points.astype(np.float32),
            'colors': colors.astype(np.float32),
            'lims':   lims,
        }
        try:
            self._socket.send(pickle.dumps(payload))
            resp = pickle.loads(self._socket.recv())
        except zmq.error.Again:
            print("[Client] ZMQ 超时，重新连接...")
            self._connect()
            raise RuntimeError("AnyGrasp 服务超时，请检查服务端是否正常运行")
        except Exception as e:
            self._connect()
            raise RuntimeError(f"ZMQ 通信异常: {e}")

        if resp.get('error'):
            raise RuntimeError(f"服务端错误: {resp['error']}")

        candidates = []
        for g in resp.get('grasps', []):
            candidates.append(GraspCandidate(
                translation=np.array(g['translation'], dtype=np.float32),
                rotation_matrix=np.array(g['rotation_matrix'], dtype=np.float32),
                width=float(g['width']),
                score=float(g['score']),
            ))
        return candidates


# ═══════════════════════════════════════════════════════════════════════════════
# 坐标变换
# ═══════════════════════════════════════════════════════════════════════════════

@dataclass
class TransformedGrasp:
    grasp_matrix: np.ndarray   # 4×4，基座系
    score: float
    position: np.ndarray       # (3,)，基座系
    quaternion: tuple          # (w, x, y, z)
    width: float


class CoordTransformer:
    """
    将相机系抓取变换到机器人基座系。

    T_base_cam = T_base_ee @ T_ee_cam
    T_grasp_base = T_base_cam @ T_grasp_cam
    """

    def __init__(self, T_ee_cam: np.ndarray, base_frame: str, ee_frame: str,
                 base_frame_tf_candidates: Optional[List[str]] = None):
        self._T_ee_cam = T_ee_cam
        self.base_frame = base_frame
        self.ee_frame   = ee_frame
        self._tf_buffer   = None
        self._tf_listener = None
        self._tf_node: Optional[Node] = None
        # 手眼标定相对于配置的 ee_frame，候选只保留同语义末端帧。
        self._ee_frame_candidates = self._build_ee_frame_candidates(ee_frame)
        self._base_frame_candidates = self._build_base_frame_candidates(
            base_frame, base_frame_tf_candidates)
        print(f"[Transform] T_ee_cam:\n{T_ee_cam}")
        print(f"[Transform] TF 查询: base 候选 {self._base_frame_candidates} → ee 候选 {self._ee_frame_candidates}")

    @staticmethod
    def _build_ee_frame_candidates(primary_ee_frame: str) -> List[str]:
        defaults = [primary_ee_frame]
        uniq = []
        for f in defaults:
            if isinstance(f, str) and f and f not in uniq:
                uniq.append(f)
        return uniq

    @staticmethod
    def _build_base_frame_candidates(primary: str,
                                     extra: Optional[List[str]] = None) -> List[str]:
        """与机械臂 TF 根帧对齐：部分 launch 用 base/world，与 camera.yaml 里 fr3_link0 不同树。"""
        # 勿含 world：多数系统无该帧；勿含 panda_link0（FR3 无）
        defaults = [primary, "base", "fr3_link0"]
        if extra:
            defaults = list(extra) + [x for x in defaults if x not in extra]
        uniq = []
        for f in defaults:
            if isinstance(f, str) and f and f not in uniq:
                uniq.append(f)
        return uniq

    def _ensure_tf(self, node: Node):
        if self._tf_buffer is None:
            # 缓存加长，避免长时间推理后旧变换被挤出 buffer
            self._tf_buffer = tf2_ros.Buffer(
                cache_time=rclpy.duration.Duration(seconds=120.0))
            # 必须用独立 Node：TransformListener(spin_thread=True) 会把 node 加进自己的
            # SingleThreadedExecutor；若与 ArmController 再共用一个 GraspRobotNode，会重复
            # add_node，导致 /tf 回调异常、lookup 长期失败（与 tf2_echo 单进程对比明显）。
            # 每次新建用唯一名，避免 _reset 后同名节点导致 rosout「Publisher already registered」
            self._tf_node = Node(f'anygrasp_tf_coord_{uuid.uuid4().hex[:8]}')
            self._tf_listener = tf2_ros.TransformListener(
                self._tf_buffer, self._tf_node, spin_thread=True
            )
            for _ in range(20):
                rclpy.spin_once(node, timeout_sec=0.1)

    def _reset_tf_listener(self, node: Node):
        """重建 TF Buffer/Listener（应对偶发断树/缓存异常）。"""
        _dispose_tf_listener_pair(self._tf_listener, getattr(self, '_tf_node', None))
        self._tf_listener = None
        self._tf_node = None
        self._tf_buffer = None
        self._ensure_tf(node)

    def release_tf(self) -> None:
        """进程退出前调用：释放 TF 子节点与 listener 线程。"""
        _dispose_tf_listener_pair(self._tf_listener, getattr(self, '_tf_node', None))
        self._tf_listener = None
        self._tf_node = None
        self._tf_buffer = None

    def _dump_available_frames(self) -> str:
        """返回 Buffer 中可见 frame 列表摘要，便于诊断。"""
        if self._tf_buffer is None:
            return "(tf buffer not ready)"
        try:
            yaml_str = self._tf_buffer.all_frames_as_yaml() or ""
        except Exception as e:
            return f"(read all_frames_as_yaml failed: {e})"

        frames = []
        for ln in yaml_str.splitlines():
            s = ln.strip()
            # all_frames_as_yaml 的 key 可能是 fr3_link0: 或 "fr3_link0":
            if not s.endswith(":"):
                continue
            key = s[:-1].strip().strip('"').strip("'")
            if key.startswith(("fr3_", "panda_", "camera_")):
                frames.append(key)
        if not frames:
            return "(no fr3/panda/camera frames parsed)"
        # 限制打印长度，避免刷屏
        preview = ", ".join(frames[:24])
        if len(frames) > 24:
            preview += f", ... (+{len(frames)-24})"
        return preview

    def _lookup_T_base_ee_with_candidates(self, node: Node, timeout: float) -> Tuple[Optional[np.ndarray], str]:
        """在候选 base / ee 帧上查询 T_base_ee（列优先：先试配置的 base_frame）。"""
        self._ensure_tf(node)
        deadline = time.time() + timeout
        last_err = ""
        # 必须用 Time()（时刻 0）：表示「最新可用变换」。用 get_clock().now() 会在 TF 时间戳
        # 略落后于系统时钟时触发 ExtrapolationException，表现为长期 lookup 失败；tf2_echo 等价于取最新。
        lookup_time = rclpy.time.Time()
        while time.time() < deadline:
            for base_name in self._base_frame_candidates:
                for ee_name in self._ee_frame_candidates:
                    try:
                        ts = self._tf_buffer.lookup_transform(
                            base_name, ee_name,
                            lookup_time,
                            timeout=rclpy.duration.Duration(seconds=2.0),
                        )
                        if base_name != self.base_frame or ee_name != self.ee_frame:
                            print(
                                f"[Transform] TF 使用候选: {base_name}→{ee_name} "
                                f"（配置为 {self.base_frame}→{self.ee_frame}）"
                            )
                        return transform_stamped_to_matrix(ts), ""
                    except (tf2_ros.LookupException,
                            tf2_ros.ExtrapolationException,
                            tf2_ros.ConnectivityException) as e:
                        msg = str(e)
                        # 候选里不存在的帧名（如未发布的 base）勿覆盖主因 fr3_link0→fr3_link8
                        if "does not exist" in msg and (
                            base_name != self.base_frame or ee_name != self.ee_frame
                        ):
                            pass
                        else:
                            last_err = msg
                    except Exception as e:
                        msg = str(e)
                        if "does not exist" in msg and (
                            base_name != self.base_frame or ee_name != self.ee_frame
                        ):
                            pass
                        elif "does not exist" in msg or "Invalid frame" in msg:
                            last_err = last_err or msg
                        else:
                            last_err = msg
            rclpy.spin_once(node, timeout_sec=0.1)
        return None, last_err

    def get_T_base_ee(self, node: Node, timeout: float = 5.0) -> Optional[np.ndarray]:
        """从 TF2 查询当前 T_base_ee（4×4），失败时自动重建并重试一次。"""
        T, last_err = self._lookup_T_base_ee_with_candidates(node, timeout)
        if T is not None:
            return T

        print(f"[Transform] TF 首次查询失败，重建 TF listener 后重试。"
              f" frames={self._dump_available_frames()}")
        self._reset_tf_listener(node)
        T, last_err2 = self._lookup_T_base_ee_with_candidates(node, timeout + 2.0)
        if T is not None:
            return T

        err = last_err2 or last_err
        print(f"[Transform] TF2 查询超时 ({timeout + 2.0}s): "
              f"已尝试 base∈{self._base_frame_candidates} 与 ee∈{self._ee_frame_candidates}. "
              f"最后错误: {err}")
        print(
            "[Transform] 若提示两棵 TF 树：请确认机械臂 state_publisher 与 "
            "camera.yaml 中 base_frame 在同一连通链上，或设置 robot.base_frame_tf_candidates。"
        )
        return None

    def transform(self, grasps_cam: List[GraspCandidate], node: Node,
                  ws: dict,
                  T_base_ee_override: Optional[np.ndarray] = None,
                  max_approach_tilt_deg: float = 90.0,
                  position_correction_base: Optional[np.ndarray] = None,
                  ) -> Tuple[List[TransformedGrasp], Optional[str]]:
        """
        将相机系抓取列表变换到基座系，按工作空间 + 接近方向倾斜角过滤。

        Args:
            grasps_cam:               相机系下抓取候选
            node:                     ROS2 节点（用于 TF2）
            ws:                       工作空间字典（含 x_min/x_max/y_min/y_max/z_min/z_max）
            max_approach_tilt_deg:    接近方向与竖直向下（0,0,-1）的最大允许夹角（°）
            position_correction_base: 基座系抓取位置平移 [dx,dy,dz]（米），不改姿态

        Returns:
            (transformed_list, error_msg)：error_msg 非 None 表示 TF 失败
        """
        if not grasps_cam:
            return [], None

        T_base_ee = T_base_ee_override if T_base_ee_override is not None else self.get_T_base_ee(node)
        if T_base_ee is None:
            return [], (
                f"TF2 查不到 {self.base_frame} → {self.ee_frame}。"
                "请确认 MoveIt2 / 机械臂驱动已启动并发布 TF。"
            )

        T_base_cam = T_base_ee @ self._T_ee_cam

        corr = np.zeros(3, dtype=np.float64)
        if position_correction_base is not None:
            corr = np.asarray(position_correction_base, dtype=np.float64).reshape(3)
        if np.any(np.abs(corr) > 1e-9):
            print(
                f"[Transform] grasp_position_correction_base（基座系，米）: "
                f"dx={corr[0]:+.4f} dy={corr[1]:+.4f} dz={corr[2]:+.4f}"
            )

        # 预计算接近方向过滤阈值：cos(max_tilt)，Z 向下分量需 < -cos_thresh
        cos_thresh = float(np.cos(np.deg2rad(max_approach_tilt_deg)))

        all_pos  = []
        ws_pass  = []   # 通过工作空间过滤
        results  = []   # 最终通过所有过滤

        for g in grasps_cam:
            T_grasp_base = (T_base_cam @ g.grasp_matrix_cam).copy()
            T_grasp_base[:3, 3] += corr
            pos = T_grasp_base[:3, 3].copy()
            all_pos.append(pos)

            if not self._in_ws(pos, ws):
                continue
            ws_pass.append((g, T_grasp_base, pos))

        # 打印接近方向诊断（工作空间内的每个候选）
        if ws_pass:
            print(f"[Transform] 工作空间内 {len(ws_pass)} 个候选的接近方向（基座系 Z 轴）：")
            for idx, (g, T_gb, pos) in enumerate(ws_pass):
                approach = T_gb[:3, 2]                          # 抓取 Z 轴
                n = np.linalg.norm(approach)
                if n > 1e-6:
                    approach_u = approach / n
                else:
                    approach_u = approach
                # 与竖直向下 (0,0,-1) 的夹角
                dot = float(-approach_u[2])                     # cos(angle)
                dot = max(-1.0, min(1.0, dot))
                tilt_deg = float(np.degrees(np.arccos(dot)))
                pass_tilt = tilt_deg <= max_approach_tilt_deg
                flag = "✓" if pass_tilt else f"✗(>{max_approach_tilt_deg:.0f}°)"
                print(f"  [{idx}] score={g.score:.3f}  "
                    f"pos=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})  "
                      f"approach=({approach_u[0]:+.3f},{approach_u[1]:+.3f},{approach_u[2]:+.3f})  "
                      f"tilt={tilt_deg:.1f}° {flag}")

                if pass_tilt:
                    results.append(TransformedGrasp(
                        grasp_matrix=T_gb,
                        score=g.score,
                        position=pos,
                        quaternion=matrix_to_quaternion(T_gb),
                        width=g.width,
                    ))

        if not results and all_pos:
            arr = np.array(all_pos)
            mn, mx = arr.min(0), arr.max(0)
            if not ws_pass:
                print(f"[Transform] 所有抓取均在工作空间外。"
                      f"变换后范围: X[{mn[0]:.3f},{mx[0]:.3f}] "
                      f"Y[{mn[1]:.3f},{mx[1]:.3f}] Z[{mn[2]:.3f},{mx[2]:.3f}]")
                print(f"[Transform] 工作空间要求: "
                      f"X[{ws['x_min']:.2f},{ws['x_max']:.2f}] "
                      f"Y[{ws['y_min']:.2f},{ws['y_max']:.2f}] "
                      f"Z[{ws['z_min']:.2f},{ws['z_max']:.2f}]")
            else:
                print(f"[Transform] 工作空间内 {len(ws_pass)} 个抓取全部被接近角过滤掉！"
                      f"（max_approach_tilt_deg={max_approach_tilt_deg:.0f}°）"
                      f"可在 camera.yaml 调大该值。")

        results.sort(key=lambda g: g.score, reverse=True)
        print(f"[Transform] {len(results)}/{len(grasps_cam)} 个抓取通过工作空间+接近角过滤")
        return results, None

    @staticmethod
    def _in_ws(pos: np.ndarray, ws: dict) -> bool:
        return (ws['x_min'] <= pos[0] <= ws['x_max'] and
                ws['y_min'] <= pos[1] <= ws['y_max'] and
                ws['z_min'] <= pos[2] <= ws['z_max'])


# ═══════════════════════════════════════════════════════════════════════════════
# 机械臂控制
# ═══════════════════════════════════════════════════════════════════════════════

class ArmController:
    """
    基于 MoveIt2 的机械臂控制器（精简版，适合真机抓取实验）。

    封装：关节空间运动、笛卡尔运动（通过 CartesianPose）、夹爪控制、抓取序列。
    """

    MOVE_GROUP   = "fr3_arm"
    EE_LINK      = "fr3_link8"
    BASE_FRAME   = "fr3_link0"
    JOINT_NAMES  = [f"fr3_joint{i}" for i in range(1, 8)]

    def __init__(self, node: Node, cfg: dict):
        self._node = node
        self._cfg  = cfg
        self._cb_group = ReentrantCallbackGroup()
        self._joint_state: Optional[JointState] = None
        self._current_pose_msg: Optional[PoseStamped] = None
        self._lock = threading.Lock()
        self._emergency = False

        # 从配置覆盖
        self.MOVE_GROUP = cfg.get('move_group', self.MOVE_GROUP)
        self.EE_LINK    = cfg.get('ee_frame',   self.EE_LINK)
        self.BASE_FRAME = cfg.get('base_frame',  self.BASE_FRAME)
        v = float(cfg.get('velocity_scaling', 0.05))
        a = float(cfg.get('accel_scaling', 0.05))
        v_max = float(cfg.get('max_velocity_scaling', 0.12))
        a_max = float(cfg.get('max_accel_scaling', 0.12))
        self._vel_scale = max(0.0, min(v, v_max))
        self._acc_scale = max(0.0, min(a, a_max))
        self._approach_vel_scale = max(
            0.0, min(float(cfg.get('approach_velocity_scaling', 0.02)), self._vel_scale)
        )
        # fr3_link8 → TCP 沿接近方向的偏移距离（Franka Hand ≈ 103.4mm）
        self._tcp_offset = float(cfg.get('tcp_offset', 0.1034))
        self._tcp_frame = str(cfg.get('tcp_frame', 'fr3_hand_tcp'))
        self._tf_buffer = tf2_ros.Buffer(
            cache_time=rclpy.duration.Duration(seconds=120.0))
        # 独立 Node 专供 TF；唯一名避免与 CoordTransformer 重复注册 rosout
        self._tf_node = Node(f'anygrasp_tf_arm_{uuid.uuid4().hex[:8]}')
        self._tf_listener = tf2_ros.TransformListener(
            self._tf_buffer, self._tf_node, spin_thread=True
        )
        print(f"[Safety] 速度限制: vel={self._vel_scale:.3f} (max={v_max:.3f}), "
              f"acc={self._acc_scale:.3f} (max={a_max:.3f}), "
              f"approach_vel={self._approach_vel_scale:.3f}")
        print(f"[Arm] TCP 帧: {self._tcp_frame}；标量回退偏移: {self._tcp_offset*1000:.1f}mm "
              f"(优先用 TF {self.EE_LINK}→{self._tcp_frame} 计算 link8 姿态)")

        # 关节状态订阅
        node.create_subscription(
            JointState, '/joint_states',
            self._cb_joints, 10,
            callback_group=self._cb_group,
        )
        node.create_subscription(
            PoseStamped, '/franka_robot_state_broadcaster/current_pose',
            self._cb_current_pose, 10,
            callback_group=self._cb_group,
        )

        # MoveIt2 Action Client
        self._mg_client = ActionClient(
            node, MoveGroup, '/move_action',
            callback_group=self._cb_group,
        )
        print("[Arm] 等待 MoveGroup action server...")
        if not self._mg_client.wait_for_server(timeout_sec=15.0):
            raise RuntimeError(
                "MoveGroup action server 不可用！\n"
                "请先启动: ros2 launch franka_fr3_moveit_config moveit.launch.py "
                "robot_ip:=172.16.0.2"
            )
        print("[Arm] MoveGroup 已连接！")

        # 夹爪 Action Clients
        self._grasp_client = None
        self._move_client  = None
        if FRANKA_GRIPPER_AVAILABLE:
            self._grasp_client = ActionClient(
                node, GraspAction, '/franka_gripper/grasp',
                callback_group=self._cb_group,
            )
            self._move_client = ActionClient(
                node, MoveAction, '/franka_gripper/move',
                callback_group=self._cb_group,
            )
            print("[Arm] 夹爪 action clients 已创建")

        # 等待关节状态
        t0 = time.time()
        while self._joint_state is None and time.time() - t0 < 5.0:
            rclpy.spin_once(node, timeout_sec=0.1)
        if self._joint_state is not None:
            print("[Arm] 关节状态已接收")
        else:
            print("[Arm] 警告：未收到关节状态")

    def _lookup_T_ee_tcp(self) -> Optional[np.ndarray]:
        """
        读取 MoveIt 末端连杆 ee_frame → TCP 帧 的齐次变换 T_ee_tcp（满足 p_ee = T @ p_tcp）。

        AnyGrasp 输出的是 TCP 位姿；MoveIt 约束的是 ee_frame（如 fr3_link8）。
        若仅用 tcp_offset 平移位置、却沿用 TCP 旋转，会与 URDF 中 link8↔TCP 的固定旋转不一致，
        表现为 Z 轴对齐但 X/Y 差约 45°（绕接近轴）。
        """
        if self._tcp_frame == self.EE_LINK:
            return np.eye(4)
        try:
            ts = self._tf_buffer.lookup_transform(
                self.EE_LINK,
                self._tcp_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0),
            )
            return transform_stamped_to_matrix(ts)
        except Exception as e:
            print(f"[Arm] TF 查询 {self.EE_LINK}→{self._tcp_frame} 失败: {e}")
            return None

    def release_tf(self) -> None:
        """进程退出前调用，避免 TransformListener 线程在 rclpy.shutdown 时抛栈。"""
        _dispose_tf_listener_pair(self._tf_listener, getattr(self, '_tf_node', None))
        self._tf_listener = None
        self._tf_node = None
        self._tf_buffer = None

    def _cb_joints(self, msg: JointState):
        with self._lock:
            self._joint_state = msg

    def _cb_current_pose(self, msg: PoseStamped):
        with self._lock:
            self._current_pose_msg = msg

    def get_current_T_base_ee(self) -> Optional[np.ndarray]:
        """
        兜底读取驱动发布的当前末端位姿（通常是 fr3_link8 在 base 系下），
        用于 TF 查询偶发失败时的回退。
        """
        with self._lock:
            ps = self._current_pose_msg
        if ps is None:
            return None

        # franka broadcaster 常用 frame_id=base；与配置 fr3_link0 在多数场景等价
        frame_id = (ps.header.frame_id or "").strip()
        if frame_id not in ("base", "fr3_link0", self.BASE_FRAME):
            return None

        p = ps.pose.position
        q = ps.pose.orientation
        T = quaternion_to_matrix(float(q.w), float(q.x), float(q.y), float(q.z))
        T[0, 3] = float(p.x)
        T[1, 3] = float(p.y)
        T[2, 3] = float(p.z)
        return T

    # ── 关节空间运动 ─────────────────────────────────────────────────────────

    def move_joints(self, joints: List[float], timeout: float = 60.0) -> bool:
        """移动到目标关节角（弧度），阻塞直到完成。"""
        if len(joints) != 7:
            print(f"[Arm] 需要 7 个关节角，给了 {len(joints)} 个")
            return False

        # 获取当前关节名
        joint_names = self.JOINT_NAMES
        with self._lock:
            if self._joint_state:
                names = [n for n in self._joint_state.name
                         if 'fr3_joint' in n or 'panda_joint' in n]
                if len(names) == 7:
                    joint_names = names

        constraints = Constraints()
        for name, val in zip(joint_names, joints):
            jc = JointConstraint()
            jc.joint_name     = name
            jc.position       = float(val)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)

        req = self._make_plan_request()
        req.goal_constraints.append(constraints)
        return self._send_goal(req, timeout)

    # ── 笛卡尔位姿运动 ───────────────────────────────────────────────────────

    def move_pose(self, pos: np.ndarray, quat_wxyz: Tuple,
                  timeout: float = 30.0) -> bool:
        """
        移动末端到目标位姿（pos=(x,y,z), quat_wxyz=(w,x,y,z)），基座系。
        """
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = self.BASE_FRAME
        goal_pose.header.stamp    = self._node.get_clock().now().to_msg()
        goal_pose.pose.position.x = float(pos[0])
        goal_pose.pose.position.y = float(pos[1])
        goal_pose.pose.position.z = float(pos[2])
        goal_pose.pose.orientation.w = float(quat_wxyz[0])
        goal_pose.pose.orientation.x = float(quat_wxyz[1])
        goal_pose.pose.orientation.y = float(quat_wxyz[2])
        goal_pose.pose.orientation.z = float(quat_wxyz[3])

        req = self._make_plan_request()

        # 位置约束
        pc = PositionConstraint()
        pc.header    = goal_pose.header
        pc.link_name = self.EE_LINK
        bv = BoundingVolume()
        sp = SolidPrimitive()
        sp.type = SolidPrimitive.SPHERE
        sp.dimensions = [0.01]
        bv.primitives.append(sp)
        bv.primitive_poses.append(goal_pose.pose)
        pc.constraint_region = bv
        pc.weight = 1.0

        # 姿态约束
        oc = OrientationConstraint()
        oc.header      = goal_pose.header
        oc.link_name   = self.EE_LINK
        oc.orientation = goal_pose.pose.orientation
        oc.absolute_x_axis_tolerance = 0.1
        oc.absolute_y_axis_tolerance = 0.1
        oc.absolute_z_axis_tolerance = 0.1
        oc.weight = 1.0

        constraints = Constraints()
        constraints.position_constraints.append(pc)
        constraints.orientation_constraints.append(oc)
        req.goal_constraints.append(constraints)
        return self._send_goal(req, timeout)

    # ── 笛卡尔直线运动 ────────────────────────────────────────────────────────

    def _cartesian_move(self, pos: np.ndarray, quat_wxyz: Tuple,
                        timeout: float = 60.0,
                        max_step: float = 0.005) -> bool:
        """
        末端沿笛卡尔直线路径运动（末端在三维空间走直线，不绕路）。

        原理：
          1. 调用 /compute_cartesian_path 服务，获得沿直线插值的关节轨迹；
          2. 若直线轨迹完整率 < 95%（存在碰撞或奇异点），
             自动降级为关节空间规划 move_pose()；
          3. 通过 /execute_trajectory action 执行轨迹。
        """
        # ── lazy 创建 service / action client ────────────────────────────────
        if not hasattr(self, '_cart_cli'):
            self._cart_cli = self._node.create_client(
                GetCartesianPath, '/compute_cartesian_path',
                callback_group=self._cb_group,
            )
        if not hasattr(self, '_exec_cli'):
            self._exec_cli = ActionClient(
                self._node, ExecuteTrajectory, '/execute_trajectory',
                callback_group=self._cb_group,
            )

        if not self._cart_cli.wait_for_service(timeout_sec=3.0):
            print("[Arm] /compute_cartesian_path 不可用，降级为关节空间规划")
            return self.move_pose(pos, quat_wxyz, timeout=timeout)

        # ── 构造请求 ──────────────────────────────────────────────────────────
        with self._lock:
            if self._joint_state is None:
                print("[Arm] 笛卡尔规划失败：未收到关节状态，降级")
                return self.move_pose(pos, quat_wxyz, timeout=timeout)
            js = self._joint_state

        start_state = RobotState()
        start_state.joint_state = js

        wp = Pose()
        wp.position.x    = float(pos[0])
        wp.position.y    = float(pos[1])
        wp.position.z    = float(pos[2])
        wp.orientation.w = float(quat_wxyz[0])
        wp.orientation.x = float(quat_wxyz[1])
        wp.orientation.y = float(quat_wxyz[2])
        wp.orientation.z = float(quat_wxyz[3])

        req = GetCartesianPath.Request()
        req.header.frame_id  = self.BASE_FRAME
        req.header.stamp     = self._node.get_clock().now().to_msg()
        req.start_state      = start_state
        req.group_name       = self.MOVE_GROUP
        req.link_name        = self.EE_LINK
        req.waypoints        = [wp]
        req.max_step         = max_step        # 插值步长（m）
        req.jump_threshold   = 0.0             # 禁用跳变检测
        req.avoid_collisions = True
        # GetCartesianPath 不支持速度缩放字段；通过事后对轨迹时间点缩放来控速

        # ── 调用规划服务 ──────────────────────────────────────────────────────
        deadline = time.time() + timeout
        future = self._cart_cli.call_async(req)
        while not future.done() and time.time() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.1)
        if not future.done():
            print("[Arm] 笛卡尔路径规划超时，降级为关节空间规划")
            return self.move_pose(pos, quat_wxyz, timeout=max(5.0, deadline - time.time()))

        resp = future.result()
        if resp.fraction < 0.95:
            print(f"[Arm] 笛卡尔路径不完整 (fraction={resp.fraction:.2f})，"
                  "可能存在碰撞/奇异点，降级为关节空间规划")
            return self.move_pose(pos, quat_wxyz, timeout=max(5.0, deadline - time.time()))

        print(f"[Arm] 笛卡尔路径规划成功 (fraction={resp.fraction:.2f}，{len(resp.solution.joint_trajectory.points)} 个点)")

        # ── 时间缩放：将轨迹时间拉长 1/vel_scale 倍，以达到目标速度 ──────────
        vel_scale = max(1e-3, min(1.0, self._vel_scale))
        if vel_scale < 0.999:
            for pt in resp.solution.joint_trajectory.points:
                t_ns = pt.time_from_start.sec * 1_000_000_000 + pt.time_from_start.nanosec
                t_ns_scaled = int(t_ns / vel_scale)
                pt.time_from_start.sec     = t_ns_scaled // 1_000_000_000
                pt.time_from_start.nanosec = t_ns_scaled %  1_000_000_000
                pt.velocities     = [v * vel_scale        for v in pt.velocities]
                pt.accelerations  = [a * vel_scale**2     for a in pt.accelerations]
            print(f"[Arm] 轨迹时间缩放 ×{1/vel_scale:.1f} (vel_scale={vel_scale:.3f})")

        # ── 执行轨迹 ──────────────────────────────────────────────────────────
        if not self._exec_cli.wait_for_server(timeout_sec=3.0):
            print("[Arm] /execute_trajectory 不可用，降级为关节空间规划")
            return self.move_pose(pos, quat_wxyz, timeout=max(5.0, deadline - time.time()))

        exec_goal = ExecuteTrajectory.Goal()
        exec_goal.trajectory = resp.solution

        gh_future = self._exec_cli.send_goal_async(exec_goal)
        while not gh_future.done() and time.time() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.1)
        if not gh_future.done():
            print("[Arm] 笛卡尔路径执行 goal 发送超时")
            return False

        gh = gh_future.result()
        if gh is None or not gh.accepted:
            print("[Arm] 笛卡尔路径执行 goal 未被接受")
            return False

        result_future = gh.get_result_async()
        while not result_future.done() and time.time() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.1)
        if not result_future.done():
            print(f"[Arm] 笛卡尔路径执行超时 ({timeout:.0f}s)")
            return False

        err_val = result_future.result().result.error_code.val
        if err_val != 1:
            print(f"[Arm] 笛卡尔路径执行失败 (MoveItErrorCode={err_val})")
            return False

        print("[Arm] 笛卡尔运动成功")
        return True

    # ── 夹爪 ─────────────────────────────────────────────────────────────────

    def open_gripper(self, width: float = 0.08, timeout: float = 10.0) -> bool:
        if not FRANKA_GRIPPER_AVAILABLE or self._move_client is None:
            print("[Arm] 模拟：open_gripper")
            return True
        goal = MoveAction.Goal()
        goal.width = float(width)
        goal.speed = 0.1
        return self._gripper_goal(self._move_client, goal, timeout)

    def close_gripper(self, width: float = 0.0, force: float = 30.0,
                      timeout: float = 10.0) -> bool:
        if not FRANKA_GRIPPER_AVAILABLE or self._grasp_client is None:
            print("[Arm] 模拟：close_gripper")
            return True
        goal = GraspAction.Goal()
        goal.width          = float(width)
        goal.speed          = 0.05
        goal.force          = float(force)
        goal.epsilon.inner  = 0.008
        goal.epsilon.outer  = 0.008
        return self._gripper_goal(self._grasp_client, goal, timeout)

    def _gripper_goal(self, client: ActionClient, goal, timeout: float) -> bool:
        if not client.wait_for_server(timeout_sec=3.0):
            print("[Arm] 夹爪 action server 不可用")
            return False
        future = client.send_goal_async(goal)
        deadline = time.time() + timeout
        while not future.done() and time.time() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.05)
        if not future.done():
            print("[Arm] 夹爪 send_goal 超时")
            return False
        gh = future.result()
        if not gh.accepted:
            print("[Arm] 夹爪目标被拒绝")
            return False
        rf = gh.get_result_async()
        while not rf.done() and time.time() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.05)
        if not rf.done():
            print("[Arm] 夹爪结果超时")
            return False
        result = rf.result()
        ok = result.result.success if hasattr(result.result, 'success') else True
        print(f"[Arm] 夹爪{'成功' if ok else '失败'}")
        return ok

    # ── 抓取序列 ─────────────────────────────────────────────────────────────

    def execute_grasp(self, grasp_matrix: np.ndarray,
                      pre_grasp_offset: float = 0.10,
                      lift_height: float = 0.15,
                      grasp_width: float = 0.0,
                      grasp_force: float = 30.0) -> bool:
        """
        执行完整抓取序列（基座系 4×4 矩阵输入）：
          1. 开夹
          2. 移到预抓取位置（沿夹爪 Z 轴后退 pre_grasp_offset）
          3. 缓慢接近目标位置
          4. 闭夹
          5. 提升 lift_height

        grasp_matrix 为 **TCP**（如 fr3_hand_tcp）在基座系下的位姿。
        MoveIt 目标为 **ee_frame**（如 fr3_link8）：优先 T_base_link8 = T_base_tcp @ inv(T_ee_tcp)（TF），
        否则回退为沿接近方向平移 tcp_offset（仅位置近似，姿态可能与 TCP 差一固定角）。
        """
        T_tcp = np.asarray(grasp_matrix, dtype=np.float64).copy()
        tcp_pos = T_tcp[:3, 3]
        R_tcp = T_tcp[:3, :3]
        approach = R_tcp[:, 2]
        approach = approach / max(np.linalg.norm(approach), 1e-9)

        print(f"\n[Arm] === 抓取序列开始 ===")
        print(f"[Arm] TCP 目标位置: ({tcp_pos[0]:.3f}, {tcp_pos[1]:.3f}, {tcp_pos[2]:.3f})")

        for _ in range(3):
            rclpy.spin_once(self._node, timeout_sec=0.02)
        T_ee_tcp = self._lookup_T_ee_tcp()
        if T_ee_tcp is not None:
            try:
                T_inv = np.linalg.inv(T_ee_tcp)
            except np.linalg.LinAlgError:
                T_ee_tcp = None

        if T_ee_tcp is not None:
            T_link8_grasp = T_tcp @ T_inv
            pos = T_link8_grasp[:3, 3].copy()
            quat = matrix_to_quaternion(T_link8_grasp)

            tcp_pre = tcp_pos - pre_grasp_offset * approach
            T_pre = np.eye(4)
            T_pre[:3, :3] = R_tcp
            T_pre[:3, 3] = tcp_pre
            T_link8_pre = T_pre @ T_inv
            pre_pos = T_link8_pre[:3, 3].copy()

            print(f"[Arm] 已用 TF 计算 {self.EE_LINK} 位姿（与 {self._tcp_frame} 一致）")
            print(f"[Arm] {self.EE_LINK} 抓取目标: ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})")
            print(f"[Arm] {self.EE_LINK} 预抓取目标: ({pre_pos[0]:.3f}, {pre_pos[1]:.3f}, {pre_pos[2]:.3f})")
        else:
            d = self._tcp_offset
            pos = tcp_pos - d * approach
            pre_pos = tcp_pos - (d + pre_grasp_offset) * approach
            quat = matrix_to_quaternion(T_tcp)
            print(f"[Arm] 回退：仅 tcp_offset={d*1000:.0f}mm（TF 不可用时旋转可能不准）")
            print(f"[Arm] {self.EE_LINK} 抓取目标: ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})")
            print(f"[Arm] {self.EE_LINK} 预抓取目标: ({pre_pos[0]:.3f}, {pre_pos[1]:.3f}, {pre_pos[2]:.3f})")

        lift_pos = pos.copy()
        lift_pos[2] += lift_height

        # ── 安全检查：预抓取高度 ────────────────────────────────────────────────
        min_z = self._cfg.get('min_pregrasp_link8_z', 0.30)
        if pre_pos[2] < min_z:
            print(f"[Arm] ✗ 安全拒绝：预抓取 fr3_link8 z={pre_pos[2]:.3f}m < 最低安全高度 {min_z:.2f}m")
            print(f"[Arm]   请尝试其他抓取候选，或在 camera.yaml 减小 min_pregrasp_link8_z")
            return False

        # ── 步骤 1：开夹 ──────────────────────────────────────────────────────
        print("[Arm] 1/5 开夹...")
        self.open_gripper(width=0.08)

        # ── 步骤 2：预抓取位置 ─────────────────────────────────────────────────
        print(f"[Arm] 2/5 移到预抓取位置 ({pre_pos[0]:.3f}, {pre_pos[1]:.3f}, {pre_pos[2]:.3f})...")
        if not self.move_pose(pre_pos, quat, timeout=30.0):
            print("[Arm] 失败：无法到达预抓取位置")
            return False

        # ── 步骤 3：缓慢接近（笛卡尔直线）──────────────────────────────────────
        print(f"[Arm] 3/5 笛卡尔直线接近 link8→({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})...")
        orig_vel = self._vel_scale
        orig_acc = self._acc_scale
        self._vel_scale = min(self._approach_vel_scale, orig_vel)
        self._acc_scale = min(self._approach_vel_scale, orig_acc)
        ok = self._cartesian_move(pos, quat, timeout=90.0)
        self._vel_scale = orig_vel
        self._acc_scale = orig_acc
        if not ok:
            print("[Arm] 失败：无法接近目标位置，退回预抓取位置")
            self.move_pose(pre_pos, quat, timeout=30.0)
            return False

        # ── 步骤 4：闭夹 ──────────────────────────────────────────────────────
        print(f"[Arm] 4/5 闭夹 (width={grasp_width:.3f}m, force={grasp_force:.0f}N)...")
        self.close_gripper(width=grasp_width, force=grasp_force)

        # ── 步骤 5：提升 ──────────────────────────────────────────────────────
        print(f"[Arm] 5/5 提升 {lift_height:.2f}m...")
        self.move_pose(lift_pos, quat, timeout=20.0)

        print("[Arm] === 抓取序列完成 ===\n")
        return True

    # ── 内部辅助 ─────────────────────────────────────────────────────────────

    def _make_plan_request(self) -> MotionPlanRequest:
        req = MotionPlanRequest()
        req.group_name = self.MOVE_GROUP
        req.num_planning_attempts = 10
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor     = self._vel_scale
        req.max_acceleration_scaling_factor = self._acc_scale
        # 工作空间（给 MoveIt2 参考）
        req.workspace_parameters.header.frame_id = self.BASE_FRAME
        req.workspace_parameters.min_corner.x = -1.0
        req.workspace_parameters.min_corner.y = -1.0
        req.workspace_parameters.min_corner.z =  0.02  # 不允许规划低于桌面的轨迹
        req.workspace_parameters.max_corner.x =  1.5
        req.workspace_parameters.max_corner.y =  1.5
        req.workspace_parameters.max_corner.z =  1.5
        return req

    def _send_goal(self, req: MotionPlanRequest, timeout: float) -> bool:
        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options.plan_only  = False
        goal.planning_options.replan     = True
        goal.planning_options.replan_attempts = 3

        future = self._mg_client.send_goal_async(goal)
        t0 = time.time()
        while not future.done() and time.time() - t0 < 10.0:
            rclpy.spin_once(self._node, timeout_sec=0.1)
        if not future.done():
            print("[Arm] MoveGroup goal 未被接受（超时）")
            return False

        gh = future.result()
        if not gh.accepted:
            print("[Arm] MoveGroup goal 被拒绝")
            return False

        rf = gh.get_result_async()
        t1 = time.time()
        last_print = t1
        while not rf.done() and time.time() - t1 < timeout:
            if self._emergency:
                gh.cancel_goal_async()
                return False
            if time.time() - last_print > 5.0:
                print(f"[Arm] 规划执行中... ({time.time()-t1:.0f}s / {timeout:.0f}s)")
                last_print = time.time()
            rclpy.spin_once(self._node, timeout_sec=0.1)

        if not rf.done():
            print(f"[Arm] 运动超时 ({timeout:.0f}s)")
            gh.cancel_goal_async()
            return False

        result = rf.result()
        success = (result.result.error_code.val == 1)
        print(f"[Arm] 运动{'成功' if success else f'失败 (err={result.result.error_code.val})'}")
        return success


# ═══════════════════════════════════════════════════════════════════════════════
# 点云生成
# ═══════════════════════════════════════════════════════════════════════════════

def depth_to_pointcloud(frame: RGBDFrame,
                        min_depth: float = 0.05,
                        max_depth: float = 1.50
                        ) -> Tuple[np.ndarray, np.ndarray]:
    """
    深度图 + 内参 → 点云 (N,3) 和颜色 (N,3)。

    Returns:
        points: (N, 3) float32，相机系，米
        colors: (N, 3) float32，RGB in [0, 1]
    """
    K = frame.K
    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]

    depth = frame.depth  # (H, W) float32，米
    color = frame.color
    H, W  = depth.shape

    # RealSense 常见情况：color/depth 分辨率不同，先对齐到 depth 分辨率再做掩码索引。
    if color.shape[:2] != (H, W):
        color = cv2.resize(color, (W, H), interpolation=cv2.INTER_LINEAR)

    xmap = np.arange(W, dtype=np.float32)
    ymap = np.arange(H, dtype=np.float32)
    xmap, ymap = np.meshgrid(xmap, ymap)

    z = depth
    x = (xmap - cx) / fx * z
    y = (ymap - cy) / fy * z

    mask = (z > min_depth) & (z < max_depth)
    points = np.stack([x, y, z], axis=-1)[mask].astype(np.float32)
    colors = (color.astype(np.float32) / 255.0)[mask].astype(np.float32)

    return points, colors


def save_grasp_overlay_image(frame: RGBDFrame,
                             grasps_cam: List['GraspCandidate'],
                             out_dir: str,
                             top_k: int = 5,
                             run_ts: str = "") -> Optional[str]:
    """
    将相机系抓取结果投影到 RGB 图像并保存，便于快速人工验证位姿合理性。

    Returns:
        生成图片路径；若失败返回 None
    """
    if frame.color is None or frame.depth is None or frame.K is None:
        return None

    color = frame.color.copy()
    H, W = frame.depth.shape
    if color.shape[:2] != (H, W):
        color = cv2.resize(color, (W, H), interpolation=cv2.INTER_LINEAR)

    # 内部统一用 BGR 画图，最后保存 BGR 文件
    canvas = cv2.cvtColor(color, cv2.COLOR_RGB2BGR)
    fx, fy = frame.K[0, 0], frame.K[1, 1]
    cx, cy = frame.K[0, 2], frame.K[1, 2]

    show_n = min(top_k, len(grasps_cam))
    for i, g in enumerate(grasps_cam[:show_n]):
        t = g.translation
        z = float(t[2])
        if z <= 1e-6:
            continue
        u = int(round(fx * float(t[0]) / z + cx))
        v = int(round(fy * float(t[1]) / z + cy))
        if not (0 <= u < W and 0 <= v < H):
            continue

        # 画抓取中心点
        cv2.circle(canvas, (u, v), 6, (0, 255, 0), -1)
        cv2.circle(canvas, (u, v), 9, (0, 120, 0), 2)

        # 只对“最佳抓取”画 Z 轴（接近方向），橙色带黑描边
        if i == 0:
            z_axis = g.rotation_matrix[:, 2].astype(np.float32)
            n = float(np.linalg.norm(z_axis))
            if n > 1e-6:
                desired_px = 100.0
                len_m = float(desired_px * z / max(fx, 1e-6))
                len_m = max(0.02, min(0.30, len_m))
                z_axis_u = z_axis / n
                tip = t + len_m * z_axis_u
                z2 = float(tip[2])
                if z2 > 1e-6:
                    u2 = int(round(fx * float(tip[0]) / z2 + cx))
                    v2 = int(round(fy * float(tip[1]) / z2 + cy))
                    if 0 <= u2 < W and 0 <= v2 < H:
                        cv2.arrowedLine(canvas, (u, v), (u2, v2),
                                        (0, 0, 0), 6, tipLength=0.2, line_type=cv2.LINE_AA)
                        cv2.arrowedLine(canvas, (u, v), (u2, v2),
                                        (0, 100, 255), 3, tipLength=0.2, line_type=cv2.LINE_AA)

        label = f"#{i} s={g.score:.3f} z={z:.3f}m"
        cv2.putText(canvas, label, (u + 8, max(18, v - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.putText(canvas, label, (u + 8, max(18, v - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (20, 20, 20), 1, cv2.LINE_AA)

    os.makedirs(out_dir, exist_ok=True)
    if not run_ts:
        run_ts = time.strftime("%Y%m%d_%H%M%S")
    out_path = os.path.join(out_dir, f"grasp_overlay_{run_ts}.jpg")
    cv2.imwrite(out_path, canvas)
    return out_path


# ═══════════════════════════════════════════════════════════════════════════════
# RViz 可视化发布
# ═══════════════════════════════════════════════════════════════════════════════

def publish_grasp_markers(node: Node, grasps: List[TransformedGrasp],
                          base_frame: str, top_k: int = 5):
    """向 RViz 发布前 top_k 个抓取的 MarkerArray。"""
    pub = node.create_publisher(MarkerArray, '/anygrasp/grasp_markers', 10)
    pose_pub = node.create_publisher(PoseStamped, '/anygrasp/best_grasp_pose', 10)

    stamp = node.get_clock().now().to_msg()
    arr = MarkerArray()
    marker_id = 0

    for i, g in enumerate(grasps[:top_k]):
        color_r = 0.0 if i == 0 else 0.8
        color_g = 0.9 if i == 0 else 0.5
        color_b = 0.0

        # 球体标记抓取点
        m = Marker()
        m.header.frame_id = base_frame
        m.header.stamp    = stamp
        m.ns   = "anygrasp"
        m.id   = marker_id; marker_id += 1
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = float(g.position[0])
        m.pose.position.y = float(g.position[1])
        m.pose.position.z = float(g.position[2])
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.03
        m.color = ColorRGBA(r=color_r, g=color_g, b=color_b, a=0.9)
        arr.markers.append(m)

        # 接近方向箭头（夹爪 Z 轴）
        z_axis = g.grasp_matrix[:3, 2]
        z_axis = z_axis / np.linalg.norm(z_axis)
        tip = g.position + 0.12 * z_axis
        m2 = Marker()
        m2.header.frame_id = base_frame
        m2.header.stamp    = stamp
        m2.ns   = "anygrasp"
        m2.id   = marker_id; marker_id += 1
        m2.type = Marker.ARROW
        m2.action = Marker.ADD
        m2.points = [
            Point(x=float(g.position[0]), y=float(g.position[1]), z=float(g.position[2])),
            Point(x=float(tip[0]),        y=float(tip[1]),        z=float(tip[2])),
        ]
        m2.scale.x = 0.008
        m2.scale.y = 0.015
        m2.color = ColorRGBA(r=0.9, g=0.1, b=0.1, a=0.95)
        arr.markers.append(m2)

    pub.publish(arr)

    # 最优抓取 PoseStamped
    if grasps:
        best = grasps[0]
        ps = PoseStamped()
        ps.header.frame_id = base_frame
        ps.header.stamp    = stamp
        ps.pose.position.x = float(best.position[0])
        ps.pose.position.y = float(best.position[1])
        ps.pose.position.z = float(best.position[2])
        q = best.quaternion
        ps.pose.orientation.w = float(q[0])
        ps.pose.orientation.x = float(q[1])
        ps.pose.orientation.y = float(q[2])
        ps.pose.orientation.z = float(q[3])
        pose_pub.publish(ps)

    node.get_logger().info(
        f"已发布 {len(arr.markers)//2} 个抓取到 RViz:\n"
        f"  MarkerArray → /anygrasp/grasp_markers\n"
        f"  PoseStamped → /anygrasp/best_grasp_pose\n"
        f"  (Fixed Frame 设为 {base_frame})"
    )


def publish_best_grasp_3d(node: Node, best: TransformedGrasp, base_frame: str):
    """
    发布仅最佳抓取的 3D 可视化（基座系）：
      - 抓取中心球
      - 姿态三轴（X红 / Y绿 / Z蓝）
      - 简化夹爪两指（白色线段）
    """
    # 关键：使用 TRANSIENT_LOCAL 保留最后一帧 MarkerArray
    # 这样即使发布节点很快退出，你在 RViz 后加入该 topic 也能立刻看到。
    qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    pub = node.create_publisher(MarkerArray, '/anygrasp/best_grasp_3d', qos)
    stamp = node.get_clock().now().to_msg()
    arr = MarkerArray()
    lifetime = Duration(seconds=180).to_msg()

    p = best.position
    R = best.grasp_matrix[:3, :3]
    x_axis = R[:, 0] / (np.linalg.norm(R[:, 0]) + 1e-9)
    y_axis = R[:, 1] / (np.linalg.norm(R[:, 1]) + 1e-9)
    z_axis = R[:, 2] / (np.linalg.norm(R[:, 2]) + 1e-9)

    origin = np.array([float(p[0]), float(p[1]), float(p[2])], dtype=np.float64)
    axis_len = 0.10

    # 0) 抓取中心
    m0 = Marker()
    m0.header.frame_id = base_frame
    m0.header.stamp = stamp
    m0.ns = "best_grasp_3d"
    m0.id = 0
    m0.type = Marker.SPHERE
    m0.action = Marker.ADD
    m0.pose.position.x = origin[0]
    m0.pose.position.y = origin[1]
    m0.pose.position.z = origin[2]
    m0.pose.orientation.w = 1.0
    m0.scale.x = m0.scale.y = m0.scale.z = 0.02
    m0.color = ColorRGBA(r=1.0, g=0.9, b=0.0, a=0.95)
    m0.lifetime = lifetime
    arr.markers.append(m0)

    def _axis_marker(mid: int, axis: np.ndarray, color: ColorRGBA):
        tip = origin + axis_len * axis
        m = Marker()
        m.header.frame_id = base_frame
        m.header.stamp = stamp
        m.ns = "best_grasp_3d"
        m.id = mid
        m.type = Marker.ARROW
        m.action = Marker.ADD
        m.points = [
            Point(x=float(origin[0]), y=float(origin[1]), z=float(origin[2])),
            Point(x=float(tip[0]), y=float(tip[1]), z=float(tip[2])),
        ]
        m.scale.x = 0.006
        m.scale.y = 0.012
        m.scale.z = 0.0
        m.color = color
        m.lifetime = lifetime
        return m

    # 1/2/3) 姿态三轴
    arr.markers.append(_axis_marker(1, x_axis, ColorRGBA(r=1.0, g=0.1, b=0.1, a=0.95)))  # X
    arr.markers.append(_axis_marker(2, y_axis, ColorRGBA(r=0.1, g=1.0, b=0.1, a=0.95)))  # Y
    arr.markers.append(_axis_marker(3, z_axis, ColorRGBA(r=0.1, g=0.4, b=1.0, a=0.95)))  # Z

    # 4) 简化夹爪两指：沿 Y 轴张开，中心在抓取点前方一点（更接近夹爪口位置）
    jaw_center = origin + 0.02 * z_axis
    half_w = max(0.002, min(0.06, float(best.width) * 0.5))
    p_left = jaw_center - half_w * y_axis
    p_right = jaw_center + half_w * y_axis
    m4 = Marker()
    m4.header.frame_id = base_frame
    m4.header.stamp = stamp
    m4.ns = "best_grasp_3d"
    m4.id = 4
    m4.type = Marker.LINE_LIST
    m4.action = Marker.ADD
    m4.points = [
        Point(x=float(p_left[0]), y=float(p_left[1]), z=float(p_left[2])),
        Point(x=float(p_right[0]), y=float(p_right[1]), z=float(p_right[2])),
    ]
    m4.scale.x = 0.007
    m4.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)
    m4.lifetime = lifetime
    arr.markers.append(m4)

    pub.publish(arr)
    node.get_logger().info(
        f"已发布最佳抓取 3D 可视化:\n"
        f"  MarkerArray → /anygrasp/best_grasp_3d\n"
        f"  (Fixed Frame 设为 {base_frame})"
    )


# ═══════════════════════════════════════════════════════════════════════════════
# 主控节点
# ═══════════════════════════════════════════════════════════════════════════════

class GraspRobotNode(Node):
    """AnyGrasp 真机抓取主控 ROS2 节点。"""

    def __init__(self, cfg: dict, dry_run: bool, no_confirm: bool,
                 target_text: str = "", vlm_nbv_root: str = "/home/data/xzl/vlm_nbv"):
        super().__init__('anygrasp_robot')
        self.cfg        = cfg
        self.dry_run    = dry_run
        self.no_confirm = no_confirm
        self.target_text = (target_text or "").strip()
        self.vlm_nbv_root = vlm_nbv_root

        self.camera      = CameraSubscriber(self, cfg)
        self.ag_client   = AnyGraspClient(cfg['zmq_port'], cfg['zmq_timeout_ms'])
        self.transformer = CoordTransformer(
            cfg['T_ee_cam'],
            cfg['base_frame'],
            cfg['ee_frame'],
            base_frame_tf_candidates=cfg.get('base_frame_tf_candidates'),
        )
        ws = {k: cfg[f'ws_{k}'] for k in
              ['x_min', 'x_max', 'y_min', 'y_max', 'z_min', 'z_max']}
        self._ws = ws
        self._mask_selector = None

        if not dry_run:
            self.arm = ArmController(self, cfg)
        else:
            self.arm = None
            self.get_logger().info("[Dry-run] 机械臂控制已跳过")

    def shutdown_ros_resources(self) -> None:
        """在 destroy_node / rclpy.shutdown 之前释放 TF 子节点与 listener 线程。"""
        try:
            if getattr(self, 'transformer', None) is not None:
                self.transformer.release_tf()
        except Exception:
            pass
        try:
            if getattr(self, 'arm', None) is not None:
                self.arm.release_tf()
        except Exception:
            pass

    # ── 主流程 ─────────────────────────────────────────────────────────────────

    def run(self) -> bool:
        self.get_logger().info("=" * 55)
        self.get_logger().info("AnyGrasp 真机抓取流程开始")
        self.get_logger().info("=" * 55)

        # ── 0. 先回 Home（你要求先回 home，再启用目标过滤）─────────────────────
        if self.arm is not None:
            home_joints = self.cfg.get('home_joints', [])
            if home_joints:
                self.get_logger().info("Step 0/5: 回到 Home 位姿...")
                if not self.arm.move_joints(home_joints, timeout=45.0):
                    self.get_logger().error("回 Home 失败，流程终止。")
                    return False
                self.get_logger().info("  已回到 Home ✓")

        # ── 0.5 初始化目标过滤（放在回 Home 之后）──────────────────────────────
        if self.target_text and self._mask_selector is None:
            self.get_logger().info(f"[Target] 启用目标分割过滤: \"{self.target_text}\"")
            self._mask_selector = TargetMaskSelector(self.vlm_nbv_root)
            if not self._mask_selector.is_ready():
                self.get_logger().warn(
                    "[Target] GroundingDINO/SAM 未就绪，将回退为无目标过滤模式。"
                )

        # ── 1. 检查 AnyGrasp 服务 ─────────────────────────────────────────────
        self.get_logger().info("Step 1/5: 检查 AnyGrasp 推理服务...")
        if not self.ag_client.is_reachable():
            self.get_logger().error(
                "AnyGrasp 服务不可达，请先在另一终端运行:\n"
                "  bash launch_server.sh"
            )
            return False
        self.get_logger().info("  AnyGrasp 服务已就绪 ✓")

        # ── 2. 获取 RGBD 帧 ───────────────────────────────────────────────────
        self.get_logger().info("Step 2/5: 获取 RGBD 图像...")
        deadline = time.time() + 8.0
        frame = None
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.15)
            frame = self.camera.get_frame(timeout=0)
            if frame is not None:
                break
        if frame is None:
            self.get_logger().error(
                "无法获取 RGBD 图像！请检查:\n"
                "  1) RealSense 相机节点已启动: ros2 launch realsense2_camera rs_launch.py\n"
                "  2) config/camera.yaml 中话题名正确 (ros2 topic list 确认)\n"
                "  3) 相机 USB 已连接"
            )
            return False
        run_ts = time.strftime("%Y%m%d_%H%M%S")
        self.get_logger().info(
            f"  获取到图像: {frame.color.shape[1]}x{frame.color.shape[0]}, "
            f"fx={frame.K[0,0]:.1f}, fy={frame.K[1,1]:.1f}"
        )

        # ── 3. 生成点云并发送到 AnyGrasp ─────────────────────────────────────
        self.get_logger().info("Step 3/5: 生成点云 + AnyGrasp 推理...")
        points, colors = depth_to_pointcloud(
            frame, self.cfg['min_depth'], self.cfg['max_depth']
        )
        self.get_logger().info(f"  点云大小: {points.shape[0]} 点")
        if points.shape[0] < 100:
            self.get_logger().error("点云点数太少（<100），请检查深度图是否正常")
            return False

        lims = self.cfg['workspace_cam']
        self.get_logger().info(
            f"  相机系工作空间 lims: "
            f"X[{lims[0]:.2f},{lims[1]:.2f}] "
            f"Y[{lims[2]:.2f},{lims[3]:.2f}] "
            f"Z[{lims[4]:.2f},{lims[5]:.2f}]"
        )

        try:
            grasps_cam = self.ag_client.get_grasps(points, colors, lims)
        except RuntimeError as e:
            self.get_logger().error(f"推理失败: {e}")
            return False

        if not grasps_cam:
            self.get_logger().error(
                "AnyGrasp 未返回任何抓取。可能原因:\n"
                "  - 场景中没有可抓取物体\n"
                "  - workspace_cam 过滤掉了所有候选（可适当放宽）\n"
                "  - 相机距离物体太近或太远"
            )
            return False
        self.get_logger().info(f"  收到 {len(grasps_cam)} 个抓取候选")

        # 若提供目标文本，则使用 GroundingDINO+SAM 生成 mask 过滤抓取候选
        if self.target_text and self._mask_selector and self._mask_selector.is_ready():
            depth_h, depth_w = frame.depth.shape
            color_for_mask = frame.color
            if color_for_mask.shape[:2] != (depth_h, depth_w):
                color_for_mask = cv2.resize(color_for_mask, (depth_w, depth_h), interpolation=cv2.INTER_LINEAR)

            t0 = time.time()
            mask, bbox, msg = self._mask_selector.build_mask(color_for_mask, self.target_text)
            if mask is None:
                self.get_logger().warn(f"[Target] 未得到有效掩码（{msg}），将使用全场景抓取。")
            else:
                before_n = len(grasps_cam)
                grasps_cam = filter_grasps_by_mask(
                    grasps_cam=grasps_cam,
                    mask=mask,
                    K=frame.K,
                    dilation_px=12,
                )
                self.get_logger().info(
                    f"[Target] 目标掩码过滤: {before_n} -> {len(grasps_cam)} "
                    f"(耗时 {time.time() - t0:.2f}s)"
                )

                vis_dir = str(Path(__file__).parent / 'debug_vis' / run_ts)
                vis_mask_path = save_target_mask_overlay(
                    image_rgb=color_for_mask,
                    mask=mask,
                    bbox=bbox,
                    target_text=self.target_text,
                    out_dir=vis_dir,
                    run_ts=run_ts,
                )
                if vis_mask_path:
                    self.get_logger().info(f"[Target] 目标掩码图已保存: {vis_mask_path}")

                if not grasps_cam:
                    self.get_logger().error(
                        "目标掩码内没有可抓取候选。\n"
                        "建议：调整目标文本、放宽 workspace_cam、或移动相机视角。"
                    )
                    return False

        # 额外可视化：将相机系抓取位姿投影到观察 RGB 图像
        vis_dir = str(Path(__file__).parent / 'debug_vis' / run_ts)
        vis_path = save_grasp_overlay_image(
            frame=frame,
            grasps_cam=grasps_cam,
            out_dir=vis_dir,
            top_k=self.cfg['top_k'],
            run_ts=run_ts,
        )
        if vis_path:
            self.get_logger().info(f"  抓取投影图已保存: {vis_path}")

        # ── 4. 坐标变换到基座系 ───────────────────────────────────────────────
        self.get_logger().info("Step 4/5: 坐标变换（相机系 → 基座系）+ 工作空间过滤...")
        T_base_ee_override = None
        if self.cfg.get('use_current_pose_for_hand_eye_transform', False):
            if self.arm is not None:
                T_base_ee_override = self.arm.get_current_T_base_ee()
                if T_base_ee_override is not None:
                    self.get_logger().info(
                        "[Transform] T_base_ee 使用驱动 "
                        "/franka_robot_state_broadcaster/current_pose（请确认与 ee_frame 手眼标定一致）"
                    )
                else:
                    self.get_logger().warn(
                        "[Transform] 已配置 use_current_pose_for_hand_eye_transform，"
                        "但未收到 current_pose，将回退到 TF。"
                    )
            else:
                self.get_logger().warn(
                    "[Transform] 无 Arm 模块，无法读 current_pose，将使用 TF。"
                )
        else:
            self.get_logger().info(
                f"[Transform] T_base_ee 使用 TF {self.cfg['base_frame']}→{self.cfg['ee_frame']} "
                "（与 hand_eye 的 T_ee_cam 中 ee 帧一致时推荐）"
            )
        grasps_base, tf_err = self.transformer.transform(
            grasps_cam, self, self._ws,
            T_base_ee_override=T_base_ee_override,
            max_approach_tilt_deg=self.cfg['max_approach_tilt_deg'],
            position_correction_base=self.cfg['grasp_position_correction_base'],
        )
        if tf_err:
            self.get_logger().error(f"坐标变换失败: {tf_err}")
            return False
        if not grasps_base:
            self.get_logger().error(
                "变换后无抓取落在基座系工作空间内。\n"
                "  请检查 config/camera.yaml 中的 workspace_base 配置，\n"
                "  或确认手眼标定 T_ee_cam 是否正确。"
            )
            return False

        # 打印 Top-K 抓取（含接近方向和倾斜角）
        top_k = self.cfg['top_k']
        print(f"\n{'─'*63}")
        print(f"  找到 {len(grasps_base)} 个有效抓取，Top-{top_k}：")
        for i, g in enumerate(grasps_base[:top_k]):
            p = g.position
            approach = g.grasp_matrix[:3, 2]
            n = np.linalg.norm(approach)
            approach_u = approach / n if n > 1e-6 else approach
            dot = max(-1.0, min(1.0, float(-approach_u[2])))
            tilt_deg = float(np.degrees(np.arccos(dot)))
            print(f"  [{i}] score={g.score:.3f}  "
                  f"pos=({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f})  "
                  f"width={g.width:.3f}m\n"
                  f"       approach=({approach_u[0]:+.3f},{approach_u[1]:+.3f},{approach_u[2]:+.3f})  "
                  f"tilt_from_vertical={tilt_deg:.1f}°")
        print(f"{'─'*63}\n")

        # 发布 RViz 可视化
        publish_grasp_markers(self, grasps_base, self.cfg['base_frame'], top_k)
        publish_best_grasp_3d(self, grasps_base[0], self.cfg['base_frame'])
        time.sleep(0.5)  # 确保消息发出

        if self.dry_run:
            self.get_logger().info("[Dry-run] 不执行机械臂，流程结束。")
            # 让发布端在 dry-run 模式下多存活一会儿，便于你在另一个终端用 ros2 topic info 检查。
            for _ in range(30):
                rclpy.spin_once(self, timeout_sec=0.1)
            return True

        # ── 5. 用户确认 + 执行 ────────────────────────────────────────────────
        self.get_logger().info("Step 5/5: 准备执行抓取...")
        best = grasps_base[0]

        if not self.no_confirm:
            p = best.position
            print(f"\n  最优抓取: score={best.score:.3f}  "
                  f"pos=({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f})  "
                  f"width={best.width:.3f}m")
            print("  是否执行？ [y/N]: ", end='', flush=True)
            try:
                ans = input().strip().lower()
            except (EOFError, KeyboardInterrupt):
                ans = 'n'
            if ans not in ('y', 'yes'):
                print("  已取消。")
                return False
            print()

        success = self.arm.execute_grasp(
            grasp_matrix=best.grasp_matrix,
            pre_grasp_offset=self.cfg['pre_grasp_offset'],
            lift_height=self.cfg['lift_height'],
            grasp_width=self.cfg['grasp_width'],
            grasp_force=self.cfg['grasp_force'],
        )

        if success:
            self.get_logger().info("抓取成功！")
        else:
            self.get_logger().error("抓取失败。")
        return success


# ═══════════════════════════════════════════════════════════════════════════════
# 入口
# ═══════════════════════════════════════════════════════════════════════════════

def main():
    parser = argparse.ArgumentParser(
        description='AnyGrasp 真机抓取主控（一帧→推理→变换→执行）',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例：
  # 普通模式（确认后执行）
  python robot_grasp.py

  # 只推理不动臂（调试用）
  python robot_grasp.py --dry-run

  # 直接执行最优抓取，跳过确认
  python robot_grasp.py --no-confirm

  # 指定配置目录
  python robot_grasp.py --config /path/to/config
""")
    parser.add_argument('--config',     type=str, default=None,
                        help='配置目录（默认: 脚本同级 config/ 目录）')
    parser.add_argument('--dry-run',    action='store_true',
                        help='只推理 + 变换，不执行机械臂')
    parser.add_argument('--no-confirm', action='store_true',
                        help='跳过人工确认，直接执行最优抓取')
    parser.add_argument('--target-text', type=str, default='',
                        help='目标文本（启用 GroundingDINO+SAM 分割过滤），如 "red cup"')
    parser.add_argument('--vlm-nbv-root', type=str, default='/home/data/xzl/vlm_nbv',
                        help='vlm_nbv 工程根目录（含 models/sam 与 models/groundingdino）')
    args = parser.parse_args()

    config_dir = args.config
    if not config_dir:
        config_dir = str(Path(__file__).parent / 'config')
    if not Path(config_dir).exists():
        print(f"[Error] 配置目录不存在: {config_dir}")
        sys.exit(1)

    print(f"[Main] 配置目录: {config_dir}")
    print(f"[Main] Dry-run: {args.dry_run}  No-confirm: {args.no_confirm}")

    try:
        cfg = load_config(config_dir)
    except Exception as e:
        print(f"[Error] 加载配置失败: {e}")
        sys.exit(1)

    print(f"[Main] T_ee_cam 已加载，det={(cfg['T_ee_cam'][:3,3]).tolist()}")

    rclpy.init()
    node: Optional[GraspRobotNode] = None
    try:
        node = GraspRobotNode(
            cfg,
            dry_run=args.dry_run,
            no_confirm=args.no_confirm,
            target_text=args.target_text,
            vlm_nbv_root=args.vlm_nbv_root,
        )
    except Exception as e:
        print(f"[Main] 创建节点失败: {e}")
        traceback.print_exc()
        rclpy.shutdown()
        sys.exit(1)

    try:
        if args.dry_run:
            print("\n[Main] Dry-run 模式：只推理，不执行机械臂")
        if not args.dry_run and not args.no_confirm:
            print("\n[Main] 交互式模式：推理后会询问是否执行")
        if not args.dry_run and args.no_confirm:
            print("\n[Main] 自动执行模式：推理后直接执行最优抓取")
            print("[Main] 3 秒后开始，按 Ctrl+C 可取消...")
            time.sleep(3)

        ok = node.run()
        sys.exit(0 if ok else 1)

    except KeyboardInterrupt:
        print("\n[Main] 用户中断")
        sys.exit(0)
    except Exception as e:
        print(f"[Main] 异常: {e}")
        traceback.print_exc()
        sys.exit(1)
    finally:
        if node is not None:
            try:
                node.shutdown_ros_resources()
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


if __name__ == '__main__':
    main()
