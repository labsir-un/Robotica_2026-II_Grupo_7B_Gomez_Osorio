#!/usr/bin/env python3
"""Nodo ROS 2 Lyrical de visión artificial en directo para accesorios y tubos de PVC 1/2".

Soporta:
  1. Cámara real en directo en WSL2 vía puente automático WindowsCameraBridge (cero firewall).
  2. Cámara USB nativa Linux /dev/video* (V4L2 / usbipd) o stream RTSP/HTTP.
  3. Respaldo con cámara sintética multi-pieza (codo, unión, tee y tubo).
  4. Clasificación de 4 clases (codo_pvc, union_pvc, tee_pvc, tubo_pvc) + detecciones 'incierta'.
  5. Control en vivo vía /vision/command (cambio de cámara, RGB/MASK/SPLIT, ajuste HSV, snapshots).
"""

from __future__ import annotations

import datetime
import json
import math
import os
import threading
import time
from typing import Dict, List, Optional, Tuple

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, PoseStamped
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from pincher_vision.kalman_tracker import (
    KalmanPoint2D,
    KalmanTrackerConfig,
    PvcKalmanTracker,
)
from pincher_vision.online_rl_learner import (
    PvcOnlineRLClassifier,
    RL_CLASSES,
)
from pincher_vision.pvc_detector import (
    ALL_PVC_LABELS,
    HomographyMapper,
    OpenCvPvcConfig,
    PvcDetection,
    _compute_parallel_leg_grasp,
    compute_bbox_center_world,
    compute_lateral_world_vec,
    detect_pvc_opencv_detailed,
    draw_pvc_overlays,
    estimate_arena_center,
    generate_synthetic_pvc_frame,
    map_yolo_class_to_pvc_target,
    segment_pvc_hsv,
    verify_assembly_scene,
)
from pincher_vision.windows_camera_bridge import WindowsCameraBridge

try:
    from ultralytics import YOLO
    HAS_ULTRALYTICS = True
except ImportError:
    YOLO = None
    HAS_ULTRALYTICS = False


def _yaw_deg_to_quat(yaw_deg: float) -> Tuple[float, float, float, float]:
    half = math.radians(yaw_deg) * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


def _is_frame_truncated(frame) -> bool:
    """Detecta frames V4L2/USB-IP truncados (franja superior válida y zona inferior en negro puro)."""
    if frame is None or frame.size == 0 or frame.shape[0] < 60:
        return True
    h = frame.shape[0]
    bottom = frame[int(h * 0.65):, :]
    top = frame[:int(h * 0.20), :]
    zero_ratio = float(np.mean(bottom <= 1))
    top_mean = float(np.mean(top))
    return zero_ratio > 0.985 and top_mean > 10.0


class PvcVisionNode(Node):
    """Detecta codo, unión, tee y tubo PVC en directo y publica poses, JSON e imagen anotada."""

    def __init__(self, node_name: str = 'pvc_vision_node', default_detector_mode: str = 'auto') -> None:
        super().__init__(node_name)

        # Parámetros de cámara en directo
        self.declare_parameter('camera_device', '0')
        self.declare_parameter('frame_width', 640)
        self.declare_parameter('frame_height', 480)
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('use_simulated_camera', False)
        self.declare_parameter('use_windows_bridge', True)
        self.declare_parameter('windows_python_path', '')
        self.declare_parameter('show_window', False)
        self.declare_parameter('view_mode', 'rgb')
        self.declare_parameter('evidence_dir', '~/ros2_lyrical/phantom_pvc_ws/evidencias')

        # Parámetros de homografía planar y ROI
        self.declare_parameter('px_center_u', 274.0)
        self.declare_parameter('px_center_v', 228.0)
        self.declare_parameter('roi_radius_px', 225.0)
        self.declare_parameter('auto_center_roi', True)
        self.declare_parameter('homography_r_px', 130.0)
        self.declare_parameter('homography_r_cm', 6.5)
        self.declare_parameter('world_center_x_cm', 14.5)
        self.declare_parameter('world_center_y_cm', 0.0)
        self.declare_parameter('scale_x_gain', 1.0)
        self.declare_parameter('scale_y_gain', 1.0)
        self.declare_parameter('camera_offset_x_cm', 0.0)
        self.declare_parameter('camera_offset_y_cm', 0.0)
        self.declare_parameter('fixture_tubo_cm', [14.5, 5.5])

        # Parámetros de detector
        self.declare_parameter('detector_mode', default_detector_mode)
        self.declare_parameter('model_path', '')
        self.declare_parameter('conf_threshold', 0.55)
        self.declare_parameter('codo_classes', ['codo', 'codo_pvc', 'elbow', 'pvc_elbow'])
        self.declare_parameter('union_classes', ['union', 'union_pvc', 'cople', 'coupler', 'coupling'])
        self.declare_parameter('tee_classes', ['tee', 'tee_pvc', 'te', 'pvc_tee'])
        self.declare_parameter('tubo_classes', ['tubo', 'tubo_pvc', 'pipe', 'pvc_pipe'])

        # Parámetros OpenCV
        self.declare_parameter('min_area_px', 600.0)
        self.declare_parameter('max_area_px', 13000.0)
        self.declare_parameter('pvc_hsv_lower', [0, 0, 155])
        self.declare_parameter('pvc_hsv_upper', [180, 65, 255])
        self.declare_parameter('use_separate_hsv', False)
        self.declare_parameter('codo_hsv_lower', [0, 0, 155])
        self.declare_parameter('codo_hsv_upper', [180, 65, 255])
        self.declare_parameter('tubo_hsv_lower', [0, 0, 155])
        self.declare_parameter('tubo_hsv_upper', [180, 65, 255])
        self.declare_parameter('elbow_max_solidity', 0.935)
        self.declare_parameter('pipe_min_solidity', 0.88)
        self.declare_parameter('pipe_circularity_min', 0.80)
        self.declare_parameter('pipe_circle_max_area_px', 5500.0)
        self.declare_parameter('pipe_long_aspect_min', 2.35)
        self.declare_parameter('pipe_long_max_width_px', 75.0)
        self.declare_parameter('union_aspect_min', 1.22)
        self.declare_parameter('union_max_area_px', 7500.0)
        self.declare_parameter('defect_depth_ratio_min', 0.13)
        self.declare_parameter('ignore_white_base', True)
        self.declare_parameter('white_base_min_area_px', 13000.0)
        self.declare_parameter('white_base_min_radius_px', 58.0)
        self.declare_parameter('white_base_min_circle_fill', 0.52)
        self.declare_parameter('detect_on_white_base', True)
        self.declare_parameter('ignore_gripper_border', True)
        self.declare_parameter('border_margin_px', 6)
        self.declare_parameter('min_pvc_mean_v', 190.0)
        self.declare_parameter('max_pvc_mean_s', 50.0)
        self.declare_parameter('bg_diff_threshold', 24.0)
        self.declare_parameter('detect_edge_pipe', True)
        self.declare_parameter('pipe_edge_min_width_px', 22.0)
        self.declare_parameter('pipe_edge_max_width_px', 72.0)
        self.declare_parameter('pipe_edge_min_length_px', 75.0)
        self.declare_parameter('pipe_edge_min_aspect', 2.0)
        self.declare_parameter('pipe_edge_min_solidity', 0.89)
        self.declare_parameter('pipe_edge_min_rect_fill', 0.78)
        self.declare_parameter('pipe_edge_min_v', 200.0)
        self.declare_parameter('pipe_edge_max_s', 45.0)
        self.declare_parameter('pipe_edge_max_area_px', 18000.0)
        self.declare_parameter('kalman_enabled', True)
        self.declare_parameter('kalman_process_noise_accel', 28.0)
        self.declare_parameter('kalman_measurement_noise_px', 5.5)
        self.declare_parameter('kalman_velocity_damping', 0.85)
        self.declare_parameter('kalman_gate_mahalanobis', 4.5)
        self.declare_parameter('kalman_max_gate_px', 58.0)
        self.declare_parameter('kalman_min_hits', 3)
        self.declare_parameter('kalman_max_missed_frames', 6)
        self.declare_parameter('kalman_yaw_alpha', 0.25)
        self.declare_parameter('rl_enabled', True)
        self.declare_parameter('rl_model_path', '~/ros2_lyrical/phantom_pvc_ws/evidencias/pvc_rl_model.json')
        self.declare_parameter('rl_learning_rate', 0.08)
        self.declare_parameter('rl_bandit_enabled', False)
        self.declare_parameter('codo_z_cm', 6.0)
        self.declare_parameter('union_z_cm', 6.0)
        self.declare_parameter('tee_z_cm', 6.0)
        self.declare_parameter('tubo_z_cm', 8.5)

        # Posiciones sintéticas de prueba (cuando se activa cámara simulada)
        self.declare_parameter('sim_codo_cm', [13.5, -5.0])
        self.declare_parameter('sim_union_cm', [11.5, -1.5])
        self.declare_parameter('sim_tee_cm', [16.5, -2.5])
        self.declare_parameter('sim_tubo_cm', [14.5, 5.5])

        # Lectura de parámetros
        self.camera_device = str(self.get_parameter('camera_device').value)
        self.frame_width = int(self.get_parameter('frame_width').value)
        self.frame_height = int(self.get_parameter('frame_height').value)
        self.publish_rate_hz = max(1.0, float(self.get_parameter('publish_rate_hz').value))
        self.use_simulated_camera = bool(self.get_parameter('use_simulated_camera').value)
        self.use_windows_bridge = bool(self.get_parameter('use_windows_bridge').value)
        self.windows_python_path = str(self.get_parameter('windows_python_path').value).strip()
        self.show_window = bool(self.get_parameter('show_window').value)
        self.view_mode = str(self.get_parameter('view_mode').value).lower().strip()
        self.evidence_dir = os.path.expanduser(str(self.get_parameter('evidence_dir').value))

        self.detector_mode = str(self.get_parameter('detector_mode').value).lower().strip()
        self.model_path = str(self.get_parameter('model_path').value).strip()
        self.conf_threshold = float(self.get_parameter('conf_threshold').value)
        self.codo_classes = [str(c) for c in self.get_parameter('codo_classes').value]
        self.union_classes = [str(c) for c in self.get_parameter('union_classes').value]
        self.tee_classes = [str(c) for c in self.get_parameter('tee_classes').value]
        self.tubo_classes = [str(c) for c in self.get_parameter('tubo_classes').value]

        sim_codo = [float(v) for v in self.get_parameter('sim_codo_cm').value]
        sim_union = [float(v) for v in self.get_parameter('sim_union_cm').value]
        sim_tee = [float(v) for v in self.get_parameter('sim_tee_cm').value]
        sim_tubo = [float(v) for v in self.get_parameter('sim_tubo_cm').value]
        fixture_tubo = [float(v) for v in self.get_parameter('fixture_tubo_cm').value]
        self.sim_codo_cm = (sim_codo[0], sim_codo[1])
        self.sim_union_cm = (sim_union[0], sim_union[1])
        self.sim_tee_cm = (sim_tee[0], sim_tee[1])
        self.sim_tubo_cm = (sim_tubo[0], sim_tubo[1])
        self.fixture_tubo_cm = (fixture_tubo[0], fixture_tubo[1])

        self.auto_center_roi = bool(self.get_parameter('auto_center_roi').value)
        self._arena_center_u = float(self.get_parameter('px_center_u').value)
        self._arena_center_v = float(self.get_parameter('px_center_v').value)
        self._arena_updates = 0
        self._last_white_bases: List[Tuple[float, float, float]] = []
        self._white_base_stale = 0
        self._roi_kf = KalmanPoint2D(
            self._arena_center_u,
            self._arena_center_v,
            process_noise_accel=6.0,
            measurement_noise_px=12.0,
            velocity_damping=0.65,
        )
        self._last_roi_kf_ts: Optional[float] = None
        self.kalman_cfg = KalmanTrackerConfig(
            enabled=bool(self.get_parameter('kalman_enabled').value),
            process_noise_accel=float(self.get_parameter('kalman_process_noise_accel').value),
            measurement_noise_px=float(self.get_parameter('kalman_measurement_noise_px').value),
            velocity_damping=float(self.get_parameter('kalman_velocity_damping').value),
            gate_mahalanobis=float(self.get_parameter('kalman_gate_mahalanobis').value),
            max_gate_px=float(self.get_parameter('kalman_max_gate_px').value),
            min_hits=max(1, int(self.get_parameter('kalman_min_hits').value)),
            max_missed_frames=max(0, int(self.get_parameter('kalman_max_missed_frames').value)),
            yaw_alpha=float(self.get_parameter('kalman_yaw_alpha').value),
        )
        self.kalman_tracker = PvcKalmanTracker(self.kalman_cfg)
        self.rl_bandit_enabled = bool(self.get_parameter('rl_bandit_enabled').value)
        self.rl_classifier = PvcOnlineRLClassifier(
            model_path=str(self.get_parameter('rl_model_path').value),
            enabled=bool(self.get_parameter('rl_enabled').value),
            learning_rate=float(self.get_parameter('rl_learning_rate').value),
        )
        self._last_det_features: Dict[str, List[float]] = {}
        self._last_primary_det: Optional[Tuple[str, List[float]]] = None

        self.mapper = HomographyMapper(
            px_center_u=self._arena_center_u,
            px_center_v=self._arena_center_v,
            roi_radius_px=float(self.get_parameter('roi_radius_px').value),
            homography_r_px=float(self.get_parameter('homography_r_px').value),
            homography_r_cm=float(self.get_parameter('homography_r_cm').value),
            world_center_x_cm=float(self.get_parameter('world_center_x_cm').value),
            world_center_y_cm=float(self.get_parameter('world_center_y_cm').value),
            scale_x_gain=float(self.get_parameter('scale_x_gain').value),
            scale_y_gain=float(self.get_parameter('scale_y_gain').value),
            camera_offset_x_cm=float(self.get_parameter('camera_offset_x_cm').value),
            camera_offset_y_cm=float(self.get_parameter('camera_offset_y_cm').value),
        )

        self.opencv_cfg = OpenCvPvcConfig(
            min_area_px=float(self.get_parameter('min_area_px').value),
            max_area_px=float(self.get_parameter('max_area_px').value),
            pvc_hsv_lower=tuple(int(x) for x in self.get_parameter('pvc_hsv_lower').value),
            pvc_hsv_upper=tuple(int(x) for x in self.get_parameter('pvc_hsv_upper').value),
            use_separate_hsv=bool(self.get_parameter('use_separate_hsv').value),
            codo_hsv_lower=tuple(int(x) for x in self.get_parameter('codo_hsv_lower').value),
            codo_hsv_upper=tuple(int(x) for x in self.get_parameter('codo_hsv_upper').value),
            tubo_hsv_lower=tuple(int(x) for x in self.get_parameter('tubo_hsv_lower').value),
            tubo_hsv_upper=tuple(int(x) for x in self.get_parameter('tubo_hsv_upper').value),
            elbow_max_solidity=float(self.get_parameter('elbow_max_solidity').value),
            pipe_min_solidity=float(self.get_parameter('pipe_min_solidity').value),
            pipe_circularity_min=float(self.get_parameter('pipe_circularity_min').value),
            pipe_circle_max_area_px=float(self.get_parameter('pipe_circle_max_area_px').value),
            pipe_long_aspect_min=float(self.get_parameter('pipe_long_aspect_min').value),
            pipe_long_max_width_px=float(self.get_parameter('pipe_long_max_width_px').value),
            union_aspect_min=float(self.get_parameter('union_aspect_min').value),
            union_max_area_px=float(self.get_parameter('union_max_area_px').value),
            defect_depth_ratio_min=float(self.get_parameter('defect_depth_ratio_min').value),
            conf_threshold=self.conf_threshold,
            ignore_white_base=bool(self.get_parameter('ignore_white_base').value),
            white_base_min_area_px=float(self.get_parameter('white_base_min_area_px').value),
            white_base_min_radius_px=float(self.get_parameter('white_base_min_radius_px').value),
            white_base_min_circle_fill=float(self.get_parameter('white_base_min_circle_fill').value),
            detect_on_white_base=bool(self.get_parameter('detect_on_white_base').value),
            ignore_gripper_border=bool(self.get_parameter('ignore_gripper_border').value),
            border_margin_px=int(self.get_parameter('border_margin_px').value),
            min_pvc_mean_v=float(self.get_parameter('min_pvc_mean_v').value),
            max_pvc_mean_s=float(self.get_parameter('max_pvc_mean_s').value),
            bg_diff_threshold=float(self.get_parameter('bg_diff_threshold').value),
            detect_edge_pipe=bool(self.get_parameter('detect_edge_pipe').value),
            pipe_edge_min_width_px=float(self.get_parameter('pipe_edge_min_width_px').value),
            pipe_edge_max_width_px=float(self.get_parameter('pipe_edge_max_width_px').value),
            pipe_edge_min_length_px=float(self.get_parameter('pipe_edge_min_length_px').value),
            pipe_edge_min_aspect=float(self.get_parameter('pipe_edge_min_aspect').value),
            pipe_edge_min_solidity=float(self.get_parameter('pipe_edge_min_solidity').value),
            pipe_edge_min_rect_fill=float(self.get_parameter('pipe_edge_min_rect_fill').value),
            pipe_edge_min_v=float(self.get_parameter('pipe_edge_min_v').value),
            pipe_edge_max_s=float(self.get_parameter('pipe_edge_max_s').value),
            pipe_edge_max_area_px=float(self.get_parameter('pipe_edge_max_area_px').value),
            codo_z_cm=float(self.get_parameter('codo_z_cm').value),
            union_z_cm=float(self.get_parameter('union_z_cm').value),
            tee_z_cm=float(self.get_parameter('tee_z_cm').value),
            tubo_z_cm=float(self.get_parameter('tubo_z_cm').value),
        )

        # Publicadores por clase + JSON unificado + imagen anotada en directo
        self.pub_codo_pose = self.create_publisher(PoseStamped, '/vision/codo_pvc', 10)
        self.pub_union_pose = self.create_publisher(PoseStamped, '/vision/union_pvc', 10)
        self.pub_tee_pose = self.create_publisher(PoseStamped, '/vision/tee_pvc', 10)
        self.pub_tubo_pose = self.create_publisher(PoseStamped, '/vision/tubo_pvc', 10)
        self.pub_codo_cm = self.create_publisher(Point, '/vision/codo_pvc_cm', 10)
        self.pub_union_cm = self.create_publisher(Point, '/vision/union_pvc_cm', 10)
        self.pub_tee_cm = self.create_publisher(Point, '/vision/tee_pvc_cm', 10)
        self.pub_tubo_cm = self.create_publisher(Point, '/vision/tubo_pvc_cm', 10)
        self.pub_detections_json = self.create_publisher(String, '/vision/pvc_detections', 10)
        self.pub_image = self.create_publisher(Image, '/vision/imagen_procesada', 5)
        self.pub_vision_event = self.create_publisher(String, '/vision/events', 10)

        # Control dinámico desde la HMI
        self.sub_cmd = self.create_subscription(String, '/vision/command', self._cb_command, 10)

        self._cam_lock = threading.Lock()
        self.bridge = CvBridge()
        self.yolo_model = None
        self.active_mode = 'opencv'
        self._init_detector()

        self.cap: Optional[cv2.VideoCapture] = None
        self.win_bridge: Optional[WindowsCameraBridge] = None
        self.camera_live = False
        self.camera_backend = 'SIM-CAM'
        self.active_recipe = 'E2'
        self._v4l2_fourcc = 'MJPG'
        self._active_v4l2_path: Optional[str] = None
        self._last_valid_live_frame = None
        self._corrupt_streak = 0
        self._last_frame_raw = None
        self._last_frame_annotated = None
        self._bg_reference_bgr = None
        self._last_payload: Dict = {}
        self._frame_timestamps: List[float] = []

        if not self.use_simulated_camera:
            self._init_camera()
        else:
            self.get_logger().info('Modo cámara sintética habilitado (use_simulated_camera:=true).')

        self.window_name = 'Vision_PVC_En_Directo'
        self.window_created = False

        self.timer = self.create_timer(1.0 / self.publish_rate_hz, self._timer_callback)
        self.get_logger().info(
            f'pvc_vision_node iniciado | detector={self.active_mode} | '
            f'backend={self.camera_backend} | camera_live={self.camera_live} | rate={self.publish_rate_hz:.1f} Hz'
        )

    def _resolve_model_path(self, raw_path: str) -> Optional[str]:
        if not raw_path:
            return None
        expanded = os.path.expanduser(raw_path)
        if os.path.isfile(expanded):
            return expanded
        try:
            share_dir = get_package_share_directory('pincher_vision')
            candidate = os.path.join(share_dir, 'models', raw_path)
            if os.path.isfile(candidate):
                return candidate
        except Exception:
            pass
        return None

    def _init_detector(self) -> None:
        if self.detector_mode == 'opencv':
            self.active_mode = 'opencv'
            return

        resolved = self._resolve_model_path(self.model_path)
        if HAS_ULTRALYTICS and resolved is not None:
            try:
                self.yolo_model = YOLO(resolved)
                self.active_mode = 'yolo'
                self.get_logger().info(f'Modelo YOLOv8 cargado desde: {resolved}')
                return
            except Exception as exc:
                self.get_logger().warning(f'No se pudo cargar YOLOv8 ({exc}); usando OpenCV.')
        else:
            if self.detector_mode == 'yolo':
                self.get_logger().warning(
                    'detector_mode=yolo solicitado, pero falta ultralytics o un model_path .pt válido. '
                    'Usando detector OpenCV PVC como respaldo.'
                )
            else:
                self.get_logger().info('Sin modelo YOLO configurado; usando detector OpenCV PVC (4 clases).')
        self.active_mode = 'opencv'

    def _release_cameras(self) -> None:
        if self.cap is not None:
            try:
                self.cap.release()
            except Exception:
                pass
            self.cap = None
        if self.win_bridge is not None:
            try:
                self.win_bridge.stop()
            except Exception:
                pass
            self.win_bridge = None
        self.camera_live = False
        self._active_v4l2_path = None

    def _try_open_v4l2_device(self, cand: str, preferred_fourcc: str = 'MJPG') -> bool:
        """Abre /dev/video* con BUFFERSIZE=2 y FPS moderado; valida que el frame no venga truncado."""
        order = (
            [('MJPG', 15.0), ('YUYV', 10.0)]
            if preferred_fourcc.upper() == 'MJPG'
            else [('YUYV', 10.0), ('MJPG', 15.0)]
        )
        for fourcc, fps_cap in order:
            cap = None
            try:
                cap = cv2.VideoCapture(cand, cv2.CAP_V4L2)
                if cap is None or not cap.isOpened():
                    if cap is not None:
                        cap.release()
                    continue
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.frame_width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.frame_height)
                cap.set(cv2.CAP_PROP_FPS, fps_cap)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)

                good_frame = None
                for _ in range(4):
                    ok, test_f = cap.read()
                    if ok and test_f is not None and not _is_frame_truncated(test_f):
                        good_frame = test_f
                        break
                    time.sleep(0.05)

                if good_frame is not None:
                    self.cap = cap
                    self.camera_live = True
                    self._v4l2_fourcc = fourcc
                    self._active_v4l2_path = cand
                    self._last_valid_live_frame = good_frame
                    self._corrupt_streak = 0
                    self.camera_backend = f'V4L2 ({cand} {fourcc})'
                    self.use_simulated_camera = False
                    self.get_logger().info(
                        f'Cámara Linux V4L2 abierta en {cand} ({self.frame_width}x{self.frame_height}, '
                        f'{fourcc} @ {fps_cap:.0f} FPS, buf=2).'
                    )
                    return True
                cap.release()
            except Exception:
                if cap is not None:
                    cap.release()
        return False

    def _init_camera(self) -> None:
        with self._cam_lock:
            self._release_cameras()
            dev_path = self.camera_device.strip()

            # 1. Stream de red explícito (RTSP / HTTP MJPEG)
            if dev_path.startswith(('http://', 'https://', 'rtsp://')):
                cap = cv2.VideoCapture(dev_path)
                if cap is not None and cap.isOpened():
                    self.cap = cap
                    self.camera_live = True
                    self.camera_backend = 'NET-STREAM'
                    self.use_simulated_camera = False
                    self.get_logger().info(f'Cámara de red abierta en directo: {dev_path}')
                    return
                if cap is not None:
                    cap.release()

            # 2. Dispositivo Linux V4L2 (/dev/video* vía nativo o usbipd)
            if os.path.islink(dev_path):
                dev_path = os.path.realpath(dev_path)

            linux_candidates = []
            if dev_path.startswith('/dev/video'):
                linux_candidates.append(dev_path)
            elif dev_path.isdigit() and os.path.exists(f'/dev/video{dev_path}'):
                linux_candidates.append(f'/dev/video{dev_path}')
            for fb in ('/dev/video0', '/dev/video2', '/dev/video4'):
                if os.path.exists(fb) and fb not in linux_candidates:
                    linux_candidates.append(fb)

            for cand in linux_candidates:
                if self._try_open_v4l2_device(cand, preferred_fourcc=self._v4l2_fourcc):
                    return

            # 3. Puente automático de cámara Windows -> WSL2 (sin firewall ni configuración extra)
            if self.use_windows_bridge:
                idx = int(dev_path) if dev_path.isdigit() else 0
                bridge = WindowsCameraBridge(
                    device_index=idx,
                    width=self.frame_width,
                    height=self.frame_height,
                    fps=self.publish_rate_hz,
                    jpeg_quality=85,
                    windows_python_path=self.windows_python_path,
                )
                if bridge.start(wait_first_frame_sec=12.0):
                    self.win_bridge = bridge
                    self.camera_live = True
                    self.camera_backend = f'WIN-CAM #{idx} EN VIVO'
                    self.use_simulated_camera = False
                    self.get_logger().info(
                        f'Cámara Windows #{idx} conectada EN DIRECTO vía puente WSL2 '
                        f'({self.frame_width}x{self.frame_height} @ {self.publish_rate_hz:.0f} Hz).'
                    )
                    return
                self.get_logger().warning(f'Puente Windows cámara #{idx} no disponible: {bridge.last_error}')

            # 4. Fallback cámara sintética
            self.camera_live = False
            self.camera_backend = 'SIM-CAM'
            self.use_simulated_camera = True
            self.get_logger().warning(
                'No se encontró cámara en directo (/dev/video* ni puente Windows); usando cámara sintética PVC.'
            )

    def _cb_command(self, msg: String) -> None:
        raw = msg.data.strip()
        upper = raw.upper()

        if upper.startswith('VIEW:'):
            mode = upper.split(':', 1)[1].strip().lower()
            if mode in ('rgb', 'mask', 'split'):
                self.view_mode = mode
                self.pub_vision_event.publish(String(data=f'Vista de visión cambiada a {mode.upper()}'))
            return

        if upper.startswith('CAM:'):
            target = raw.split(':', 1)[1].strip()
            if target.upper() == 'SIM':
                with self._cam_lock:
                    self._release_cameras()
                    self.use_simulated_camera = True
                    self.camera_backend = 'SIM-CAM'
                self._bg_reference_bgr = None
                self._last_white_bases = ()
                self.kalman_tracker.reset()
                self.pub_vision_event.publish(String(data='Cámara cambiada a modo SIMULADA'))
            else:
                self.camera_device = target
                self.use_simulated_camera = False
                self._init_camera()
                self._bg_reference_bgr = None
                self._last_white_bases = ()
                self.kalman_tracker.reset()
                self.pub_vision_event.publish(String(data=f'Fuente de cámara activa: {self.camera_backend}'))
            return

        if upper.startswith('RECIPE:'):
            self.active_recipe = upper.split(':', 1)[1].strip()
            return

        if upper.startswith('HSV:'):
            try:
                vals = [int(float(x)) for x in raw.split(':', 1)[1].split(',')]
                if len(vals) == 6:
                    self.opencv_cfg.pvc_hsv_lower = (vals[0], vals[1], vals[2])
                    self.opencv_cfg.pvc_hsv_upper = (vals[3], vals[4], vals[5])
                    self.pub_vision_event.publish(
                        String(data=f'Umbrales HSV actualizados: low={vals[:3]} high={vals[3:]}')
                    )
            except Exception as exc:
                self.get_logger().warning(f'Formato HSV inválido ({raw}): {exc}')
            return

        if upper.startswith('SHOW_WINDOW:'):
            flag = upper.split(':', 1)[1].strip() in ('1', 'TRUE', 'ON')
            self.show_window = flag
            if not flag and self.window_created:
                cv2.destroyWindow(self.window_name)
                self.window_created = False
            return

        if upper == 'CAPTURE_BG':
            if self._last_frame_raw is not None:
                self._bg_reference_bgr = self._last_frame_raw.copy()
                self.kalman_tracker.reset()
                self.pub_vision_event.publish(
                    String(data='Fondo de referencia capturado (base blanca ignorada).')
                )
            else:
                self.pub_vision_event.publish(
                    String(data='No hay frame disponible todavía para fijar fondo de referencia.')
                )
            return

        if upper == 'CLEAR_BG':
            self._bg_reference_bgr = None
            self.kalman_tracker.reset()
            self.pub_vision_event.publish(
                String(data='Fondo de referencia limpiado (modo automático).')
            )
            return

        if upper.startswith('KALMAN:'):
            flag = upper.split(':', 1)[1].strip() in ('1', 'TRUE', 'ON')
            self.kalman_cfg.enabled = flag
            self.kalman_tracker.reset()
            self.pub_vision_event.publish(
                String(data=f'Filtro de Kalman 2D: {"ACTIVO" if flag else "DESACTIVADO"}')
            )
            return

        if upper == 'KALMAN_RESET':
            self.kalman_tracker.reset()
            self.pub_vision_event.publish(String(data='Pistas del Filtro de Kalman reiniciadas.'))
            return

        if upper.startswith('RL:'):
            flag = upper.split(':', 1)[1].strip() in ('1', 'TRUE', 'ON')
            self.rl_classifier.enabled = flag
            self.pub_vision_event.publish(
                String(data=f'Refuerzo en línea RL: {"ACTIVO" if flag else "DESACTIVADO"}')
            )
            return

        if upper.startswith('RL_BANDIT:'):
            flag = upper.split(':', 1)[1].strip() in ('1', 'TRUE', 'ON')
            self.rl_bandit_enabled = flag
            self.pub_vision_event.publish(
                String(data=f'Bandit HSV adaptativo: {"ACTIVO" if flag else "DESACTIVADO"}')
            )
            return

        if upper.startswith('RL_REWARD:'):
            parts = raw.split(':')
            try:
                r_val = float(parts[1].strip())
            except (IndexError, ValueError):
                return
            target_lbl = parts[2].strip().lower() if len(parts) >= 3 and parts[2].strip() else ''
            feats = None
            act_lbl = target_lbl
            if target_lbl and target_lbl in self._last_det_features:
                feats = self._last_det_features[target_lbl]
            elif self._last_primary_det is not None:
                act_lbl, feats = self._last_primary_det
            if feats is not None and act_lbl:
                res = self.rl_classifier.apply_reward(feats, act_lbl, r_val, update_bandit=True, save=True)
                if self.rl_bandit_enabled:
                    arm = self.rl_classifier.bandit.select_next_arm()
                    self.opencv_cfg.pvc_hsv_lower = arm.hsv_lower
                    self.opencv_cfg.pvc_hsv_upper = arm.hsv_upper
                    self.opencv_cfg.min_pvc_mean_v = arm.min_pvc_mean_v
                    self.opencv_cfg.max_pvc_mean_s = arm.max_pvc_mean_s
                st = res.get('stats', {})
                self.pub_vision_event.publish(
                    String(
                        data=f'RL Recompensa {r_val:+.2f} en {act_lbl} | '
                        f'exp={st.get("total_updates", 0)} | R_prom={st.get("avg_reward", 0.0):+.2f} | '
                        f'peso={st.get("policy_weight", 0.0):.2f}'
                    )
                )
            else:
                self.pub_vision_event.publish(
                    String(data='RL Recompensa ignorada: aún no hay detección reciente en memoria.')
                )
            return

        if upper.startswith('RL_CORRECT:'):
            parts = [p.strip().lower() for p in raw.split(':')[1:] if p.strip()]
            if not parts:
                return
            if len(parts) >= 2:
                src_lbl, true_lbl = parts[0], parts[1]
            else:
                src_lbl, true_lbl = '', parts[0]
            if true_lbl not in RL_CLASSES:
                self.pub_vision_event.publish(String(data=f'Clase RL inválida: {true_lbl}'))
                return
            feats = self._last_det_features.get(src_lbl) if src_lbl else None
            if feats is None and self._last_primary_det is not None:
                feats = self._last_primary_det[1]
            if feats is not None:
                res = self.rl_classifier.apply_correction(feats, true_lbl, save=True)
                st = res.get('stats', {})
                self.pub_vision_event.publish(
                    String(
                        data=f'RL Corrección -> {true_lbl} guardada | '
                        f'exp={st.get("total_updates", 0)} | corr={st.get("corrections", 0)} | '
                        f'peso={st.get("policy_weight", 0.0):.2f}'
                    )
                )
            else:
                self.pub_vision_event.publish(
                    String(data='RL Corrección ignorada: coloca una pieza visible primero.')
                )
            return

        if upper == 'RL_RESET':
            self.rl_classifier.reset(save=True)
            self.pub_vision_event.publish(String(data='Modelo RL reiniciado (pesos y buffer en cero).'))
            return

        if upper.startswith('SNAPSHOT'):
            tag = raw.split(':', 1)[1].strip() if ':' in raw else 'manual'
            saved = self._save_evidence_snapshot(tag)
            if saved:
                self.pub_vision_event.publish(String(data=f'Evidencia guardada: {saved}'))
            return

    def _save_evidence_snapshot(self, tag: str) -> Optional[str]:
        if self._last_frame_annotated is None:
            return None
        try:
            os.makedirs(self.evidence_dir, exist_ok=True)
            ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            safe_tag = ''.join(ch if ch.isalnum() or ch in ('_', '-') else '_' for ch in tag)[:32]
            base = os.path.join(self.evidence_dir, f'vision_{ts}_{safe_tag}')
            cv2.imwrite(f'{base}_anotada.jpg', self._last_frame_annotated)
            if self._last_frame_raw is not None:
                cv2.imwrite(f'{base}_cruda.jpg', self._last_frame_raw)
            with open(f'{base}_meta.json', 'w', encoding='utf-8') as f:
                json.dump(self._last_payload, f, indent=2, ensure_ascii=False)
            return f'{base}_anotada.jpg'
        except Exception as exc:
            self.get_logger().error(f'No se pudo guardar evidencia visual: {exc}')
            return None

    def _detect_yolo(self, frame_bgr) -> Tuple[List[PvcDetection], List[PvcDetection]]:
        if self.yolo_model is None:
            return [], []
        results = self.yolo_model(frame_bgr, conf=min(0.25, self.conf_threshold), verbose=False)
        best: Dict[str, PvcDetection] = {}
        all_dets: List[PvcDetection] = []

        z_map = {
            'codo_pvc': self.opencv_cfg.codo_z_cm,
            'union_pvc': self.opencv_cfg.union_z_cm,
            'tee_pvc': self.opencv_cfg.tee_z_cm,
            'tubo_pvc': self.opencv_cfg.tubo_z_cm,
        }

        for result in results:
            for box in result.boxes:
                cls_id = int(box.cls[0].item())
                raw_name = str(self.yolo_model.names.get(cls_id, f'class_{cls_id}'))
                label = map_yolo_class_to_pvc_target(
                    raw_name,
                    self.codo_classes,
                    self.tubo_classes,
                    self.union_classes,
                    self.tee_classes,
                )
                if label is None:
                    continue

                conf = float(box.conf[0].item())
                final_label = label if conf >= self.conf_threshold else 'incierta'
                xyxy = box.xyxy[0].cpu().numpy()
                x1, y1, x2, y2 = (int(xyxy[0]), int(xyxy[1]), int(xyxy[2]), int(xyxy[3]))
                u = float((x1 + x2) * 0.5)
                v = float((y1 + y2) * 0.5)
                if not self.mapper.is_inside_roi(u, v):
                    continue

                det_u, det_v, det_yaw = u, v, 0.0
                align_err_y: Optional[float] = None
                tcp_ang_y: Optional[float] = None
                lat_vec_y: Optional[List[float]] = None
                if final_label == 'codo_pvc':
                    fh, fw = frame_bgr.shape[:2]
                    rx0, ry0 = max(0, x1), max(0, y1)
                    rx1, ry1 = min(fw, x2), min(fh, y2)
                    if (rx1 - rx0) >= 8 and (ry1 - ry0) >= 8:
                        roi_crop = frame_bgr[ry0:ry1, rx0:rx1]
                        roi_mask = segment_pvc_hsv(
                            roi_crop, self.opencv_cfg.pvc_hsv_lower, self.opencv_cfg.pvc_hsv_upper
                        )
                        rcnts, _ = cv2.findContours(roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                        if rcnts:
                            best_c = max(rcnts, key=cv2.contourArea)
                            if cv2.contourArea(best_c) >= 150.0:
                                best_c_full = best_c + np.array([[[rx0, ry0]]], dtype=best_c.dtype)
                                det_u, det_v, det_yaw, align_err_y, tcp_ang_y = _compute_parallel_leg_grasp(
                                    best_c_full, u, v, 0.0, self.mapper, frame_bgr.shape
                                )
                                lat_vec_y = compute_lateral_world_vec(det_u, det_v, det_yaw, self.mapper)

                x_cm, y_cm = self.mapper.pixel_to_world_cm(det_u, det_v)
                z_cm = z_map.get(label, self.opencv_cfg.codo_z_cm)
                area = float(max(0, x2 - x1) * max(0, y2 - y1))
                w = max(1, x2 - x1)
                h = max(1, y2 - y1)
                det = PvcDetection(
                    label=final_label,
                    raw_class=raw_name,
                    confidence=round(conf, 3),
                    u=round(det_u, 1),
                    v=round(det_v, 1),
                    x_cm=x_cm,
                    y_cm=y_cm,
                    z_cm=z_cm,
                    yaw_deg=round(det_yaw, 1),
                    bbox=(x1, y1, x2, y2),
                    area_px=round(area, 1),
                    solidity=1.0,
                    aspect_ratio=round(max(w, h) / min(w, h), 3),
                    source='yolo',
                    approach_align_err_deg=align_err_y,
                    tcp_base_angle_deg=tcp_ang_y,
                    lateral_vec_world=lat_vec_y,
                    bbox_center_world=compute_bbox_center_world((x1, y1, x2, y2), self.mapper),
                )
                all_dets.append(det)
                if final_label in ALL_PVC_LABELS:
                    prev = best.get(final_label)
                    if prev is None or det.confidence > prev.confidence:
                        best[final_label] = det

        return [best[k] for k in ALL_PVC_LABELS if k in best], all_dets

    def _publish_detection(self, det: PvcDetection, stamp) -> None:
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'world'
        pose.pose.position.x = det.x_cm / 100.0
        pose.pose.position.y = det.y_cm / 100.0
        pose.pose.position.z = det.z_cm / 100.0
        qx, qy, qz, qw = _yaw_deg_to_quat(det.yaw_deg)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        pt_cm = Point(x=det.x_cm, y=det.y_cm, z=det.z_cm)

        if det.label == 'codo_pvc':
            self.pub_codo_pose.publish(pose)
            self.pub_codo_cm.publish(pt_cm)
        elif det.label == 'union_pvc':
            self.pub_union_pose.publish(pose)
            self.pub_union_cm.publish(pt_cm)
        elif det.label == 'tee_pvc':
            self.pub_tee_pose.publish(pose)
            self.pub_tee_cm.publish(pt_cm)
        elif det.label == 'tubo_pvc':
            self.pub_tubo_pose.publish(pose)
            self.pub_tubo_cm.publish(pt_cm)

    def _acquire_frame(self):
        with self._cam_lock:
            if self.win_bridge is not None and self.win_bridge.is_running:
                ok, frame = self.win_bridge.read()
                if ok and frame is not None:
                    return frame, self.camera_backend, True
            if self.cap is not None and self.cap.isOpened():
                ok, frame = self.cap.read()
                if ok and frame is not None:
                    if not _is_frame_truncated(frame):
                        self._corrupt_streak = 0
                        self._last_valid_live_frame = frame
                        return frame, self.camera_backend, True

                    # Frame truncado por congestión USB/IP: descartar y recuperar si persiste
                    self._corrupt_streak += 1
                    if self._corrupt_streak >= 10 and self._active_v4l2_path is not None:
                        alt_fourcc = 'YUYV' if self._v4l2_fourcc == 'MJPG' else 'MJPG'
                        cand = self._active_v4l2_path
                        self.get_logger().warning(
                            f'Detectados {self._corrupt_streak} frames truncados en {cand} ({self._v4l2_fourcc}); '
                            f'reabriendo automáticamente en {alt_fourcc}...'
                        )
                        self._release_cameras()
                        self._try_open_v4l2_device(cand, preferred_fourcc=alt_fourcc)
                    if self._last_valid_live_frame is not None:
                        return self._last_valid_live_frame.copy(), self.camera_backend, True
                    return frame, self.camera_backend, True

        frame = generate_synthetic_pvc_frame(
            self.mapper,
            codo_cm=self.sim_codo_cm,
            tubo_cm=self.sim_tubo_cm,
            width=self.frame_width,
            height=self.frame_height,
            union_cm=self.sim_union_cm,
            tee_cm=self.sim_tee_cm,
        )
        return frame, 'SIM-CAM', False

    def _timer_callback(self) -> None:
        frame, source_tag, is_live = self._acquire_frame()
        now_m = time.monotonic()
        self._frame_timestamps.append(now_m)
        self._frame_timestamps = [t for t in self._frame_timestamps if now_m - t <= 2.0]
        fps = (
            (len(self._frame_timestamps) - 1) / max(0.001, self._frame_timestamps[-1] - self._frame_timestamps[0])
            if len(self._frame_timestamps) >= 2
            else 0.0
        )

        hsv_mask = None
        det_meta: Dict = {}
        if self.active_mode == 'yolo':
            best_dets, all_dets = self._detect_yolo(frame)
        else:
            best_dets, all_dets, hsv_mask = detect_pvc_opencv_detailed(
                frame,
                self.mapper,
                self.opencv_cfg,
                background_bgr=self._bg_reference_bgr,
                out_meta=det_meta,
                known_white_bases=self._last_white_bases,
                rl_classifier=self.rl_classifier,
            )
        ignored_bases = det_meta.get('ignored_bases', [])
        for d in all_dets:
            if d.features:
                self._last_det_features[d.label] = list(d.features)
                if d.label in ALL_PVC_LABELS:
                    self._last_primary_det = (d.label, list(d.features))

        # Memoria corta del círculo blanco (mantiene centrado el ROI ante oclusiones momentáneas)
        if ignored_bases:
            self._last_white_bases = list(ignored_bases)
            self._white_base_stale = 0
        else:
            self._white_base_stale += 1
            if self._white_base_stale > 25:
                self._last_white_bases = []

        # Centrado automático del círculo ROI estabilizado por Filtro de Kalman 2D
        if self.auto_center_roi and is_live:
            ref_bases = ignored_bases if ignored_bases else self._last_white_bases
            arena_ctr = estimate_arena_center(frame, ref_bases)
            if arena_ctr is not None:
                dt_roi = (now_m - self._last_roi_kf_ts) if self._last_roi_kf_ts is not None else 0.06
                self._last_roi_kf_ts = now_m
                self._roi_kf.predict(dt_roi)
                ru, rv = self._roi_kf.update(arena_ctr[0], arena_ctr[1])
                self._arena_center_u, self._arena_center_v = ru, rv
                self._arena_updates += 1
                if math.hypot(
                    self._arena_center_u - self.mapper.px_center_u,
                    self._arena_center_v - self.mapper.px_center_v,
                ) >= 2.0:
                    self.mapper = HomographyMapper(
                        px_center_u=round(self._arena_center_u, 1),
                        px_center_v=round(self._arena_center_v, 1),
                        roi_radius_px=self.mapper.roi_radius_px,
                        homography_r_px=self.mapper.homography_r_px,
                        homography_r_cm=self.mapper.homography_r_cm,
                        world_center_x_cm=self.mapper.world_center_x_cm,
                        world_center_y_cm=self.mapper.world_center_y_cm,
                        scale_x_gain=self.mapper.scale_x_gain,
                        scale_y_gain=self.mapper.scale_y_gain,
                        camera_offset_x_cm=self.mapper.camera_offset_x_cm,
                        camera_offset_y_cm=self.mapper.camera_offset_y_cm,
                    )

        # Estabilización temporal con Filtro de Kalman 2D (posición, velocidad, orientación y anti-parpadeo)
        best_dets, all_dets, kalman_meta = self.kalman_tracker.step(
            all_dets,
            self.mapper,
            timestamp_s=now_m,
        )

        stamp = self.get_clock().now().to_msg()
        det_map: Dict[str, Optional[dict]] = {
            'codo_pvc': None,
            'union_pvc': None,
            'tee_pvc': None,
            'tubo_pvc': None,
        }
        for det in best_dets:
            self._publish_detection(det, stamp)
            det_map[det.label] = det.to_dict()

        counts_by_class = {
            'codo_pvc': sum(1 for d in all_dets if d.label == 'codo_pvc'),
            'union_pvc': sum(1 for d in all_dets if d.label == 'union_pvc'),
            'tee_pvc': sum(1 for d in all_dets if d.label == 'tee_pvc'),
            'tubo_pvc': sum(1 for d in all_dets if d.label == 'tubo_pvc'),
            'incierta': sum(1 for d in all_dets if d.label == 'incierta'),
        }
        uncertain_list = [d.to_dict() for d in all_dets if d.label == 'incierta']
        verification = verify_assembly_scene(all_dets, self.active_recipe, self.fixture_tubo_cm)

        white_base_world = None
        wb_ref = ignored_bases[0] if ignored_bases else (self._last_white_bases[0] if self._last_white_bases else None)
        if wb_ref is not None:
            wb_x, wb_y = self.mapper.pixel_to_world_cm(wb_ref[0], wb_ref[1])
            wb_x2, wb_y2 = self.mapper.pixel_to_world_cm(wb_ref[0] + wb_ref[2], wb_ref[1])
            wb_r = math.hypot(wb_x2 - wb_x, wb_y2 - wb_y)
            white_base_world = {
                'x_cm': round(float(wb_x), 2),
                'y_cm': round(float(wb_y), 2),
                'radius_cm': round(float(wb_r), 2),
            }

        payload = {
            'timestamp': round(time.time(), 3),
            'mode': self.active_mode,
            'camera_live': is_live,
            'source_tag': source_tag,
            'camera_device': self.camera_device,
            'view_mode': self.view_mode,
            'fps': round(fps, 1),
            'hsv_lower': list(self.opencv_cfg.pvc_hsv_lower),
            'hsv_upper': list(self.opencv_cfg.pvc_hsv_upper),
            'fixture_tubo_cm': list(self.fixture_tubo_cm),
            'roi_center_px': [round(self.mapper.px_center_u, 1), round(self.mapper.px_center_v, 1)],
            'white_bases_ignored': len(ignored_bases),
            'white_base_world': white_base_world,
            'bg_reference_active': self._bg_reference_bgr is not None,
            'kalman_enabled': bool(kalman_meta.get('enabled', False)),
            'kalman_confirmed_tracks': int(kalman_meta.get('confirmed_tracks', 0)),
            'kalman_tracks': kalman_meta.get('tracks', []),
            'rl_stats': self.rl_classifier.stats(),
            'codo': det_map['codo_pvc'],
            'union': det_map['union_pvc'],
            'tee': det_map['tee_pvc'],
            'tubo': det_map['tubo_pvc'],
            'inciertas': uncertain_list,
            'counts_by_class': counts_by_class,
            'all_detections': [d.to_dict() for d in all_dets],
            'verification': verification,
        }
        self._last_payload = payload
        self.pub_detections_json.publish(String(data=json.dumps(payload)))

        kf_tag = 'KF:ON' if kalman_meta.get('enabled') else 'KF:OFF'
        rl_tag = f'RL:{self.rl_classifier.total_updates}' if self.rl_classifier.enabled else 'RL:OFF'
        status_line = (
            f'{source_tag} | {fps:.1f} FPS | {self.active_mode.upper()} {kf_tag} {rl_tag} | '
            f'C:{counts_by_class["codo_pvc"]} U:{counts_by_class["union_pvc"]} '
            f'T:{counts_by_class["tee_pvc"]} Tubo:{counts_by_class["tubo_pvc"]} '
            f'Inc:{counts_by_class["incierta"]}'
        )
        annotated = draw_pvc_overlays(
            frame,
            all_dets,
            self.mapper,
            status_text=status_line,
            fixture_tubo_cm=self.fixture_tubo_cm,
            hsv_mask=hsv_mask,
            view_mode=self.view_mode,
            ignored_bases=ignored_bases,
        )
        self._last_frame_raw = frame
        self._last_frame_annotated = annotated

        try:
            img_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
            img_msg.header.stamp = stamp
            img_msg.header.frame_id = 'camera_link'
            self.pub_image.publish(img_msg)
        except Exception as exc:
            self.get_logger().error(f'Error publicando /vision/imagen_procesada: {exc}')

        if self.show_window:
            if not self.window_created:
                cv2.namedWindow(self.window_name, cv2.WINDOW_AUTOSIZE)
                self.window_created = True
            cv2.imshow(self.window_name, annotated)
            cv2.waitKey(1)

    def destroy_node(self) -> bool:
        with self._cam_lock:
            self._release_cameras()
        if self.window_created:
            cv2.destroyAllWindows()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PvcVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
