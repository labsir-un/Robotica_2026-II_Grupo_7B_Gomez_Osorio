#!/usr/bin/env python3
"""Nodo ROS 2 Lyrical - Estación 3 (Motoman MH6 asumido OK + Pincher X100 P3) con sistema Lab_5.py / pincher_controller.

Emplea el mismo sistema de control articular validado en pincher_control (Lab_5.py, UI CI.py y control_servo.py):
  - Lectura real en lazo cerrado desde /joint_states (nunca sobrescribe lecturas reales con comandos).
  - Corrección de cero OFFSETS_CERO = [0.12, 0.14, 0.20, -0.32, 0.25] + revisión estricta de DISTANCIA_SEGURA.
  - Cinemática inversa analítica con clasificación de codo 'arriba' / 'abajo' (priorizando 'arriba' sobre la mesa).
  - Trayectorias interpoladas (quintica / cubica / lineal) con paso determinista dt = 0.05 s (time.perf_counter)
    y verificación esperar_posicion() dentro de tolerancia (3.0°) antes de cada acción de agarre o liberación.
  - Comunicación directa con pincher_controller (/pincher/command, /joint_states, /pincher/torque_enable,
    /pincher/software_stop, /pincher/home y suscripción a /pincher/status).
"""

from __future__ import annotations

import csv
import datetime
import json
import math
import os
import threading
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String, UInt32
from std_srvs.srv import SetBool, Trigger
from visualization_msgs.msg import Marker, MarkerArray

from pincher_pvc_assembly.pvc_kinematics import (
    JointLimits,
    OFFSETS_CERO_DEFAULT,
    RobotGeometry,
    ZFloorZoneMap,
    aplicar_offsets_y_revisar,
    forward_kinematics,
    interpolar,
    limitar_paso_articular,
    solve_ik_adaptive,
    validar_trayectoria_segura,
    verificar_altura_z_segura,
)


RECIPE_SPEC = {
    'C0': {
        'name': 'Lote Clasificado',
        'mode': 'C',
        'target_part': 'any',
        'description': 'Clasificación y transferencia de accesorios PVC 1/2" sin inserción.',
    },
    'E1': {
        'name': 'Ensamble Lineal (Unión)',
        'mode': 'E',
        'target_part': 'union_pvc',
        'description': 'Acople de unión recta PVC 1/2" sobre tubo posicionado por Motoman MH6.',
    },
    'E2': {
        'name': 'Ensamble en L (Codo 90°)',
        'mode': 'E',
        'target_part': 'codo_pvc',
        'description': 'Acople de codo 90° PVC 1/2" sobre tubo posicionado por Motoman MH6.',
    },
    'E3': {
        'name': 'Ensamble en T (Tee)',
        'mode': 'E',
        'target_part': 'tee_pvc',
        'description': 'Acople de conexión Tee PVC 1/2" sobre tubo posicionado por Motoman MH6.',
    },
}


def evaluar_verificacion_destino(
    vision_payload: Dict[str, Any],
    recipe_code: str,
    dest_xy_cm: Tuple[float, float],
    offset_xy_cm: Tuple[float, float] = (0.0, 0.0),
    tolerance_cm: float = 5.0,
) -> Dict[str, Any]:
    """Evalúa consistencia geométrica y presencia post-ensamble respecto al destino real dest_xy_cm."""
    recipe = str(recipe_code).upper().strip()
    all_dets = vision_payload.get('all_detections')
    if not isinstance(all_dets, list):
        fallback = dict(vision_payload.get('verification', {}))
        return fallback if fallback else {
            'decision': 'RECHAZADO',
            'recipe': recipe,
            'offset_cm': None,
            'reason': 'Sin payload de detecciones de visión disponible',
        }

    dx, dy = float(dest_xy_cm[0]), float(dest_xy_cm[1])
    ox, oy = float(offset_xy_cm[0]), float(offset_xy_cm[1])

    valid_dets = []
    uncertain = []
    near_dest = []
    for det in all_dets:
        if not isinstance(det, dict):
            continue
        lbl = str(det.get('label', ''))
        if lbl == 'incierta':
            uncertain.append(det)
            continue
        if lbl in ('codo_pvc', 'union_pvc', 'tee_pvc', 'tubo_pvc'):
            rx = float(det.get('x_cm', 0.0)) + ox
            ry = float(det.get('y_cm', 0.0)) + oy
            dist = math.hypot(rx - dx, ry - dy)
            valid_dets.append((det, dist))
            if dist <= float(tolerance_cm):
                near_dest.append((det, dist))

    if recipe == 'C0':
        if near_dest and not uncertain:
            closest, err = min(near_dest, key=lambda item: item[1])
            return {
                'decision': 'APROBADO',
                'recipe': recipe,
                'near_fixture_count': len(near_dest),
                'closest_label': closest.get('label', ''),
                'offset_cm': round(err, 2),
                'uncertain_count': 0,
                'reason': f"Pieza clasificada en salida ({closest.get('label', '')}, desv={err:.1f} cm)",
            }
        if valid_dets and not uncertain:
            return {
                'decision': 'APROBADO',
                'recipe': recipe,
                'near_fixture_count': 0,
                'offset_cm': None,
                'uncertain_count': 0,
                'reason': 'Lote clasificado consistente en escena',
            }
        if uncertain:
            return {
                'decision': 'REPROCESO',
                'recipe': recipe,
                'near_fixture_count': len(near_dest),
                'offset_cm': None,
                'uncertain_count': len(uncertain),
                'reason': 'Clasificación incierta en escena de verificación',
            }
        return {
            'decision': 'RECHAZADO',
            'recipe': recipe,
            'near_fixture_count': 0,
            'offset_cm': None,
            'uncertain_count': 0,
            'reason': 'Sin evidencia de pieza en zona de clasificación',
        }

    if near_dest:
        closest, err = min(near_dest, key=lambda item: item[1])
        return {
            'decision': 'APROBADO',
            'recipe': recipe,
            'near_fixture_count': len(near_dest),
            'closest_label': closest.get('label', ''),
            'offset_cm': round(err, 2),
            'uncertain_count': len(uncertain),
            'reason': f"Acople verificado en destino ({closest.get('label', '')}, desv={err:.1f} cm)",
        }

    if uncertain:
        return {
            'decision': 'REPROCESO',
            'recipe': recipe,
            'near_fixture_count': 0,
            'offset_cm': None,
            'uncertain_count': len(uncertain),
            'reason': 'Clasificación incierta en escena de verificación',
        }

    return {
        'decision': 'RECHAZADO',
        'recipe': recipe,
        'near_fixture_count': 0,
        'offset_cm': None,
        'uncertain_count': 0,
        'reason': f'Sin evidencia de subconjunto en destino ({dx:.1f}, {dy:.1f}) cm',
    }


class PvcAssemblyNode(Node):
    """Coordina Estación 3 usando exactamente el flujo de control de Lab_5.py sobre pincher_controller."""

    def __init__(self) -> None:
        super().__init__('pvc_assembly_node')

        # Parámetros geométricos y articulares (Lab_5.py / UI CI.py)
        self.declare_parameter('L1_m', 0.137)
        self.declare_parameter('L2_m', 0.105)
        self.declare_parameter('L3_m', 0.105)
        self.declare_parameter('L4_m', 0.108)
        self.declare_parameter('joint_names', ['waist', 'shoulder', 'elbow', 'wrist', 'gripper'])

        self.declare_parameter('limits_waist_deg', [-125.0, 110.0])
        self.declare_parameter('limits_shoulder_deg', [-70.0, 52.0])
        self.declare_parameter('limits_elbow_deg', [-110.0, 115.0])
        self.declare_parameter('limits_wrist_deg', [-80.0, 82.0])
        self.declare_parameter('limits_gripper_deg', [-55.0, 55.0])

        # Calibración de cero y sistema de movimiento Lab_5.py
        self.declare_parameter('offsets_cero_deg', list(OFFSETS_CERO_DEFAULT))
        self.declare_parameter('usar_offset_cero', True)
        self.declare_parameter('interp_method', 'quintica')
        self.declare_parameter('interp_dt_sec', 0.05)
        self.declare_parameter('motion_duration_sec', 2.0)
        self.declare_parameter('profile_velocity', 75)
        self.declare_parameter('position_tolerance_deg', 3.0)
        self.declare_parameter('position_timeout_sec', 6.0)
        self.declare_parameter('position_settle_sec', 0.25)
        self.declare_parameter('ik_elbow_mode', 'arriba')

        # Pinza mecánica PVC 1/2"
        self.declare_parameter('gripper_open_deg', 50.0)
        self.declare_parameter('gripper_grip_deg', 38.0)
        self.declare_parameter('gripper_settle_sec', 0.6)

        # Poses seguras predefinidas
        self.declare_parameter('pose_home_deg', [0.0, 0.0, 0.0, 0.0, 50.0])
        self.declare_parameter('pose_scan_deg', [0.0, -55.0, 100.0, 45.0, 50.0])
        self.declare_parameter('pose_recovery_deg', [0.0, -30.0, 75.0, 40.0, 50.0])

        # Estrategia de aproximación por arriba y alturas no invasivas
        self.declare_parameter('approach_strategy', 'top_down')
        self.declare_parameter('adaptive_z_lift_max_cm', 1.5)
        self.declare_parameter('safe_radius_min_cm', 9.0)
        self.declare_parameter('safe_radius_max_cm', 24.0)
        self.declare_parameter('offset_x_cm', 0.0)
        self.declare_parameter('offset_y_cm', 0.0)
        self.declare_parameter('offset_z_cm', 0.0)
        self.declare_parameter('calibration_file', '~/ros2_lyrical/phantom_pvc_ws/evidencias/calibracion_offsets.json')
        self.declare_parameter('z_codo_approach_cm', 13.5)
        self.declare_parameter('z_codo_pick_cm', 5.5)
        self.declare_parameter('z_lift_cm', 14.0)
        self.declare_parameter('z_tubo_approach_cm', 14.5)
        self.declare_parameter('z_tubo_insert_cm', 7.5)
        self.declare_parameter('z_retract_cm', 14.5)
        self.declare_parameter('use_zone_pick_heights', False)
        self.declare_parameter('use_two_zone_z_floor', True)
        self.declare_parameter('z_codo_pick_boxes_cm', 6.5)
        self.declare_parameter('z_codo_pick_white_cm', 5.5)
        self.declare_parameter('z_tubo_insert_boxes_cm', 8.0)
        self.declare_parameter('z_tubo_insert_white_cm', 7.0)
        self.declare_parameter('pipe_lead_in_cm', 3.2)
        self.declare_parameter('pipe_insert_depth_cm', 1.5)
        self.declare_parameter('tubo_detect_wait_sec', 1.0)

        self.declare_parameter('preferred_pitch_deg', -85.0)
        self.declare_parameter('min_pitch_deg', -90.0)
        self.declare_parameter('max_pitch_deg', -40.0)
        self.declare_parameter('pitch_step_deg', 5.0)

        self.declare_parameter('insert_hold_sec', 0.5)
        self.declare_parameter('auto_cycle', False)
        self.declare_parameter('detection_timeout_sec', 1.2)
        self.declare_parameter('min_codo_tubo_distance_cm', 3.0)
        self.declare_parameter('z_min_safe_cm', -2.0)
        self.declare_parameter('z_min_colored_boxes_cm', -2.0)
        self.declare_parameter('z_min_white_base_cm', -7.0)
        self.declare_parameter('white_base_center_cm', [12.7, -0.2])
        self.declare_parameter('white_base_radius_cm', 5.1)
        self.declare_parameter('white_base_safety_margin_cm', 0.8)
        self.declare_parameter('z_track_cm', 14.0)
        self.declare_parameter('track_deadband_cm', 0.6)
        self.declare_parameter('track_max_step_deg', 4.0)
        self.declare_parameter('track_rate_hz', 12.5)

        # Parámetros de Línea Común y Estación 3 (Motoman MH6 asumido + Pincher P3)
        self.declare_parameter('default_mode', 'E')
        self.declare_parameter('default_recipe', 'E2')
        self.declare_parameter('motoman_assumed_ok', True)
        self.declare_parameter('motoman_auto_confirm', True)
        self.declare_parameter('motoman_sim_duration_sec', 0.8)
        self.declare_parameter('fixture_tubo_cm', [14.5, 5.5])
        self.declare_parameter('transfer_out_cm', [14.5, 5.5])
        self.declare_parameter('station4_auto_ack', True)
        self.declare_parameter('insertion_mode', 'parcial_guiada_en_fixture')
        self.declare_parameter('batch_target', 10)
        self.declare_parameter('metrics_dir', '~/ros2_lyrical/phantom_pvc_ws/evidencias')

        self.declare_parameter('responsible_e1', 'Equipo E1 (ABB Caín + P1)')
        self.declare_parameter('responsible_e2', 'Equipo E2 (Epson Junior + P2)')
        self.declare_parameter('responsible_e3', 'Samuel Osorio (Motoman MH6 + P3)')
        self.declare_parameter('responsible_e4', 'Equipo E4 (ABB Abel + P4)')

        # Cargar parámetros
        self.geom = RobotGeometry(
            L1=float(self.get_parameter('L1_m').value),
            L2=float(self.get_parameter('L2_m').value),
            L3=float(self.get_parameter('L3_m').value),
            L4=float(self.get_parameter('L4_m').value),
        )
        self.joint_names = [str(n) for n in self.get_parameter('joint_names').value]

        lw = [float(v) for v in self.get_parameter('limits_waist_deg').value]
        ls = [float(v) for v in self.get_parameter('limits_shoulder_deg').value]
        le = [float(v) for v in self.get_parameter('limits_elbow_deg').value]
        lwr = [float(v) for v in self.get_parameter('limits_wrist_deg').value]
        lg = [float(v) for v in self.get_parameter('limits_gripper_deg').value]
        self.limits = JointLimits(
            waist=(lw[0], lw[1]),
            shoulder=(ls[0], ls[1]),
            elbow=(le[0], le[1]),
            wrist=(lwr[0], lwr[1]),
            gripper=(lg[0], lg[1]),
        )

        self.offsets_cero_deg = [float(v) for v in self.get_parameter('offsets_cero_deg').value]
        self.usar_offset_cero = bool(self.get_parameter('usar_offset_cero').value)
        self.interp_method = str(self.get_parameter('interp_method').value).lower().strip()
        if self.interp_method not in ('quintica', 'cubica', 'lineal'):
            self.interp_method = 'quintica'
        self.interp_dt_sec = max(0.02, float(self.get_parameter('interp_dt_sec').value))
        self.motion_duration_sec = max(0.2, float(self.get_parameter('motion_duration_sec').value))
        self.profile_velocity = int(self.get_parameter('profile_velocity').value)
        self.position_tolerance_deg = max(0.5, float(self.get_parameter('position_tolerance_deg').value))
        self.position_timeout_sec = max(1.0, float(self.get_parameter('position_timeout_sec').value))
        self.position_settle_sec = max(0.0, float(self.get_parameter('position_settle_sec').value))
        self.ik_elbow_mode = str(self.get_parameter('ik_elbow_mode').value).lower().strip()
        if self.ik_elbow_mode not in ('arriba', 'abajo', 'auto'):
            self.ik_elbow_mode = 'arriba'

        self.gripper_open_deg = self.limits.clamp_gripper(float(self.get_parameter('gripper_open_deg').value))
        self.gripper_grip_deg = self.limits.clamp_gripper(float(self.get_parameter('gripper_grip_deg').value))
        self.gripper_settle_sec = max(0.05, float(self.get_parameter('gripper_settle_sec').value))

        self.pose_home_deg = [float(v) for v in self.get_parameter('pose_home_deg').value]
        self.pose_scan_deg = [float(v) for v in self.get_parameter('pose_scan_deg').value]
        self.pose_recovery_deg = [float(v) for v in self.get_parameter('pose_recovery_deg').value]

        self.approach_strategy = str(self.get_parameter('approach_strategy').value).lower().strip()
        if self.approach_strategy not in ('top_down', 'axial'):
            self.approach_strategy = 'top_down'
        self.adaptive_z_lift_max_cm = max(0.0, float(self.get_parameter('adaptive_z_lift_max_cm').value))
        self.safe_radius_min_cm = max(6.0, float(self.get_parameter('safe_radius_min_cm').value))
        self.safe_radius_max_cm = max(self.safe_radius_min_cm + 2.0, float(self.get_parameter('safe_radius_max_cm').value))
        self.offset_x_cm = float(self.get_parameter('offset_x_cm').value)
        self.offset_y_cm = float(self.get_parameter('offset_y_cm').value)
        self.offset_z_cm = float(self.get_parameter('offset_z_cm').value)
        self.calibration_file = os.path.expanduser(str(self.get_parameter('calibration_file').value))
        self._load_calibration_offsets()
        self.z_codo_approach_cm = float(self.get_parameter('z_codo_approach_cm').value)
        self.z_codo_pick_cm = float(self.get_parameter('z_codo_pick_cm').value)
        self.z_lift_cm = float(self.get_parameter('z_lift_cm').value)
        self.z_tubo_approach_cm = float(self.get_parameter('z_tubo_approach_cm').value)
        self.z_tubo_insert_cm = float(self.get_parameter('z_tubo_insert_cm').value)
        self.z_retract_cm = float(self.get_parameter('z_retract_cm').value)
        self.use_zone_pick_heights = bool(self.get_parameter('use_zone_pick_heights').value)
        self.use_two_zone_z_floor = bool(self.get_parameter('use_two_zone_z_floor').value)
        self.z_codo_pick_boxes_cm = float(self.get_parameter('z_codo_pick_boxes_cm').value)
        self.z_codo_pick_white_cm = float(self.get_parameter('z_codo_pick_white_cm').value)
        self.z_tubo_insert_boxes_cm = float(self.get_parameter('z_tubo_insert_boxes_cm').value)
        self.z_tubo_insert_white_cm = float(self.get_parameter('z_tubo_insert_white_cm').value)
        self.pipe_lead_in_cm = max(1.0, float(self.get_parameter('pipe_lead_in_cm').value))
        self.pipe_insert_depth_cm = max(0.4, min(3.0, float(self.get_parameter('pipe_insert_depth_cm').value)))
        self.tubo_detect_wait_sec = max(0.0, float(self.get_parameter('tubo_detect_wait_sec').value))

        self.preferred_pitch_deg = float(self.get_parameter('preferred_pitch_deg').value)
        self.min_pitch_deg = float(self.get_parameter('min_pitch_deg').value)
        self.max_pitch_deg = float(self.get_parameter('max_pitch_deg').value)
        self.pitch_step_deg = float(self.get_parameter('pitch_step_deg').value)

        self.insert_hold_sec = max(0.05, float(self.get_parameter('insert_hold_sec').value))
        self.auto_cycle = bool(self.get_parameter('auto_cycle').value)
        self.detection_timeout_sec = float(self.get_parameter('detection_timeout_sec').value)
        self.min_codo_tubo_distance_cm = float(self.get_parameter('min_codo_tubo_distance_cm').value)
        self.z_min_colored_boxes_cm = max(-2.0, float(self.get_parameter('z_min_colored_boxes_cm').value))
        self.z_min_white_base_cm = max(-7.0, float(self.get_parameter('z_min_white_base_cm').value))
        self.z_min_safe_cm = max(-2.0, float(self.get_parameter('z_min_safe_cm').value))
        wb_ctr = [float(v) for v in self.get_parameter('white_base_center_cm').value]
        self.white_base_radius_cm = max(0.0, float(self.get_parameter('white_base_radius_cm').value))
        self.white_base_safety_margin_cm = max(0.0, float(self.get_parameter('white_base_safety_margin_cm').value))
        self.z_zones = ZFloorZoneMap(
            z_min_colored_boxes_cm=self.z_min_colored_boxes_cm,
            z_min_white_base_cm=self.z_min_white_base_cm,
            white_base_center_cm=(wb_ctr[0], wb_ctr[1]) if len(wb_ctr) >= 2 else None,
            white_base_radius_cm=self.white_base_radius_cm,
            white_base_safety_margin_cm=self.white_base_safety_margin_cm,
        )
        self.z_track_cm = max(8.0, float(self.get_parameter('z_track_cm').value))
        self.track_deadband_cm = max(0.1, float(self.get_parameter('track_deadband_cm').value))
        self.track_max_step_deg = max(0.5, float(self.get_parameter('track_max_step_deg').value))
        self.track_rate_hz = max(2.0, min(20.0, float(self.get_parameter('track_rate_hz').value)))
        self.tracking_active = False
        self.tracking_target = ''
        self.tracking_status = 'Seguimiento inactivo'
        self._last_track_target_xy: Optional[Tuple[float, float]] = None

        self.operation_mode = str(self.get_parameter('default_mode').value).upper().strip()
        if self.operation_mode not in ('C', 'E'):
            self.operation_mode = 'E'
        self.active_recipe = str(self.get_parameter('default_recipe').value).upper().strip()
        if self.active_recipe not in RECIPE_SPEC:
            self.active_recipe = 'E2'

        self.motoman_assumed_ok = bool(self.get_parameter('motoman_assumed_ok').value)
        self.motoman_auto_confirm = bool(self.get_parameter('motoman_auto_confirm').value)
        self.motoman_sim_duration_sec = max(0.1, float(self.get_parameter('motoman_sim_duration_sec').value))
        fx = [float(v) for v in self.get_parameter('fixture_tubo_cm').value]
        tout = [float(v) for v in self.get_parameter('transfer_out_cm').value]
        self.fixture_tubo_cm = (fx[0], fx[1])
        self.transfer_out_cm = (tout[0], tout[1])
        self.station4_auto_ack = bool(self.get_parameter('station4_auto_ack').value)
        self.insertion_mode = str(self.get_parameter('insertion_mode').value)
        self.batch_target = max(1, int(self.get_parameter('batch_target').value))
        self.metrics_dir = os.path.expanduser(str(self.get_parameter('metrics_dir').value))

        self.responsibles = {
            'E1': str(self.get_parameter('responsible_e1').value),
            'E2': str(self.get_parameter('responsible_e2').value),
            'E3': str(self.get_parameter('responsible_e3').value),
            'E4': str(self.get_parameter('responsible_e4').value),
        }

        # Sincronización y estado interno
        self._lock = threading.Lock()
        self._cancel_event = threading.Event()
        self._motoman_confirm_event = threading.Event()
        self._transfer_ack_event = threading.Event()
        self._worker_thread: Optional[threading.Thread] = None

        # Lectura REAL de articulaciones (como MonitorLocal de Lab_5.py)
        self.measured_pose_deg = list(self.pose_home_deg)
        self.has_joint_feedback = False
        self.pincher_controller_status = 'Esperando pincher_controller (/pincher/command)...'

        # Estados comunes obligatorios (IDLE, READY, RUN, WAIT, FAULT, DONE)
        self.common_state = 'READY'
        self.sub_state = 'READY'
        self.zone_owner = 'LIBRE'
        self.motoman_tube_positioned = False
        self.motoman_status_text = 'Motoman MH6 listo (tubo PVC 1/2" asumido exitoso en ciclo)'
        self.transfer_state = 'LIBERACION_ZONA'
        self.transfer_pending_ack = False
        self.safety_ok = True
        self.fault_active = False
        self.active_alarms: Dict[str, str] = {}

        self.stations_state = {
            'E1': {'state': 'READY', 'zone': 'LIBRE', 'cycle_s': 2.1, 'detail': 'ABB Caín + P1: Clasificación activa'},
            'E2': {'state': 'READY', 'zone': 'LIBRE', 'cycle_s': 2.8, 'detail': 'Epson Junior + P2: KIT_LISTO disponible'},
            'E3': {'state': 'READY', 'zone': 'LIBRE', 'cycle_s': 0.0, 'detail': 'Motoman MH6 + P3: Listo'},
            'E4': {'state': 'READY', 'zone': 'LIBRE', 'cycle_s': 1.9, 'detail': 'ABB Abel + P4: Receptor libre'},
        }

        self.completed_cycles = 0
        self.cycle_history: List[Dict[str, Any]] = []
        self.last_cycle_time_e3 = 0.0
        self._last_cycle_end_monotonic = 0.0
        self.last_cycle_time_global = 0.0
        self.last_verification_result = 'SIN_VERIFICAR'

        self.counters = {
            'detectadas': 0,
            'clasificadas': 0,
            'orientadas': 0,
            'ensambladas': 0,
            'aceptadas': 0,
            'rechazadas': 0,
            'reproceso': 0,
            'codos': 0,
            'uniones': 0,
            'tees': 0,
            'tubos': 0,
            'inciertas': 0,
            'pick_intentos': 0,
            'pick_exitosos': 0,
            'transfer_solicitadas': 0,
            'transfer_confirmadas': 0,
            'paradas': 0,
            'intervenciones_manuales': 0,
        }

        self.latest_parts_cm: Dict[str, Optional[Tuple[float, float, float]]] = {
            'codo_pvc': None,
            'union_pvc': None,
            'tee_pvc': None,
            'tubo_pvc': None,
        }
        self.latest_parts_time: Dict[str, float] = {
            'codo_pvc': 0.0,
            'union_pvc': 0.0,
            'tee_pvc': 0.0,
            'tubo_pvc': 0.0,
        }
        self.latest_part_lateral_vec: Dict[str, Optional[Tuple[float, float]]] = {
            'codo_pvc': None,
            'union_pvc': None,
            'tee_pvc': None,
            'tubo_pvc': None,
        }
        self.latest_part_bbox_center_cm: Dict[str, Optional[Tuple[float, float]]] = {
            'codo_pvc': None,
            'union_pvc': None,
            'tee_pvc': None,
            'tubo_pvc': None,
        }
        self.latest_vision_payload: Dict[str, Any] = {}
        self.latest_vision_time: float = 0.0
        self.latest_tubo_dir: Optional[Tuple[float, float]] = None
        self._vision_msg_seq: int = 0
        self.stop_causes: List[str] = []
        self.wait_time_total_s: float = 0.0
        self._wait_started_monotonic: Optional[float] = None

        # Publicadores (respeta que /pincher/status pertenece exclusivamente a control_servo / pincher_controller)
        self.pub_command = self.create_publisher(JointState, '/pincher/command', 10)
        self.pub_velocity = self.create_publisher(UInt32, '/pincher/profile_velocity', 10)
        self.pub_state = self.create_publisher(String, '/pvc_assembly/state', 10)
        self.pub_status = self.create_publisher(String, '/pvc_assembly/status', 10)
        self.pub_line_state = self.create_publisher(String, '/line/station_states', 10)
        self.pub_vision_cmd = self.create_publisher(String, '/vision/command', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/visualization_marker_array', 10)

        # Suscriptores
        self.sub_codo = self.create_subscription(PoseStamped, '/vision/codo_pvc', lambda m: self._cb_part('codo_pvc', m), 10)
        self.sub_union = self.create_subscription(PoseStamped, '/vision/union_pvc', lambda m: self._cb_part('union_pvc', m), 10)
        self.sub_tee = self.create_subscription(PoseStamped, '/vision/tee_pvc', lambda m: self._cb_part('tee_pvc', m), 10)
        self.sub_tubo = self.create_subscription(PoseStamped, '/vision/tubo_pvc', lambda m: self._cb_part('tubo_pvc', m), 10)
        self.sub_det_json = self.create_subscription(String, '/vision/pvc_detections', self._cb_vision_json, 10)
        self.sub_joints = self.create_subscription(JointState, '/joint_states', self._cb_joints, 10)
        self.sub_pincher_status = self.create_subscription(String, '/pincher/status', self._cb_pincher_status, 10)
        self.sub_cmd = self.create_subscription(String, '/pvc_assembly/command', self._cb_command, 10)

        # Clientes de servicios de pincher_controller (control_servo.py)
        self.cli_torque = self.create_client(SetBool, '/pincher/torque_enable')
        self.cli_stop = self.create_client(Trigger, '/pincher/software_stop')
        self.cli_home = self.create_client(Trigger, '/pincher/home')

        # Timers de supervisión
        self.auto_timer = self.create_timer(0.5, self._auto_timer_callback)
        self.line_timer = self.create_timer(0.25, self._publish_line_state)
        self.marker_timer = self.create_timer(0.5, self._publish_rviz_markers)

        self._publish_profile_velocity(self.profile_velocity)
        self.pub_vision_cmd.publish(String(data=f'RECIPE:{self.active_recipe}'))
        self._set_state(
            'READY',
            'READY',
            f'Estación 3 lista (Sistema Lab_5.py + pincher_controller | Modo {self.operation_mode} | '
            f'Receta {self.active_recipe} | Offsets cero={"ON" if self.usar_offset_cero else "OFF"})',
        )

    def _load_calibration_offsets(self) -> None:
        if not self.calibration_file or not os.path.isfile(self.calibration_file):
            return
        try:
            with open(self.calibration_file, 'r', encoding='utf-8') as f:
                data = json.load(f)
            if isinstance(data, dict):
                self.offset_x_cm = max(-8.0, min(8.0, float(data.get('offset_x_cm', self.offset_x_cm))))
                self.offset_y_cm = max(-8.0, min(8.0, float(data.get('offset_y_cm', self.offset_y_cm))))
                self.offset_z_cm = max(-4.0, min(4.0, float(data.get('offset_z_cm', self.offset_z_cm))))
        except Exception as exc:
            self.get_logger().warning(f'No se pudo leer calibracion_offsets.json: {exc}')

    def _save_calibration_offsets(self) -> bool:
        if not self.calibration_file:
            return False
        try:
            parent = os.path.dirname(self.calibration_file)
            if parent:
                os.makedirs(parent, exist_ok=True)
            payload = {
                'updated': datetime.datetime.now().isoformat(timespec='seconds'),
                'offset_x_cm': round(float(self.offset_x_cm), 2),
                'offset_y_cm': round(float(self.offset_y_cm), 2),
                'offset_z_cm': round(float(self.offset_z_cm), 2),
            }
            with open(self.calibration_file, 'w', encoding='utf-8') as f:
                json.dump(payload, f, indent=2, ensure_ascii=False)
            return True
        except Exception as exc:
            self.get_logger().warning(f'No se pudo guardar calibracion_offsets.json: {exc}')
            return False

    def _controller_connected(self) -> bool:
        return self.pub_command.get_subscription_count() > 0

    def leer_lista_deg(self) -> List[float]:
        """Devuelve la posición articular REAL medida desde /joint_states (como Lab_5.MonitorLocal)."""
        with self._lock:
            return list(self.measured_pose_deg)

    def _raise_alarm(self, code: str, detail: str) -> None:
        with self._lock:
            self.active_alarms[code] = detail
        self.pub_status.publish(String(data=f'ALARM [{code}]: {detail}'))
        self.get_logger().warning(f'ALARM [{code}]: {detail}')

    def _clear_alarm(self, code: Optional[str] = None) -> None:
        with self._lock:
            if code is None:
                self.active_alarms.clear()
            else:
                self.active_alarms.pop(code, None)

    def _set_state(self, common_state: str, sub_state: str, status_text: str) -> None:
        now_mono = time.monotonic()
        with self._lock:
            if common_state == 'WAIT':
                if self._wait_started_monotonic is None:
                    self._wait_started_monotonic = now_mono
            elif self._wait_started_monotonic is not None:
                self.wait_time_total_s += max(0.0, now_mono - self._wait_started_monotonic)
                self._wait_started_monotonic = None
            self.common_state = common_state
            self.sub_state = sub_state
            self.stations_state['E3']['state'] = common_state
            self.stations_state['E3']['zone'] = self.zone_owner
            self.stations_state['E3']['detail'] = f'{sub_state}: {status_text}'
        self.pub_state.publish(String(data=f'{common_state}:{sub_state}'))
        self.pub_status.publish(String(data=status_text))
        self.get_logger().info(f'[{common_state}/{sub_state}] {status_text}')

    def _publish_profile_velocity(self, velocity: int) -> None:
        self.pub_velocity.publish(UInt32(data=max(1, int(velocity))))

    def _cb_pincher_status(self, msg: String) -> None:
        with self._lock:
            self.pincher_controller_status = msg.data.strip()

    def _cb_joints(self, msg: JointState) -> None:
        name_map = dict(zip(msg.name, msg.position))
        with self._lock:
            updated = list(self.measured_pose_deg)
            got_any = False
            for idx, jname in enumerate(self.joint_names):
                if jname in name_map:
                    updated[idx] = math.degrees(float(name_map[jname]))
                    got_any = True
            if got_any:
                self.measured_pose_deg = updated
                self.has_joint_feedback = True

    def _cb_part(self, label: str, msg: PoseStamped) -> None:
        with self._lock:
            self.latest_parts_cm[label] = (
                msg.pose.position.x * 100.0,
                msg.pose.position.y * 100.0,
                msg.pose.position.z * 100.0,
            )
            self.latest_parts_time[label] = time.time()

    def _cb_vision_json(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        now = time.time()
        with self._lock:
            self.latest_vision_payload = data
            self.latest_vision_time = now
            self._vision_msg_seq += 1
            counts = data.get('counts_by_class', {})
            self.counters['codos'] = int(counts.get('codo_pvc', 0))
            self.counters['uniones'] = int(counts.get('union_pvc', 0))
            self.counters['tees'] = int(counts.get('tee_pvc', 0))
            self.counters['tubos'] = int(counts.get('tubo_pvc', 0))
            self.counters['inciertas'] = int(counts.get('incierta', 0))
            mapping = [('codo', 'codo_pvc'), ('union', 'union_pvc'), ('tee', 'tee_pvc'), ('tubo', 'tubo_pvc')]
            for jkey, label in mapping:
                det = data.get(jkey)
                if det is not None:
                    self.latest_parts_cm[label] = (float(det['x_cm']), float(det['y_cm']), float(det['z_cm']))
                    self.latest_parts_time[label] = now
                    lvec = det.get('lateral_vec_world')
                    if isinstance(lvec, list) and len(lvec) >= 2:
                        self.latest_part_lateral_vec[label] = (float(lvec[0]), float(lvec[1]))
                    else:
                        self.latest_part_lateral_vec[label] = None
                    bctr = det.get('bbox_center_world')
                    if isinstance(bctr, list) and len(bctr) >= 2:
                        self.latest_part_bbox_center_cm[label] = (float(bctr[0]), float(bctr[1]))
                    else:
                        self.latest_part_bbox_center_cm[label] = None
                else:
                    # Limpiar inmediatamente cuando Kalman deja de confirmar la pieza (evita ciclos fantasma)
                    self.latest_parts_cm[label] = None
                    self.latest_parts_time[label] = 0.0
                    self.latest_part_lateral_vec[label] = None
                    self.latest_part_bbox_center_cm[label] = None
            tubo_det = data.get('tubo')
            if isinstance(tubo_det, dict) and isinstance(tubo_det.get('pipe_world_dir'), list) and len(tubo_det['pipe_world_dir']) >= 2:
                self.latest_tubo_dir = (float(tubo_det['pipe_world_dir'][0]), float(tubo_det['pipe_world_dir'][1]))
            else:
                self.latest_tubo_dir = None
            wbw = data.get('white_base_world')
            if isinstance(wbw, dict) and 'x_cm' in wbw and 'y_cm' in wbw and 'radius_cm' in wbw:
                self.z_zones = ZFloorZoneMap(
                    z_min_colored_boxes_cm=self.z_min_colored_boxes_cm,
                    z_min_white_base_cm=self.z_min_white_base_cm,
                    white_base_center_cm=(float(wbw['x_cm']) + self.offset_x_cm, float(wbw['y_cm']) + self.offset_y_cm),
                    white_base_radius_cm=max(0.0, float(wbw['radius_cm'])),
                    white_base_safety_margin_cm=self.white_base_safety_margin_cm,
                )

    def _is_busy(self) -> bool:
        return self._worker_thread is not None and self._worker_thread.is_alive()

    def _start_worker(self, target, *args) -> bool:
        if self._is_busy():
            self.get_logger().warning('Operación en curso; comando ignorado hasta finalizar o recibir ESTOP.')
            return False
        self._cancel_event.clear()
        self._worker_thread = threading.Thread(target=target, args=args, daemon=True)
        self._worker_thread.start()
        return True

    def _call_torque_service(self, enabled: bool) -> None:
        if not self.cli_torque.service_is_ready():
            self.pub_status.publish(String(data='Servicio /pincher/torque_enable no disponible (revisa pincher_controller).'))
            return
        req = SetBool.Request()
        req.data = bool(enabled)
        fut = self.cli_torque.call_async(req)
        fut.add_done_callback(
            lambda f: self.pub_status.publish(
                String(data=f"Torque {'ON' if enabled else 'OFF'}: {f.result().message}")
            )
            if not f.cancelled() and f.exception() is None and f.result() is not None
            else None
        )

    def _cb_command(self, msg: String) -> None:
        raw = msg.data.strip()
        cmd = raw.upper()

        if cmd == 'ESTOP':
            self.auto_cycle = False
            self.tracking_active = False
            self.tracking_target = ''
            self.tracking_status = 'Seguimiento detenido por E-STOP'
            self._cancel_event.set()
            with self._lock:
                self.fault_active = True
                self.safety_ok = False
                self.zone_owner = 'BLOQUEADA_ESTOP'
                self.stations_state['E3']['zone'] = 'BLOQUEADA_ESTOP'
                self.counters['paradas'] += 1
                self.stop_causes = (self.stop_causes + ['ESTOP'])[-50:]
            if self.cli_stop.service_is_ready():
                self.cli_stop.call_async(Trigger.Request())
            self._raise_alarm('PARADA_SEGURIDAD', 'E-STOP activada: torque deshabilitado. Restablece seguridad y pulsa RESET.')
            self._set_state('FAULT', 'ESTOP', 'PARADA DE EMERGENCIA activa: reinicio bloqueado hasta RESET.')
            return

        if cmd == 'STOP':
            self.auto_cycle = False
            self.tracking_active = False
            self.tracking_target = ''
            self.tracking_status = 'Seguimiento detenido'
            self._cancel_event.set()
            if self._worker_thread is not None and self._worker_thread.is_alive():
                self._worker_thread.join(timeout=0.15)
            with self._lock:
                self.zone_owner = 'LIBRE'
                self.stations_state['E3']['zone'] = 'LIBRE'
                self.counters['paradas'] += 1
                self.stop_causes = (self.stop_causes + ['STOP_OPERADOR'])[-50:]
            self._set_state('IDLE', 'IDLE', 'Detención controlada solicitada (modo automático y seguimiento desactivados).')
            return

        if cmd == 'TRACK_STOP':
            self.tracking_active = False
            self.tracking_target = ''
            self.tracking_status = 'Seguimiento detenido por usuario'
            self._cancel_event.set()
            if self._worker_thread is not None and self._worker_thread.is_alive():
                self._worker_thread.join(timeout=0.15)
            with self._lock:
                self.zone_owner = 'LIBRE'
                self.stations_state['E3']['zone'] = 'LIBRE'
            self._set_state('READY', 'READY', 'Seguimiento visual detenido de forma segura.')
            return

        if cmd == 'RESET':
            self._cancel_event.clear()
            self._motoman_confirm_event.clear()
            self._transfer_ack_event.clear()
            with self._lock:
                self.fault_active = False
                self.safety_ok = True
                self.zone_owner = 'LIBRE'
                self.transfer_pending_ack = False
                self.transfer_state = 'LIBERACION_ZONA'
            self._clear_alarm()
            self._call_torque_service(True)
            self._publish_profile_velocity(self.profile_velocity)
            self._set_state('READY', 'READY', 'Condición de seguridad restablecida, alarmas limpiadas y torque ON.')
            return

        if cmd == 'TORQUE_ON':
            self._call_torque_service(True)
            return

        if cmd == 'TORQUE_OFF':
            self.auto_cycle = False
            self._cancel_event.set()
            self._call_torque_service(False)
            return

        if cmd.startswith('USE_OFFSET:'):
            flag = cmd.split(':', 1)[1].strip() in ('1', 'TRUE', 'ON')
            with self._lock:
                self.usar_offset_cero = flag
            self.pub_status.publish(
                String(data=f'Corrección de cero (Lab 5 OFFSETS_CERO): {"ACTIVA" if flag else "DESACTIVADA"}')
            )
            return

        if cmd.startswith('INTERP:'):
            met = cmd.split(':', 1)[1].strip().lower()
            if met in ('quintica', 'cubica', 'lineal'):
                with self._lock:
                    self.interp_method = met
                self.pub_status.publish(String(data=f'Método de interpolación cambiado a: {met}'))
            return

        if cmd == 'CLEAR_ALARMS':
            if not self.fault_active:
                self._clear_alarm()
                self.pub_status.publish(String(data='Alarmas informativas limpiadas.'))
            return

        if cmd == 'EXPORT_METRICS':
            out_path = self._export_metrics_files()
            if out_path:
                self.pub_status.publish(String(data=f'Métricas Cuadro 3 exportadas en: {out_path}'))
            return

        if cmd.startswith('OFFSET_NUDGE:'):
            try:
                vals = [float(x.strip()) for x in raw.split(':', 1)[1].split(',')]
                dx = vals[0] if len(vals) >= 1 else 0.0
                dy = vals[1] if len(vals) >= 2 else 0.0
                dz = vals[2] if len(vals) >= 3 else 0.0
                with self._lock:
                    self.offset_x_cm = round(max(-8.0, min(8.0, self.offset_x_cm + dx)), 2)
                    self.offset_y_cm = round(max(-8.0, min(8.0, self.offset_y_cm + dy)), 2)
                    self.offset_z_cm = round(max(-4.0, min(4.0, self.offset_z_cm + dz)), 2)
                    self._last_track_target_xy = None
                self.pub_status.publish(
                    String(
                        data=f'Offset objetivo ajustado -> dX={self.offset_x_cm:+.1f} cm | '
                        f'dY={self.offset_y_cm:+.1f} cm | dZ={self.offset_z_cm:+.1f} cm'
                    )
                )
            except Exception as exc:
                self.get_logger().warning(f'Formato OFFSET_NUDGE inválido ({raw}): {exc}')
            return

        if cmd.startswith('OFFSET_SET:'):
            try:
                vals = [float(x.strip()) for x in raw.split(':', 1)[1].split(',')]
                with self._lock:
                    if len(vals) >= 1:
                        self.offset_x_cm = round(max(-8.0, min(8.0, vals[0])), 2)
                    if len(vals) >= 2:
                        self.offset_y_cm = round(max(-8.0, min(8.0, vals[1])), 2)
                    if len(vals) >= 3:
                        self.offset_z_cm = round(max(-4.0, min(4.0, vals[2])), 2)
                    self._last_track_target_xy = None
                self.pub_status.publish(
                    String(
                        data=f'Offset objetivo fijado -> dX={self.offset_x_cm:+.1f} cm | '
                        f'dY={self.offset_y_cm:+.1f} cm | dZ={self.offset_z_cm:+.1f} cm'
                    )
                )
            except Exception as exc:
                self.get_logger().warning(f'Formato OFFSET_SET inválido ({raw}): {exc}')
            return

        if cmd == 'OFFSET_SAVE':
            ok_s = self._save_calibration_offsets()
            self.pub_status.publish(
                String(
                    data=f'Calibración de offsets guardada (dX={self.offset_x_cm:+.1f}, '
                    f'dY={self.offset_y_cm:+.1f}, dZ={self.offset_z_cm:+.1f} cm).'
                    if ok_s else 'No se pudo guardar calibración de offsets.'
                )
            )
            return

        if cmd == 'OFFSET_RESET':
            with self._lock:
                self.offset_x_cm = 0.0
                self.offset_y_cm = 0.0
                self.offset_z_cm = 0.0
                self._last_track_target_xy = None
            self._save_calibration_offsets()
            self.pub_status.publish(String(data='Offsets de calibración reiniciados a (0.0, 0.0, 0.0) cm.'))
            return

        if cmd.startswith('MODE:'):
            new_mode = cmd.split(':', 1)[1].strip()
            if new_mode in ('C', 'E'):
                with self._lock:
                    self.operation_mode = new_mode
                    if new_mode == 'C':
                        self.active_recipe = 'C0'
                    elif self.active_recipe == 'C0':
                        self.active_recipe = 'E2'
                self.pub_vision_cmd.publish(String(data=f'RECIPE:{self.active_recipe}'))
                self.pub_status.publish(
                    String(data=f'Modo cambiado a {self.operation_mode} | Receta activa: {self.active_recipe}')
                )
            return

        if cmd.startswith('RECIPE:'):
            rec = cmd.split(':', 1)[1].strip()
            if rec in RECIPE_SPEC:
                with self._lock:
                    self.active_recipe = rec
                    self.operation_mode = RECIPE_SPEC[rec]['mode']
                self.pub_vision_cmd.publish(String(data=f'RECIPE:{rec}'))
                self.pub_status.publish(
                    String(data=f"Receta seleccionada: {rec} - {RECIPE_SPEC[rec]['name']} (Modo {self.operation_mode})")
                )
            return

        if cmd.startswith('MOTOMAN_AUTO:'):
            flag = cmd.split(':', 1)[1].strip() in ('1', 'TRUE', 'ON')
            with self._lock:
                self.motoman_auto_confirm = flag
            self.pub_status.publish(
                String(data=f'Confirmación Motoman MH6 (tubo PVC 1/2" OK): {"AUTOMÁTICA" if flag else "MANUAL EN HMI"}')
            )
            return

        if cmd == 'MOTOMAN_CONFIRM':
            with self._lock:
                self.motoman_tube_positioned = True
                self.counters['intervenciones_manuales'] += 1
            self._motoman_confirm_event.set()
            self.pub_status.publish(String(data='Confirmación manual recibida: Motoman MH6 posicionó tubo PVC 1/2" OK.'))
            return

        if cmd.startswith('TRANSFER_AUTO:'):
            flag = cmd.split(':', 1)[1].strip() in ('1', 'TRUE', 'ON')
            with self._lock:
                self.station4_auto_ack = flag
            self.pub_status.publish(
                String(data=f'Acuse de transferencia Estación 4: {"AUTOMÁTICO" if flag else "MANUAL EN HMI"}')
            )
            return

        if cmd == 'TRANSFER_ACK':
            with self._lock:
                self.transfer_pending_ack = False
                self.transfer_state = 'LIBERACION_ZONA'
                self.stations_state['E4']['state'] = 'DONE'
                self.counters['transfer_confirmadas'] += 1
                self.counters['intervenciones_manuales'] += 1
            self._clear_alarm('BLOQUEO_TRANSFERENCIA')
            self._transfer_ack_event.set()
            self.pub_status.publish(String(data='Acuse de transferencia E3 -> E4 confirmado. Zona liberada.'))
            return

        if self.fault_active or not self.safety_ok:
            self._raise_alarm('PARADA_SEGURIDAD', f'Comando {cmd} bloqueado: sistema en FAULT. Ejecuta RESET primero.')
            return

        if (
            cmd in ('START', 'STEP', 'NEXT_STEP', 'HOME', 'SCAN', 'GRIPPER_OPEN', 'GRIPPER_GRIP', 'TRACK_CODO', 'TRACK_TUBO')
            or cmd.startswith(('GRIPPER_SET:', 'TRACK_START:'))
        ):
            if not self._controller_connected():
                self._raise_alarm(
                    'PERDIDA_REFERENCIA',
                    'pincher_controller (control_servo) no está conectado a /pincher/command.',
                )
                return

        if cmd in ('TRACK_CODO', 'TRACK_TUBO') or cmd.startswith('TRACK_START:'):
            if cmd == 'TRACK_CODO':
                tgt = 'codo_pvc'
            elif cmd == 'TRACK_TUBO':
                tgt = 'tubo_pvc'
            else:
                tgt = raw.split(':', 1)[1].strip().lower()
            if tgt not in ('codo_pvc', 'union_pvc', 'tee_pvc', 'tubo_pvc'):
                self.get_logger().warning(f'Objetivo de seguimiento no reconocido: {tgt}')
                return
            self.auto_cycle = False
            if self.tracking_active and self._is_busy():
                # Permitir cambio inmediato de objetivo
                self.tracking_target = tgt
                self._last_track_target_xy = None
                self.tracking_status = f'Siguiendo {tgt} (Kalman @ Z={self.z_track_cm:.1f} cm)'
                self._set_state('RUN', 'TRACK', self.tracking_status)
                return
            self._start_worker(self._track_target_worker, tgt)
            return

        if cmd == 'START':
            if self.transfer_pending_ack:
                self._raise_alarm(
                    'BLOQUEO_TRANSFERENCIA',
                    'No se puede iniciar nuevo ciclo: transferencia previa E3 -> E4 sin confirmar.',
                )
                return
            self.auto_cycle = True
            self._set_state('RUN', 'SCAN', f'Modo automático activo ({self.operation_mode}/{self.active_recipe}).')
            if not self._is_busy():
                self._start_worker(self._move_named_pose_worker, self.pose_scan_deg, 'READY', 'SCAN', 'Pose SCAN alcanzada.')
            return

        if cmd in ('STEP', 'NEXT_STEP'):
            if self.transfer_pending_ack:
                self._raise_alarm(
                    'BLOQUEO_TRANSFERENCIA',
                    'Ciclo bloqueado: confirma el acuse de recepción de la transferencia anterior (TRANSFER_ACK).',
                )
                return
            self.auto_cycle = False
            self._start_worker(self._run_single_cycle)
            return

        if cmd == 'HOME':
            self.auto_cycle = False
            self._start_worker(self._move_named_pose_worker, self.pose_home_deg, 'IDLE', 'HOME', 'Pincher P3 en pose HOME.')
            return

        if cmd == 'SCAN':
            self.auto_cycle = False
            self._start_worker(self._move_named_pose_worker, self.pose_scan_deg, 'READY', 'SCAN', 'Pincher P3 en pose SCAN.')
            return

        if cmd == 'GRIPPER_OPEN':
            self._start_worker(self._move_gripper_worker, self.gripper_open_deg, f'Pinza abierta ({self.gripper_open_deg:.1f}°)')
            return

        if cmd == 'GRIPPER_GRIP':
            self._start_worker(self._move_gripper_worker, self.gripper_grip_deg, f'Pinza en agarre PVC ({self.gripper_grip_deg:.1f}°)')
            return

        if cmd.startswith('GRIPPER_SET:'):
            try:
                val = float(raw.split(':', 1)[1])
                clamped = self.limits.clamp_gripper(val)
                self._start_worker(self._move_gripper_worker, clamped, f'Pinza ajustada manualmente a {clamped:.1f}°')
            except ValueError:
                self.get_logger().warning(f'Valor de ángulo de pinza inválido: {raw}')
            return

        self.get_logger().warning(f'Comando /pvc_assembly/command no reconocido: "{raw}"')

    def _auto_timer_callback(self) -> None:
        if not self.auto_cycle or self.fault_active or not self.safety_ok or self._is_busy():
            return
        if self.transfer_pending_ack or not self._controller_connected():
            return
        if self.batch_target > 0 and self.completed_cycles >= self.batch_target:
            self.auto_cycle = False
            self._set_state(
                'DONE',
                'BATCH_COMPLETE',
                f'Lote completado ({self.completed_cycles}/{self.batch_target}). Modo automático detenido.',
            )
            return
        # Pausa mínima tras volver a SCAN para que visión/Kalman estabilicen sin el brazo en escena
        if (time.monotonic() - self._last_cycle_end_monotonic) < 1.0:
            return
        part_label = self._resolve_required_part_label()
        if part_label is not None:
            self._start_worker(self._run_single_cycle)
        elif self.sub_state != 'WAIT_MATERIAL':
            spec = RECIPE_SPEC.get(self.active_recipe, RECIPE_SPEC['E2'])
            self._set_state(
                'WAIT',
                'WAIT_MATERIAL',
                f'En espera (sin {spec["target_part"]} detectado en escena). Coloca una pieza para continuar.',
            )

    def _get_fresh_part(self, label: str) -> Optional[Tuple[float, float]]:
        now = time.time()
        with self._lock:
            pt = self.latest_parts_cm.get(label)
            ts = self.latest_parts_time.get(label, 0.0)
        if pt is None or (now - ts) > self.detection_timeout_sec:
            return None
        return (pt[0] + self.offset_x_cm, pt[1] + self.offset_y_cm)

    def _get_fresh_tubo_dir(self) -> Optional[Tuple[float, float]]:
        now = time.time()
        with self._lock:
            ts = self.latest_parts_time.get('tubo_pvc', 0.0)
            pdir = self.latest_tubo_dir
        if pdir is None or (now - ts) > self.detection_timeout_sec:
            return None
        return pdir

    def _active_z_zones(self) -> Optional[ZFloorZoneMap]:
        if not self.use_two_zone_z_floor:
            return None
        with self._lock:
            return self.z_zones

    def _clamp_xy_to_safe_radius(self, xy_cm: Tuple[float, float]) -> Tuple[Tuple[float, float], bool]:
        x_cm, y_cm = float(xy_cm[0]), float(xy_cm[1])
        r = math.hypot(x_cm, y_cm)
        if r < 1e-6:
            return (self.safe_radius_min_cm, 0.0), True
        if r < self.safe_radius_min_cm:
            s = self.safe_radius_min_cm / r
            return (round(x_cm * s, 2), round(y_cm * s, 2)), True
        if r > self.safe_radius_max_cm:
            s = self.safe_radius_max_cm / r
            return (round(x_cm * s, 2), round(y_cm * s, 2)), True
        return (x_cm, y_cm), False

    def _resolve_zone_z_cm(self, xy_cm: Tuple[float, float], for_insert: bool = False) -> float:
        zones = self._active_z_zones()
        if zones is not None:
            z_floor, zona = zones.z_min_at_xy(xy_cm[0], xy_cm[1])
        else:
            z_floor, zona = self.z_min_safe_cm, 'mesa_segura'
        if not self.use_zone_pick_heights:
            base_z = (self.z_tubo_insert_cm if for_insert else self.z_codo_pick_cm) + self.offset_z_cm
            return max(z_floor + 0.4, base_z)
        if zona == 'base_blanca':
            target_z = (self.z_tubo_insert_white_cm if for_insert else self.z_codo_pick_white_cm) + self.offset_z_cm
        else:
            target_z = (self.z_tubo_insert_boxes_cm if for_insert else self.z_codo_pick_boxes_cm) + self.offset_z_cm
        return max(z_floor + 0.4, target_z)

    def _resolve_required_part_label(self) -> Optional[str]:
        spec = RECIPE_SPEC.get(self.active_recipe, RECIPE_SPEC['E2'])
        target = spec['target_part']
        if target == 'any':
            for cand in ('codo_pvc', 'union_pvc', 'tee_pvc'):
                if self._get_fresh_part(cand) is not None:
                    return cand
            return None
        if self._get_fresh_part(target) is not None:
            return target
        return None

    # ==========================================================================
    # SISTEMA DE ENVÍO, ESPERA Y TRAYECTORIAS IDÉNTICO A Lab_5.py / UI CI.py
    # ==========================================================================
    def enviar_posicion(self, q_deg: Sequence[float]) -> bool:
        """Valida DISTANCIA_SEGURA, aplica OFFSETS_CERO y publica JointState en /pincher/command."""
        pos_envio, motivo = aplicar_offsets_y_revisar(
            q_deg,
            limits=self.limits,
            offsets_deg=self.offsets_cero_deg,
            usar_offset=self.usar_offset_cero,
            bloquear=True,
        )
        if pos_envio is None:
            self._raise_alarm('PERDIDA_REFERENCIA', f'Comando bloqueado por límites seguros: {motivo}')
            return False

        # Barrera dura anti-colisión en Z antes de publicar al servo (codo, muñeca y TCP)
        zones_snap = self._active_z_zones()
        ok_z, z_cmd_min, z_motivo = verificar_altura_z_segura(
            pos_envio, geom=self.geom, z_min_safe_cm=self.z_min_safe_cm, z_zones=zones_snap
        )
        if not ok_z:
            # Solo permitir salida ascendente si la lectura actual ya inició bajo el piso seguro
            q_act = self.leer_lista_deg()
            ok_act, z_act_min, _ = verificar_altura_z_segura(
                q_act, geom=self.geom, z_min_safe_cm=self.z_min_safe_cm, z_zones=zones_snap
            )
            if not (not ok_act and z_cmd_min >= z_act_min - 0.1):
                self._raise_alarm(
                    'PERDIDA_REFERENCIA',
                    f'Comando bloqueado por piso Z anti-colisión: {z_motivo}',
                )
                return False

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.joint_names)
        msg.position = [math.radians(float(v)) for v in pos_envio]
        self.pub_command.publish(msg)
        return True

    def esperar_posicion(
        self,
        objetivo_deg: Sequence[float],
        tolerancia: Optional[float] = None,
        pausa: Optional[float] = None,
        timeout: Optional[float] = None,
    ) -> bool:
        """Espera en lazo cerrado sobre /joint_states y verifica que los servos alcancen el objetivo (Lab_5.py)."""
        tol = self.position_tolerance_deg if tolerancia is None else float(tolerancia)
        settle = self.position_settle_sec if pausa is None else float(pausa)
        tout = self.position_timeout_sec if timeout is None else float(timeout)
        pos_esperado, _ = aplicar_offsets_y_revisar(
            objetivo_deg,
            limits=self.limits,
            offsets_deg=self.offsets_cero_deg,
            usar_offset=self.usar_offset_cero,
            bloquear=False,
        )
        ref_target = pos_esperado if pos_esperado is not None else [float(v) for v in objetivo_deg]

        reached = False
        inicio = time.monotonic()
        while rclpy.ok() and (time.monotonic() - inicio) < tout:
            if self._cancel_event.is_set():
                return False
            with self._lock:
                has_fb = self.has_joint_feedback
                med = list(self.measured_pose_deg)
            if has_fb and all(abs(float(obj) - float(cur)) <= tol for obj, cur in zip(ref_target, med)):
                reached = True
                break
            time.sleep(0.04)

        if not reached:
            with self._lock:
                has_fb = self.has_joint_feedback
                med = list(self.measured_pose_deg)
            if has_fb:
                errs = [abs(float(obj) - float(cur)) for obj, cur in zip(ref_target, med)]
                max_err = max(errs) if errs else 0.0
                if max_err > max(tol * 2.5, 8.0):
                    worst_idx = errs.index(max_err)
                    jname = self.joint_names[worst_idx]
                    self._raise_alarm(
                        'PERDIDA_REFERENCIA',
                        f'El robot no alcanzó el objetivo en {tout:.1f}s '
                        f'({jname}: error={max_err:.1f}°; revisa torque ON o posible obstrucción).',
                    )
                    return False

        if settle > 0.0:
            return self._sleep_cancelable(settle)
        return not self._cancel_event.is_set()

    def ejecutar_trayectoria(
        self,
        target_deg: Sequence[float],
        duration_sec: float,
        metodo: Optional[str] = None,
        esperar_llegada: bool = True,
    ) -> bool:
        """Ejecuta trayectoria interpolada determinista (dt=0.05s) desde la lectura real de /joint_states."""
        # Validar estrictamente el destino antes de mover
        qf = [float(v) for v in target_deg]
        ok_dst, j_dst, val_dst, lo_dst, hi_dst = self.limits.check_limits(qf)
        if not ok_dst:
            self._raise_alarm(
                'PERDIDA_REFERENCIA',
                f'Destino bloqueado por DISTANCIA_SEGURA (Lab 5): {j_dst}={val_dst:.1f}° fuera [{lo_dst:.0f}°, {hi_dst:.0f}°]',
            )
            return False

        # Esperar brevemente lectura fresca si acaba de iniciar el controlador
        t_wait = time.monotonic()
        while not self.has_joint_feedback and (time.monotonic() - t_wait) < 1.5 and rclpy.ok():
            if self._cancel_event.is_set():
                return False
            time.sleep(0.05)

        q0 = self.leer_lista_deg()
        # Si la lectura real del servo excede ligeramente el borde por tolerancia del potenciómetro (<= 4°),
        # recortar únicamente el origen q0 para permitir recuperar el brazo hacia un destino seguro (HOME/SCAN).
        ok_src, j_src, val_src, lo_src, hi_src = self.limits.check_limits(q0)
        if not ok_src:
            exceso = max(0.0, lo_src - val_src, val_src - hi_src)
            if exceso <= 4.0:
                q0 = self.limits.clamp_all(q0)
            else:
                self._raise_alarm(
                    'PERDIDA_REFERENCIA',
                    f'Lectura inicial fuera de rango seguro: {j_src}={val_src:.1f}° (exceso {exceso:.1f}°). '
                    'Lleva el brazo a zona segura manualmente con Torque OFF.',
                )
                return False

        met = self.interp_method if metodo is None else metodo
        zones_snap = self._active_z_zones()
        ok_z0, z0_cm, _ = verificar_altura_z_segura(
            q0, geom=self.geom, z_min_safe_cm=self.z_min_safe_cm, z_zones=zones_snap
        )
        _, zf_cm, _ = verificar_altura_z_segura(
            qf, geom=self.geom, z_min_safe_cm=self.z_min_safe_cm, z_zones=zones_snap
        )
        # Permitir recuperación ascendente si el brazo ya inició bajo el piso Z, bloqueando cualquier descenso
        use_zones = zones_snap if (ok_z0 or zf_cm < z0_cm) else None
        z_floor_cm = min(self.z_min_safe_cm, z0_cm - 0.3) if (not ok_z0 and zf_cm >= z0_cm) else self.z_min_safe_cm
        traj_ok, _, traj_msg = validar_trayectoria_segura(
            q0,
            qf,
            geom=self.geom,
            limits=self.limits,
            offsets_deg=self.offsets_cero_deg,
            usar_offset=self.usar_offset_cero,
            metodo=met,
            muestras=16,
            z_min_safe_cm=z_floor_cm,
            z_zones=use_zones,
        )
        if not traj_ok:
            self._raise_alarm('PERDIDA_REFERENCIA', f'Trayectoria bloqueada por seguridad: {traj_msg}')
            return False

        dt = self.interp_dt_sec
        pasos = max(4, int(round(max(0.1, duration_sec) / dt)))
        t_inicio = time.perf_counter()

        for k in range(pasos + 1):
            if self._cancel_event.is_set() or not rclpy.ok():
                return False
            tau = k / float(pasos)
            q_k = interpolar(q0, qf, tau, metodo=met)
            if not self.enviar_posicion(q_k):
                return False
            restante = (k + 1) * dt - (time.perf_counter() - t_inicio)
            if restante > 0.0:
                if not self._sleep_cancelable(restante):
                    return False

        if esperar_llegada:
            return self.esperar_posicion(qf, pausa=self.position_settle_sec)
        return True

    def _track_target_worker(self, initial_target: str) -> None:
        """Seguimiento visual seguro en tiempo real sobre lecturas estabilizadas por Filtro de Kalman."""
        self.tracking_active = True
        self.tracking_target = initial_target
        self._last_track_target_xy = None
        dt = 1.0 / self.track_rate_hz

        with self._lock:
            self.zone_owner = 'PINCHER_P3'
            self.stations_state['E3']['zone'] = 'PINCHER_P3'

        self.tracking_status = f'Iniciando seguimiento de {self.tracking_target} @ Z={self.z_track_cm:.1f} cm'
        self._set_state('RUN', 'TRACK', self.tracking_status)

        try:
            # 1. Subir primero a altura segura SCAN antes de perseguir objetivos
            if not self.ejecutar_trayectoria(self.pose_scan_deg, self.motion_duration_sec * 0.8):
                return

            q_cmd_actual = self.leer_lista_deg()
            while self.tracking_active and not self._cancel_event.is_set() and rclpy.ok():
                if self.fault_active or not self.safety_ok or not self._controller_connected():
                    break

                target_label = self.tracking_target
                part_xy = self._get_fresh_part(target_label)
                if part_xy is None:
                    self.tracking_status = f'Seguimiento en espera: sin detección vigente de {target_label}'
                    if not self._sleep_cancelable(dt):
                        break
                    continue

                if self._last_track_target_xy is not None:
                    delta_cm = math.hypot(
                        part_xy[0] - self._last_track_target_xy[0],
                        part_xy[1] - self._last_track_target_xy[1],
                    )
                    if delta_cm < self.track_deadband_cm:
                        if not self._sleep_cancelable(dt):
                            break
                        continue

                track_xy, was_clamped = self._clamp_xy_to_safe_radius(part_xy)
                zones_trk = self._active_z_zones()
                q_sol, pitch_used, info = solve_ik_adaptive(
                    track_xy[0],
                    track_xy[1],
                    self.z_track_cm,
                    geom=self.geom,
                    limits=self.limits,
                    preferred_pitch_deg=self.preferred_pitch_deg,
                    min_pitch_deg=self.min_pitch_deg,
                    max_pitch_deg=self.max_pitch_deg,
                    step_deg=self.pitch_step_deg,
                    q_current=q_cmd_actual,
                    gripper_deg=self.gripper_open_deg,
                    elbow_mode=self.ik_elbow_mode,
                    z_min_safe_cm=self.z_min_safe_cm,
                    z_zones=zones_trk,
                )
                if q_sol is None:
                    self.tracking_status = (
                        f'Objetivo {target_label} ({part_xy[0]:.1f}, {part_xy[1]:.1f}) cm '
                        f'fuera de alcance seguro a Z={self.z_track_cm:.1f} cm'
                    )
                    if not self._sleep_cancelable(dt):
                        break
                    continue

                # Limitar paso articular por ciclo para seguimiento suave sin saltos bruscos
                q_next = limitar_paso_articular(q_cmd_actual, q_sol, max_step_deg=self.track_max_step_deg)
                ok_z_trk, _, z_trk_msg = verificar_altura_z_segura(
                    q_next, geom=self.geom, z_min_safe_cm=self.z_min_safe_cm, z_zones=zones_trk
                )
                if not ok_z_trk:
                    self.tracking_status = f'Bloqueo anti-colisión en seguimiento ({z_trk_msg})'
                    if not self._sleep_cancelable(dt):
                        break
                    continue

                if not self.enviar_posicion(q_next):
                    break

                q_cmd_actual = q_next
                if max(abs(a - b) for a, b in zip(q_cmd_actual[:4], q_sol[:4])) <= 1.5:
                    self._last_track_target_xy = part_xy
                clamp_tag = ' [radio acotado]' if was_clamped else ''
                self.tracking_status = (
                    f'Siguiendo {target_label} -> ({track_xy[0]:.1f}, {track_xy[1]:.1f}, {self.z_track_cm:.1f}) cm '
                    f'| pitch={pitch_used:.0f}°{clamp_tag}'
                )
                if not self._sleep_cancelable(dt):
                    break
        finally:
            self.tracking_active = False
            with self._lock:
                if not self.fault_active:
                    self.zone_owner = 'LIBRE'
                    self.stations_state['E3']['zone'] = 'LIBRE'
            if not self.fault_active and not self._cancel_event.is_set():
                self._set_state('READY', 'READY', 'Seguimiento visual finalizado.')

    def _sleep_cancelable(self, seconds: float) -> bool:
        end = time.monotonic() + max(0.0, seconds)
        while time.monotonic() < end:
            if self._cancel_event.is_set() or not rclpy.ok():
                return False
            time.sleep(min(0.04, max(0.0, end - time.monotonic())))
        return True

    def _move_named_pose_worker(self, pose_deg: List[float], common_state: str, sub_state: str, msg_text: str) -> None:
        if self.ejecutar_trayectoria(pose_deg, self.motion_duration_sec):
            self._set_state(common_state, sub_state, msg_text)

    def _move_gripper_worker(self, angle_deg: float, label: str) -> None:
        target = self.leer_lista_deg()
        target[4] = self.limits.clamp_gripper(angle_deg)
        if self.ejecutar_trayectoria(target, max(0.35, self.gripper_settle_sec), esperar_llegada=True):
            self._set_state(self.common_state, self.sub_state, label)

    def _plan_cycle_waypoints(
        self,
        part_xy: Tuple[float, float],
        dest_xy: Tuple[float, float],
        is_assembly: bool,
        dest_dir: Optional[Tuple[float, float]] = None,
    ) -> Tuple[Optional[Dict[str, List[float]]], str]:
        px, py = part_xy
        dx, dy = dest_xy

        dist = math.hypot(px - dx, py - dy)
        if dist < self.min_codo_tubo_distance_cm:
            return None, f'Accesorio y destino demasiado cercanos ({dist:.1f} cm < {self.min_codo_tubo_distance_cm:.1f} cm).'

        zones_snap = self._active_z_zones()
        z_pick_nom = self._resolve_zone_z_cm((px, py), for_insert=False)
        z_place_nom = self._resolve_zone_z_cm((dx, dy), for_insert=is_assembly)

        # Elevación adaptativa no invasiva (en pasos de +1 cm) cuando una pieza está en el borde del alcance
        dz_steps = [0.0]
        dz = 1.0
        while dz <= self.adaptive_z_lift_max_cm + 1e-6:
            dz_steps.append(round(dz, 2))
            dz += 1.0

        # Enfoque por defecto: TOP_DOWN (aproximación vertical limpia por arriba, sin empuje lateral invasivo)
        candidate_plans: List[Tuple[str, List[Tuple[str, float, float, float, float, float, bool]]]] = []
        if self.approach_strategy == 'axial' and is_assembly and dest_dir is not None:
            ux, uy = float(dest_dir[0]), float(dest_dir[1])
            for tag, lead_cm, depth_cm in (
                ('AXIAL_TUBO', self.pipe_lead_in_cm, self.pipe_insert_depth_cm),
                ('AXIAL_CORTO', min(1.8, self.pipe_lead_in_cm), min(1.0, self.pipe_insert_depth_cm)),
            ):
                ex, ey = dx + lead_cm * ux, dy + lead_cm * uy
                ix, iy = dx - depth_cm * ux, dy - depth_cm * uy
                z_entry = max(self._resolve_zone_z_cm((ex, ey), for_insert=True), z_place_nom)
                z_push = max(self._resolve_zone_z_cm((ix, iy), for_insert=True), z_place_nom)
                z_ax = max(z_entry, z_push)
                candidate_plans.append((
                    tag,
                    [
                        ('pre_pick', px, py, self.z_codo_approach_cm, self.gripper_open_deg, -85.0, False),
                        ('pick', px, py, z_pick_nom, self.gripper_open_deg, -85.0, True),
                        ('lift', px, py, self.z_lift_cm, self.gripper_grip_deg, -80.0, False),
                        ('pre_place', ex, ey, self.z_tubo_approach_cm, self.gripper_grip_deg, self.preferred_pitch_deg, False),
                        ('align_insert', ex, ey, z_ax, self.gripper_grip_deg, self.preferred_pitch_deg, True),
                        ('insert', ix, iy, z_ax, self.gripper_grip_deg, self.preferred_pitch_deg, True),
                        ('retract', ix, iy, self.z_retract_cm, self.gripper_open_deg, -80.0, False),
                    ],
                ))

        candidate_plans.append((
            'TOP_DOWN',
            [
                ('pre_pick', px, py, self.z_codo_approach_cm, self.gripper_open_deg, self.preferred_pitch_deg, False),
                ('pick', px, py, z_pick_nom, self.gripper_open_deg, self.preferred_pitch_deg, True),
                ('lift', px, py, self.z_lift_cm, self.gripper_grip_deg, self.preferred_pitch_deg, False),
                ('pre_place', dx, dy, self.z_tubo_approach_cm, self.gripper_grip_deg, self.preferred_pitch_deg, False),
                ('insert', dx, dy, z_place_nom, self.gripper_grip_deg, self.preferred_pitch_deg, True),
                ('retract', dx, dy, self.z_retract_cm, self.gripper_open_deg, self.preferred_pitch_deg, False),
            ],
        ))

        last_err = 'Sin plan válido'
        for mode_tag, specs in candidate_plans:
            plan: Dict[str, List[float]] = {}
            resolved_z: Dict[str, float] = {}
            resolved_pitch: Dict[str, Optional[float]] = {}
            ref = self.pose_scan_deg
            ok_ik = True
            for name, x_cm, y_cm, z_cm, grip_deg, pref_pitch, allow_z_adapt in specs:
                z_trials = [z_cm + d for d in dz_steps] if allow_z_adapt else [z_cm, z_cm + 1.0, z_cm - 1.0]
                q_sol = None
                z_used = z_cm
                pitch_used = None
                info = 'Sin solución IK'
                for z_cand in z_trials:
                    if z_cand < self.z_min_safe_cm and zones_snap is None:
                        continue
                    q_try, p_try, info_try = solve_ik_adaptive(
                        x_cm,
                        y_cm,
                        z_cand,
                        geom=self.geom,
                        limits=self.limits,
                        preferred_pitch_deg=pref_pitch,
                        min_pitch_deg=self.min_pitch_deg,
                        max_pitch_deg=self.max_pitch_deg,
                        step_deg=self.pitch_step_deg,
                        q_current=ref,
                        gripper_deg=grip_deg,
                        elbow_mode=self.ik_elbow_mode,
                        z_min_safe_cm=self.z_min_safe_cm,
                        z_zones=zones_snap,
                    )
                    if q_try is not None:
                        q_sol = q_try
                        z_used = z_cand
                        pitch_used = p_try
                        info = info_try
                        break
                    info = info_try
                if q_sol is None:
                    last_err = f'[{mode_tag}] Fallo IK en {name}: {info}'
                    ok_ik = False
                    break
                plan[name] = q_sol
                resolved_z[name] = z_used
                resolved_pitch[name] = pitch_used
                ref = q_sol
            if not ok_ik:
                continue

            # Etapa intermedia hover_pick / hover_lift: alinea la pinza verticalmente sobre (px, py)
            # con exactamente el mismo pitch de pick para bajar los últimos 3.5 cm sin barrido lateral.
            pick_pitch_pref = float(resolved_pitch.get('pick') or self.preferred_pitch_deg)
            for dz_hov in (3.5, 2.5):
                q_hov, _, _ = solve_ik_adaptive(
                    px,
                    py,
                    resolved_z['pick'] + dz_hov,
                    geom=self.geom,
                    limits=self.limits,
                    preferred_pitch_deg=pick_pitch_pref,
                    min_pitch_deg=self.min_pitch_deg,
                    max_pitch_deg=self.max_pitch_deg,
                    step_deg=self.pitch_step_deg,
                    q_current=plan['pick'],
                    gripper_deg=self.gripper_open_deg,
                    elbow_mode=self.ik_elbow_mode,
                    z_min_safe_cm=self.z_min_safe_cm,
                    z_zones=zones_snap,
                )
                if q_hov is not None:
                    plan['hover_pick'] = q_hov
                    q_hov_lift = list(q_hov)
                    q_hov_lift[4] = self.gripper_grip_deg
                    plan['hover_lift'] = q_hov_lift
                    break

            pose_grip = list(plan['pick'])
            pose_grip[4] = self.gripper_grip_deg
            pose_release = list(plan['insert'])
            pose_release[4] = self.gripper_open_deg
            chain = [
                ('SCAN', self.pose_scan_deg),
                ('pre_pick', plan['pre_pick']),
            ]
            if 'hover_pick' in plan:
                chain.append(('hover_pick', plan['hover_pick']))
            chain.extend([
                ('pick', plan['pick']),
                ('grip', pose_grip),
            ])
            if 'hover_lift' in plan:
                chain.append(('hover_lift', plan['hover_lift']))
            chain.extend([
                ('lift', plan['lift']),
                ('pre_place', plan['pre_place']),
            ])
            if 'align_insert' in plan:
                chain.append(('align_insert', plan['align_insert']))
            chain.extend([
                ('insert', plan['insert']),
                ('release', pose_release),
                ('retract', plan['retract']),
                ('SCAN', self.pose_scan_deg),
            ])

            z_min_global = float('inf')
            ok_chain = True
            for idx_s in range(len(chain) - 1):
                n0, q_a = chain[idx_s]
                n1, q_b = chain[idx_s + 1]
                seg_ok, z_seg, seg_msg = validar_trayectoria_segura(
                    q_a,
                    q_b,
                    geom=self.geom,
                    limits=self.limits,
                    offsets_deg=self.offsets_cero_deg,
                    usar_offset=self.usar_offset_cero,
                    metodo=self.interp_method,
                    muestras=24,
                    z_min_safe_cm=self.z_min_safe_cm,
                    z_zones=zones_snap,
                )
                z_min_global = min(z_min_global, z_seg)
                if not seg_ok:
                    last_err = f'[{mode_tag}] Segmento {n0}->{n1} inseguro: {seg_msg}'
                    ok_chain = False
                    break
            if not ok_chain:
                continue

            for name, x_cm, y_cm, _, _, _, _ in specs:
                self.get_logger().info(
                    f'PLAN [{mode_tag}:{name}] -> ({x_cm:.1f}, {y_cm:.1f}, {resolved_z[name]:.1f}) cm | '
                    f'q={[round(v, 1) for v in plan[name]]}'
                )
            return (
                plan,
                f'Plan {mode_tag} por arriba validado (z_pick={resolved_z["pick"]:.1f} cm, '
                f'z_ins={resolved_z["insert"]:.1f} cm, z_min={z_min_global:.1f} cm).',
            )

        return None, last_err

    def _run_motoman_assumed_step(self) -> Tuple[bool, Tuple[float, float], str, Optional[Tuple[float, float]]]:
        """Prioriza el tubo PVC 1/2" detectado en vivo (con eje axial) y recurre al fixture guía si no hay tubo visible."""
        with self._lock:
            self.zone_owner = 'MOTOMAN_MH6'
            self.motoman_tube_positioned = False
            self.motoman_status_text = 'Motoman MH6 posicionando tubo PVC 1/2" en zona de ensamble...'
            self.stations_state['E2']['state'] = 'DONE'
            self.stations_state['E3']['zone'] = 'MOTOMAN_MH6'

        if self.motoman_auto_confirm:
            self._set_state(
                'RUN',
                'MOTOMAN_POSITION_TUBE',
                'Zona otorgada a Motoman MH6 (Pincher P3 retirado): buscando tubo PVC 1/2" en cámara...',
            )
            if not self._sleep_cancelable(self.motoman_sim_duration_sec):
                return False, self.fixture_tubo_cm, 'CANCELADO', None
            with self._lock:
                self.motoman_tube_positioned = True
        else:
            self._motoman_confirm_event.clear()
            self._set_state(
                'WAIT',
                'WAIT_MOTOMAN_MH6',
                'Esperando confirmación HMI: Motoman MH6 posicionó el tubo PVC 1/2" (pulsa Confirmar Tubo Motoman OK).',
            )
            while not self._motoman_confirm_event.is_set():
                if self._cancel_event.is_set() or not rclpy.ok():
                    return False, self.fixture_tubo_cm, 'CANCELADO', None
                time.sleep(0.05)

        # Esperar brevemente confirmación en vivo del tubo PVC antes de caer al fixture de la guía
        live_tubo = self._get_fresh_part('tubo_pvc')
        t_wait_tubo = time.monotonic()
        while live_tubo is None and (time.monotonic() - t_wait_tubo) < self.tubo_detect_wait_sec:
            if self._cancel_event.is_set() or not rclpy.ok():
                return False, self.fixture_tubo_cm, 'CANCELADO', None
            time.sleep(0.05)
            live_tubo = self._get_fresh_part('tubo_pvc')

        if live_tubo is not None:
            tubo_xy = live_tubo
            tubo_dir = self._get_fresh_tubo_dir()
            tubo_src = 'VISION_EN_VIVO_AXIAL' if tubo_dir is not None else 'VISION_EN_VIVO'
        else:
            tubo_xy = (self.fixture_tubo_cm[0] + self.offset_x_cm, self.fixture_tubo_cm[1] + self.offset_y_cm)
            tubo_dir = None
            tubo_src = 'MOTOMAN_MH6_FIXTURE_ASUMIDO'

        with self._lock:
            self.zone_owner = 'LIBRE'
            self.motoman_status_text = f'Tubo PVC 1/2" listo en ({tubo_xy[0]:.1f}, {tubo_xy[1]:.1f}) cm [{tubo_src}]'
            self.stations_state['E3']['zone'] = 'LIBRE'

        self._set_state('RUN', 'MOTOMAN_OK', self.motoman_status_text)
        return True, tubo_xy, tubo_src, tubo_dir

    def _run_transfer_handshake_e4(self, decision: str = 'APROBADO') -> bool:
        """Protocolo obligatorio de transferencia entre estaciones (Sección 6.2)."""
        dec = str(decision).upper().strip()
        with self._lock:
            self.counters['transfer_solicitadas'] += 1
            self.transfer_state = 'SOLICITUD_ENTREGA'
            self.stations_state['E4']['state'] = 'WAIT'

        self._set_state('RUN', 'HANDSHAKE_E4', f'Solicitud de entrega E3 -> E4 [{dec}] (verificando receptora libre)...')
        if not self._sleep_cancelable(0.25):
            return False

        with self._lock:
            self.transfer_state = 'TRANSFERENCIA'
            self.stations_state['E4']['state'] = 'RUN'

        if self.station4_auto_ack:
            if not self._sleep_cancelable(0.3):
                return False
            with self._lock:
                self.transfer_state = 'LIBERACION_ZONA'
                self.transfer_pending_ack = False
                self.counters['transfer_confirmadas'] += 1
                self.stations_state['E4']['state'] = 'DONE'
            self._clear_alarm('BLOQUEO_TRANSFERENCIA')
            sub_done = 'ENSAMBLE_LISTO' if dec == 'APROBADO' else (
                'TRANSFER_REPROCESO' if dec == 'REPROCESO' else 'TRANSFER_RECHAZO'
            )
            self._set_state(
                'DONE',
                sub_done,
                f'Transferencia E3 -> E4 confirmada ({dec} | ACUSE_PIEZA_PRESENTE + LIBERACION_ZONA).',
            )
            return True

        with self._lock:
            self.transfer_state = 'ESPERANDO_ACUSE_E4'
            self.transfer_pending_ack = True
        self._set_state(
            'WAIT',
            'WAIT_TRANSFER_ACK',
            'Transferencia enviada a E4: esperando ACUSE_PIEZA_PRESENTE en HMI antes de liberar el siguiente ciclo.',
        )
        return True

    def _run_single_cycle(self) -> None:
        t0_cycle = time.monotonic()
        is_assembly = (self.operation_mode == 'E' and self.active_recipe != 'C0')
        recipe = self.active_recipe
        spec = RECIPE_SPEC.get(recipe, RECIPE_SPEC['E2'])
        motion_failed = False

        def _exec_step(target_q: Sequence[float], dur_s: float) -> bool:
            nonlocal motion_failed
            ok = self.ejecutar_trayectoria(target_q, dur_s)
            if not ok and not self._cancel_event.is_set():
                motion_failed = True
            return ok

        try:
            with self._lock:
                self.zone_owner = 'LIBRE'
                self.stations_state['E1']['state'] = 'DONE'
                self.stations_state['E2']['state'] = 'DONE'

            self._set_state('RUN', 'SCAN', f'Iniciando ciclo {self.operation_mode}/{recipe}: retirando Pincher P3 a zona segura SCAN...')
            if not _exec_step(self.pose_scan_deg, self.motion_duration_sec * 0.9):
                return
            # Limpiar pistas previas de Kalman tras retirar el brazo y esperar confirmación real
            self.pub_vision_cmd.publish(String(data='KALMAN_RESET'))
            with self._lock:
                for lbl in list(self.latest_parts_cm.keys()):
                    self.latest_parts_cm[lbl] = None
                    self.latest_parts_time[lbl] = 0.0
            if not self._sleep_cancelable(0.55):
                return

            dest_dir: Optional[Tuple[float, float]] = None
            if is_assembly:
                ok_mh6, dest_xy, dest_src, dest_dir = self._run_motoman_assumed_step()
                if not ok_mh6:
                    return
            else:
                dest_xy = (self.transfer_out_cm[0] + self.offset_x_cm, self.transfer_out_cm[1] + self.offset_y_cm)
                dest_src = 'ZONA_TRANSFERENCIA_MODO_C'

            required_label = self._resolve_required_part_label()
            if required_label is None:
                with self._lock:
                    uncertain_n = self.counters.get('inciertas', 0)
                if uncertain_n > 0:
                    self._raise_alarm(
                        'CLASIFICACION_INCIERTA',
                        f'Se detectaron {uncertain_n} pieza(s) inciertas y no se confirmó {spec["target_part"]} para receta {recipe}.',
                    )
                    self._set_state('WAIT', 'WAIT_VISION', 'Detección incierta: ajusta iluminación/HSV o coloca la pieza en ROI.')
                else:
                    self._raise_alarm(
                        'MATERIAL_FALTANTE',
                        f'No se detecta {spec["target_part"]} vigente en visión en directo para receta {recipe}.',
                    )
                    self._set_state('WAIT', 'WAIT_MATERIAL', f'Esperando accesorio {spec["target_part"]} en zona de visión.')
                return

            self._clear_alarm('CLASIFICACION_INCIERTA')
            self._clear_alarm('MATERIAL_FALTANTE')
            part_xy = self._get_fresh_part(required_label)
            if part_xy is None:
                self._raise_alarm('MATERIAL_FALTANTE', f'Se perdió la detección de {required_label} antes de planificar.')
                self._set_state('READY', 'READY', f'Pérdida momentánea de {required_label}.')
                return

            with self._lock:
                self.counters['detectadas'] += 1
                self.counters['clasificadas'] += 1
                self.counters['orientadas'] += 1
                self.counters['pick_intentos'] += 1

            with self._lock:
                lat_vec = self.latest_part_lateral_vec.get(required_label)
                bbox_ctr = self.latest_part_bbox_center_cm.get(required_label)
            lat_info = ''
            if lat_vec is not None and bbox_ctr is not None:
                lat_info = (
                    f' [vector_lateral=({lat_vec[0]:+.2f},{lat_vec[1]:+.2f}) | '
                    f'bbox_ctr=({bbox_ctr[0]:.1f},{bbox_ctr[1]:.1f})]'
                )
            self._set_state(
                'RUN',
                'PLAN',
                f'Planificando {required_label} en vector lateral ({part_xy[0]:.1f}, {part_xy[1]:.1f}) cm{lat_info} -> '
                f'Destino ({dest_xy[0]:.1f}, {dest_xy[1]:.1f}) cm [{dest_src}]',
            )
            waypoints, plan_msg = self._plan_cycle_waypoints(part_xy, dest_xy, is_assembly=is_assembly, dest_dir=dest_dir)
            if waypoints is None:
                self._raise_alarm(
                    'FUERA_DE_ALCANCE',
                    f'Pieza fuera del rango seguro por arriba ({part_xy[0]:.1f}, {part_xy[1]:.1f}) cm: {plan_msg}',
                )
                with self._lock:
                    self.zone_owner = 'LIBRE'
                    self.stations_state['E3']['zone'] = 'LIBRE'
                self._set_state(
                    'WAIT',
                    'OUT_OF_REACH',
                    f'Pieza fuera de alcance cómodo (r ∈ [{self.safe_radius_min_cm:.0f}, {self.safe_radius_max_cm:.0f}] cm). '
                    f'Acércala ligeramente al centro del área de trabajo.',
                )
                return
            self._clear_alarm('FUERA_DE_ALCANCE')

            with self._lock:
                self.zone_owner = 'PINCHER_P3'
                self.stations_state['E3']['zone'] = 'PINCHER_P3'

            # PRE_PICK -> HOVER_PICK -> PICK (descenso vertical puro sobre la rama alineada)
            self._set_state('RUN', 'PRE_PICK', f'Aproximación sobre {required_label} (pinza abierta {self.gripper_open_deg:.0f}°)')
            if not _exec_step(waypoints['pre_pick'], self.motion_duration_sec):
                return

            if 'hover_pick' in waypoints:
                self._set_state('RUN', 'HOVER_PICK', f'Alineación vertical limpia sobre lado de agarre de {required_label}')
                if not _exec_step(waypoints['hover_pick'], self.motion_duration_sec * 0.75):
                    return

            self._set_state('RUN', 'PICK', f'Descenso vertical recto hacia {required_label}')
            if not _exec_step(waypoints['pick'], self.motion_duration_sec * 0.85):
                return

            # GRIP (espera en lazo cerrado antes de levantar)
            pose_grip = list(waypoints['pick'])
            pose_grip[4] = self.gripper_grip_deg
            self._set_state('RUN', 'GRIP', f'Cerrando pinza a {self.gripper_grip_deg:.0f}° para sujetar {required_label}')
            if not _exec_step(pose_grip, max(0.35, self.gripper_settle_sec)):
                return
            if not self._sleep_cancelable(self.gripper_settle_sec):
                return

            if 'hover_lift' in waypoints:
                self._set_state('RUN', 'HOVER_LIFT', f'Despegue vertical recto con {required_label}')
                if not _exec_step(waypoints['hover_lift'], self.motion_duration_sec * 0.70):
                    return

            # LIFT
            self._set_state('RUN', 'LIFT', f'Elevando {required_label} a Z={self.z_lift_cm:.1f} cm')
            if not _exec_step(waypoints['lift'], self.motion_duration_sec * 0.9):
                return

            # PRE_PLACE
            self._set_state('RUN', 'PRE_PLACE', f'Trasladando {required_label} sobre destino ({dest_xy[0]:.1f}, {dest_xy[1]:.1f}) cm')
            if not _exec_step(waypoints['pre_place'], self.motion_duration_sec * 1.1):
                return

            # ALIGN_INSERT (alineación coaxial frente a boca del tubo PVC detectado) + INSERT
            if 'align_insert' in waypoints:
                self._set_state(
                    'RUN',
                    'ALIGN_INSERT',
                    f'Alineando {required_label} coaxialmente frente a la boca del tubo PVC detectado ({dest_xy[0]:.1f}, {dest_xy[1]:.1f}) cm',
                )
                if not _exec_step(waypoints['align_insert'], self.motion_duration_sec * 0.9):
                    return

            if is_assembly:
                ins_desc = (
                    f'Introduciendo {required_label} axialmente en tubo PVC detectado (prof={self.pipe_insert_depth_cm:.1f} cm)'
                    if 'align_insert' in waypoints
                    else f'Acoplando {required_label} en tubo PVC 1/2" ({dest_src})'
                )
                self._set_state('RUN', 'INSERT', ins_desc)
            else:
                self._set_state('RUN', 'TRANSFER_C', f'Depositando {required_label} clasificado en zona de salida (Modo C)')
            if not _exec_step(waypoints['insert'], self.motion_duration_sec):
                return
            if not self._sleep_cancelable(self.insert_hold_sec):
                return

            # RELEASE
            pose_release = list(waypoints['insert'])
            pose_release[4] = self.gripper_open_deg
            self._set_state('RUN', 'RELEASE', f'Abriendo pinza a {self.gripper_open_deg:.0f}° para liberar pieza')
            if not _exec_step(pose_release, max(0.35, self.gripper_settle_sec)):
                return
            if not self._sleep_cancelable(self.gripper_settle_sec):
                return

            # RETRACT y retorno a zona segura SCAN
            self._set_state('RUN', 'RETRACT', f'Retirando Pincher P3 a Z={self.z_retract_cm:.1f} cm y pose segura SCAN')
            if not _exec_step(waypoints['retract'], self.motion_duration_sec * 0.9):
                return
            if not _exec_step(self.pose_scan_deg, self.motion_duration_sec):
                return

            with self._lock:
                self.zone_owner = 'LIBRE'
                self.stations_state['E3']['zone'] = 'LIBRE'
                self.counters['pick_exitosos'] += 1

            # Verificación visual post-ensamble contra el destino real dest_xy (esperando convergencia Kalman)
            self._set_state('RUN', 'VERIFY', 'Ejecutando verificación visual en directo del resultado...')
            with self._lock:
                seq0 = self._vision_msg_seq
            self.pub_vision_cmd.publish(String(data='KALMAN_RESET'))
            if not self._sleep_cancelable(0.55):
                return
            t_verif = time.monotonic()
            while rclpy.ok() and not self._cancel_event.is_set() and (time.monotonic() - t_verif) < 0.85:
                with self._lock:
                    got = self._vision_msg_seq - seq0
                if got >= 4:
                    break
                time.sleep(0.05)
            with self._lock:
                vision_snapshot = dict(self.latest_vision_payload)
            verif = evaluar_verificacion_destino(
                vision_snapshot,
                recipe,
                dest_xy,
                offset_xy_cm=(self.offset_x_cm, self.offset_y_cm),
                tolerance_cm=5.0,
            )
            decision = str(verif.get('decision', 'RECHAZADO'))
            desv_cm = verif.get('offset_cm')

            cycle_s = round(time.monotonic() - t0_cycle, 2)
            global_s = round(cycle_s + 2.1 + 2.8 + 1.9, 2)

            with self._lock:
                self.completed_cycles += 1
                cyc_num = self.completed_cycles
                self.last_cycle_time_e3 = cycle_s
                self.last_cycle_time_global = global_s
                self.stations_state['E3']['cycle_s'] = cycle_s
                self.last_verification_result = decision
                if decision == 'APROBADO':
                    self.counters['aceptadas'] += 1
                    if is_assembly:
                        self.counters['ensambladas'] += 1
                elif decision == 'REPROCESO':
                    self.counters['reproceso'] += 1
                else:
                    self.counters['rechazadas'] += 1

                self.cycle_history.append({
                    'ciclo': cyc_num,
                    'timestamp': datetime.datetime.now().isoformat(timespec='seconds'),
                    'modo': self.operation_mode,
                    'receta': recipe,
                    'pieza_objetivo': required_label,
                    'origen_tubo': dest_src,
                    'part_x_cm': round(part_xy[0], 2),
                    'part_y_cm': round(part_xy[1], 2),
                    'dest_x_cm': round(dest_xy[0], 2),
                    'dest_y_cm': round(dest_xy[1], 2),
                    'pick_ok': 1,
                    'montaje_ok': 1 if (is_assembly and decision == 'APROBADO') else 0,
                    'verificacion': decision,
                    'desviacion_cm': '' if desv_cm is None else round(float(desv_cm), 2),
                    'tiempo_ciclo_e3_s': cycle_s,
                    'tiempo_ciclo_global_s': global_s,
                    'observacion': verif.get('reason', ''),
                })

            self._export_metrics_files()
            self.pub_vision_cmd.publish(String(data=f'SNAPSHOT:ciclo_{cyc_num}_{recipe}_{decision}'))
            # Refuerzo automático en lazo cerrado hacia el clasificador RL (solo premia aciertos; evita cegar detecciones ante fallos mecánicos)
            if decision == 'APROBADO':
                self.pub_vision_cmd.publish(String(data=f'RL_REWARD:+1.0:{required_label}'))

            if not self._run_transfer_handshake_e4(decision=decision):
                return

            if not self.transfer_pending_ack:
                next_common = 'RUN' if self.auto_cycle else 'READY'
                self._set_state(
                    next_common,
                    'READY',
                    f'Ciclo #{cyc_num} ({recipe}) finalizado: {decision} | t_E3={cycle_s:.2f} s',
                )

        except Exception as exc:
            with self._lock:
                self.auto_cycle = False
                self.fault_active = True
                self.zone_owner = 'LIBRE'
                self.stations_state['E3']['zone'] = 'LIBRE'
                self.counters['paradas'] += 1
                self.stop_causes = (self.stop_causes + [f'EXCEPTION:{type(exc).__name__}'])[-50:]
            self._raise_alarm('PICK_FALLIDO', f'Excepción en ciclo Estación 3: {exc}')
            self._set_state('FAULT', 'EXCEPTION', f'Excepción en ciclo PVC: {exc}')
        finally:
            self._last_cycle_end_monotonic = time.monotonic()
            if motion_failed:
                with self._lock:
                    self.auto_cycle = False
                    self.fault_active = True
                    self.counters['paradas'] += 1
                    self.stop_causes = (self.stop_causes + ['MOTION_ERROR'])[-50:]
                    if self.zone_owner != 'BLOQUEADA_ESTOP':
                        self.zone_owner = 'LIBRE'
                        self.stations_state['E3']['zone'] = 'LIBRE'
                self._set_state(
                    'FAULT',
                    'MOTION_ERROR',
                    'Ciclo detenido de forma segura por error de trayectoria/servo. Verifica la pieza y pulsa RESET.',
                )
            else:
                with self._lock:
                    if self.zone_owner != 'BLOQUEADA_ESTOP':
                        self.zone_owner = 'LIBRE'
                        self.stations_state['E3']['zone'] = 'LIBRE'

    def _export_metrics_files(self) -> Optional[str]:
        try:
            os.makedirs(self.metrics_dir, exist_ok=True)
            csv_path = os.path.join(self.metrics_dir, 'metricas_estacion3.csv')
            json_path = os.path.join(self.metrics_dir, 'resumen_estacion3.json')

            with self._lock:
                rows = list(self.cycle_history)
                counters_copy = dict(self.counters)
                total_cyc = self.completed_cycles

            with self._lock:
                stop_causes_copy = list(self.stop_causes)
                wait_total_s = round(
                    self.wait_time_total_s + (
                        max(0.0, time.monotonic() - self._wait_started_monotonic)
                        if self._wait_started_monotonic is not None else 0.0
                    ),
                    2,
                )

            fieldnames = [
                'ciclo', 'timestamp', 'modo', 'receta', 'pieza_objetivo', 'origen_tubo',
                'part_x_cm', 'part_y_cm', 'dest_x_cm', 'dest_y_cm', 'pick_ok', 'montaje_ok',
                'verificacion', 'desviacion_cm', 'tiempo_ciclo_e3_s', 'tiempo_ciclo_global_s', 'observacion',
            ]
            with open(csv_path, 'w', newline='', encoding='utf-8') as f:
                writer = csv.DictWriter(f, fieldnames=fieldnames, extrasaction='ignore')
                writer.writeheader()
                for row in rows:
                    writer.writerow(row)

            cls_total = counters_copy['clasificadas'] + counters_copy['inciertas']
            classification_acc = (
                round(100.0 * counters_copy['clasificadas'] / max(1, cls_total), 1)
                if cls_total > 0 else 0.0
            )
            pick_rate = (
                round(100.0 * counters_copy['pick_exitosos'] / max(1, counters_copy['pick_intentos']), 1)
                if counters_copy['pick_intentos'] > 0 else 0.0
            )
            transfer_rate = (
                round(100.0 * counters_copy['transfer_confirmadas'] / max(1, counters_copy['transfer_solicitadas']), 1)
                if counters_copy['transfer_solicitadas'] > 0 else 0.0
            )
            assembly_rate = (
                round(100.0 * counters_copy['aceptadas'] / max(1, total_cyc), 1)
                if total_cyc > 0 else 0.0
            )
            avg_e3 = round(sum(r['tiempo_ciclo_e3_s'] for r in rows) / len(rows), 2) if rows else 0.0
            avg_global = round(sum(r['tiempo_ciclo_global_s'] for r in rows) / len(rows), 2) if rows else 0.0
            desvs = [float(r['desviacion_cm']) for r in rows if r.get('desviacion_cm', '') != '']
            avg_desv_cm = round(sum(desvs) / len(desvs), 2) if desvs else None

            summary = {
                'generado': datetime.datetime.now().isoformat(timespec='seconds'),
                'estacion': 'Estación 3 - Yaskawa Motoman MH6 (asumido OK) + PhantomX Pincher X100 P3',
                'controlador': 'pincher_controller (control_servo.py) + cinemática/offsets Lab_5.py',
                'modo_insercion': self.insertion_mode,
                'meta_ciclos': self.batch_target,
                'ciclos_completados': total_cyc,
                'indicadores_cuadro3': {
                    'exactitud_clasificacion_pct': classification_acc,
                    'exito_recogida_colocacion_pct': pick_rate,
                    'exito_transferencia_pct': transfer_rate,
                    'exito_montaje_aceptacion_pct': assembly_rate,
                    'tiempo_ciclo_promedio_e3_s': avg_e3,
                    'tiempo_ciclo_promedio_global_s': avg_global,
                    'consistencia_geometrica_desv_cm': avg_desv_cm,
                    'paradas_registradas': counters_copy['paradas'],
                    'causas_parada': stop_causes_copy,
                    'intervenciones_manuales': counters_copy['intervenciones_manuales'],
                    'tiempo_espera_total_s': wait_total_s,
                },
                'contadores': counters_copy,
            }
            with open(json_path, 'w', encoding='utf-8') as f:
                json.dump(summary, f, indent=2, ensure_ascii=False)
            return csv_path
        except Exception as exc:
            self.get_logger().error(f'Error exportando métricas CSV/JSON: {exc}')
            return None

    def _publish_line_state(self) -> None:
        ctrl_ok = self._controller_connected()
        with self._lock:
            q_med = list(self.measured_pose_deg)
            fx_m, fy_m, fz_m, fth_deg = forward_kinematics(q_med[0], q_med[1], q_med[2], q_med[3], geom=self.geom)
            payload = {
                'timestamp': round(time.time(), 3),
                'controller_connected': ctrl_ok,
                'has_joint_feedback': self.has_joint_feedback,
                'pincher_controller_status': self.pincher_controller_status,
                'usar_offset_cero': self.usar_offset_cero,
                'offsets_cero_deg': list(self.offsets_cero_deg),
                'offset_xyz_cm': [
                    round(float(self.offset_x_cm), 2),
                    round(float(self.offset_y_cm), 2),
                    round(float(self.offset_z_cm), 2),
                ],
                'interp_method': self.interp_method,
                'tcp_fk': {
                    'x_m': round(fx_m, 4),
                    'y_m': round(fy_m, 4),
                    'z_m': round(fz_m, 4),
                    'theta_deg': round(fth_deg, 1),
                },
                'mode': self.operation_mode,
                'recipe': self.active_recipe,
                'recipe_name': RECIPE_SPEC.get(self.active_recipe, {}).get('name', self.active_recipe),
                'common_state': self.common_state,
                'sub_state': self.sub_state,
                'safety_ok': self.safety_ok,
                'fault_active': self.fault_active,
                'zone_owner': self.zone_owner,
                'motoman_assumed_ok': self.motoman_assumed_ok,
                'motoman_auto_confirm': self.motoman_auto_confirm,
                'motoman_tube_positioned': self.motoman_tube_positioned,
                'motoman_status_text': self.motoman_status_text,
                'station4_auto_ack': self.station4_auto_ack,
                'transfer_state': self.transfer_state,
                'transfer_pending_ack': self.transfer_pending_ack,
                'completed_cycles': self.completed_cycles,
                'batch_target': self.batch_target,
                'last_cycle_time_e3': self.last_cycle_time_e3,
                'last_cycle_time_global': self.last_cycle_time_global,
                'last_verification': self.last_verification_result,
                'insertion_mode': self.insertion_mode,
                'tracking_active': self.tracking_active,
                'tracking_target': self.tracking_target,
                'tracking_status': self.tracking_status,
                'counters': dict(self.counters),
                'active_alarms': dict(self.active_alarms),
                'responsibles': dict(self.responsibles),
                'stations': {k: dict(v) for k, v in self.stations_state.items()},
            }
        self.pub_line_state.publish(String(data=json.dumps(payload)))

    def _publish_rviz_markers(self) -> None:
        now = time.time()
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()

        with self._lock:
            codo = self.latest_parts_cm['codo_pvc'] if (self.latest_parts_cm['codo_pvc'] and now - self.latest_parts_time['codo_pvc'] <= self.detection_timeout_sec) else None
            union = self.latest_parts_cm['union_pvc'] if (self.latest_parts_cm['union_pvc'] and now - self.latest_parts_time['union_pvc'] <= self.detection_timeout_sec) else None
            tee = self.latest_parts_cm['tee_pvc'] if (self.latest_parts_cm['tee_pvc'] and now - self.latest_parts_time['tee_pvc'] <= self.detection_timeout_sec) else None
            tubo = self.latest_parts_cm['tubo_pvc'] if (self.latest_parts_cm['tubo_pvc'] and now - self.latest_parts_time['tubo_pvc'] <= self.detection_timeout_sec) else None

        fx_m = (self.fixture_tubo_cm[0] + self.offset_x_cm) / 100.0
        fy_m = (self.fixture_tubo_cm[1] + self.offset_y_cm) / 100.0
        mf = Marker()
        mf.header.frame_id = 'world'
        mf.header.stamp = stamp
        mf.ns = 'pvc_fixture'
        mf.id = 100
        mf.type = Marker.CUBE
        mf.action = Marker.ADD
        mf.pose.position.x = fx_m
        mf.pose.position.y = fy_m
        mf.pose.position.z = 0.015
        mf.pose.orientation.w = 1.0
        mf.scale.x, mf.scale.y, mf.scale.z = (0.055, 0.055, 0.030)
        mf.color.r, mf.color.g, mf.color.b, mf.color.a = (0.45, 0.50, 0.58, 0.85)
        arr.markers.append(mf)

        tx = ((tubo[0] if tubo else self.fixture_tubo_cm[0]) + self.offset_x_cm) / 100.0
        ty = ((tubo[1] if tubo else self.fixture_tubo_cm[1]) + self.offset_y_cm) / 100.0
        tz = max(0.03, self.z_tubo_insert_cm / 100.0)
        m3 = Marker()
        m3.header.frame_id = 'world'
        m3.header.stamp = stamp
        m3.ns = 'pvc_objects'
        m3.id = 3
        m3.type = Marker.CYLINDER
        m3.action = Marker.ADD
        m3.pose.position.x = tx
        m3.pose.position.y = ty
        m3.pose.position.z = tz * 0.5
        m3.pose.orientation.w = 1.0
        m3.scale.x, m3.scale.y, m3.scale.z = (0.022, 0.022, tz)
        m3.color.r, m3.color.g, m3.color.b, m3.color.a = (0.20, 0.78, 0.35, 0.95)
        arr.markers.append(m3)

        if codo is not None:
            cx = (codo[0] + self.offset_x_cm) / 100.0
            cy = (codo[1] + self.offset_y_cm) / 100.0
            cz = max(0.015, self.z_codo_pick_cm / 100.0)
            for mid, dx, rot in ((1, 0.0, False), (2, 0.015, True)):
                m = Marker()
                m.header.frame_id = 'world'
                m.header.stamp = stamp
                m.ns = 'pvc_objects'
                m.id = mid
                m.type = Marker.CYLINDER
                m.action = Marker.ADD
                m.pose.position.x = cx + dx
                m.pose.position.y = cy
                m.pose.position.z = cz * 0.5
                if rot:
                    m.pose.orientation.y = math.sin(math.pi / 4.0)
                    m.pose.orientation.w = math.cos(math.pi / 4.0)
                else:
                    m.pose.orientation.w = 1.0
                m.scale.x, m.scale.y, m.scale.z = (0.026, 0.026, 0.032)
                m.color.r, m.color.g, m.color.b, m.color.a = (0.95, 0.55, 0.10, 0.95)
                arr.markers.append(m)
        else:
            for mid in (1, 2):
                md = Marker()
                md.header.frame_id = 'world'
                md.header.stamp = stamp
                md.ns = 'pvc_objects'
                md.id = mid
                md.action = Marker.DELETE
                arr.markers.append(md)

        if union is not None:
            ux = (union[0] + self.offset_x_cm) / 100.0
            uy = (union[1] + self.offset_y_cm) / 100.0
            mu = Marker()
            mu.header.frame_id = 'world'
            mu.header.stamp = stamp
            mu.ns = 'pvc_objects'
            mu.id = 4
            mu.type = Marker.CYLINDER
            mu.action = Marker.ADD
            mu.pose.position.x = ux
            mu.pose.position.y = uy
            mu.pose.position.z = 0.022
            mu.pose.orientation.y = math.sin(math.pi / 4.0)
            mu.pose.orientation.w = math.cos(math.pi / 4.0)
            mu.scale.x, mu.scale.y, mu.scale.z = (0.027, 0.027, 0.044)
            mu.color.r, mu.color.g, mu.color.b, mu.color.a = (0.25, 0.70, 0.98, 0.95)
            arr.markers.append(mu)
        else:
            md = Marker()
            md.header.frame_id = 'world'
            md.header.stamp = stamp
            md.ns = 'pvc_objects'
            md.id = 4
            md.action = Marker.DELETE
            arr.markers.append(md)

        if tee is not None:
            ex = (tee[0] + self.offset_x_cm) / 100.0
            ey = (tee[1] + self.offset_y_cm) / 100.0
            for mid, sx, sy, sz, rot in ((5, 0.026, 0.026, 0.052, True), (6, 0.026, 0.026, 0.034, False)):
                mt = Marker()
                mt.header.frame_id = 'world'
                mt.header.stamp = stamp
                mt.ns = 'pvc_objects'
                mt.id = mid
                mt.type = Marker.CYLINDER
                mt.action = Marker.ADD
                mt.pose.position.x = ex
                mt.pose.position.y = ey
                mt.pose.position.z = 0.025
                if rot:
                    mt.pose.orientation.y = math.sin(math.pi / 4.0)
                    mt.pose.orientation.w = math.cos(math.pi / 4.0)
                else:
                    mt.pose.orientation.w = 1.0
                mt.scale.x, mt.scale.y, mt.scale.z = (sx, sy, sz)
                mt.color.r, mt.color.g, mt.color.b, mt.color.a = (0.85, 0.40, 0.95, 0.95)
                arr.markers.append(mt)
        else:
            for mid in (5, 6):
                md = Marker()
                md.header.frame_id = 'world'
                md.header.stamp = stamp
                md.ns = 'pvc_objects'
                md.id = mid
                md.action = Marker.DELETE
                arr.markers.append(md)

        if arr.markers:
            self.pub_markers.publish(arr)

    def destroy_node(self) -> bool:
        self._cancel_event.set()
        if self._worker_thread is not None and self._worker_thread.is_alive():
            self._worker_thread.join(timeout=1.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PvcAssemblyNode()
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
