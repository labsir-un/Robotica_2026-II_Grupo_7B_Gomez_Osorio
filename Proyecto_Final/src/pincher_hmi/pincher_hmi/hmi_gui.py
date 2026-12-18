#!/usr/bin/env python3
"""Interfaz HMI Común en PyQt6 - Proyecto Final Robótica 2026-II (Línea PVC 1/2", Estación 3).

Integra:
  - Visión artificial EN DIRECTO (/vision/imagen_procesada) con cambio de cámara, vista RGB/HSV/Split,
    ajuste HSV en vivo y captura de evidencias.
  - Selección de Modo (C / E) y Receta (C0, E1 Unión, E2 Codo 90°, E3 Tee).
  - Monitoreo de las 4 estaciones con estados comunes obligatorios (IDLE, READY, RUN, WAIT, FAULT, DONE)
    y semáforo de autorización de zona compartida.
  - Coordinación Estación 3: Yaskawa Motoman MH6 asumido OK (tubo PVC 1/2" posicionado) + Pincher P3,
    protocolo de transferencia E3 -> E4, contadores, tiempos de ciclo, alarmas y exportación CSV.
  - Telemetría AX-12A (/joint_states), control de pinza PVC (50°/38°), RViz2 3D y E-STOP con rearme.
"""

from __future__ import annotations

import datetime
import json
import math
import os
import subprocess
import sys
import time
from typing import Dict, Optional

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
from PyQt6.QtCore import Qt, QThread, QTimer, pyqtSignal, pyqtSlot
from PyQt6.QtGui import QColor, QFont, QImage, QPixmap
from PyQt6.QtWidgets import (
    QAbstractItemView,
    QApplication,
    QCheckBox,
    QComboBox,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMainWindow,
    QMessageBox,
    QProgressBar,
    QPushButton,
    QSlider,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String


JOINT_META = [
    ('waist', 'Base', -125, 110),
    ('shoulder', 'Hombro', -70, 52),
    ('elbow', 'Codo', -110, 115),
    ('wrist', 'Muñeca', -80, 82),
    ('gripper', 'Pinza', -55, 55),
]

STATION_CARDS_META = [
    ('E1', '1. Clasificación', 'ABB Caín + Pincher P1', '#1e40af'),
    ('E2', '2. Orientación', 'Epson Junior + Pincher P2', '#0f766e'),
    ('E3', '3. Ensamblaje [ACTIVA]', 'Motoman MH6 + Pincher P3', '#b45309'),
    ('E4', '4. Verificación', 'ABB Abel + Pincher P4', '#6d28d9'),
]

STATE_COLORS = {
    'IDLE': '#475569',
    'READY': '#1e6b43',
    'RUN': '#1565c0',
    'WAIT': '#b45309',
    'FAULT': '#c62828',
    'DONE': '#2e7d32',
}


class Ros2SpinWorker(QThread):
    """Hilo secundario de spin ROS 2 que emite señales seguras hacia Qt."""

    joint_state_received = pyqtSignal(dict)
    image_received = pyqtSignal(QImage)
    detections_received = pyqtSignal(dict)
    line_state_received = pyqtSignal(dict)
    fsm_state_received = pyqtSignal(str)
    status_received = pyqtSignal(str)
    vision_event_received = pyqtSignal(str)
    log_emitted = pyqtSignal(str, str)

    def __init__(self, node: 'PincherHmiNode') -> None:
        super().__init__()
        self.node = node
        self._running = True

    def run(self) -> None:
        while self._running and rclpy.ok():
            try:
                rclpy.spin_once(self.node, timeout_sec=0.03)
            except Exception as exc:
                self.log_emitted.emit('ERROR', f'Error en rclpy.spin_once: {exc}')
            time.sleep(0.005)

    def stop(self) -> None:
        self._running = False
        self.wait(1500)


class PincherHmiNode(Node):
    """Nodo puente ROS 2 para la interfaz HMI Común de Línea en PyQt6."""

    def __init__(self) -> None:
        super().__init__('pincher_hmi_node')
        self.bridge = CvBridge()
        self.worker: Optional[Ros2SpinWorker] = None

        self.pub_cmd = self.create_publisher(String, '/pvc_assembly/command', 10)
        self.pub_vision_cmd = self.create_publisher(String, '/vision/command', 10)

        self.sub_joints = self.create_subscription(JointState, '/joint_states', self._cb_joints, 10)
        self.sub_img = self.create_subscription(Image, '/vision/imagen_procesada', self._cb_image, 5)
        self.sub_det = self.create_subscription(String, '/vision/pvc_detections', self._cb_detections, 10)
        self.sub_line = self.create_subscription(String, '/line/station_states', self._cb_line_state, 10)
        self.sub_state = self.create_subscription(String, '/pvc_assembly/state', self._cb_state, 10)
        self.sub_status = self.create_subscription(String, '/pvc_assembly/status', self._cb_status, 10)
        self.sub_vevent = self.create_subscription(String, '/vision/events', self._cb_vision_event, 10)

    def set_worker(self, worker: Ros2SpinWorker) -> None:
        self.worker = worker

    def send_assembly_command(self, cmd: str) -> None:
        self.pub_cmd.publish(String(data=cmd))

    def send_vision_command(self, cmd: str) -> None:
        self.pub_vision_cmd.publish(String(data=cmd))

    def _cb_joints(self, msg: JointState) -> None:
        if self.worker is None:
            return
        joint_map = {name: math.degrees(float(pos)) for name, pos in zip(msg.name, msg.position)}
        self.worker.joint_state_received.emit(joint_map)

    def _cb_image(self, msg: Image) -> None:
        if self.worker is None:
            return
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            h, w, ch = rgb.shape
            qimg = QImage(rgb.data, w, h, ch * w, QImage.Format.Format_RGB888).copy()
            self.worker.image_received.emit(qimg)
        except Exception as exc:
            self.worker.log_emitted.emit('WARN', f'Error decodificando imagen ROS: {exc}')

    def _cb_detections(self, msg: String) -> None:
        if self.worker is None:
            return
        try:
            self.worker.detections_received.emit(json.loads(msg.data))
        except json.JSONDecodeError:
            pass

    def _cb_line_state(self, msg: String) -> None:
        if self.worker is None:
            return
        try:
            self.worker.line_state_received.emit(json.loads(msg.data))
        except json.JSONDecodeError:
            pass

    def _cb_state(self, msg: String) -> None:
        if self.worker is not None:
            self.worker.fsm_state_received.emit(msg.data.strip())

    def _cb_status(self, msg: String) -> None:
        if self.worker is not None:
            self.worker.status_received.emit(msg.data.strip())

    def _cb_vision_event(self, msg: String) -> None:
        if self.worker is not None:
            self.worker.vision_event_received.emit(msg.data.strip())


class PincherPvcHmiWindow(QMainWindow):
    """Ventana principal HMI Común PyQt6 para la línea PVC 1/2" (Estación 3: Motoman MH6 + Pincher P3)."""

    def __init__(self, ros_node: PincherHmiNode, start_workers: bool = True) -> None:
        super().__init__()
        self.ros_node = ros_node
        self.rviz_proc: Optional[subprocess.Popen] = None
        self.worker: Optional[Ros2SpinWorker] = None
        self._syncing_controls = False

        self.setWindowTitle('HMI Línea PVC 1/2" - Proyecto Final Robótica 2026-II (Estación 3: Motoman MH6 + Pincher P3)')
        self.resize(1340, 800)
        self._apply_dark_theme()
        self._build_ui()

        self.clock_timer = QTimer(self)
        self.clock_timer.timeout.connect(self._update_clock)
        self.clock_timer.start(1000)
        self._update_clock()

        if start_workers:
            self.worker = Ros2SpinWorker(self.ros_node)
            self.ros_node.set_worker(self.worker)
            self.worker.joint_state_received.connect(self._on_joint_states)
            self.worker.image_received.connect(self._on_camera_frame)
            self.worker.detections_received.connect(self._on_detections)
            self.worker.line_state_received.connect(self._on_line_state)
            self.worker.fsm_state_received.connect(self._on_fsm_state)
            self.worker.status_received.connect(self._on_status)
            self.worker.vision_event_received.connect(lambda txt: self._add_log('INFO', f'[VISIÓN] {txt}'))
            self.worker.log_emitted.connect(self._add_log)
            self.worker.start()

        self._add_log('INFO', 'HMI Común PyQt6 iniciada | Estación 3: Motoman MH6 (asumido OK) + Pincher X100 P3.')

    def _apply_dark_theme(self) -> None:
        self.setStyleSheet(
            """
            QMainWindow, QWidget { background-color: #10151f; color: #e8eef7; font-family: "DejaVu Sans", sans-serif; font-size: 11px; }
            QGroupBox {
                border: 1px solid #2b3548; border-radius: 6px; margin-top: 8px;
                font-weight: bold; color: #93c5fd; padding-top: 8px;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }
            QPushButton {
                background-color: #24314a; color: #f1f5f9; border: 1px solid #3c4f73;
                border-radius: 5px; padding: 6px 10px; font-weight: bold;
            }
            QPushButton:hover { background-color: #314466; }
            QPushButton:pressed { background-color: #1b2538; }
            QComboBox {
                background-color: #1a2233; color: #f1f5f9; border: 1px solid #3c4f73;
                border-radius: 4px; padding: 4px 8px; font-weight: bold;
            }
            QProgressBar {
                border: 1px solid #38445c; border-radius: 4px; text-align: center;
                background-color: #171e2b; color: #ffffff; font-weight: bold;
            }
            QProgressBar::chunk { background-color: #2d8cff; border-radius: 3px; }
            QTableWidget {
                background-color: #0d1118; alternate-background-color: #141a25;
                gridline-color: #252e40; color: #dce4f0; border: 1px solid #2b3548;
            }
            QFrame#StationCard { background-color: #161d2b; border: 1px solid #2c384f; border-radius: 6px; }
            QFrame#StationCardActive { background-color: #1a2436; border: 2px solid #f59e0b; border-radius: 6px; }
            QFrame#CounterCard { background-color: #161d2b; border: 1px solid #2d3a52; border-radius: 5px; }
            """
        )

    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setSpacing(6)
        root.setContentsMargins(8, 8, 8, 8)

        # 1. CABECERA GLOBAL
        header = QHBoxLayout()
        title_box = QVBoxLayout()
        lbl_title = QLabel('PROYECTO FINAL ROBÓTICA 2026-II - CLASIFICACIÓN Y ENSAMBLAJE PVC 1/2"')
        lbl_title.setFont(QFont('DejaVu Sans', 12, QFont.Weight.Bold))
        lbl_sub = QLabel('Estación 3 Activa: Yaskawa Motoman MH6 "El Chambeador" (tubo PVC asumido OK) + PhantomX Pincher X100 P3')
        lbl_sub.setStyleSheet('color: #94a3b8; font-size: 10px;')
        title_box.addWidget(lbl_title)
        title_box.addWidget(lbl_sub)
        header.addLayout(title_box)
        header.addStretch()

        self.lbl_ctrl_badge = QLabel('CONTROLADOR: SIN CONEXIÓN')
        self.lbl_ctrl_badge.setStyleSheet(
            'background-color: #991b1b; color: white; padding: 6px 10px; border-radius: 5px; font-weight: bold;'
        )
        header.addWidget(self.lbl_ctrl_badge)

        self.lbl_clock = QLabel('--/--/---- --:--:--')
        self.lbl_clock.setStyleSheet('background-color: #1a2233; padding: 6px 10px; border-radius: 5px; color: #cbd5e1;')
        header.addWidget(self.lbl_clock)

        self.lbl_fsm_badge = QLabel('ESTADO: READY')
        self.lbl_fsm_badge.setStyleSheet(
            'background-color: #1e6b43; color: white; padding: 6px 14px; border-radius: 5px; font-weight: bold;'
        )
        header.addWidget(self.lbl_fsm_badge)
        root.addLayout(header)

        # 2. FILA DE LAS 4 ESTACIONES DE LA LÍNEA COMÚN (Sección 8 / Figura 6)
        stations_row = QHBoxLayout()
        stations_row.setSpacing(6)
        self.station_widgets: Dict[str, Dict[str, QLabel]] = {}
        for sid, stitle, srobots, accent in STATION_CARDS_META:
            card = QFrame()
            card.setObjectName('StationCardActive' if sid == 'E3' else 'StationCard')
            cl = QVBoxLayout(card)
            cl.setContentsMargins(8, 5, 8, 5)
            cl.setSpacing(2)

            top = QHBoxLayout()
            l_title = QLabel(stitle)
            l_title.setStyleSheet(f'color: white; background-color: {accent}; padding: 2px 6px; border-radius: 3px; font-weight: bold;')
            l_state = QLabel('READY')
            l_state.setStyleSheet('background-color: #1e6b43; color: white; padding: 2px 8px; border-radius: 3px; font-weight: bold;')
            top.addWidget(l_title)
            top.addStretch()
            top.addWidget(l_state)
            cl.addLayout(top)

            l_robots = QLabel(srobots)
            l_robots.setStyleSheet('color: #e2e8f0; font-weight: bold; font-size: 10px;')
            l_zone = QLabel('Zona: LIBRE | Ciclo: 0.0 s')
            l_zone.setStyleSheet('color: #93c5fd; font-size: 10px;')
            l_resp = QLabel('Resp: --')
            l_resp.setStyleSheet('color: #94a3b8; font-size: 10px;')
            cl.addWidget(l_robots)
            cl.addWidget(l_zone)
            cl.addWidget(l_resp)

            self.station_widgets[sid] = {'state': l_state, 'zone': l_zone, 'resp': l_resp}
            stations_row.addWidget(card, stretch=1)
        root.addLayout(stations_row)

        # 3. CUERPO CENTRAL: 2 COLUMNAS
        body = QHBoxLayout()
        body.setSpacing(8)

        # === COLUMNA IZQUIERDA: VISIÓN EN DIRECTO + CONTADORES ===
        left_col = QVBoxLayout()
        left_col.setSpacing(6)

        cam_group = QGroupBox('VISIÓN ARTIFICIAL EN DIRECTO (/vision/imagen_procesada)')
        cam_layout = QVBoxLayout(cam_group)
        cam_layout.setSpacing(5)

        # Controles de cámara y vista en directo (2 filas compactas para pantallas 1366x768)
        cam_bar_top = QHBoxLayout()
        self.lbl_vision_mode = QLabel('Fuente: Conectando...')
        self.lbl_vision_mode.setStyleSheet('color: #38bdf8; font-weight: bold;')
        cam_bar_top.addWidget(self.lbl_vision_mode)
        cam_bar_top.addStretch()

        cam_bar_top.addWidget(QLabel('Cámara:'))
        self.cmb_camera = QComboBox()
        self.cmb_camera.addItems(['Cam 0 (Live)', 'Cam 1 (Live)', 'Cam 2 (Live)', 'Simulada'])
        self.cmb_camera.currentIndexChanged.connect(self._on_camera_select)
        cam_bar_top.addWidget(self.cmb_camera)

        cam_bar_top.addWidget(QLabel('Vista:'))
        self.cmb_view = QComboBox()
        self.cmb_view.addItems(['RGB Anotado', 'Máscara HSV', 'Split RGB+HSV'])
        self.cmb_view.currentIndexChanged.connect(self._on_view_select)
        cam_bar_top.addWidget(self.cmb_view)
        cam_layout.addLayout(cam_bar_top)

        cam_bar_actions = QHBoxLayout()
        btn_bg_cap = QPushButton('Fijar Fondo')
        btn_bg_cap.setStyleSheet('background-color: #0f766e; padding: 4px 8px;')
        btn_bg_cap.setToolTip('Captura la mesa vacía (incluyendo la base blanca) como referencia.')
        btn_bg_cap.clicked.connect(lambda: self.ros_node.send_vision_command('CAPTURE_BG'))
        cam_bar_actions.addWidget(btn_bg_cap)

        btn_bg_clr = QPushButton('Limpiar Fondo')
        btn_bg_clr.setStyleSheet('background-color: #475569; padding: 4px 8px;')
        btn_bg_clr.setToolTip('Vuelve al modo automático sin fondo fijo.')
        btn_bg_clr.clicked.connect(lambda: self.ros_node.send_vision_command('CLEAR_BG'))
        cam_bar_actions.addWidget(btn_bg_clr)

        self.chk_kalman = QCheckBox('Kalman 2D')
        self.chk_kalman.setChecked(True)
        self.chk_kalman.setToolTip('Estabiliza posición, velocidad y ángulo de las detecciones con Filtro de Kalman 2D.')
        self.chk_kalman.toggled.connect(
            lambda checked: self.ros_node.send_vision_command(f'KALMAN:{"1" if checked else "0"}')
            if not self._syncing_controls
            else None
        )
        cam_bar_actions.addWidget(self.chk_kalman)

        btn_kf_rst = QPushButton('Reset Kalman')
        btn_kf_rst.setStyleSheet('background-color: #334155; padding: 4px 8px;')
        btn_kf_rst.setToolTip('Reinicia las pistas del Filtro de Kalman 2D.')
        btn_kf_rst.clicked.connect(lambda: self.ros_node.send_vision_command('KALMAN_RESET'))
        cam_bar_actions.addWidget(btn_kf_rst)
        cam_bar_actions.addStretch()

        btn_snap = QPushButton('Capturar Evidencia')
        btn_snap.setStyleSheet('background-color: #0369a1; padding: 4px 8px;')
        btn_snap.clicked.connect(lambda: self.ros_node.send_vision_command('SNAPSHOT:hmi_manual'))
        cam_bar_actions.addWidget(btn_snap)
        cam_layout.addLayout(cam_bar_actions)

        # Visor de video en directo
        self.lbl_camera = QLabel('Esperando video EN DIRECTO en /vision/imagen_procesada...')
        self.lbl_camera.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_camera.setMinimumSize(460, 290)
        self.lbl_camera.setStyleSheet('background-color: #090c12; border: 1px solid #2b3447;')
        cam_layout.addWidget(self.lbl_camera, stretch=1)

        # Ajuste rápido HSV en vivo (para PVC blanco/gris bajo luz real)
        hsv_bar = QHBoxLayout()
        self.lbl_vmin = QLabel('HSV V_min: 155')
        self.sld_vmin = QSlider(Qt.Orientation.Horizontal)
        self.sld_vmin.setRange(60, 230)
        self.sld_vmin.setValue(155)
        self.sld_vmin.valueChanged.connect(self._on_hsv_changed)

        self.lbl_smax = QLabel('HSV S_max: 65')
        self.sld_smax = QSlider(Qt.Orientation.Horizontal)
        self.sld_smax.setRange(25, 160)
        self.sld_smax.setValue(65)
        self.sld_smax.valueChanged.connect(self._on_hsv_changed)

        hsv_bar.addWidget(self.lbl_vmin)
        hsv_bar.addWidget(self.sld_vmin)
        hsv_bar.addWidget(self.lbl_smax)
        hsv_bar.addWidget(self.sld_smax)
        cam_layout.addLayout(hsv_bar)

        # Barra de aprendizaje por refuerzo sostenido (Recompensa / Error / Corrección)
        rl_bar = QHBoxLayout()
        self.chk_rl = QCheckBox('RL Activo')
        self.chk_rl.setChecked(True)
        self.chk_rl.setToolTip('Activa el clasificador adaptativo por refuerzo sostenido (REINFORCE + Replay).')
        self.chk_rl.toggled.connect(
            lambda checked: self.ros_node.send_vision_command(f'RL:{"1" if checked else "0"}')
            if not self._syncing_controls
            else None
        )
        rl_bar.addWidget(self.chk_rl)

        btn_rl_ok = QPushButton('✓ Acierto (+1)')
        btn_rl_ok.setStyleSheet('background-color: #15803d; padding: 3px 7px;')
        btn_rl_ok.setToolTip('Otorga recompensa +1.0 a la detección actual (refuerzo positivo).')
        btn_rl_ok.clicked.connect(lambda: self.ros_node.send_vision_command('RL_REWARD:+1.0'))
        rl_bar.addWidget(btn_rl_ok)

        btn_rl_err = QPushButton('✗ Error/FP (-1)')
        btn_rl_err.setStyleSheet('background-color: #b91c1c; padding: 3px 7px;')
        btn_rl_err.setToolTip('Penaliza con -1.0 la detección actual para que el modelo rechace falsos positivos similares.')
        btn_rl_err.clicked.connect(lambda: self.ros_node.send_vision_command('RL_REWARD:-1.0'))
        rl_bar.addWidget(btn_rl_err)

        self.cmb_rl_class = QComboBox()
        self.cmb_rl_class.addItems(['codo_pvc', 'union_pvc', 'tee_pvc', 'tubo_pvc', 'fondo_fp'])
        self.cmb_rl_class.setToolTip('Clase real correcta para enseñanza supervisada inmediata.')
        rl_bar.addWidget(self.cmb_rl_class)

        btn_rl_corr = QPushButton('Corregir')
        btn_rl_corr.setStyleSheet('background-color: #1d4ed8; padding: 3px 7px;')
        btn_rl_corr.clicked.connect(
            lambda: self.ros_node.send_vision_command(f'RL_CORRECT:{self.cmb_rl_class.currentText()}')
        )
        rl_bar.addWidget(btn_rl_corr)

        self.lbl_rl_stats = QLabel('RL: 0 exp | R=0.00')
        self.lbl_rl_stats.setStyleSheet('color: #a5f3fc; font-size: 10px; font-weight: bold;')
        rl_bar.addWidget(self.lbl_rl_stats, stretch=1)
        cam_layout.addLayout(rl_bar)

        # Detecciones en tiempo real (4 clases + inciertas + verificación)
        det_grid = QGridLayout()
        self.lbl_codo_info = QLabel('Codo: --')
        self.lbl_codo_info.setStyleSheet('color: #fb923c; font-weight: bold;')
        self.lbl_union_info = QLabel('Unión: --')
        self.lbl_union_info.setStyleSheet('color: #38bdf8; font-weight: bold;')
        self.lbl_tee_info = QLabel('Tee: --')
        self.lbl_tee_info.setStyleSheet('color: #e879f9; font-weight: bold;')
        self.lbl_tubo_info = QLabel('Tubo: --')
        self.lbl_tubo_info.setStyleSheet('color: #4ade80; font-weight: bold;')
        self.lbl_verif_info = QLabel('Verificación visual: -- | Inciertas: 0')
        self.lbl_verif_info.setStyleSheet('color: #facc15; font-weight: bold;')

        det_grid.addWidget(self.lbl_codo_info, 0, 0)
        det_grid.addWidget(self.lbl_union_info, 0, 1)
        det_grid.addWidget(self.lbl_tee_info, 1, 0)
        det_grid.addWidget(self.lbl_tubo_info, 1, 1)
        det_grid.addWidget(self.lbl_verif_info, 2, 0, 1, 2)
        cam_layout.addLayout(det_grid)
        left_col.addWidget(cam_group, stretch=4)

        # Contadores de Piezas y Lote (Figura 6)
        cnt_group = QGroupBox('CONTADORES DE PIEZAS, PROGRESO DE LOTE Y TIEMPOS DE CICLO')
        cnt_layout = QVBoxLayout(cnt_group)

        cards_row = QHBoxLayout()
        self.part_counter_labels: Dict[str, QLabel] = {}
        for key, label, col in (
            ('codos', 'Codos 1/2"', '#ea580c'),
            ('uniones', 'Uniones 1/2"', '#0284c7'),
            ('tees', 'Tees 1/2"', '#9333ea'),
            ('tubos', 'Tubos 1/2"', '#16a34a'),
        ):
            f = QFrame()
            f.setObjectName('CounterCard')
            fl = QVBoxLayout(f)
            fl.setContentsMargins(6, 4, 6, 4)
            lh = QLabel(label)
            lh.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lh.setStyleSheet(f'background-color: {col}; color: white; border-radius: 3px; padding: 2px; font-weight: bold;')
            lv = QLabel('0')
            lv.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lv.setFont(QFont('DejaVu Sans', 14, QFont.Weight.Bold))
            fl.addWidget(lh)
            fl.addWidget(lv)
            self.part_counter_labels[key] = lv
            cards_row.addWidget(f)
        cnt_layout.addLayout(cards_row)

        self.lbl_process_counters = QLabel(
            'Detectadas: 0 | Clasificadas: 0 | Orientadas: 0 | Ensambladas: 0 | Aceptadas: 0 | Reproceso: 0 | Rechazadas: 0'
        )
        self.lbl_process_counters.setStyleSheet('color: #e2e8f0; font-weight: bold;')
        cnt_layout.addWidget(self.lbl_process_counters)

        prog_row = QHBoxLayout()
        self.lbl_batch = QLabel('Estructuras terminadas: 0 / 10')
        self.bar_batch = QProgressBar()
        self.bar_batch.setRange(0, 10)
        self.bar_batch.setValue(0)
        self.lbl_cycle_times = QLabel('t_E3: 0.00 s | t_Global: 0.00 s')
        self.lbl_cycle_times.setStyleSheet('color: #38bdf8; font-weight: bold;')
        prog_row.addWidget(self.lbl_batch)
        prog_row.addWidget(self.bar_batch, stretch=1)
        prog_row.addWidget(self.lbl_cycle_times)
        cnt_layout.addLayout(prog_row)

        left_col.addWidget(cnt_group, stretch=1)
        body.addLayout(left_col, stretch=3)

        # === COLUMNA DERECHA: RECETAS + MOTOMAN/HANDSHAKE + SERVOS/PINZA + ALARMAS ===
        right_col = QVBoxLayout()
        right_col.setSpacing(6)

        # Modo y Recetas
        rec_group = QGroupBox('MODO DE OPERACIÓN Y RECETAS DE PRODUCCIÓN')
        rec_grid = QGridLayout(rec_group)

        rec_grid.addWidget(QLabel('Modo:'), 0, 0)
        self.cmb_mode = QComboBox()
        self.cmb_mode.addItems(['E - Clasificación y Ensamblaje', 'C - Clasificación y Transferencia'])
        self.cmb_mode.currentIndexChanged.connect(self._on_mode_changed)
        rec_grid.addWidget(self.cmb_mode, 0, 1)

        rec_grid.addWidget(QLabel('Receta:'), 1, 0)
        self.cmb_recipe = QComboBox()
        self.cmb_recipe.addItems([
            'E2 - Ensamble en L (Codo 90° + Tubo)',
            'E1 - Ensamble Lineal (Unión + Tubo)',
            'E3 - Ensamble en T (Tee + Tubo)',
            'C0 - Lote de Accesorios Clasificados',
        ])
        self.cmb_recipe.currentIndexChanged.connect(self._on_recipe_changed)
        rec_grid.addWidget(self.cmb_recipe, 1, 1)
        right_col.addWidget(rec_group)

        # Coordinación Estación 3 (Motoman MH6 asumido OK + Transferencia E3->E4)
        coord_group = QGroupBox('COORDINACIÓN ESTACIÓN 3 (MOTOMAN MH6 ASUMIDO OK + HANDSHAKE E4)')
        coord_layout = QVBoxLayout(coord_group)

        zone_row = QHBoxLayout()
        self.lbl_zone_owner = QLabel('ZONA COMPARTIDA: LIBRE')
        self.lbl_zone_owner.setStyleSheet('background-color: #1e6b43; color: white; padding: 4px 8px; border-radius: 4px; font-weight: bold;')
        self.lbl_transfer_state = QLabel('Transferencia E3→E4: LIBERACION_ZONA')
        self.lbl_transfer_state.setStyleSheet('color: #cbd5e1; font-weight: bold;')
        zone_row.addWidget(self.lbl_zone_owner)
        zone_row.addWidget(self.lbl_transfer_state, stretch=1)
        coord_layout.addLayout(zone_row)

        self.lbl_motoman_status = QLabel('Motoman MH6: Tubo PVC 1/2" asumido posicionado OK en fixture.')
        self.lbl_motoman_status.setWordWrap(True)
        self.lbl_motoman_status.setStyleSheet('color: #86efac;')
        coord_layout.addWidget(self.lbl_motoman_status)

        chk_row = QHBoxLayout()
        self.chk_motoman_auto = QCheckBox('Motoman MH6 Auto-OK')
        self.chk_motoman_auto.setChecked(True)
        self.chk_motoman_auto.toggled.connect(
            lambda checked: self._send_cmd(f'MOTOMAN_AUTO:{"1" if checked else "0"}')
        )
        self.chk_e4_auto = QCheckBox('Acuse E4 Automático')
        self.chk_e4_auto.setChecked(True)
        self.chk_e4_auto.toggled.connect(
            lambda checked: self._send_cmd(f'TRANSFER_AUTO:{"1" if checked else "0"}')
        )
        chk_row.addWidget(self.chk_motoman_auto)
        chk_row.addWidget(self.chk_e4_auto)
        coord_layout.addLayout(chk_row)

        btn_coord_row = QHBoxLayout()
        btn_mh6_ok = QPushButton('Confirmar Tubo Motoman OK')
        btn_mh6_ok.setStyleSheet('background-color: #0f766e;')
        btn_mh6_ok.clicked.connect(lambda: self._send_cmd('MOTOMAN_CONFIRM'))

        btn_e4_ack = QPushButton('Acuse Transferencia E4')
        btn_e4_ack.setStyleSheet('background-color: #4f46e5;')
        btn_e4_ack.clicked.connect(lambda: self._send_cmd('TRANSFER_ACK'))

        btn_export = QPushButton('Exportar CSV')
        btn_export.clicked.connect(lambda: self._send_cmd('EXPORT_METRICS'))

        btn_coord_row.addWidget(btn_mh6_ok)
        btn_coord_row.addWidget(btn_e4_ack)
        btn_coord_row.addWidget(btn_export)
        coord_layout.addLayout(btn_coord_row)
        right_col.addWidget(coord_group)

        # Telemetría Servos AX-12A + Control de Pinza
        joints_group = QGroupBox('TELEMETRÍA SERVOS AX-12A (/joint_states) Y PINZA PVC (50° / 38°)')
        joints_v = QVBoxLayout(joints_group)
        joints_grid = QGridLayout()
        self.joint_bars: Dict[str, QProgressBar] = {}
        self.joint_labels: Dict[str, QLabel] = {}
        for row, (jkey, jlabel, lo, hi) in enumerate(JOINT_META):
            joints_grid.addWidget(QLabel(jlabel), row, 0)
            bar = QProgressBar()
            bar.setRange(lo, hi)
            bar.setValue(0)
            bar.setMaximumHeight(16)
            bar.setFormat('%v°')
            joints_grid.addWidget(bar, row, 1)
            val_lbl = QLabel('0.0°')
            val_lbl.setMinimumWidth(52)
            val_lbl.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            joints_grid.addWidget(val_lbl, row, 2)
            self.joint_bars[jkey] = bar
            self.joint_labels[jkey] = val_lbl
        joints_v.addLayout(joints_grid)

        grip_row = QHBoxLayout()
        btn_open = QPushButton('Abrir (50°)')
        btn_open.setStyleSheet('background-color: #1f6f8b;')
        btn_open.clicked.connect(lambda: self._send_cmd('GRIPPER_OPEN'))
        btn_grip = QPushButton('Agarrar (38°)')
        btn_grip.setStyleSheet('background-color: #9e5a16;')
        btn_grip.clicked.connect(lambda: self._send_cmd('GRIPPER_GRIP'))
        self.lbl_grip_slider = QLabel('50°')
        self.grip_slider = QSlider(Qt.Orientation.Horizontal)
        self.grip_slider.setRange(0, 50)
        self.grip_slider.setValue(50)
        self.grip_slider.valueChanged.connect(lambda v: self.lbl_grip_slider.setText(f'{v}°'))
        btn_apply_grip = QPushButton('Set')
        btn_apply_grip.clicked.connect(lambda: self._send_cmd(f'GRIPPER_SET:{self.grip_slider.value()}'))
        grip_row.addWidget(btn_open)
        grip_row.addWidget(btn_grip)
        grip_row.addWidget(self.grip_slider)
        grip_row.addWidget(self.lbl_grip_slider)
        grip_row.addWidget(btn_apply_grip)
        joints_v.addLayout(grip_row)

        lab5_row = QHBoxLayout()
        self.lbl_tcp_fk = QLabel('TCP (Lab 5): x=-- y=-- z=-- θ=--')
        self.lbl_tcp_fk.setStyleSheet('color: #93c5fd; font-weight: bold; font-size: 10px;')
        self.chk_offsets_cero = QCheckBox('Offsets cero (Lab 5)')
        self.chk_offsets_cero.setChecked(True)
        self.chk_offsets_cero.toggled.connect(
            lambda checked: self._send_cmd(f'USE_OFFSET:{"1" if checked else "0"}')
        )
        btn_tq_on = QPushButton('Torque ON')
        btn_tq_on.setStyleSheet('background-color: #15803d; padding: 4px 8px;')
        btn_tq_on.clicked.connect(lambda: self._send_cmd('TORQUE_ON'))
        btn_tq_off = QPushButton('Torque OFF')
        btn_tq_off.setStyleSheet('background-color: #7f1d1d; padding: 4px 8px;')
        btn_tq_off.clicked.connect(self._confirm_torque_off)
        lab5_row.addWidget(self.lbl_tcp_fk, stretch=1)
        lab5_row.addWidget(self.chk_offsets_cero)
        lab5_row.addWidget(btn_tq_on)
        lab5_row.addWidget(btn_tq_off)
        joints_v.addLayout(lab5_row)

        track_row = QHBoxLayout()
        btn_trk_codo = QPushButton('Seguir Codo')
        btn_trk_codo.setStyleSheet('background-color: #c2410c; padding: 4px 8px;')
        btn_trk_codo.setToolTip('Seguimiento visual seguro en vivo del codo filtrado por Kalman (Z=14 cm).')
        btn_trk_codo.clicked.connect(lambda: self._send_cmd('TRACK_CODO'))
        btn_trk_tubo = QPushButton('Seguir Tubo')
        btn_trk_tubo.setStyleSheet('background-color: #15803d; padding: 4px 8px;')
        btn_trk_tubo.setToolTip('Seguimiento visual seguro en vivo de la punta del tubo filtrada por Kalman (Z=14 cm).')
        btn_trk_tubo.clicked.connect(lambda: self._send_cmd('TRACK_TUBO'))
        btn_trk_stop = QPushButton('Detener Seg.')
        btn_trk_stop.setStyleSheet('background-color: #475569; padding: 4px 8px;')
        btn_trk_stop.clicked.connect(lambda: self._send_cmd('TRACK_STOP'))
        self.lbl_track_status = QLabel('Seg: inactivo')
        self.lbl_track_status.setStyleSheet('color: #cbd5e1; font-size: 10px;')
        track_row.addWidget(btn_trk_codo)
        track_row.addWidget(btn_trk_tubo)
        track_row.addWidget(btn_trk_stop)
        track_row.addWidget(self.lbl_track_status, stretch=1)
        joints_v.addLayout(track_row)

        # Calibración fina en vivo del error fijo respecto al vector objetivo (X, Y, Z)
        cal_row = QHBoxLayout()
        self.lbl_offset_xyz = QLabel('Offset: X=+0.0 Y=+0.0 Z=+0.0')
        self.lbl_offset_xyz.setStyleSheet('color: #fde047; font-weight: bold; font-size: 10px;')
        cal_row.addWidget(self.lbl_offset_xyz)
        for lbl_b, cmd_b in (
            ('-X', 'OFFSET_NUDGE:-0.5,0,0'),
            ('+X', 'OFFSET_NUDGE:0.5,0,0'),
            ('-Y', 'OFFSET_NUDGE:0,-0.5,0'),
            ('+Y', 'OFFSET_NUDGE:0,0.5,0'),
            ('-Z', 'OFFSET_NUDGE:0,0,-0.5'),
            ('+Z', 'OFFSET_NUDGE:0,0,0.5'),
        ):
            b = QPushButton(lbl_b)
            b.setStyleSheet('background-color: #334155; padding: 3px 5px; font-size: 10px;')
            b.setToolTip('Ajusta en vivo ±0.5 cm el vector objetivo')
            b.clicked.connect(lambda _checked=False, c=cmd_b: self._send_cmd(c))
            cal_row.addWidget(b)
        btn_off_save = QPushButton('Guardar')
        btn_off_save.setStyleSheet('background-color: #0f766e; padding: 3px 6px; font-size: 10px;')
        btn_off_save.setToolTip('Guarda el offset calibrado en evidencias/calibracion_offsets.json')
        btn_off_save.clicked.connect(lambda: self._send_cmd('OFFSET_SAVE'))
        cal_row.addWidget(btn_off_save)
        joints_v.addLayout(cal_row)
        right_col.addWidget(joints_group)

        # Alarmas y Eventos
        log_group = QGroupBox('ALARMAS ACTIVAS Y REGISTRO DE EVENTOS')
        log_layout = QVBoxLayout(log_group)

        alarm_row = QHBoxLayout()
        self.lbl_alarms_banner = QLabel('Sin alarmas activas - Condición de seguridad OK')
        self.lbl_alarms_banner.setStyleSheet(
            'background-color: #143625; color: #86efac; padding: 5px 8px; border-radius: 4px; font-weight: bold;'
        )
        self.lbl_alarms_banner.setWordWrap(True)
        btn_clr_alarms = QPushButton('Limpiar Alarmas')
        btn_clr_alarms.setStyleSheet('background-color: #334155; padding: 4px 8px;')
        btn_clr_alarms.setToolTip('Limpia las alarmas no críticas (si no hay E-STOP/FAULT).')
        btn_clr_alarms.clicked.connect(lambda: self._send_cmd('CLEAR_ALARMS'))
        alarm_row.addWidget(self.lbl_alarms_banner, stretch=1)
        alarm_row.addWidget(btn_clr_alarms)
        log_layout.addLayout(alarm_row)

        self.log_table = QTableWidget(0, 3)
        self.log_table.setHorizontalHeaderLabels(['Hora', 'Nivel', 'Evento'])
        self.log_table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.log_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        self.log_table.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeMode.ResizeToContents)
        self.log_table.horizontalHeader().setSectionResizeMode(2, QHeaderView.ResizeMode.Stretch)
        log_layout.addWidget(self.log_table)
        right_col.addWidget(log_group, stretch=2)

        body.addLayout(right_col, stretch=2)
        root.addLayout(body, stretch=1)

        # 4. BARRA DE COMANDOS INFERIOR (Figura 6 del PDF)
        footer = QHBoxLayout()
        footer.setSpacing(6)

        btn_home = QPushButton('HOME')
        btn_home.setMinimumHeight(40)
        btn_home.clicked.connect(lambda: self._send_cmd('HOME'))

        btn_start = QPushButton('START AUTO')
        btn_start.setMinimumHeight(40)
        btn_start.setStyleSheet('background-color: #1e7e34; font-size: 12px;')
        btn_start.clicked.connect(lambda: self._send_cmd('START'))

        btn_stop = QPushButton('STOP')
        btn_stop.setMinimumHeight(40)
        btn_stop.setStyleSheet('background-color: #b45309; font-size: 12px;')
        btn_stop.clicked.connect(lambda: self._send_cmd('STOP'))

        btn_reset = QPushButton('RESET / REARME')
        btn_reset.setMinimumHeight(40)
        btn_reset.setStyleSheet('background-color: #1d4ed8; font-size: 12px;')
        btn_reset.clicked.connect(lambda: self._send_cmd('RESET'))

        btn_step = QPushButton('NEXT STEP (1 CICLO)')
        btn_step.setMinimumHeight(40)
        btn_step.setStyleSheet('background-color: #0284c7; font-size: 12px;')
        btn_step.clicked.connect(lambda: self._send_cmd('STEP'))

        btn_scan = QPushButton('SCAN')
        btn_scan.setMinimumHeight(40)
        btn_scan.clicked.connect(lambda: self._send_cmd('SCAN'))

        btn_rviz = QPushButton('RViz2 3D')
        btn_rviz.setMinimumHeight(40)
        btn_rviz.clicked.connect(self._launch_rviz)

        btn_estop = QPushButton('E-STOP')
        btn_estop.setMinimumHeight(40)
        btn_estop.setStyleSheet('background-color: #c62828; color: white; font-size: 13px; font-weight: bold;')
        btn_estop.clicked.connect(lambda: self._send_cmd('ESTOP'))

        for b in (btn_home, btn_start, btn_stop, btn_reset, btn_step, btn_scan, btn_rviz, btn_estop):
            footer.addWidget(b, stretch=1)
        root.addLayout(footer)

    def _update_clock(self) -> None:
        self.lbl_clock.setText(datetime.datetime.now().strftime('%d/%m/%Y  %H:%M:%S'))

    def _send_cmd(self, cmd: str) -> None:
        if self._syncing_controls:
            return
        self.ros_node.send_assembly_command(cmd)
        self._add_log('INFO', f'Comando -> {cmd}')

    def _on_camera_select(self, idx: int) -> None:
        mapping = {0: 'CAM:0', 1: 'CAM:1', 2: 'CAM:2', 3: 'CAM:SIM'}
        self.ros_node.send_vision_command(mapping.get(idx, 'CAM:0'))

    def _on_view_select(self, idx: int) -> None:
        mapping = {0: 'VIEW:RGB', 1: 'VIEW:MASK', 2: 'VIEW:SPLIT'}
        self.ros_node.send_vision_command(mapping.get(idx, 'VIEW:RGB'))

    def _on_hsv_changed(self) -> None:
        vmin = self.sld_vmin.value()
        smax = self.sld_smax.value()
        self.lbl_vmin.setText(f'HSV V_min: {vmin}')
        self.lbl_smax.setText(f'HSV S_max: {smax}')
        self.ros_node.send_vision_command(f'HSV:0,0,{vmin},180,{smax},255')

    def _on_mode_changed(self, idx: int) -> None:
        if self._syncing_controls:
            return
        self._send_cmd('MODE:E' if idx == 0 else 'MODE:C')

    def _on_recipe_changed(self, idx: int) -> None:
        if self._syncing_controls:
            return
        codes = ['E2', 'E1', 'E3', 'C0']
        if 0 <= idx < len(codes):
            self._send_cmd(f'RECIPE:{codes[idx]}')

    def _confirm_torque_off(self) -> None:
        resp = QMessageBox.question(
            self,
            'Confirmar Torque OFF (Seguridad AX-12A)',
            'Deshabilitar el torque liberará los servos del PhantomX Pincher X100.\n'
            'Asegúrate de sostener el brazo o haberlo llevado a HOME/SCAN antes de continuar.\n\n'
            '¿Deseas desactivar el torque ahora?',
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )
        if resp == QMessageBox.StandardButton.Yes:
            self._send_cmd('TORQUE_OFF')

    def _launch_rviz(self) -> None:
        if self.rviz_proc is not None and self.rviz_proc.poll() is None:
            self._add_log('INFO', 'RViz2 ya se encuentra en ejecución.')
            return
        try:
            rviz_cmd = ['rviz2']
            try:
                rviz_cfg = os.path.join(
                    get_package_share_directory('pincher_description'),
                    'rviz',
                    'pincher.rviz',
                )
                if os.path.isfile(rviz_cfg):
                    rviz_cmd = ['rviz2', '-d', rviz_cfg]
            except Exception:
                pass
            self.rviz_proc = subprocess.Popen(rviz_cmd)
            self._add_log('INFO', f'RViz2 lanzado sin duplicar robot_state_publisher ({" ".join(rviz_cmd)}).')
        except Exception as exc:
            self._add_log('ERROR', f'No se pudo lanzar RViz2: {exc}')

    @pyqtSlot(dict)
    def _on_joint_states(self, joint_map: Dict[str, float]) -> None:
        for jkey, _, lo, hi in JOINT_META:
            if jkey in joint_map:
                deg = joint_map[jkey]
                clamped = int(round(max(lo, min(hi, deg))))
                self.joint_bars[jkey].setValue(clamped)
                self.joint_labels[jkey].setText(f'{deg:.1f}°')

    @pyqtSlot(QImage)
    def _on_camera_frame(self, qimg: QImage) -> None:
        pix = QPixmap.fromImage(qimg).scaled(
            self.lbl_camera.size(),
            Qt.AspectRatioMode.KeepAspectRatio,
            Qt.TransformationMode.SmoothTransformation,
        )
        self.lbl_camera.setPixmap(pix)

    @pyqtSlot(dict)
    def _on_detections(self, payload: dict) -> None:
        mode = str(payload.get('mode', '--')).upper()
        src = str(payload.get('source_tag', 'SIM-CAM'))
        fps = float(payload.get('fps', 0.0))
        live_color = '#4ade80' if payload.get('camera_live') else '#facc15'
        kf_on = bool(payload.get('kalman_enabled', False))
        kf_txt = f'KF:ON({int(payload.get("kalman_confirmed_tracks", 0))})' if kf_on else 'KF:OFF'
        self.lbl_vision_mode.setStyleSheet(f'color: {live_color}; font-weight: bold;')
        self.lbl_vision_mode.setText(f'Fuente: {src} | {fps:.1f} FPS | {mode} | {kf_txt}')
        rl_st = payload.get('rl_stats') or {}
        rl_on = bool(rl_st.get('enabled', True))
        rl_upd = int(rl_st.get('total_updates', 0))
        rl_avg = float(rl_st.get('avg_reward', 0.0))
        rl_w = float(rl_st.get('policy_weight', 0.0))
        self.lbl_rl_stats.setText(f'RL: {rl_upd} exp | R={rl_avg:+.2f} | w={rl_w:.2f}')

        self._syncing_controls = True
        try:
            self.chk_kalman.setChecked(kf_on)
            self.chk_rl.setChecked(rl_on)
        finally:
            self._syncing_controls = False

        def _fmt(name: str, det: Optional[dict]) -> str:
            if not det:
                return f'{name}: Sin detección'
            return f"{name}: ({det['x_cm']:.1f}, {det['y_cm']:.1f}) cm | yaw={det['yaw_deg']:.0f}° | c={det['confidence']:.2f}"

        self.lbl_codo_info.setText(_fmt('Codo', payload.get('codo')))
        self.lbl_union_info.setText(_fmt('Unión', payload.get('union')))
        self.lbl_tee_info.setText(_fmt('Tee', payload.get('tee')))
        self.lbl_tubo_info.setText(_fmt('Tubo', payload.get('tubo')))

        verif = payload.get('verification', {})
        inc = len(payload.get('inciertas', []))
        self.lbl_verif_info.setText(
            f"Verificación: {verif.get('decision', '--')} ({verif.get('reason', '')}) | Inciertas: {inc}"
        )

    @pyqtSlot(dict)
    def _on_line_state(self, data: dict) -> None:
        ctrl_ok = bool(data.get('controller_connected', False))
        if ctrl_ok:
            self.lbl_ctrl_badge.setText('CONTROLADOR: CONECTADO')
            self.lbl_ctrl_badge.setStyleSheet(
                'background-color: #15803d; color: white; padding: 6px 10px; border-radius: 5px; font-weight: bold;'
            )
        else:
            self.lbl_ctrl_badge.setText('CONTROLADOR: SIN CONEXIÓN')
            self.lbl_ctrl_badge.setStyleSheet(
                'background-color: #991b1b; color: white; padding: 6px 10px; border-radius: 5px; font-weight: bold;'
            )

        tcp = data.get('tcp_fk')
        if isinstance(tcp, dict):
            self.lbl_tcp_fk.setText(
                f"TCP (Lab 5): x={tcp.get('x_m', 0.0):+.3f}m y={tcp.get('y_m', 0.0):+.3f}m "
                f"z={tcp.get('z_m', 0.0):+.3f}m θ={tcp.get('theta_deg', 0.0):+.1f}°"
            )
        off_xyz = data.get('offset_xyz_cm')
        if isinstance(off_xyz, list) and len(off_xyz) >= 3:
            self.lbl_offset_xyz.setText(
                f'Offset: X={float(off_xyz[0]):+.1f} Y={float(off_xyz[1]):+.1f} Z={float(off_xyz[2]):+.1f}'
            )

        common = str(data.get('common_state', 'READY'))
        sub = str(data.get('sub_state', common))
        bg = STATE_COLORS.get(common, '#1e6b43')
        self.lbl_fsm_badge.setText(f'ESTADO: {common} ({sub})')
        self.lbl_fsm_badge.setStyleSheet(
            f'background-color: {bg}; color: white; padding: 6px 14px; border-radius: 5px; font-weight: bold;'
        )

        # Actualizar tarjetas de las 4 estaciones
        stations = data.get('stations', {})
        resps = data.get('responsibles', {})
        for sid, widgets in self.station_widgets.items():
            st_info = stations.get(sid, {})
            st = str(st_info.get('state', 'READY'))
            zone = str(st_info.get('zone', 'LIBRE'))
            cyc_s = float(st_info.get('cycle_s', 0.0))
            st_bg = STATE_COLORS.get(st, '#1e6b43')
            widgets['state'].setText(st)
            widgets['state'].setStyleSheet(
                f'background-color: {st_bg}; color: white; padding: 2px 8px; border-radius: 3px; font-weight: bold;'
            )
            widgets['zone'].setText(f'Zona: {zone} | Ciclo: {cyc_s:.1f} s')
            widgets['resp'].setText(f"Resp: {resps.get(sid, '--')}")

        # Zona compartida y Motoman MH6
        zone_owner = str(data.get('zone_owner', 'LIBRE'))
        z_bg = '#1e6b43' if zone_owner == 'LIBRE' else ('#b45309' if zone_owner == 'MOTOMAN_MH6' else ('#1565c0' if zone_owner == 'PINCHER_P3' else '#c62828'))
        self.lbl_zone_owner.setText(f'ZONA COMPARTIDA: {zone_owner}')
        self.lbl_zone_owner.setStyleSheet(
            f'background-color: {z_bg}; color: white; padding: 4px 8px; border-radius: 4px; font-weight: bold;'
        )
        self.lbl_motoman_status.setText(str(data.get('motoman_status_text', '')))
        self.lbl_transfer_state.setText(f"Transferencia E3→E4: {data.get('transfer_state', '--')}")
        trk_st = str(data.get('tracking_status', 'Seguimiento inactivo'))
        trk_on = bool(data.get('tracking_active', False))
        self.lbl_track_status.setText(trk_st)
        self.lbl_track_status.setStyleSheet(
            'color: #4ade80; font-weight: bold; font-size: 10px;' if trk_on else 'color: #cbd5e1; font-size: 10px;'
        )

        # Contadores
        cnt = data.get('counters', {})
        for key in ('codos', 'uniones', 'tees', 'tubos'):
            self.part_counter_labels[key].setText(str(cnt.get(key, 0)))

        self.lbl_process_counters.setText(
            f"Detectadas: {cnt.get('detectadas', 0)} | Clasificadas: {cnt.get('clasificadas', 0)} | "
            f"Orientadas: {cnt.get('orientadas', 0)} | Ensambladas: {cnt.get('ensambladas', 0)} | "
            f"Aceptadas: {cnt.get('aceptadas', 0)} | Reproceso: {cnt.get('reproceso', 0)} | "
            f"Rechazadas: {cnt.get('rechazadas', 0)}"
        )

        done = int(data.get('completed_cycles', 0))
        target = max(1, int(data.get('batch_target', 10)))
        self.bar_batch.setRange(0, target)
        self.bar_batch.setValue(min(done, target))
        self.lbl_batch.setText(f'Estructuras terminadas: {done} / {target}')
        self.lbl_cycle_times.setText(
            f"t_E3: {float(data.get('last_cycle_time_e3', 0.0)):.2f} s | "
            f"t_Global: {float(data.get('last_cycle_time_global', 0.0)):.2f} s"
        )

        # Alarmas activas
        alarms = data.get('active_alarms', {})
        if alarms:
            summary = ' | '.join(f'{k}: {v}' for k, v in alarms.items())
            self.lbl_alarms_banner.setText(f'ALARMAS ACTIVAS -> {summary}')
            self.lbl_alarms_banner.setStyleSheet(
                'background-color: #7f1d1d; color: #fecaca; padding: 5px 8px; border-radius: 4px; font-weight: bold;'
            )
        else:
            self.lbl_alarms_banner.setText('Sin alarmas activas - Condición de seguridad OK')
            self.lbl_alarms_banner.setStyleSheet(
                'background-color: #143625; color: #86efac; padding: 5px 8px; border-radius: 4px; font-weight: bold;'
            )

        # Sincronizar selectores sin re-disparar comandos
        self._syncing_controls = True
        try:
            mode_idx = 0 if data.get('mode', 'E') == 'E' else 1
            if self.cmb_mode.currentIndex() != mode_idx:
                self.cmb_mode.setCurrentIndex(mode_idx)
            rec_map = {'E2': 0, 'E1': 1, 'E3': 2, 'C0': 3}
            r_idx = rec_map.get(str(data.get('recipe', 'E2')), 0)
            if self.cmb_recipe.currentIndex() != r_idx:
                self.cmb_recipe.setCurrentIndex(r_idx)
            self.chk_motoman_auto.setChecked(bool(data.get('motoman_auto_confirm', True)))
            self.chk_e4_auto.setChecked(bool(data.get('station4_auto_ack', True)))
            self.chk_offsets_cero.setChecked(bool(data.get('usar_offset_cero', True)))
        finally:
            self._syncing_controls = False

    @pyqtSlot(str)
    def _on_fsm_state(self, state: str) -> None:
        common = state.split(':', 1)[0] if ':' in state else state
        bg = STATE_COLORS.get(common, '#1e6b43')
        self.lbl_fsm_badge.setText(f'ESTADO: {state}')
        self.lbl_fsm_badge.setStyleSheet(
            f'background-color: {bg}; color: white; padding: 6px 14px; border-radius: 5px; font-weight: bold;'
        )

    @pyqtSlot(str)
    def _on_status(self, text: str) -> None:
        if 'ALARM' in text or 'FAULT' in text or 'EMERGENCIA' in text:
            level = 'ALARM'
        elif 'Esperando' in text or 'bloqueado' in text:
            level = 'WARN'
        else:
            level = 'INFO'
        self._add_log(level, text)

    @pyqtSlot(str, str)
    def _add_log(self, level: str, text: str) -> None:
        ts = datetime.datetime.now().strftime('%H:%M:%S')
        row = self.log_table.rowCount()
        if row > 250:
            self.log_table.removeRow(0)
            row = self.log_table.rowCount()
        self.log_table.insertRow(row)
        item_ts = QTableWidgetItem(ts)
        item_lvl = QTableWidgetItem(level)
        item_msg = QTableWidgetItem(text)

        if level in ('ERROR', 'ALARM'):
            color = QColor(239, 83, 80)
        elif level == 'WARN':
            color = QColor(255, 202, 40)
        else:
            color = QColor(102, 187, 106)
        item_lvl.setForeground(color)
        item_lvl.setFont(QFont('DejaVu Sans', 9, QFont.Weight.Bold))

        self.log_table.setItem(row, 0, item_ts)
        self.log_table.setItem(row, 1, item_lvl)
        self.log_table.setItem(row, 2, item_msg)
        self.log_table.scrollToBottom()

    def closeEvent(self, event) -> None:
        self.clock_timer.stop()
        if self.worker is not None:
            self.worker.stop()
        if self.rviz_proc is not None and self.rviz_proc.poll() is None:
            self.rviz_proc.terminate()
        super().closeEvent(event)


def main(args=None) -> int:
    rclpy.init(args=args)
    app = QApplication(sys.argv)
    node = PincherHmiNode()
    win = PincherPvcHmiWindow(node, start_workers=True)
    win.show()
    try:
        rc = app.exec()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
