"""Módulo puro de visión artificial (homografía planar + clasificación PVC 1/2" OpenCV / YOLOv8).

Soporta las cuatro geometrías del Proyecto Final Robótica 2026-II:
  - codo_pvc  (Codo 90° 1/2")
  - union_pvc (Unión recta / cople 1/2")
  - tee_pvc   (Conexión Tee 1/2")
  - tubo_pvc  (Tubo PVC 1/2")
Además:
  - Ignora automáticamente bases circulares blancas grandes ("fondo blanco") y los dedos/brazos
    de la pinza que entran desde el borde de imagen, evitando falsos positivos de tubo o incierta.
  - Extrae piezas de PVC blancas incluso cuando se apoyan sobre la base circular blanca
    (automáticamente vía contraste/bordes interiores o mediante resta de fondo de referencia).
  - Mantiene clasificación 'incierta' para piezas realmente ambiguas y verificación post-ensamble.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from pincher_vision.online_rl_learner import extract_contour_rl_features


ALL_PVC_LABELS = ('codo_pvc', 'union_pvc', 'tee_pvc', 'tubo_pvc')


@dataclass
class PvcDetection:
    """Resultado estructurado de detección para accesorios y tubos de PVC."""

    label: str  # 'codo_pvc' | 'union_pvc' | 'tee_pvc' | 'tubo_pvc' | 'incierta'
    raw_class: str
    confidence: float
    u: float
    v: float
    x_cm: float
    y_cm: float
    z_cm: float
    yaw_deg: float
    bbox: Tuple[int, int, int, int]  # (x1, y1, x2, y2)
    area_px: float
    solidity: float
    aspect_ratio: float
    source: str  # 'opencv' | 'yolo'
    circularity: float = 0.0
    defects_count: int = 0
    polygon: Optional[List[List[int]]] = None
    approach_align_err_deg: Optional[float] = None
    tcp_base_angle_deg: Optional[float] = None
    pipe_world_dir: Optional[List[float]] = None
    lateral_vec_world: Optional[List[float]] = None
    bbox_center_world: Optional[List[float]] = None
    features: Optional[List[float]] = None
    rl_adjusted: bool = False
    rl_prob: Optional[float] = None

    def to_dict(self) -> Dict[str, Any]:
        data = asdict(self)
        data['bbox'] = list(self.bbox)
        return data


@dataclass
class OpenCvPvcConfig:
    """Parámetros del detector OpenCV para piezas de PVC de 1/2 pulgada."""

    min_area_px: float = 600.0
    max_area_px: float = 13000.0
    pvc_hsv_lower: Tuple[int, int, int] = (0, 0, 155)
    pvc_hsv_upper: Tuple[int, int, int] = (180, 65, 255)
    use_separate_hsv: bool = False
    codo_hsv_lower: Tuple[int, int, int] = (0, 0, 155)
    codo_hsv_upper: Tuple[int, int, int] = (180, 65, 255)
    tubo_hsv_lower: Tuple[int, int, int] = (0, 0, 155)
    tubo_hsv_upper: Tuple[int, int, int] = (180, 65, 255)
    elbow_max_solidity: float = 0.935
    pipe_min_solidity: float = 0.88
    pipe_circularity_min: float = 0.80
    pipe_circle_max_area_px: float = 5500.0
    pipe_long_aspect_min: float = 2.35
    pipe_long_max_width_px: float = 75.0
    union_aspect_min: float = 1.22
    union_max_area_px: float = 7500.0
    defect_depth_ratio_min: float = 0.13
    conf_threshold: float = 0.55
    ignore_white_base: bool = True
    white_base_min_area_px: float = 13000.0
    white_base_min_radius_px: float = 58.0
    white_base_min_circle_fill: float = 0.52
    detect_on_white_base: bool = True
    ignore_gripper_border: bool = True
    border_margin_px: int = 6
    min_pvc_mean_v: float = 190.0
    max_pvc_mean_s: float = 50.0
    bg_diff_threshold: float = 24.0
    detect_edge_pipe: bool = True
    pipe_edge_min_width_px: float = 22.0
    pipe_edge_max_width_px: float = 72.0
    pipe_edge_min_length_px: float = 75.0
    pipe_edge_min_aspect: float = 2.0
    pipe_edge_min_solidity: float = 0.89
    pipe_edge_min_rect_fill: float = 0.78
    pipe_edge_min_v: float = 200.0
    pipe_edge_max_s: float = 45.0
    pipe_edge_max_area_px: float = 18000.0
    codo_z_cm: float = 6.0
    union_z_cm: float = 6.0
    tee_z_cm: float = 6.0
    tubo_z_cm: float = 8.5


class HomographyMapper:
    """Transforma píxeles (u, v) a coordenadas cartesianas (X_cm, Y_cm) mediante homografía planar."""

    def __init__(
        self,
        px_center_u: float = 320.0,
        px_center_v: float = 240.0,
        roi_radius_px: float = 210.0,
        homography_r_px: float = 130.0,
        homography_r_cm: float = 6.5,
        world_center_x_cm: float = 14.5,
        world_center_y_cm: float = 0.0,
        scale_x_gain: float = 1.0,
        scale_y_gain: float = 1.0,
        camera_offset_x_cm: float = 0.0,
        camera_offset_y_cm: float = 0.0,
        src_pts_px: Optional[Sequence[Sequence[float]]] = None,
        dst_pts_cm: Optional[Sequence[Sequence[float]]] = None,
    ) -> None:
        self.px_center_u = float(px_center_u)
        self.px_center_v = float(px_center_v)
        self.roi_radius_px = float(roi_radius_px)
        self.homography_r_px = float(homography_r_px)
        self.homography_r_cm = float(homography_r_cm)
        self.world_center_x_cm = float(world_center_x_cm)
        self.world_center_y_cm = float(world_center_y_cm)
        self.scale_x_gain = float(scale_x_gain)
        self.scale_y_gain = float(scale_y_gain)
        self.camera_offset_x_cm = float(camera_offset_x_cm)
        self.camera_offset_y_cm = float(camera_offset_y_cm)

        if src_pts_px is not None and dst_pts_cm is not None and len(src_pts_px) >= 4 and len(dst_pts_cm) >= 4:
            src = np.array(src_pts_px, dtype=np.float32)
            dst = np.array(dst_pts_cm, dtype=np.float32)
        else:
            cu, cv = self.px_center_u, self.px_center_v
            r_px = self.homography_r_px
            r_cm_x = self.homography_r_cm * self.scale_x_gain
            r_cm_y = self.homography_r_cm * self.scale_y_gain
            x_ctr = self.world_center_x_cm + self.camera_offset_x_cm
            y_ctr = self.world_center_y_cm + self.camera_offset_y_cm

            src = np.array([
                [cu, cv - r_px],  # Norte (arriba en imagen -> X menor)
                [cu, cv + r_px],  # Sur (abajo en imagen -> X mayor)
                [cu - r_px, cv],  # Oeste (izquierda en imagen -> Y negativo)
                [cu + r_px, cv],  # Este (derecha en imagen -> Y positivo)
            ], dtype=np.float32)

            dst = np.array([
                [x_ctr - r_cm_x, y_ctr],
                [x_ctr + r_cm_x, y_ctr],
                [x_ctr, y_ctr - r_cm_y],
                [x_ctr, y_ctr + r_cm_y],
            ], dtype=np.float32)

        self.H_matrix, _ = cv2.findHomography(src, dst)
        self.H_inv = np.linalg.inv(self.H_matrix) if self.H_matrix is not None else None

    def is_inside_roi(self, u: float, v: float) -> bool:
        if self.roi_radius_px <= 0.0:
            return True
        return math.hypot(u - self.px_center_u, v - self.px_center_v) <= self.roi_radius_px

    def pixel_to_world_cm(self, u: float, v: float) -> Tuple[float, float]:
        if self.H_matrix is not None:
            pt = np.array([[[float(u), float(v)]]], dtype=np.float32)
            transformed = cv2.perspectiveTransform(pt, self.H_matrix)
            return round(float(transformed[0][0][0]), 2), round(float(transformed[0][0][1]), 2)
        du = float(u) - self.px_center_u
        dv = float(v) - self.px_center_v
        x_cm = self.world_center_x_cm + dv * 0.05 + self.camera_offset_x_cm
        y_cm = self.world_center_y_cm + du * 0.05 + self.camera_offset_y_cm
        return round(x_cm, 2), round(y_cm, 2)

    def world_cm_to_pixel(self, x_cm: float, y_cm: float) -> Tuple[float, float]:
        if self.H_inv is not None:
            pt = np.array([[[float(x_cm), float(y_cm)]]], dtype=np.float32)
            transformed = cv2.perspectiveTransform(pt, self.H_inv)
            return float(transformed[0][0][0]), float(transformed[0][0][1])
        u = self.px_center_u + (float(y_cm) - self.world_center_y_cm - self.camera_offset_y_cm) / 0.05
        v = self.px_center_v + (float(x_cm) - self.world_center_x_cm - self.camera_offset_x_cm) / 0.05
        return float(u), float(v)


def map_yolo_class_to_pvc_target(
    raw_name: str,
    codo_classes: Iterable[str] = ('codo', 'codo_pvc', 'elbow', 'pvc_elbow'),
    tubo_classes: Iterable[str] = ('tubo', 'tubo_pvc', 'pipe', 'pvc_pipe'),
    union_classes: Iterable[str] = ('union', 'union_pvc', 'cople', 'coupler', 'coupling'),
    tee_classes: Iterable[str] = ('tee', 'tee_pvc', 'te', 't_fitting', 'pvc_tee'),
) -> Optional[str]:
    """Mapea un nombre de clase YOLO a 'codo_pvc', 'union_pvc', 'tee_pvc', 'tubo_pvc' o None."""
    norm = raw_name.lower().strip().replace('-', '_').replace(' ', '_')
    codo_set = {c.lower().strip().replace('-', '_').replace(' ', '_') for c in codo_classes}
    tubo_set = {t.lower().strip().replace('-', '_').replace(' ', '_') for t in tubo_classes}
    union_set = {u.lower().strip().replace('-', '_').replace(' ', '_') for u in union_classes}
    tee_set = {t.lower().strip().replace('-', '_').replace(' ', '_') for t in tee_classes}

    if norm in codo_set or 'codo' in norm or 'elbow' in norm:
        return 'codo_pvc'
    if norm in union_set or 'union' in norm or 'cople' in norm or 'coupl' in norm:
        return 'union_pvc'
    if norm in tee_set or norm == 't' or 'tee' in norm:
        return 'tee_pvc'
    if norm in tubo_set or 'tubo' in norm or 'pipe' in norm or 'cilindro' in norm:
        return 'tubo_pvc'
    return None


def _count_significant_defects(contour: np.ndarray, min_depth_ratio: float = 0.13) -> int:
    """Cuenta escotes/concavidades profundas (1 para codo en L, 2 para tee en T)."""
    if len(contour) < 5:
        return 0
    peri = cv2.arcLength(contour, True)
    approx = cv2.approxPolyDP(contour, max(1.5, 0.015 * peri), True)
    if len(approx) < 4:
        return 0

    hull_idx = cv2.convexHull(approx, returnPoints=False)
    if hull_idx is None or len(hull_idx) < 3:
        return 0

    try:
        defects = cv2.convexityDefects(approx, hull_idx)
    except cv2.error:
        return 0
    if defects is None:
        return 0

    (_, _), (rw, rh), _ = cv2.minAreaRect(contour)
    ref_len = max(min(rw, rh), 12.0)
    min_depth_px = ref_len * min_depth_ratio

    count = 0
    for row in defects.reshape(-1, 4):
        s_idx, e_idx, f_idx, depth_fixed = int(row[0]), int(row[1]), int(row[2]), int(row[3])
        depth_px = float(depth_fixed) / 256.0
        if depth_px < min_depth_px:
            continue
        start = approx[s_idx][0].astype(float)
        end = approx[e_idx][0].astype(float)
        far = approx[f_idx][0].astype(float)
        a = np.linalg.norm(end - start)
        b = np.linalg.norm(far - start)
        c = np.linalg.norm(end - far)
        if b < 1e-3 or c < 1e-3:
            continue
        cos_ang = max(-1.0, min(1.0, (b * b + c * c - a * a) / (2.0 * b * c)))
        angle_deg = math.degrees(math.acos(cos_ang))
        # Un escote geométrico real en codo (90°) o tee (90°) tiene ángulo interior < 130°
        if angle_deg < 130.0:
            count += 1
    return count


def _extract_contour_features(
    contour: np.ndarray,
    defect_depth_ratio_min: float = 0.13,
) -> Optional[Tuple[float, float, Tuple[int, int, int, int], float, float, float, float, float, int, float]]:
    area = float(cv2.contourArea(contour))
    if area <= 0.0:
        return None

    moments = cv2.moments(contour)
    if abs(moments['m00']) < 1e-6:
        return None
    u = float(moments['m10'] / moments['m00'])
    v = float(moments['m01'] / moments['m00'])

    x, y, w, h = cv2.boundingRect(contour)
    bbox = (int(x), int(y), int(x + w), int(y + h))

    peri = float(cv2.arcLength(contour, True))
    circularity = (4.0 * math.pi * area / (peri * peri)) if peri > 1e-6 else 0.0

    hull = cv2.convexHull(contour)
    hull_area = float(cv2.contourArea(hull))
    solidity = area / hull_area if hull_area > 1e-6 else 1.0

    (_, _), (rw, rh), angle = cv2.minAreaRect(contour)
    min_side = max(min(rw, rh), 1.0)
    max_side = max(rw, rh, 1.0)
    aspect_ratio = float(max_side / min_side)
    yaw_deg = float(angle if rw >= rh else angle + 90.0)

    defects_count = _count_significant_defects(contour, min_depth_ratio=defect_depth_ratio_min)
    return u, v, bbox, area, solidity, aspect_ratio, yaw_deg, circularity, defects_count, float(min_side)


def segment_pvc_hsv(frame_bgr: np.ndarray, lower: Tuple[int, int, int], upper: Tuple[int, int, int]) -> np.ndarray:
    """Segmenta PVC blanco/gris en espacio HSV con apertura y cierre morfológico."""
    frame_hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(
        frame_hsv,
        np.array(lower, dtype=np.uint8),
        np.array(upper, dtype=np.uint8),
    )
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def _select_favorable_elbow_approach(
    u: float,
    v: float,
    raw_yaw_deg: float,
    mapper: HomographyMapper,
) -> Tuple[float, float, float]:
    """Calcula el sentido más favorable del codo 90° alineado con el ángulo base->TCP (vector approach 4-DOF).

    Evalúa las dos direcciones ortogonales del codo (raw_yaw y raw_yaw + 90°) y ambos sentidos (0° / 180°),
    eligiendo el que mejor se alinea con psi_base_tcp = atan2(y_cm, x_cm) para un agarre cómodo.
    Devuelve (best_img_yaw_deg, align_err_deg, psi_base_tcp_deg).
    """
    x0, y0 = mapper.pixel_to_world_cm(u, v)
    psi_tcp_deg = math.degrees(math.atan2(y0, x0))

    def _wrap180(a: float) -> float:
        return ((a + 180.0) % 360.0) - 180.0

    best_img_yaw = raw_yaw_deg
    best_err = 180.0
    step_px = 20.0
    for base_ang in (raw_yaw_deg, raw_yaw_deg + 90.0):
        for sense in (0.0, 180.0):
            cand_img_deg = _wrap180(base_ang + sense)
            rad = math.radians(cand_img_deg)
            x1, y1 = mapper.pixel_to_world_cm(u + step_px * math.cos(rad), v + step_px * math.sin(rad))
            world_dir_deg = math.degrees(math.atan2(y1 - y0, x1 - x0))
            err = abs(_wrap180(world_dir_deg - psi_tcp_deg))
            if err < best_err:
                best_err = err
                best_img_yaw = cand_img_deg

    return round(best_img_yaw, 1), round(best_err, 1), round(psi_tcp_deg, 1)

def _compute_pipe_world_dir(
    tail_pt: Tuple[float, float],
    tip_pt: Tuple[float, float],
    mapper: HomographyMapper,
) -> Optional[List[float]]:
    """Calcula el vector unitario [ux, uy] en el marco del robot apuntando hacia afuera por la boca del tubo."""
    tx, ty = mapper.pixel_to_world_cm(tail_pt[0], tail_pt[1])
    px, py = mapper.pixel_to_world_cm(tip_pt[0], tip_pt[1])
    dx, dy = float(px - tx), float(py - ty)
    norm = math.hypot(dx, dy)
    if norm < 1e-4:
        return None
    return [round(dx / norm, 4), round(dy / norm, 4)]


def compute_lateral_world_vec(
    u: float,
    v: float,
    yaw_deg: float,
    mapper: HomographyMapper,
) -> Optional[List[float]]:
    """Vector unitario [vx, vy] en mundo (cm) del vector lateral favorable dibujado sobre la pieza."""
    rad = math.radians(float(yaw_deg))
    x0, y0 = mapper.pixel_to_world_cm(u, v)
    x1, y1 = mapper.pixel_to_world_cm(u + 20.0 * math.cos(rad), v + 20.0 * math.sin(rad))
    dx, dy = float(x1 - x0), float(y1 - y0)
    norm = math.hypot(dx, dy)
    if norm < 1e-4:
        return None
    return [round(dx / norm, 4), round(dy / norm, 4)]


def compute_bbox_center_world(
    bbox: Tuple[int, int, int, int],
    mapper: HomographyMapper,
) -> List[float]:
    """Centro geométrico del cuadrado delimitador en coordenadas mundo [x_cm, y_cm] (solo referencia)."""
    bx_cm, by_cm = mapper.pixel_to_world_cm(0.5 * (bbox[0] + bbox[2]), 0.5 * (bbox[1] + bbox[3]))
    return [round(float(bx_cm), 2), round(float(by_cm), 2)]


def _fit_true_l_elbow_legs(
    contour: np.ndarray,
    img_shape: Tuple[int, ...],
    mapper: HomographyMapper,
) -> Optional[Tuple[float, float, float, float, float]]:
    """Ajusta un modelo ortogonal real en L (90°) sobre la cresta medial y evalúa ambas ramas reales.

    Evita la inclinación ~45° hacia la hipotenusa de cv2.minAreaRect, valida que la esquina tenga
    masa real dentro del contorno, ubica la cresta interior exacta mediante distanceTransform al 52%
    desde la esquina hacia la boca libre y escoge la rama cuyo eje cilíndrico real mejor se alinea
    con el vector approach de la pinza (atan2(y, x)).
    """
    h, w = int(img_shape[0]), int(img_shape[1])
    bx, by, bw, bh = cv2.boundingRect(contour)
    pad = 4
    x0, y0 = max(0, bx - pad), max(0, by - pad)
    x1, y1 = min(w, bx + bw + pad), min(h, by + bh + pad)
    roi_w, roi_h = x1 - x0, y1 - y0
    if roi_w < 8 or roi_h < 8:
        return None

    shifted = contour - np.array([[[x0, y0]]], dtype=contour.dtype)
    cmask = np.zeros((roi_h, roi_w), dtype=np.uint8)
    cv2.drawContours(cmask, [shifted], -1, 255, -1)
    ys, xs = np.nonzero(cmask)
    if len(xs) < 30:
        return None

    dt = cv2.distanceTransform(cmask, cv2.DIST_L2, 5)
    dt_max = float(dt.max())
    pts = np.stack([xs.astype(np.float32), ys.astype(np.float32)], axis=1)
    weights = dt[ys, xs].astype(np.float32)

    core_mask = weights >= (0.45 * dt_max)
    cpts = pts[core_mask] if int(np.count_nonzero(core_mask)) >= 15 else pts
    mean_p = cpts.mean(axis=0)
    rel = cpts - mean_p

    best_cost = 1e18
    best_state = None
    for ang_deg in range(0, 90, 2):
        rad = math.radians(ang_deg)
        ca, sa = math.cos(rad), math.sin(rad)
        u = rel[:, 0] * ca + rel[:, 1] * sa
        v = -rel[:, 0] * sa + rel[:, 1] * ca
        u_lo, u_hi = float(np.percentile(u, 5)), float(np.percentile(u, 95))
        v_lo, v_hi = float(np.percentile(v, 5)), float(np.percentile(v, 95))
        u_span = max(4.0, u_hi - u_lo)
        v_span = max(4.0, v_hi - v_lo)
        for u_arm_init in (u_lo + 0.22 * u_span, u_hi - 0.22 * u_span):
            for v_arm_init in (v_lo + 0.22 * v_span, v_hi - 0.22 * v_span):
                du = np.abs(u - u_arm_init)
                dv = np.abs(v - v_arm_init)
                in_v_leg = dv <= du
                in_u_leg = ~in_v_leg
                if int(np.count_nonzero(in_v_leg)) < 5 or int(np.count_nonzero(in_u_leg)) < 5:
                    continue
                v_arm = float(np.median(v[in_v_leg]))
                u_arm = float(np.median(u[in_u_leg]))
                # Validar que la esquina (u_arm, v_arm) tenga masa real (evita ajustar sobre el cuadrante hueco)
                corner_r2 = max(8.0, 0.25 * min(u_span, v_span)) ** 2
                near_corner = ((u - u_arm) ** 2 + (v - v_arm) ** 2) <= corner_r2
                if int(np.count_nonzero(near_corner)) < 4:
                    continue
                d_res = np.minimum(np.abs(u - u_arm), np.abs(v - v_arm))
                cost = float(np.mean(d_res * d_res))
                if cost < best_cost:
                    best_cost = cost
                    best_state = (ang_deg, ca, sa, u_arm, v_arm, u_lo, u_hi, v_lo, v_hi)

    if best_state is None:
        return None

    ang_deg, ca, sa, u_arm, v_arm, u_lo, u_hi, v_lo, v_hi = best_state
    e1 = np.array([ca, sa], dtype=np.float32)
    e2 = np.array([-sa, ca], dtype=np.float32)
    rel_all = pts - mean_p
    u_all = rel_all @ e1
    v_all = rel_all @ e2

    legs: List[Tuple[float, float, float]] = []

    # Rama A (corre paralela a e1, con v ≈ v_arm): punto sólido al 52% desde la esquina hacia la boca libre
    u_free_a = u_hi if abs(u_hi - u_arm) >= abs(u_lo - u_arm) else u_lo
    dir_a = 1.0 if u_free_a >= u_arm else -1.0
    len_a = abs(u_free_a - u_arm)
    u_g_a = u_arm + 0.52 * dir_a * len_a
    sl_a = (np.abs(u_all - u_g_a) <= max(4.0, 0.16 * len_a)) & (np.abs(v_all - v_arm) <= max(10.0, dt_max * 1.1))
    if int(np.count_nonzero(sl_a)) >= 5:
        pa = pts[sl_a][int(np.argmax(weights[sl_a]))]
    else:
        pa = mean_p + u_g_a * e1 + v_arm * e2
    legs.append((float(pa[0] + x0), float(pa[1] + y0), float(ang_deg)))

    # Rama B (corre paralela a e2, con u ≈ u_arm): punto sólido al 52% desde la esquina hacia la boca libre
    v_free_b = v_hi if abs(v_hi - v_arm) >= abs(v_lo - v_arm) else v_lo
    dir_b = 1.0 if v_free_b >= v_arm else -1.0
    len_b = abs(v_free_b - v_arm)
    v_g_b = v_arm + 0.52 * dir_b * len_b
    sl_b = (np.abs(v_all - v_g_b) <= max(4.0, 0.16 * len_b)) & (np.abs(u_all - u_arm) <= max(10.0, dt_max * 1.1))
    if int(np.count_nonzero(sl_b)) >= 5:
        pb = pts[sl_b][int(np.argmax(weights[sl_b]))]
    else:
        pb = mean_p + u_arm * e1 + v_g_b * e2
    legs.append((float(pb[0] + x0), float(pb[1] + y0), float(ang_deg + 90.0)))

    def _wrap180(a: float) -> float:
        return ((a + 180.0) % 360.0) - 180.0

    best_score = 1e18
    best_out: Optional[Tuple[float, float, float, float, float]] = None
    for gu, gv, axis_img_deg in legs:
        gx, gy = mapper.pixel_to_world_cm(gu, gv)
        psi_tcp = math.degrees(math.atan2(gy, gx))
        r_cm = math.hypot(gx, gy)
        best_err = 180.0
        best_yaw = axis_img_deg
        for sense in (0.0, 180.0):
            cand = _wrap180(axis_img_deg + sense)
            rad = math.radians(cand)
            x2, y2 = mapper.pixel_to_world_cm(gu + 20.0 * math.cos(rad), gv + 20.0 * math.sin(rad))
            w_ang = math.degrees(math.atan2(y2 - gy, x2 - gx))
            err = abs(_wrap180(w_ang - psi_tcp))
            if err < best_err:
                best_err = err
                best_yaw = cand
        score = best_err + 0.6 * max(0.0, r_cm - 18.0)
        if score < best_score:
            best_score = score
            best_out = (round(gu, 1), round(gv, 1), round(best_yaw, 1), round(best_err, 1), round(psi_tcp, 1))

    return best_out


def _compute_parallel_leg_grasp(
    contour: np.ndarray,
    u_ctr: float,
    v_ctr: float,
    fallback_yaw_deg: float,
    mapper: HomographyMapper,
    img_shape: Tuple[int, ...],
) -> Tuple[float, float, float, float, float]:
    """Calcula el punto de agarre sobre la cresta medial de la rama real mejor alineada con el approach."""
    l_fit = _fit_true_l_elbow_legs(contour, img_shape, mapper)
    if l_fit is not None:
        return l_fit

    fav_yaw, align_err, psi_tcp = _select_favorable_elbow_approach(u_ctr, v_ctr, float(fallback_yaw_deg), mapper)
    return round(u_ctr, 1), round(v_ctr, 1), fav_yaw, align_err, psi_tcp



def _touches_frame_border(bbox: Tuple[int, int, int, int], width: int, height: int, margin: int) -> bool:
    x1, y1, x2, y2 = bbox
    return x1 <= margin or y1 <= margin or x2 >= (width - margin) or y2 >= (height - margin)


def _build_oriented_quad(
    tail_pt: Tuple[float, float],
    tip_pt: Tuple[float, float],
    half_width: float,
    pad_tail: float = 0.0,
    pad_tip: float = 0.0,
) -> np.ndarray:
    """Construye un cuadrilátero orientado a lo largo del segmento tail->tip."""
    tx, ty = float(tail_pt[0]), float(tail_pt[1])
    px, py = float(tip_pt[0]), float(tip_pt[1])
    vx, vy = px - tx, py - ty
    norm = math.hypot(vx, vy)
    if norm < 1e-4:
        vx, vy = 1.0, 0.0
    else:
        vx, vy = vx / norm, vy / norm
    nx, ny = -vy, vx
    p0 = np.array([tx - pad_tail * vx, ty - pad_tail * vy], dtype=np.float32)
    p1 = np.array([px + pad_tip * vx, py + pad_tip * vy], dtype=np.float32)
    nvec = np.array([nx * half_width, ny * half_width], dtype=np.float32)
    return np.round(np.array([p0 - nvec, p0 + nvec, p1 + nvec, p1 - nvec])).astype(np.int32)


def _extract_rotated_pipe_geometry(
    contour: np.ndarray,
    mapper: HomographyMapper,
) -> Tuple[Tuple[float, float], Tuple[float, float], float, float, List[List[int]]]:
    """Calcula rectángulo rotado (4 vértices), punta libre, cola, yaw real y ancho de un tubo PVC recto."""
    rect = cv2.minAreaRect(contour)
    (_, _), (rw, rh), _ = rect
    min_side = float(max(min(rw, rh), 1.0))

    line_params = cv2.fitLine(contour, cv2.DIST_L2, 0, 0.01, 0.01).flatten()
    vx, vy = float(line_params[0]), float(line_params[1])

    pts = contour.reshape(-1, 2).astype(np.float32)
    u_c = float(np.mean(pts[:, 0]))
    v_c = float(np.mean(pts[:, 1]))
    proj = (pts[:, 0] - u_c) * vx + (pts[:, 1] - v_c) * vy
    min_p = float(np.min(proj))
    max_p = float(np.max(proj))
    band = max(10.0, min_side * 0.55)

    end_a_pts = pts[proj <= (min_p + band)]
    end_b_pts = pts[proj >= (max_p - band)]
    end_a = (
        float(np.mean(end_a_pts[:, 0])) if len(end_a_pts) else u_c,
        float(np.mean(end_a_pts[:, 1])) if len(end_a_pts) else v_c,
    )
    end_b = (
        float(np.mean(end_b_pts[:, 0])) if len(end_b_pts) else u_c,
        float(np.mean(end_b_pts[:, 1])) if len(end_b_pts) else v_c,
    )

    # Elegir como punta el extremo más cercano al centro del área de trabajo (arena/fixture)
    da = math.hypot(end_a[0] - mapper.px_center_u, end_a[1] - mapper.px_center_v)
    db = math.hypot(end_b[0] - mapper.px_center_u, end_b[1] - mapper.px_center_v)
    if da < db:
        tip_pt, tail_pt = end_a, end_b
        vx, vy = -vx, -vy
    else:
        tip_pt, tail_pt = end_b, end_a

    yaw_deg = round(math.degrees(math.atan2(vy, vx)), 1)
    box = np.round(cv2.boxPoints(rect)).astype(np.int32)
    return tip_pt, tail_pt, yaw_deg, min_side, box.tolist()


def _detect_edge_pipe(
    contour: np.ndarray,
    feats: Tuple[float, float, Tuple[int, int, int, int], float, float, float, float, float, int, float],
    hsv_img: np.ndarray,
    width: int,
    height: int,
    mapper: HomographyMapper,
    cfg: OpenCvPvcConfig,
    require_inside_roi: bool = True,
) -> Optional[Tuple[PvcDetection, Tuple[float, float], float]]:
    """Detecta un tubo PVC 1/2" recto que entra desde un borde en cualquier ángulo y reporta su boca libre."""
    if not cfg.detect_edge_pipe:
        return None
    u_c, v_c, bbox, area, solidity, aspect, _, circ, defects, _ = feats
    if area < cfg.min_area_px or area > cfg.pipe_edge_max_area_px:
        return None

    x1, y1, x2, y2 = bbox
    m = cfg.border_margin_px
    touches = set()
    if x1 <= m:
        touches.add('L')
    if x2 >= (width - m):
        touches.add('R')
    if y1 <= m:
        touches.add('T')
    if y2 >= (height - m):
        touches.add('B')
    # Permitir 1 borde o 2 bordes adyacentes (esquina), rechazar bordes opuestos
    if not touches or len(touches) > 2 or touches in ({'L', 'R'}, {'T', 'B'}):
        return None

    (_, _), (rw, rh), _ = cv2.minAreaRect(contour)
    min_side = float(min(rw, rh))
    max_side = float(max(rw, rh))
    rect_fill = area / max(float(rw * rh), 1.0)

    # Geometría de tubo recto PVC 1/2" (lados paralelos, sin escotes, ancho y longitud realistas)
    if not (cfg.pipe_edge_min_width_px <= min_side <= cfg.pipe_edge_max_width_px):
        return None
    if max_side < cfg.pipe_edge_min_length_px or aspect < cfg.pipe_edge_min_aspect:
        return None
    if solidity < cfg.pipe_edge_min_solidity or rect_fill < cfg.pipe_edge_min_rect_fill or defects > 0:
        return None

    # Eje real del tubo con fitLine (soporta tubos horizontales, verticales y diagonales)
    line_params = cv2.fitLine(contour, cv2.DIST_L2, 0, 0.01, 0.01).flatten()
    vx, vy = float(line_params[0]), float(line_params[1])

    # Rechazar marcos/márgenes paralelos al borde tocado (debe entrar al menos ~20° hacia adentro)
    if len(touches) == 1:
        edge = next(iter(touches))
        if edge in ('L', 'R') and abs(vx) < 0.34:
            return None
        if edge in ('T', 'B') and abs(vy) < 0.34:
            return None
    else:
        if abs(vx) < 0.22 or abs(vy) < 0.22:
            return None

    # Blancura pura de PVC (rechaza dedos grisáceos de pinza 3D y sombras del escritorio)
    cm = np.zeros((height, width), dtype=np.uint8)
    cv2.drawContours(cm, [contour], -1, 255, -1)
    _, mean_s, mean_v, _ = cv2.mean(hsv_img, mask=cm)
    if mean_v < cfg.pipe_edge_min_v or mean_s > cfg.pipe_edge_max_s:
        return None

    # Orientar (vx, vy) desde el borde tocado hacia el extremo libre interior
    pts = contour.reshape(-1, 2).astype(np.float32)
    bmask = np.zeros(len(pts), dtype=bool)
    if 'L' in touches:
        bmask |= (pts[:, 0] <= m + 4)
    if 'R' in touches:
        bmask |= (pts[:, 0] >= width - m - 4)
    if 'T' in touches:
        bmask |= (pts[:, 1] <= m + 4)
    if 'B' in touches:
        bmask |= (pts[:, 1] >= height - m - 4)
    bpts = pts[bmask] if np.any(bmask) else pts
    bu, bv = float(np.mean(bpts[:, 0])), float(np.mean(bpts[:, 1]))
    if vx * (u_c - bu) + vy * (v_c - bv) < 0.0:
        vx, vy = -vx, -vy

    proj = (pts[:, 0] - u_c) * vx + (pts[:, 1] - v_c) * vy
    max_p = float(np.max(proj))
    min_p = float(np.min(proj))
    band = max(10.0, min_side * 0.55)
    tip_pts = pts[proj >= (max_p - band)]
    tail_pts = pts[proj <= (min_p + band)]
    if len(tip_pts) == 0:
        tip_pts = pts
    if len(tail_pts) == 0:
        tail_pts = bpts

    tip_u = float(np.mean(tip_pts[:, 0]))
    tip_v = float(np.mean(tip_pts[:, 1]))
    tail_u = float(np.mean(tail_pts[:, 0]))
    tail_v = float(np.mean(tail_pts[:, 1]))

    if require_inside_roi and not mapper.is_inside_roi(tip_u, tip_v):
        return None

    axis_yaw = round(math.degrees(math.atan2(vy, vx)), 1)
    quad = _build_oriented_quad((tail_u, tail_v), (tip_u, tip_v), half_width=min_side * 0.52, pad_tail=4.0, pad_tip=4.0)
    tip_x, tip_y = mapper.pixel_to_world_cm(tip_u, tip_v)
    pipe_dir = _compute_pipe_world_dir((tail_u, tail_v), (tip_u, tip_v), mapper)
    conf = min(0.97, 0.74 + max(0.0, rect_fill - cfg.pipe_edge_min_rect_fill) * 1.1)
    det = PvcDetection(
        label='tubo_pvc',
        raw_class='opencv_edge_tubo_pvc',
        confidence=round(conf, 3),
        u=round(tip_u, 1),
        v=round(tip_v, 1),
        x_cm=tip_x,
        y_cm=tip_y,
        z_cm=cfg.tubo_z_cm,
        yaw_deg=axis_yaw,
        bbox=bbox,
        area_px=round(area, 1),
        solidity=round(solidity, 3),
        aspect_ratio=round(aspect, 3),
        source='opencv',
        circularity=round(circ, 3),
        defects_count=defects,
        polygon=quad.tolist(),
        pipe_world_dir=pipe_dir,
    )
    return det, (tail_u, tail_v), min_side


def _extend_edge_pipe_over_white_bases(
    det: PvcDetection,
    tail_pt: Tuple[float, float],
    pipe_width_px: float,
    frame_bgr: np.ndarray,
    hsv_img: np.ndarray,
    white_bases: Sequence[Tuple[float, float, float]],
    mapper: HomographyMapper,
    cfg: OpenCvPvcConfig,
) -> PvcDetection:
    """Extiende un tubo PVC (horizontal, vertical o diagonal) siguiendo su perfil de luminosidad sobre la base blanca.

    Al avanzar paso a paso por el eje real del tubo y exigir luminosidad alta en el núcleo + contraste
    positivo respecto a los costados, se detiene exactamente en la boca del tubo sin seguir su sombra oscura.
    """
    if not white_bases:
        return det
    h, w = frame_bgr.shape[:2]
    rad = math.radians(det.yaw_deg)
    vx, vy = math.cos(rad), math.sin(rad)
    nx, ny = -vy, vx

    tip_u, tip_v = float(det.u), float(det.v)
    min_s = max(20.0, float(pipe_width_px))
    half_w = min_s * 0.5 + 14.0

    lab = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2LAB)
    L_ch = lab[:, :, 0].astype(np.float32)
    S_ch = hsv_img[:, :, 1].astype(np.float32)

    # Medir luminosidad de referencia sobre el segmento seguro del tubo antes de entrar al disco
    ref_L_vals: List[float] = []
    for s_ref in (-26.0, -20.0, -14.0, -8.0):
        ru = tip_u + s_ref * vx
        rv = tip_v + s_ref * vy
        for dt in (-6.0, 0.0, 6.0):
            xu = int(round(ru + dt * nx))
            yv = int(round(rv + dt * ny))
            if 0 <= xu < w and 0 <= yv < h:
                ref_L_vals.append(float(L_ch[yv, xu]))
    pipe_L_ref = float(np.median(ref_L_vals)) if ref_L_vals else 205.0

    best_adv = 0.0
    core_half = max(6.0, min_s * 0.28)
    side_in = max(core_half + 4.0, min_s * 0.48)
    side_out = side_in + max(8.0, min_s * 0.28)

    for bx, by, brad in white_bases:
        # El rayo del tubo debe acercarse e intersectar este disco blanco
        d_perp = abs((bx - tip_u) * nx + (by - tip_v) * ny)
        d_along = (bx - tip_u) * vx + (by - tip_v) * vy
        dist_tip_disk = math.hypot(tip_u - bx, tip_v - by)
        if d_perp > (brad + half_w * 0.5) or d_along < -20.0 or dist_tip_disk > (brad + 42.0):
            continue

        # Marchar a lo largo del eje del tubo mientras esté dentro del disco blanco (excluyendo su borde opuesto)
        max_scan = min(2.0 * brad, d_along + brad - 6.0)
        if max_scan <= 12.0:
            continue

        last_valid_s = 0.0
        miss_streak = 0
        s = 2.0
        while s <= max_scan:
            pu = tip_u + s * vx
            pv = tip_v + s * vy
            if not (4.0 <= pu < w - 4.0 and 4.0 <= pv < h - 4.0):
                break
            d_center = math.hypot(pu - bx, pv - by)
            # Evitar cruzar el borde opuesto del disco blanco
            if s > 20.0 and d_center > (brad - 5.0):
                break

            core_l: List[float] = []
            core_s: List[float] = []
            side_l: List[float] = []
            dt = -side_out
            while dt <= side_out + 1e-3:
                xu = int(round(pu + dt * nx))
                yv = int(round(pv + dt * ny))
                if 0 <= xu < w and 0 <= yv < h:
                    adt = abs(dt)
                    if adt <= core_half:
                        core_l.append(float(L_ch[yv, xu]))
                        core_s.append(float(S_ch[yv, xu]))
                    elif side_in <= adt <= side_out:
                        side_l.append(float(L_ch[yv, xu]))
                dt += 2.0

            if not core_l or not side_l:
                miss_streak += 1
            else:
                lc = float(np.mean(core_l))
                sc = float(np.mean(core_s))
                ls = float(np.mean(side_l))
                # El cuerpo blanco del tubo se mantiene brillante y por encima de los costados/sombra
                is_pipe_body = (
                    lc >= max(172.0, pipe_L_ref - 28.0)
                    and sc <= max(52.0, cfg.pipe_edge_max_s + 10.0)
                    and (lc - ls) >= 4.5
                )
                if is_pipe_body:
                    last_valid_s = s
                    miss_streak = 0
                else:
                    miss_streak += 1

            if miss_streak >= 4:
                break
            s += 2.0

        if last_valid_s > best_adv:
            best_adv = last_valid_s

    if best_adv < 12.0:
        return det

    # Retroceder 4 px desde el borde frontal para ubicar el centro de la boca real del tubo
    eff_adv = max(4.0, best_adv - 4.0)
    new_tip_u = tip_u + eff_adv * vx
    new_tip_v = tip_v + eff_adv * vy

    quad = _build_oriented_quad(
        tail_pt,
        (new_tip_u, new_tip_v),
        half_width=min_s * 0.54,
        pad_tail=4.0,
        pad_tip=4.0,
    )
    qx1 = max(0, min(det.bbox[0], int(np.min(quad[:, 0]))))
    qy1 = max(0, min(det.bbox[1], int(np.min(quad[:, 1]))))
    qx2 = min(w - 1, max(det.bbox[2], int(np.max(quad[:, 0]))))
    qy2 = min(h - 1, max(det.bbox[3], int(np.max(quad[:, 1]))))

    tip_x, tip_y = mapper.pixel_to_world_cm(new_tip_u, new_tip_v)
    return PvcDetection(
        label=det.label,
        raw_class='opencv_edge_tubo_pvc_extended',
        confidence=det.confidence,
        u=round(new_tip_u, 1),
        v=round(new_tip_v, 1),
        x_cm=tip_x,
        y_cm=tip_y,
        z_cm=det.z_cm,
        yaw_deg=det.yaw_deg,
        bbox=(int(qx1), int(qy1), int(qx2), int(qy2)),
        area_px=det.area_px,
        solidity=det.solidity,
        aspect_ratio=det.aspect_ratio,
        source=det.source,
        circularity=det.circularity,
        defects_count=det.defects_count,
        polygon=quad.tolist(),
        pipe_world_dir=det.pipe_world_dir or _compute_pipe_world_dir(tail_pt, (new_tip_u, new_tip_v), mapper),
    )


def estimate_arena_center(
    frame_bgr: np.ndarray,
    white_bases: Sequence[Tuple[float, float, float]],
) -> Optional[Tuple[float, float]]:
    """Estima el centro (u, v) de la arena combinando las cajas de colores y el círculo blanco."""
    h, w = frame_bgr.shape[:2]
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    color_mask = cv2.inRange(hsv, np.array([0, 75, 85], dtype=np.uint8), np.array([180, 255, 255], dtype=np.uint8))
    k9 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
    color_mask = cv2.morphologyEx(color_mask, cv2.MORPH_OPEN, k9)
    color_mask = cv2.morphologyEx(color_mask, cv2.MORPH_CLOSE, k9)

    cnts, _ = cv2.findContours(color_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    arena = np.zeros((h, w), dtype=np.uint8)
    color_found = 0
    for c in cnts:
        if float(cv2.contourArea(c)) >= 3500.0:
            cv2.drawContours(arena, [c], -1, 255, -1)
            color_found += 1
    if color_found == 0:
        return None

    has_white_base = bool(white_bases)
    if has_white_base:
        bx, by, br = white_bases[0]
        cv2.circle(arena, (int(round(bx)), int(round(by))), int(round(br)), 255, -1)

    if int(cv2.countNonZero(arena)) < 20000:
        return None

    m = cv2.moments(arena)
    if abs(m['m00']) < 1e-6:
        return None
    ux = float(m['m10'] / m['m00'])
    uy = float(m['m01'] / m['m00'])

    if has_white_base:
        bx = float(white_bases[0][0])
        # El eje horizontal del círculo blanco alinea con la simetría de las cajas de colores
        cu = max(w * 0.25, min(w * 0.75, 0.60 * bx + 0.40 * ux))
        cv_c = max(h * 0.25, min(h * 0.75, uy))
    else:
        cu = max(w * 0.25, min(w * 0.75, ux))
        cv_c = max(h * 0.25, min(h * 0.75, uy))
    return round(cu, 1), round(cv_c, 1)


def _passes_pvc_whiteness(
    contour: np.ndarray,
    hsv_img: np.ndarray,
    cfg: OpenCvPvcConfig,
) -> bool:
    """Rechaza objetos grises/apagados (como dedos de pinza impresos en 3D) que no son PVC blanco."""
    if not cfg.ignore_gripper_border:
        return True
    h, w = hsv_img.shape[:2]
    cmask = np.zeros((h, w), dtype=np.uint8)
    cv2.drawContours(cmask, [contour], -1, 255, -1)
    _, mean_s, mean_v, _ = cv2.mean(hsv_img, mask=cmask)
    return mean_v >= cfg.min_pvc_mean_v and mean_s <= cfg.max_pvc_mean_s


def _circumcircle(p1: np.ndarray, p2: np.ndarray, p3: np.ndarray) -> Optional[Tuple[float, float, float]]:
    ax, ay = float(p1[0]), float(p1[1])
    bx, by = float(p2[0]), float(p2[1])
    cx, cy = float(p3[0]), float(p3[1])
    d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-4:
        return None
    ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay) + (cx * cx + cy * cy) * (ay - by)) / d
    uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx) + (cx * cx + cy * cy) * (bx - ax)) / d
    return ux, uy, math.hypot(ax - ux, ay - uy)


def _fit_white_base_circle(
    contour: np.ndarray,
    mask: np.ndarray,
    cfg: OpenCvPvcConfig,
    max_radius: float = 135.0,
) -> Optional[Tuple[float, float, float]]:
    """Ajuste de base circular blanca vía HoughCircles + Kåsa + área blanca neta.

    Evita círculos sobredimensionados ('círculo largo') o encogidos incluso cuando un tubo diagonal,
    su sombra y un codo se fusionan simultáneamente con el disco blanco.
    """
    if not cfg.ignore_white_base or float(cv2.contourArea(contour)) < cfg.white_base_min_area_px:
        return None

    h, w = mask.shape[:2]
    cmask = np.zeros((h, w), dtype=np.uint8)
    cv2.drawContours(cmask, [contour], -1, 255, -1)

    dense_cnts, _ = cv2.findContours(cmask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not dense_cnts:
        return None
    pts = max(dense_cnts, key=cv2.contourArea).reshape(-1, 2).astype(np.float32)
    if len(pts) < 24:
        return None

    min_r = float(cfg.white_base_min_radius_px)
    candidates: List[Tuple[float, float, float]] = []

    # 1. Candidatos principales por HoughCircles sobre la silueta suavizada del bloque blanco
    blurred = cv2.GaussianBlur(cmask, (9, 9), 2.0)
    hc = cv2.HoughCircles(
        blurred,
        cv2.HOUGH_GRADIENT,
        dp=1.2,
        minDist=60,
        param1=100,
        param2=22,
        minRadius=int(round(min_r)),
        maxRadius=int(round(max_radius)),
    )
    if hc is not None:
        for ux, uy, r in hc[0][:8]:
            candidates.append((float(ux), float(uy), float(r)))

    # 2. Candidato auxiliar para discos limpios sin objetos pegados
    hull = cv2.convexHull(contour)
    (hx, hy), hr = cv2.minEnclosingCircle(hull)
    if min_r <= hr <= max_radius:
        candidates.append((float(hx), float(hy), float(hr)))

    if not candidates:
        return None

    best_circle: Optional[Tuple[float, float, float]] = None
    best_score = -1e9
    for ux, uy, r in candidates:
        # Evaluar tanto el candidato directo de Hough como su refinamiento por Kåsa (tol 5 px)
        trials = [(ux, uy, r)]
        dists0 = np.hypot(pts[:, 0] - ux, pts[:, 1] - uy)
        in_pts0 = pts[np.abs(dists0 - r) <= 5.0]
        if len(in_pts0) >= 24:
            A = np.column_stack([2.0 * in_pts0[:, 0], 2.0 * in_pts0[:, 1], np.ones(len(in_pts0), dtype=np.float32)])
            b = in_pts0[:, 0] ** 2 + in_pts0[:, 1] ** 2
            sol, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
            rx, ry = float(sol[0]), float(sol[1])
            rr_sq = float(sol[2]) + rx * rx + ry * ry
            if rr_sq > 0.0:
                rr = math.sqrt(rr_sq)
                if min_r <= rr <= max_radius:
                    trials.append((rx, ry, rr))

        for cu, cv_y, cr in trials:
            if cu < 0.0 or cu > w or cv_y < 0.0 or cv_y > h:
                continue
            dists = np.hypot(pts[:, 0] - cu, pts[:, 1] - cv_y)
            in_pts = pts[np.abs(dists - cr) <= 5.5]
            if len(in_pts) < 30:
                continue
            angs = np.arctan2(in_pts[:, 1] - cv_y, in_pts[:, 0] - cu)
            bins = np.floor((angs + math.pi) / (2.0 * math.pi) * 36.0).astype(int) % 36
            cov = int(len(np.unique(bins)))
            if cov < 9:
                continue

            circ_m = np.zeros((h, w), dtype=np.uint8)
            cv2.circle(circ_m, (int(round(cu)), int(round(cv_y))), int(round(cr)), 255, -1)
            c_px = int(np.count_nonzero(circ_m))
            w_px = int(np.count_nonzero(cv2.bitwise_and(circ_m, mask)))
            b_px = c_px - w_px
            fill = w_px / max(1.0, float(c_px))
            min_fill = float(cfg.white_base_min_circle_fill)
            if cov >= 14 and len(in_pts) >= 150:
                min_fill = min(min_fill, 0.44)
            if fill < min_fill:
                continue

            # Área blanca neta: maximiza cobertura del disco real y penaliza círculos sobredimensionados
            net_area = float(w_px) - 1.25 * float(b_px)
            score = net_area * (0.5 + cov / 36.0)
            if score > best_score:
                best_score = score
                best_circle = (float(cu), float(cv_y), float(cr))

    return best_circle


def _is_white_base_contour(contour: np.ndarray, area: float, cfg: OpenCvPvcConfig) -> Optional[Tuple[float, float, float]]:
    """Identifica una base circular blanca grande (fondo de la estación) para excluirla."""
    if not cfg.ignore_white_base or area < cfg.white_base_min_area_px:
        return None
    hull = cv2.convexHull(contour)
    (cx, cy), rad = cv2.minEnclosingCircle(hull)
    if rad < cfg.white_base_min_radius_px:
        return None
    hull_area = float(cv2.contourArea(hull))
    circle_area = max(math.pi * rad * rad, 1.0)
    fill_ratio = hull_area / circle_area
    if fill_ratio >= cfg.white_base_min_circle_fill:
        return float(cx), float(cy), float(rad)
    return None


def _classify_pvc_contour(
    solidity: float,
    aspect_ratio: float,
    circularity: float,
    defects_count: int,
    cfg: OpenCvPvcConfig,
    area_px: float = 2000.0,
    min_side_px: float = 40.0,
    on_white_base: bool = False,
) -> Tuple[str, float, float]:
    """Clasifica un contorno PVC en codo_pvc, union_pvc, tee_pvc, tubo_pvc o incierta."""
    # 1. Prioridad a formas cóncavas / con escote geométrico (codo real en L o tee en T)
    if defects_count >= 2 and solidity <= 0.92 and circularity <= 0.76:
        if on_white_base:
            # Sobre base blanca las sombras del contorno suelen generar un 2.º defecto espurio en un codo:
            # solo clasificar como tee_pvc si conserva claramente proporciones limpias en T.
            if defects_count == 2 and aspect_ratio >= 1.38 and solidity <= 0.72 and circularity >= 0.35:
                margin = max(0.0, 0.92 - solidity)
                conf = min(0.94, 0.70 + margin * 1.1)
                return 'tee_pvc', conf, cfg.tee_z_cm
            conf = min(0.92, 0.72 + max(0.0, 0.94 - solidity) * 0.9)
            return 'codo_pvc', conf, cfg.codo_z_cm
        margin = max(0.0, 0.92 - solidity)
        conf = min(0.96, 0.70 + margin * 1.1)
        return 'tee_pvc', conf, cfg.tee_z_cm

    if (
        (defects_count == 1 and solidity <= cfg.elbow_max_solidity and circularity <= 0.78)
        or (solidity <= 0.86 and circularity <= 0.74)
    ):
        margin = max(0.0, cfg.elbow_max_solidity - solidity)
        conf = min(0.96, 0.72 + margin * 1.2)
        return 'codo_pvc', conf, cfg.codo_z_cm

    if on_white_base and solidity <= 0.94 and circularity <= 0.78 and area_px >= 1200.0:
        margin = max(0.0, 0.94 - solidity)
        conf = min(0.92, 0.70 + margin * 1.1)
        return 'codo_pvc', conf, cfg.codo_z_cm

    # 2. Formas genuinamente convexas (tubo vertical 1/2", tubo horizontal largo o unión recta)
    if solidity >= cfg.pipe_min_solidity:
        margin = max(0.0, solidity - cfg.pipe_min_solidity)
        # Tubo visto desde arriba (sección circular pequeña ~1/2", nunca una base blanca gigante)
        if (
            circularity >= cfg.pipe_circularity_min
            and aspect_ratio <= 1.30
            and area_px <= cfg.pipe_circle_max_area_px
        ):
            conf = min(0.96, 0.70 + margin * 1.8)
            return 'tubo_pvc', conf, cfg.tubo_z_cm
        # Tubo largo recto acostado (estrecho en su dimensión menor, ~1/2")
        if aspect_ratio >= cfg.pipe_long_aspect_min and min_side_px <= cfg.pipe_long_max_width_px:
            conf = min(0.96, 0.70 + margin * 1.8)
            return 'tubo_pvc', conf, cfg.tubo_z_cm
        # Unión recta / cople corto
        if cfg.union_aspect_min <= aspect_ratio < cfg.pipe_long_aspect_min and area_px <= cfg.union_max_area_px:
            conf = min(0.94, 0.66 + margin * 1.5)
            return 'union_pvc', conf, cfg.union_z_cm
        return 'incierta', 0.45, cfg.union_z_cm

    return 'incierta', 0.45, cfg.codo_z_cm


def _extract_pieces_on_white_base(
    frame_bgr: np.ndarray,
    hsv_img: np.ndarray,
    white_bases: Sequence[Tuple[float, float, float]],
    mapper: HomographyMapper,
    cfg: OpenCvPvcConfig,
    exclude_mask: Optional[np.ndarray] = None,
) -> List[PvcDetection]:
    """Detecta piezas PVC blancas apoyadas directamente sobre la base circular blanca.

    Usa anclajes de bordes interiores (descartando la pinza que entra por el borde del disco)
    y resta de plano de iluminación en espacio LAB/HSV para aislar el cuerpo 3D blanco de su sombra.
    """
    if not cfg.detect_on_white_base or not white_bases:
        return []

    h, w = frame_bgr.shape[:2]
    lab = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2LAB)
    L_ch = lab[:, :, 0]
    S_ch = hsv_img[:, :, 1]
    V_ch = hsv_img[:, :, 2]

    k5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    k11 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))
    k13 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (13, 13))
    k21 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (21, 21))
    # Normalización local CLAHE sobre Lab-L para mejorar contraste de piezas blancas sobre disco blanco
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
    L_eq = clahe.apply(L_ch)
    L_blur = cv2.GaussianBlur(L_eq, (5, 5), 1.0)
    canny_all = cv2.Canny(L_blur, 24, 68)

    found: List[PvcDetection] = []

    for cx, cy, rad in white_bases:
        inner_r = max(15, int(round(rad * 0.87)))
        inner = np.zeros((h, w), dtype=np.uint8)
        cv2.circle(inner, (int(round(cx)), int(round(cy))), inner_r, 255, -1)
        rim_ring = cv2.subtract(inner, cv2.erode(inner, k11))

        # Excluir intrusión del brazo negro del robot / sombras fuertes que entran desde el borde del disco
        dark_in_disk = ((inner > 0) & (V_ch < 115)).astype(np.uint8) * 255
        dark_in_disk = cv2.morphologyEx(dark_in_disk, cv2.MORPH_CLOSE, k11)
        arm_shadow_mask = np.zeros((h, w), dtype=np.uint8)
        dcnts, _ = cv2.findContours(dark_in_disk, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for dc in dcnts:
            if float(cv2.contourArea(dc)) < 350.0:
                continue
            dcm = np.zeros((h, w), dtype=np.uint8)
            cv2.drawContours(dcm, [dc], -1, 255, -1)
            if int(np.count_nonzero(cv2.bitwise_and(dcm, rim_ring))) > 15:
                cv2.drawContours(arm_shadow_mask, [dc], -1, 255, -1)
        if int(np.count_nonzero(arm_shadow_mask)) > 0:
            arm_shadow_mask = cv2.dilate(arm_shadow_mask, k21, iterations=2)

        edges = cv2.bitwise_and(canny_all, inner)
        if int(np.count_nonzero(arm_shadow_mask)) > 0:
            edges = cv2.bitwise_and(edges, cv2.bitwise_not(arm_shadow_mask))
        if exclude_mask is not None:
            edges = cv2.bitwise_and(edges, cv2.bitwise_not(exclude_mask))
        closed = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, k13)
        ecnts, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        bg_mask = cv2.bitwise_and(inner, cv2.bitwise_not(cv2.dilate(closed, k13)))
        if int(np.count_nonzero(bg_mask)) > 200:
            disk_L = float(np.median(L_ch[bg_mask > 0]))
            disk_S = float(np.median(S_ch[bg_mask > 0]))
        else:
            disk_L = float(np.median(L_ch[inner > 0]))
            disk_S = float(np.median(S_ch[inner > 0]))

        for ec in ecnts:
            ea = float(cv2.contourArea(ec))
            if ea < 600.0 or ea > 14000.0:
                continue
            ecm = np.zeros((h, w), dtype=np.uint8)
            cv2.drawContours(ecm, [ec], -1, 255, -1)
            rim_hits = int(np.count_nonzero(cv2.bitwise_and(ecm, rim_ring)))
            if rim_hits > 140:
                # Invasión amplia desde el exterior del disco (brazo/mano o pinza cubriendo el borde)
                continue
            if rim_hits > 50:
                # Si la pieza roza el borde interior del disco, aceptar únicamente PVC blanco de baja saturación
                ec_s = float(np.mean(S_ch[ecm > 0]))
                ec_v = float(np.mean(V_ch[ecm > 0]))
                if ec_s > 42.0 or ec_v < 135.0:
                    continue

            # Recortar búsqueda al entorno inmediato del anclaje interior (evita sangrado hacia sombras del disco)
            patch = cv2.bitwise_and(cv2.dilate(ecm, k21), inner)
            if int(np.count_nonzero(arm_shadow_mask)) > 0:
                patch = cv2.bitwise_and(patch, cv2.bitwise_not(arm_shadow_mask))
            body = (
                (patch > 0)
                & (V_ch >= 185)
                & (S_ch <= 48)
                & (L_ch.astype(np.float32) >= disk_L - 12.0)
                & (
                    (L_ch.astype(np.float32) >= disk_L + 6.0)
                    | (S_ch.astype(np.float32) <= max(34.0, disk_S - 4.0))
                )
            ).astype(np.uint8) * 255
            body = cv2.morphologyEx(body, cv2.MORPH_OPEN, k5)
            body = cv2.morphologyEx(body, cv2.MORPH_CLOSE, k11)

            pcnts, _ = cv2.findContours(body, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for pc in pcnts:
                feats = _extract_contour_features(pc, cfg.defect_depth_ratio_min)
                if feats is None:
                    continue
                u, v, bbox, area, solidity, aspect, yaw_deg, circ, defects, min_side = feats
                if area < 1000.0 or area > cfg.max_area_px:
                    continue
                if not mapper.is_inside_roi(u, v):
                    continue
                if cfg.ignore_gripper_border and _touches_frame_border(bbox, w, h, cfg.border_margin_px):
                    continue
                if exclude_mask is not None:
                    bx1, by1, bx2, by2 = bbox
                    bmask = np.zeros((h, w), dtype=np.uint8)
                    bmask[by1:by2, bx1:bx2] = 255
                    b_px = float(cv2.countNonZero(bmask))
                    if b_px > 0.0 and (float(cv2.countNonZero(cv2.bitwise_and(bmask, exclude_mask))) / b_px) >= 0.15:
                        continue

                label, conf, z_cm = _classify_pvc_contour(
                    solidity,
                    aspect,
                    circ,
                    defects,
                    cfg,
                    area_px=area,
                    min_side_px=min_side,
                    on_white_base=True,
                )
                if conf < cfg.conf_threshold:
                    label = 'incierta'

                det_u_wb, det_v_wb = round(u, 1), round(v, 1)
                det_yaw_wb = round(yaw_deg, 1)
                align_err_wb: Optional[float] = None
                tcp_ang_wb: Optional[float] = None
                if label == 'codo_pvc':
                    det_u_wb, det_v_wb, det_yaw_wb, align_err_wb, tcp_ang_wb = _compute_parallel_leg_grasp(
                        pc, u, v, yaw_deg, mapper, frame_bgr.shape
                    )
                rl_feats_wb = extract_contour_rl_features(
                    pc, frame_bgr, hsv_img, area, solidity, aspect, circ, defects, min_side, on_white_base=True
                )
                x_cm, y_cm = mapper.pixel_to_world_cm(det_u_wb, det_v_wb)
                found.append(
                    PvcDetection(
                        label=label,
                        raw_class=f'opencv_whitebase_{label}',
                        confidence=round(conf, 3),
                        u=det_u_wb,
                        v=det_v_wb,
                        x_cm=x_cm,
                        y_cm=y_cm,
                        z_cm=z_cm,
                        yaw_deg=det_yaw_wb,
                        bbox=bbox,
                        area_px=round(area, 1),
                        solidity=round(solidity, 3),
                        aspect_ratio=round(aspect, 3),
                        source='opencv',
                        circularity=round(circ, 3),
                        defects_count=defects,
                        approach_align_err_deg=align_err_wb,
                        tcp_base_angle_deg=tcp_ang_wb,
                        lateral_vec_world=(
                            compute_lateral_world_vec(det_u_wb, det_v_wb, det_yaw_wb, mapper)
                            if label == 'codo_pvc' else None
                        ),
                        bbox_center_world=compute_bbox_center_world(bbox, mapper),
                        features=rl_feats_wb,
                    )
                )

    return found


def _recover_known_white_bases(
    known_white_bases: Optional[Sequence[Tuple[float, float, float]]],
    mask: np.ndarray,
    existing: Sequence[Tuple[float, float, float]],
    min_visible_ratio: float = 0.14,
) -> List[Tuple[float, float, float]]:
    """Mantiene exclusión del disco blanco cuando el brazo del robot lo ocluye parcialmente."""
    if not known_white_bases or existing:
        return []
    h, w = mask.shape[:2]
    recovered: List[Tuple[float, float, float]] = []
    for bx, by, brad in known_white_bases:
        if brad < 30.0:
            continue
        cm = np.zeros((h, w), dtype=np.uint8)
        cv2.circle(cm, (int(round(bx)), int(round(by))), int(round(brad)), 255, -1)
        total_px = int(np.count_nonzero(cm))
        if total_px <= 0:
            continue
        vis_px = int(np.count_nonzero(cv2.bitwise_and(cm, mask)))
        if (float(vis_px) / float(total_px)) >= min_visible_ratio:
            recovered.append((float(bx), float(by), float(brad)))
    return recovered


def detect_pvc_opencv_detailed(
    frame_bgr: np.ndarray,
    mapper: HomographyMapper,
    config: Optional[OpenCvPvcConfig] = None,
    background_bgr: Optional[np.ndarray] = None,
    out_meta: Optional[Dict[str, Any]] = None,
    known_white_bases: Optional[Sequence[Tuple[float, float, float]]] = None,
    rl_classifier: Optional[Any] = None,
) -> Tuple[List[PvcDetection], List[PvcDetection], np.ndarray]:
    """Detecta todas las piezas PVC en la escena y retorna (mejores_por_clase, todas, mascara_hsv).

    Si se proporciona ``background_bgr`` (fondo vacío capturado), utiliza diferencia en espacio LAB
    combinada con la máscara HSV para aislar piezas nuevas incluso sobre la base circular blanca.
    Si se proporciona ``known_white_bases``, evita falsos positivos cuando el brazo ocluye el disco blanco.
    Si se proporciona ``rl_classifier``, refina clases/confianzas y descarta falsos positivos aprendidos.
    """
    cfg = config or OpenCvPvcConfig()
    h, w = frame_bgr.shape[:2]
    hsv_img = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    best_by_label: Dict[str, PvcDetection] = {}
    all_detections: List[PvcDetection] = []
    ignored_bases: List[Tuple[float, float, float]] = []
    z_by_label = {
        'codo_pvc': cfg.codo_z_cm,
        'union_pvc': cfg.union_z_cm,
        'tee_pvc': cfg.tee_z_cm,
        'tubo_pvc': cfg.tubo_z_cm,
    }

    def _register_detection(det: PvcDetection, contour: Optional[np.ndarray] = None) -> None:
        if rl_classifier is not None and det.features:
            new_lbl, new_conf, was_adj, rl_p = rl_classifier.refine_prediction(
                det.label, det.confidence, det.features
            )
            if new_lbl == 'fondo_fp':
                return  # Descartado como falso positivo aprendido por refuerzo
            det.label = new_lbl
            det.confidence = new_conf
            det.z_cm = z_by_label.get(new_lbl, det.z_cm)
            det.rl_adjusted = bool(was_adj)
            det.rl_prob = float(rl_p)

        # Si RL reclasificó una pieza a codo_pvc, asegurar que apunte al vector lateral favorable (no al centro)
        if det.label == 'codo_pvc' and det.approach_align_err_deg is None and contour is not None:
            du_rl, dv_rl, dy_rl, err_rl, psi_rl = _compute_parallel_leg_grasp(
                contour, det.u, det.v, det.yaw_deg, mapper, frame_bgr.shape
            )
            det.u = round(du_rl, 1)
            det.v = round(dv_rl, 1)
            det.x_cm, det.y_cm = mapper.pixel_to_world_cm(du_rl, dv_rl)
            det.yaw_deg = dy_rl
            det.approach_align_err_deg = err_rl
            det.tcp_base_angle_deg = psi_rl

        if det.bbox_center_world is None:
            det.bbox_center_world = compute_bbox_center_world(det.bbox, mapper)
        if det.label == 'codo_pvc' and det.lateral_vec_world is None:
            det.lateral_vec_world = compute_lateral_world_vec(det.u, det.v, det.yaw_deg, mapper)

        all_detections.append(det)
        if det.label in ALL_PVC_LABELS:
            prev = best_by_label.get(det.label)
            if prev is None:
                best_by_label[det.label] = det
            elif det.label == 'codo_pvc' and det.approach_align_err_deg is not None and prev.approach_align_err_deg is not None:
                # Elegir el codo más favorablemente alineado con el vector approach del TCP (combinado con confianza)
                det_score = det.confidence - 0.004 * det.approach_align_err_deg
                prev_score = prev.confidence - 0.004 * prev.approach_align_err_deg
                if (det_score, det.area_px) > (prev_score, prev.area_px):
                    best_by_label[det.label] = det
            elif det.confidence > prev.confidence:
                best_by_label[det.label] = det

    # Modo opcional con fondo de referencia capturado (resta en LAB + filtro de blancura PVC)
    if background_bgr is not None and background_bgr.shape == frame_bgr.shape:
        lab_cur = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
        lab_bg = cv2.cvtColor(background_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
        lab_diff = np.linalg.norm(lab_cur - lab_bg, axis=2)

        hsv_mask = segment_pvc_hsv(frame_bgr, cfg.pvc_hsv_lower, cfg.pvc_hsv_upper)
        fg_mask = ((lab_diff >= cfg.bg_diff_threshold) & (hsv_mask > 0)).astype(np.uint8) * 255
        k5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        fg_mask = cv2.morphologyEx(fg_mask, cv2.MORPH_OPEN, k5)
        fg_mask = cv2.morphologyEx(fg_mask, cv2.MORPH_CLOSE, k5)

        # Identificar base blanca en el fondo de referencia solo para el overlay informativo
        bg_hsv_mask = segment_pvc_hsv(background_bgr, cfg.pvc_hsv_lower, cfg.pvc_hsv_upper)
        bg_cnts, _ = cv2.findContours(bg_hsv_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for bc in bg_cnts:
            base_circle = _fit_white_base_circle(bc, bg_hsv_mask, cfg)
            if base_circle is not None:
                ignored_bases.append(base_circle)

        contours, _ = cv2.findContours(fg_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            feats = _extract_contour_features(contour, cfg.defect_depth_ratio_min)
            if feats is None:
                continue
            u, v, bbox, area, solidity, aspect, yaw_deg, circ, defects, min_side = feats
            if area < cfg.min_area_px:
                continue
            if _touches_frame_border(bbox, w, h, cfg.border_margin_px):
                edge_res = _detect_edge_pipe(contour, feats, hsv_img, w, h, mapper, cfg, require_inside_roi=False)
                if edge_res is not None:
                    edge_pipe, tail_pt, pipe_w = edge_res
                    edge_pipe = _extend_edge_pipe_over_white_bases(
                        edge_pipe, tail_pt, pipe_w, frame_bgr, hsv_img, ignored_bases, mapper, cfg
                    )
                    edge_pipe.features = extract_contour_rl_features(
                        contour, frame_bgr, hsv_img, area, solidity, aspect, circ, defects, min_side, on_white_base=False
                    )
                    if mapper.is_inside_roi(edge_pipe.u, edge_pipe.v):
                        _register_detection(edge_pipe)
                if cfg.ignore_gripper_border:
                    continue
            if area > cfg.max_area_px:
                continue
            if not mapper.is_inside_roi(u, v):
                continue
            if not _passes_pvc_whiteness(contour, hsv_img, cfg):
                continue

            label, conf, z_cm = _classify_pvc_contour(
                solidity,
                aspect,
                circ,
                defects,
                cfg,
                area_px=area,
                min_side_px=min_side,
            )
            if conf < cfg.conf_threshold:
                label = 'incierta'

            poly_pts: Optional[List[List[int]]] = None
            det_u, det_v, det_yaw = u, v, round(yaw_deg, 1)
            align_err_bg: Optional[float] = None
            tcp_ang_bg: Optional[float] = None
            pipe_dir_bg: Optional[List[float]] = None
            raw_cls = f'opencv_bg_{label}'
            tail_pt_int: Optional[Tuple[float, float]] = None
            pipe_w_int = min_side
            if label == 'tubo_pvc' and aspect >= cfg.pipe_long_aspect_min:
                tip_pt, tail_pt_int, det_yaw, pipe_w_int, poly_pts = _extract_rotated_pipe_geometry(contour, mapper)
                det_u, det_v = tip_pt[0], tip_pt[1]
                pipe_dir_bg = _compute_pipe_world_dir(tail_pt_int, tip_pt, mapper)
                raw_cls = 'opencv_bg_rot_tubo_pvc'
            elif label == 'codo_pvc':
                det_u, det_v, det_yaw, align_err_bg, tcp_ang_bg = _compute_parallel_leg_grasp(
                    contour, u, v, yaw_deg, mapper, frame_bgr.shape
                )

            rl_feats_bg = extract_contour_rl_features(
                contour, frame_bgr, hsv_img, area, solidity, aspect, circ, defects, min_side, on_white_base=False
            )
            x_cm, y_cm = mapper.pixel_to_world_cm(det_u, det_v)
            det_obj = PvcDetection(
                label=label,
                raw_class=raw_cls,
                confidence=round(conf, 3),
                u=round(det_u, 1),
                v=round(det_v, 1),
                x_cm=x_cm,
                y_cm=y_cm,
                z_cm=z_cm,
                yaw_deg=det_yaw,
                bbox=bbox,
                area_px=round(area, 1),
                solidity=round(solidity, 3),
                aspect_ratio=round(aspect, 3),
                source='opencv',
                circularity=round(circ, 3),
                defects_count=defects,
                polygon=poly_pts,
                approach_align_err_deg=align_err_bg,
                tcp_base_angle_deg=tcp_ang_bg,
                pipe_world_dir=pipe_dir_bg,
                features=rl_feats_bg,
            )
            if tail_pt_int is not None and ignored_bases:
                det_obj = _extend_edge_pipe_over_white_bases(
                    det_obj, tail_pt_int, pipe_w_int, frame_bgr, hsv_img, ignored_bases, mapper, cfg
                )
            _register_detection(det_obj, contour=contour)

        if out_meta is not None:
            out_meta['ignored_bases'] = list(ignored_bases)
        best_list = [best_by_label[k] for k in ALL_PVC_LABELS if k in best_by_label]
        return best_list, all_detections, fg_mask

    if cfg.use_separate_hsv:
        mask_codo = segment_pvc_hsv(frame_bgr, cfg.codo_hsv_lower, cfg.codo_hsv_upper)
        mask_tubo = segment_pvc_hsv(frame_bgr, cfg.tubo_hsv_lower, cfg.tubo_hsv_upper)
        mask = cv2.bitwise_or(mask_codo, mask_tubo)
        mask_specs = [('codo_pvc', mask_codo), ('tubo_pvc', mask_tubo)]
        for forced_label, submask in mask_specs:
            raw_cnts, _ = cv2.findContours(submask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            clean_submask = submask.copy()
            for rc in raw_cnts:
                base_circle = _fit_white_base_circle(rc, submask, cfg)
                if base_circle is not None:
                    ignored_bases.append(base_circle)
                    cv2.circle(
                        clean_submask,
                        (int(round(base_circle[0])), int(round(base_circle[1]))),
                        int(round(base_circle[2] + 5.0)),
                        0,
                        -1,
                    )
            if ignored_bases:
                clean_submask = cv2.morphologyEx(
                    clean_submask,
                    cv2.MORPH_OPEN,
                    cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)),
                )
            contours, _ = cv2.findContours(clean_submask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for contour in contours:
                feats = _extract_contour_features(contour, cfg.defect_depth_ratio_min)
                if feats is None:
                    continue
                u, v, bbox, area, solidity, aspect, yaw_deg, circ, defects, _ = feats
                if area < cfg.min_area_px or area > cfg.max_area_px:
                    continue
                if cfg.ignore_gripper_border and _touches_frame_border(bbox, w, h, cfg.border_margin_px):
                    continue
                if not mapper.is_inside_roi(u, v):
                    continue
                if not _passes_pvc_whiteness(contour, hsv_img, cfg):
                    continue
                det_u_s, det_v_s, det_yaw_s = round(u, 1), round(v, 1), round(yaw_deg, 1)
                align_err_s: Optional[float] = None
                tcp_ang_s: Optional[float] = None
                lat_vec_s: Optional[List[float]] = None
                if forced_label == 'codo_pvc':
                    det_u_s, det_v_s, det_yaw_s, align_err_s, tcp_ang_s = _compute_parallel_leg_grasp(
                        contour, u, v, yaw_deg, mapper, frame_bgr.shape
                    )
                    lat_vec_s = compute_lateral_world_vec(det_u_s, det_v_s, det_yaw_s, mapper)
                x_cm, y_cm = mapper.pixel_to_world_cm(det_u_s, det_v_s)
                z_cm = cfg.codo_z_cm if forced_label == 'codo_pvc' else cfg.tubo_z_cm
                conf = min(0.95, 0.60 + min(area / 6000.0, 0.35))
                det = PvcDetection(
                    label=forced_label,
                    raw_class=f'opencv_{forced_label}',
                    confidence=round(conf, 3),
                    u=round(det_u_s, 1),
                    v=round(det_v_s, 1),
                    x_cm=x_cm,
                    y_cm=y_cm,
                    z_cm=z_cm,
                    yaw_deg=det_yaw_s,
                    bbox=bbox,
                    area_px=round(area, 1),
                    solidity=round(solidity, 3),
                    aspect_ratio=round(aspect, 3),
                    source='opencv',
                    circularity=round(circ, 3),
                    defects_count=defects,
                    approach_align_err_deg=align_err_s,
                    tcp_base_angle_deg=tcp_ang_s,
                    lateral_vec_world=lat_vec_s,
                    bbox_center_world=compute_bbox_center_world(bbox, mapper),
                )
                all_detections.append(det)
                prev = best_by_label.get(forced_label)
                if prev is None or det.area_px > prev.area_px:
                    best_by_label[forced_label] = det
    else:
        mask = segment_pvc_hsv(frame_bgr, cfg.pvc_hsv_lower, cfg.pvc_hsv_upper)
        raw_cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        # 1. Detectar bases circulares blancas grandes (aunque un codo o la pinza toquen su borde)
        for rc in raw_cnts:
            base_circle = _fit_white_base_circle(rc, mask, cfg)
            if base_circle is not None:
                ignored_bases.append(base_circle)

        # 1b. Si el brazo del robot ocluye más de la mitad del disco blanco, mantener exclusión con memoria previa
        if cfg.ignore_white_base and not ignored_bases and known_white_bases:
            ignored_bases.extend(_recover_known_white_bases(known_white_bases, mask, ignored_bases))

        # Sustraer los discos de base blanca (+5 px) para despegar piezas PVC apoyadas junto al borde
        clean_mask = mask.copy()
        if ignored_bases:
            for bx, by, brad in ignored_bases:
                cv2.circle(clean_mask, (int(round(bx)), int(round(by))), int(round(brad + 5.0)), 0, -1)
            clean_mask = cv2.morphologyEx(
                clean_mask,
                cv2.MORPH_OPEN,
                cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)),
            )

        contours, _ = cv2.findContours(clean_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        pipe_exclude_mask = np.zeros((h, w), dtype=np.uint8)

        for contour in contours:
            feats = _extract_contour_features(contour, cfg.defect_depth_ratio_min)
            if feats is None:
                continue
            u, v, bbox, area, solidity, aspect, yaw_deg, circ, defects, min_side = feats

            if area < cfg.min_area_px:
                continue

            # 2. Contornos pegados al borde: aceptar SOLO tubos rectos PVC 1/2" reales; rechazar pinza/mesa
            if _touches_frame_border(bbox, w, h, cfg.border_margin_px):
                edge_res = _detect_edge_pipe(contour, feats, hsv_img, w, h, mapper, cfg, require_inside_roi=False)
                if edge_res is not None:
                    edge_pipe, tail_pt, pipe_w = edge_res
                    edge_pipe = _extend_edge_pipe_over_white_bases(
                        edge_pipe, tail_pt, pipe_w, frame_bgr, hsv_img, ignored_bases, mapper, cfg
                    )
                    edge_pipe.features = extract_contour_rl_features(
                        contour, frame_bgr, hsv_img, area, solidity, aspect, circ, defects, min_side, on_white_base=False
                    )
                    if mapper.is_inside_roi(edge_pipe.u, edge_pipe.v):
                        _register_detection(edge_pipe)
                        ex_quad = _build_oriented_quad(
                            tail_pt,
                            (edge_pipe.u, edge_pipe.v),
                            half_width=pipe_w * 0.55 + 18.0,
                            pad_tail=10.0,
                            pad_tip=18.0,
                        )
                        cv2.fillConvexPoly(pipe_exclude_mask, ex_quad, 255)
                if cfg.ignore_gripper_border:
                    continue

            # 3. Filtrar por rango físico realista de piezas PVC 1/2" interiores
            if area > cfg.max_area_px:
                continue

            if not mapper.is_inside_roi(u, v):
                continue

            # 3b. Descartar medias lunas residuales pegadas al borde del disco blanco sustraído
            if ignored_bases:
                is_rim_sliver = False
                for bx, by, brad in ignored_bases:
                    dist_ctr = math.hypot(u - bx, v - by)
                    if (brad - 16.0) <= dist_ctr <= (brad + 12.0) and (min_side < 36.0 or (solidity < 0.72 and area < 2400.0)):
                        is_rim_sliver = True
                        break
                if is_rim_sliver:
                    continue

            # 4. Excluir objetos grises/apagados (dedos de la pinza impresos en 3D)
            if not _passes_pvc_whiteness(contour, hsv_img, cfg):
                continue

            label, conf, z_cm = _classify_pvc_contour(
                solidity,
                aspect,
                circ,
                defects,
                cfg,
                area_px=area,
                min_side_px=min_side,
            )
            if conf < cfg.conf_threshold:
                label = 'incierta'

            poly_pts: Optional[List[List[int]]] = None
            det_u, det_v, det_yaw = u, v, round(yaw_deg, 1)
            align_err_main: Optional[float] = None
            tcp_ang_main: Optional[float] = None
            pipe_dir_main: Optional[List[float]] = None
            raw_cls = f'opencv_{label}'
            tail_pt_int: Optional[Tuple[float, float]] = None
            pipe_w_int = min_side
            if label == 'tubo_pvc' and aspect >= cfg.pipe_long_aspect_min:
                tip_pt, tail_pt_int, det_yaw, pipe_w_int, poly_pts = _extract_rotated_pipe_geometry(contour, mapper)
                det_u, det_v = tip_pt[0], tip_pt[1]
                pipe_dir_main = _compute_pipe_world_dir(tail_pt_int, tip_pt, mapper)
                raw_cls = 'opencv_rot_tubo_pvc'
            elif label == 'codo_pvc':
                det_u, det_v, det_yaw, align_err_main, tcp_ang_main = _compute_parallel_leg_grasp(
                    contour, u, v, yaw_deg, mapper, frame_bgr.shape
                )

            rl_feats_main = extract_contour_rl_features(
                contour, frame_bgr, hsv_img, area, solidity, aspect, circ, defects, min_side, on_white_base=False
            )
            x_cm, y_cm = mapper.pixel_to_world_cm(det_u, det_v)
            det_obj = PvcDetection(
                label=label,
                raw_class=raw_cls,
                confidence=round(conf, 3),
                u=round(det_u, 1),
                v=round(det_v, 1),
                x_cm=x_cm,
                y_cm=y_cm,
                z_cm=z_cm,
                yaw_deg=det_yaw,
                bbox=bbox,
                area_px=round(area, 1),
                solidity=round(solidity, 3),
                aspect_ratio=round(aspect, 3),
                source='opencv',
                circularity=round(circ, 3),
                defects_count=defects,
                polygon=poly_pts,
                approach_align_err_deg=align_err_main,
                tcp_base_angle_deg=tcp_ang_main,
                pipe_world_dir=pipe_dir_main,
                features=rl_feats_main,
            )
            if tail_pt_int is not None:
                if ignored_bases:
                    det_obj = _extend_edge_pipe_over_white_bases(
                        det_obj, tail_pt_int, pipe_w_int, frame_bgr, hsv_img, ignored_bases, mapper, cfg
                    )
                ex_quad = _build_oriented_quad(
                    tail_pt_int,
                    (det_obj.u, det_obj.v),
                    half_width=pipe_w_int * 0.55 + 18.0,
                    pad_tail=10.0,
                    pad_tip=18.0,
                )
                cv2.fillConvexPoly(pipe_exclude_mask, ex_quad, 255)
            _register_detection(det_obj, contour=contour)

        # 5. Búsqueda automática de piezas PVC blancas apoyadas SOBRE la base circular blanca
        #    (excluyendo la franja de cualquier tubo PVC que se extienda sobre la base)
        if ignored_bases and cfg.detect_on_white_base:
            ex_mask = pipe_exclude_mask if int(cv2.countNonZero(pipe_exclude_mask)) > 0 else None
            for wb_det in _extract_pieces_on_white_base(
                frame_bgr, hsv_img, ignored_bases, mapper, cfg, exclude_mask=ex_mask
            ):
                _register_detection(wb_det)

    if out_meta is not None:
        out_meta['ignored_bases'] = list(ignored_bases)

    best_list = [best_by_label[k] for k in ALL_PVC_LABELS if k in best_by_label]
    return best_list, all_detections, mask


def detect_pvc_opencv(
    frame_bgr: np.ndarray,
    mapper: HomographyMapper,
    config: Optional[OpenCvPvcConfig] = None,
) -> List[PvcDetection]:
    """Interfaz compatible que devuelve las mejores detecciones por clase PVC."""
    best_list, _, _ = detect_pvc_opencv_detailed(frame_bgr, mapper, config)
    return best_list


def verify_assembly_scene(
    detections: Sequence[PvcDetection],
    recipe_code: str,
    fixture_xy_cm: Tuple[float, float],
    tolerance_cm: float = 4.5,
) -> Dict[str, Any]:
    """Verifica consistencia geométrica y presencia en el fixture para control de calidad (Etapa 3/4)."""
    recipe = recipe_code.upper().strip()
    fx, fy = float(fixture_xy_cm[0]), float(fixture_xy_cm[1])
    near_fixture = [
        d for d in detections
        if d.label != 'incierta' and math.hypot(d.x_cm - fx, d.y_cm - fy) <= tolerance_cm
    ]
    uncertain = [d for d in detections if d.label == 'incierta']

    if recipe == 'C0':
        valid_acc = [d for d in detections if d.label in ('codo_pvc', 'union_pvc', 'tee_pvc', 'tubo_pvc')]
        decision = 'APROBADO' if valid_acc and not uncertain else ('REPROCESO' if uncertain else 'RECHAZADO')
        return {
            'decision': decision,
            'recipe': recipe,
            'near_fixture_count': len(near_fixture),
            'valid_total': len(valid_acc),
            'uncertain_count': len(uncertain),
            'reason': 'Lote clasificado consistente' if decision == 'APROBADO' else 'Detección incierta o ausente',
        }

    # Para E1/E2/E3: tras acople en fixture debe existir masa/contorno PVC en la zona del fixture
    if near_fixture:
        closest = min(near_fixture, key=lambda d: math.hypot(d.x_cm - fx, d.y_cm - fy))
        err_cm = round(math.hypot(closest.x_cm - fx, closest.y_cm - fy), 2)
        return {
            'decision': 'APROBADO',
            'recipe': recipe,
            'near_fixture_count': len(near_fixture),
            'closest_label': closest.label,
            'offset_cm': err_cm,
            'uncertain_count': len(uncertain),
            'reason': f'Acople verificado en fixture ({closest.label}, desv={err_cm:.1f} cm)',
        }

    if uncertain:
        return {
            'decision': 'REPROCESO',
            'recipe': recipe,
            'near_fixture_count': 0,
            'uncertain_count': len(uncertain),
            'reason': 'Clasificación incierta en escena de verificación',
        }

    return {
        'decision': 'RECHAZADO',
        'recipe': recipe,
        'near_fixture_count': 0,
        'uncertain_count': 0,
        'reason': 'Sin evidencia de subconjunto en zona de fixture',
    }


def generate_synthetic_pvc_frame(
    mapper: HomographyMapper,
    codo_cm: Optional[Tuple[float, float]] = (13.5, -5.0),
    tubo_cm: Optional[Tuple[float, float]] = (14.5, 5.5),
    width: int = 640,
    height: int = 480,
    union_cm: Optional[Tuple[float, float]] = None,
    tee_cm: Optional[Tuple[float, float]] = None,
) -> np.ndarray:
    """Genera una imagen sintética cenital de la mesa con codo, tubo y opcionalmente unión y tee PVC."""
    frame = np.full((height, width, 3), (38, 40, 44), dtype=np.uint8)
    cv2.rectangle(frame, (20, 20), (width - 20, height - 20), (48, 52, 58), 2)

    # 1) Codo de PVC 90° (polígono en L centrado en su centroide de área)
    if codo_cm is not None:
        codo_u, codo_v = mapper.world_cm_to_pixel(codo_cm[0], codo_cm[1])
        arm_len = 54.0
        arm_thick = 20.0
        l_poly = np.array([
            [0.0, 0.0],
            [arm_len, 0.0],
            [arm_len, arm_thick],
            [arm_thick, arm_thick],
            [arm_thick, arm_len],
            [0.0, arm_len],
        ], dtype=np.float32)
        m = cv2.moments(l_poly)
        cx = m['m10'] / m['m00']
        cy = m['m01'] / m['m00']
        l_poly_shifted = np.round(l_poly - np.array([cx, cy]) + np.array([codo_u, codo_v])).astype(np.int32)
        cv2.fillPoly(frame, [l_poly_shifted], (232, 232, 236))
        cv2.polylines(frame, [l_poly_shifted], isClosed=True, color=(190, 195, 200), thickness=2)

    # 2) Unión recta PVC (rectángulo compacto, aspect ~1.73, solidity ~0.98)
    if union_cm is not None:
        uu, uv = mapper.world_cm_to_pixel(union_cm[0], union_cm[1])
        half_w, half_h = 26, 15
        p1 = (int(round(uu - half_w)), int(round(uv - half_h)))
        p2 = (int(round(uu + half_w)), int(round(uv + half_h)))
        cv2.rectangle(frame, p1, p2, (234, 236, 240), -1)
        cv2.rectangle(frame, p1, p2, (188, 192, 198), 2)

    # 3) Conexión Tee PVC (polígono en T con 2 escotes interiores, solidity ~0.64)
    if tee_cm is not None:
        tu, tv = mapper.world_cm_to_pixel(tee_cm[0], tee_cm[1])
        t_poly = np.array([
            [-32.0, -10.0],
            [32.0, -10.0],
            [32.0, 10.0],
            [10.0, 10.0],
            [10.0, 34.0],
            [-10.0, 34.0],
            [-10.0, 10.0],
            [-32.0, 10.0],
        ], dtype=np.float32)
        mt = cv2.moments(t_poly)
        tcx = mt['m10'] / mt['m00']
        tcy = mt['m01'] / mt['m00']
        t_poly_shifted = np.round(t_poly - np.array([tcx, tcy]) + np.array([tu, tv])).astype(np.int32)
        cv2.fillPoly(frame, [t_poly_shifted], (233, 234, 238))
        cv2.polylines(frame, [t_poly_shifted], isClosed=True, color=(190, 195, 200), thickness=2)

    # 4) Tubo de PVC vertical (sección circular vista desde arriba, alta solidez ~0.98 y circularidad ~0.90)
    if tubo_cm is not None:
        tubo_u, tubo_v = mapper.world_cm_to_pixel(tubo_cm[0], tubo_cm[1])
        cv2.circle(frame, (int(round(tubo_u)), int(round(tubo_v))), 22, (235, 238, 242), -1)
        cv2.circle(frame, (int(round(tubo_u)), int(round(tubo_v))), 22, (185, 190, 195), 2)

    return frame


def draw_pvc_overlays(
    frame_bgr: np.ndarray,
    detections: Sequence[PvcDetection],
    mapper: HomographyMapper,
    status_text: str = '',
    fixture_tubo_cm: Optional[Tuple[float, float]] = None,
    hsv_mask: Optional[np.ndarray] = None,
    view_mode: str = 'rgb',
    ignored_bases: Sequence[Tuple[float, float, float]] = (),
) -> np.ndarray:
    """Dibuja ROI, retícula, bases blancas ignoradas, fixture del Motoman MH6 y detecciones."""
    mode = view_mode.lower().strip()
    if mode == 'mask' and hsv_mask is not None:
        canvas = cv2.cvtColor(hsv_mask, cv2.COLOR_GRAY2BGR)
    else:
        canvas = frame_bgr.copy()

    cu, cv = int(round(mapper.px_center_u)), int(round(mapper.px_center_v))

    # Círculo ROI del espacio de trabajo
    if mapper.roi_radius_px > 0:
        cv2.circle(canvas, (cu, cv), int(round(mapper.roi_radius_px)), (90, 160, 220), 2)

    # Bases circulares blancas ignoradas (visualización tenue de exclusión)
    for bx, by, brad in ignored_bases:
        bi, bj, br = int(round(bx)), int(round(by)), int(round(brad))
        cv2.circle(canvas, (bi, bj), br, (150, 155, 165), 1, cv2.LINE_AA)
        cv2.putText(
            canvas,
            'BASE BLANCA (IGNORADA)',
            (max(6, bi - 82), min(canvas.shape[0] - 8, bj + br - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.38,
            (170, 175, 185),
            1,
            cv2.LINE_AA,
        )

    # Retícula central calibrada
    cv2.line(canvas, (cu - 14, cv), (cu + 14, cv), (220, 220, 220), 1)
    cv2.line(canvas, (cu, cv - 14), (cu, cv + 14), (220, 220, 220), 1)
    cv2.circle(canvas, (cu, cv), 3, (0, 255, 255), -1)

    # Marca de fixture del Motoman MH6 (donde se asume tubo PVC 1/2" posicionado)
    if fixture_tubo_cm is not None:
        fu, fv = mapper.world_cm_to_pixel(fixture_tubo_cm[0], fixture_tubo_cm[1])
        fi, fj = int(round(fu)), int(round(fv))
        cv2.circle(canvas, (fi, fj), 28, (255, 200, 40), 1, cv2.LINE_AA)
        cv2.drawMarker(canvas, (fi, fj), (255, 200, 40), cv2.MARKER_CROSS, 14, 1)
        cv2.putText(
            canvas,
            'FIXTURE MH6',
            (max(4, fi - 42), min(canvas.shape[0] - 8, fj + 42)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.40,
            (255, 200, 40),
            1,
            cv2.LINE_AA,
        )

    palette = {
        'codo_pvc': (0, 165, 255),     # Naranja
        'union_pvc': (255, 190, 60),   # Azul celeste
        'tee_pvc': (220, 110, 255),    # Magenta
        'tubo_pvc': (60, 220, 80),     # Verde
        'incierta': (50, 70, 245),     # Rojo alerta
    }
    tag_names = {
        'codo_pvc': 'CODO PVC',
        'union_pvc': 'UNION PVC',
        'tee_pvc': 'TEE PVC',
        'tubo_pvc': 'TUBO PVC',
        'incierta': 'INCIERTA',
    }

    for det in detections:
        color = palette.get(det.label, (255, 255, 0))
        x1, y1, x2, y2 = det.bbox
        if det.polygon is not None and len(det.polygon) >= 3:
            poly = np.array(det.polygon, dtype=np.int32).reshape((-1, 1, 2))
            cv2.polylines(canvas, [poly], isClosed=True, color=color, thickness=2, lineType=cv2.LINE_AA)
        else:
            cv2.rectangle(canvas, (x1, y1), (x2, y2), color, 2)

        pu, pv = int(round(det.u)), int(round(det.v))
        rad = math.radians(det.yaw_deg)
        dx = int(round(24.0 * math.cos(rad)))
        dy = int(round(24.0 * math.sin(rad)))
        if det.label == 'tubo_pvc' and det.polygon is not None:
            # Resaltar la punta libre del tubo y su eje de inserción con flecha orientada
            cv2.circle(canvas, (pu, pv), 8, (0, 255, 255), 2, cv2.LINE_AA)
            cv2.circle(canvas, (pu, pv), 4, (0, 0, 255), -1, cv2.LINE_AA)
            cv2.arrowedLine(canvas, (pu, pv), (pu + dx, pv + dy), (0, 255, 255), 2, cv2.LINE_AA, tipLength=0.35)
        elif det.label == 'codo_pvc':
            # Referencia tenue en el centro del bbox (para evidenciar que el objetivo es el vector lateral y NO el centro)
            bcu, bcv = int(round(0.5 * (x1 + x2))), int(round(0.5 * (y1 + y2)))
            cv2.drawMarker(canvas, (bcu, bcv), (130, 140, 155), cv2.MARKER_TILTED_CROSS, 7, 1)
            # Retícula destacada del punto de agarre sobre el tramo recto lateral favorable
            cv2.circle(canvas, (pu, pv), 8, (0, 255, 255), 2, cv2.LINE_AA)
            cv2.circle(canvas, (pu, pv), 4, (0, 0, 255), -1, cv2.LINE_AA)
            cv2.arrowedLine(canvas, (pu, pv), (pu + dx, pv + dy), (0, 255, 255), 2, cv2.LINE_AA, tipLength=0.35)
        else:
            cv2.circle(canvas, (pu, pv), 5, (0, 0, 255), -1)
            cv2.line(canvas, (pu, pv), (pu + dx, pv + dy), color, 2)

        tag = tag_names.get(det.label, det.label.upper())
        text = f'{tag} ({det.confidence:.2f}) X={det.x_cm:.1f} Y={det.y_cm:.1f}'
        txt_x = max(6, min(canvas.shape[1] - 230, int(round(det.u)) - 45 if det.polygon else x1))
        txt_y = max(40, int(round(det.v)) - 14 if det.polygon else y1 - 8)
        cv2.putText(
            canvas,
            text,
            (txt_x, txt_y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.46,
            color,
            2,
            cv2.LINE_AA,
        )

    if mode == 'split' and hsv_mask is not None:
        mask_bgr = cv2.cvtColor(hsv_mask, cv2.COLOR_GRAY2BGR)
        cv2.putText(
            mask_bgr,
            'MASCARA HSV EN VIVO',
            (10, 44),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )
        half_w = canvas.shape[1] // 2
        h = canvas.shape[0]
        left = cv2.resize(canvas, (half_w, h))
        right = cv2.resize(mask_bgr, (canvas.shape[1] - half_w, h))
        canvas = np.hstack([left, right])

    if status_text:
        cv2.rectangle(canvas, (0, 0), (canvas.shape[1], 26), (18, 22, 28), -1)
        cv2.putText(
            canvas,
            status_text,
            (8, 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (235, 242, 252),
            1,
            cv2.LINE_AA,
        )

    return canvas
