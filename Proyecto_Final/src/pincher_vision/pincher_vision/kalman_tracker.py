"""Filtro de Kalman 2D (velocidad constante) + asociación multi-pieza y suavizado angular para visión PVC.

Estabiliza las lecturas (u, v, x_cm, y_cm, yaw_deg) de las piezas PVC 1/2" y del centro ROI:
  - Elimina jitter de cámara/iluminación mediante estado [u, v, du, dv] y actualización forma Joseph.
  - Descarta falsos positivos transitorios (p. ej. destellos de 1-2 frames) con confirmación min_hits.
  - Rechaza saltos espurios mediante compuerta Mahalanobis + distancia máxima en píxeles.
  - Mantiene continuidad durante oclusiones breves (coasting) con amortiguamiento de velocidad.
  - Filtra el ángulo yaw_deg en el círculo unitario (cos, sin) evitando discontinuidades en ±180°.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from pincher_vision.pvc_detector import (
    ALL_PVC_LABELS,
    HomographyMapper,
    PvcDetection,
    compute_bbox_center_world,
    compute_lateral_world_vec,
)


@dataclass
class KalmanTrackerConfig:
    """Parámetros del filtro de Kalman multi-pieza PVC."""

    enabled: bool = True
    process_noise_accel: float = 28.0       # Desv. estándar aceleración de proceso [px/s²]
    measurement_noise_px: float = 5.5       # Desv. estándar medición cámara [px]
    velocity_damping: float = 0.85          # Amortiguamiento de velocidad por paso (evita overshoot)
    gate_mahalanobis: float = 4.5           # Umbral chi-cuadrado (2 DOF, ~99.9%)
    max_gate_px: float = 58.0               # Compuerta euclidiana máxima de asociación [px]
    min_hits: int = 3                       # Frames confirmados antes de publicar la pista
    max_missed_frames: int = 6              # Frames máximos en coasting (predicción sin medición)
    yaw_alpha: float = 0.25                 # Factor de suavizado circular (cos/sin) para yaw_deg
    conf_alpha: float = 0.30                # Suavizado exponencial de confianza
    coast_conf_decay: float = 0.92          # Decaimiento de confianza por frame predicho


class KalmanPoint2D:
    """Filtro de Kalman lineal 2D con estado x = [u, v, du, dv]^T y actualización Joseph."""

    def __init__(
        self,
        u0: float,
        v0: float,
        process_noise_accel: float = 28.0,
        measurement_noise_px: float = 5.5,
        velocity_damping: float = 0.85,
    ) -> None:
        self.x = np.array([float(u0), float(v0), 0.0, 0.0], dtype=np.float64)
        r_var = max(1.0, float(measurement_noise_px) ** 2)
        self.P = np.diag([r_var, r_var, 400.0, 400.0]).astype(np.float64)
        self.H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]], dtype=np.float64)
        self.R = np.diag([r_var, r_var]).astype(np.float64)
        self.sigma_a = max(1.0, float(process_noise_accel))
        self.damping = max(0.2, min(1.0, float(velocity_damping)))

    def predict(self, dt: float) -> Tuple[float, float]:
        dt_c = max(0.01, min(0.5, float(dt)))
        F = np.array([
            [1.0, 0.0, dt_c, 0.0],
            [0.0, 1.0, 0.0, dt_c],
            [0.0, 0.0, self.damping, 0.0],
            [0.0, 0.0, 0.0, self.damping],
        ], dtype=np.float64)

        q_var = self.sigma_a ** 2
        dt2 = dt_c * dt_c
        dt3 = dt2 * dt_c * 0.5
        dt4 = dt2 * dt2 * 0.25
        Q = q_var * np.array([
            [dt4, 0.0, dt3, 0.0],
            [0.0, dt4, 0.0, dt3],
            [dt3, 0.0, dt2, 0.0],
            [0.0, dt3, 0.0, dt2],
        ], dtype=np.float64)
        # Piso pequeño en diagonal de posición para evitar colapso de covarianza en objetos estáticos
        Q[0, 0] += 0.35
        Q[1, 1] += 0.35

        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        return float(self.x[0]), float(self.x[1])

    def mahalanobis_distance(self, u: float, v: float) -> float:
        z = np.array([float(u), float(v)], dtype=np.float64)
        y = z - (self.H @ self.x)
        S = self.H @ self.P @ self.H.T + self.R
        try:
            d2 = float(y.T @ np.linalg.solve(S, y))
        except np.linalg.LinAlgError:
            return float('inf')
        return math.sqrt(max(0.0, d2))

    def update(self, u: float, v: float) -> Tuple[float, float]:
        z = np.array([float(u), float(v)], dtype=np.float64)
        y = z - (self.H @ self.x)
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + (K @ y)

        # Forma Joseph para estabilidad numérica (P simétrica definida positiva)
        I_KH = np.eye(4, dtype=np.float64) - (K @ self.H)
        self.P = I_KH @ self.P @ I_KH.T + K @ self.R @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        return float(self.x[0]), float(self.x[1])

    @property
    def position(self) -> Tuple[float, float]:
        return float(self.x[0]), float(self.x[1])

    @property
    def velocity(self) -> Tuple[float, float]:
        return float(self.x[2]), float(self.x[3])

    @property
    def pos_std_px(self) -> float:
        return math.sqrt(max(0.0, 0.5 * (float(self.P[0, 0]) + float(self.P[1, 1]))))


class _PvcTrack:
    """Pista individual gestionada por PvcKalmanTracker."""

    def __init__(self, track_id: int, det: PvcDetection, cfg: KalmanTrackerConfig) -> None:
        self.track_id = int(track_id)
        self.label = det.label
        self.kf = KalmanPoint2D(
            det.u,
            det.v,
            process_noise_accel=cfg.process_noise_accel,
            measurement_noise_px=cfg.measurement_noise_px,
            velocity_damping=cfg.velocity_damping,
        )
        rad = math.radians(det.yaw_deg)
        self.yaw_cos = math.cos(rad)
        self.yaw_sin = math.sin(rad)
        self.confidence = float(det.confidence)
        self.hits = 1
        self.age = 1
        self.missed = 0
        self.last_det = det
        self.last_raw_u = float(det.u)
        self.last_raw_v = float(det.v)
        self.predicted_only = False

    @property
    def yaw_deg(self) -> float:
        return round(math.degrees(math.atan2(self.yaw_sin, self.yaw_cos)), 1)

    def predict(self, dt: float) -> None:
        self.kf.predict(dt)
        self.age += 1
        self.missed += 1
        self.predicted_only = True

    def update(self, det: PvcDetection, cfg: KalmanTrackerConfig) -> None:
        self.last_raw_u = float(det.u)
        self.last_raw_v = float(det.v)

        # Evitar que Kalman promedie entre Rama A y Rama B del codo hacia el centro geométrico vacío del bbox:
        # si la orientación del vector lateral salta > 55° con desplazamiento > 12 px, hacer snap limpio a la rama ganadora.
        rad = math.radians(det.yaw_deg)
        prev_yaw = math.degrees(math.atan2(self.yaw_sin, self.yaw_cos))
        yaw_diff = abs(((det.yaw_deg - prev_yaw + 180.0) % 360.0) - 180.0)
        tu, tv = self.kf.position
        pos_jump = math.hypot(float(det.u) - tu, float(det.v) - tv)
        if det.label == 'codo_pvc' and yaw_diff > 55.0 and pos_jump > 12.0:
            self.kf.x = np.array([float(det.u), float(det.v), 0.0, 0.0], dtype=np.float64)
            r_var = max(1.0, float(cfg.measurement_noise_px) ** 2)
            self.kf.P = np.diag([r_var, r_var, 400.0, 400.0]).astype(np.float64)
            self.yaw_cos, self.yaw_sin = math.cos(rad), math.sin(rad)
        else:
            self.kf.update(det.u, det.v)
            a_y = max(0.05, min(1.0, cfg.yaw_alpha))
            self.yaw_cos = (1.0 - a_y) * self.yaw_cos + a_y * math.cos(rad)
            self.yaw_sin = (1.0 - a_y) * self.yaw_sin + a_y * math.sin(rad)
            norm = math.hypot(self.yaw_cos, self.yaw_sin)
            if norm > 1e-6:
                self.yaw_cos /= norm
                self.yaw_sin /= norm
            else:
                self.yaw_cos, self.yaw_sin = math.cos(rad), math.sin(rad)

        a_c = max(0.05, min(1.0, cfg.conf_alpha))
        self.confidence = (1.0 - a_c) * self.confidence + a_c * float(det.confidence)
        self.last_det = det
        self.hits += 1
        self.missed = 0
        self.predicted_only = False

    def decay_confidence(self, cfg: KalmanTrackerConfig) -> None:
        self.confidence = max(0.10, self.confidence * cfg.coast_conf_decay)

    def to_detection(self, mapper: HomographyMapper) -> PvcDetection:
        fu, fv = self.kf.position
        du = fu - self.last_det.u
        dv = fv - self.last_det.v

        x1, y1, x2, y2 = self.last_det.bbox
        shifted_bbox = (
            int(round(x1 + du)),
            int(round(y1 + dv)),
            int(round(x2 + du)),
            int(round(y2 + dv)),
        )
        shifted_poly = None
        if self.last_det.polygon is not None:
            shifted_poly = [
                [int(round(pt[0] + du)), int(round(pt[1] + dv))]
                for pt in self.last_det.polygon
            ]

        x_cm, y_cm = mapper.pixel_to_world_cm(fu, fv)
        raw_cls = self.last_det.raw_class
        if self.predicted_only and not raw_cls.endswith('_kf_pred'):
            raw_cls = f'{raw_cls}_kf_pred'

        lat_vec = (
            compute_lateral_world_vec(fu, fv, self.yaw_deg, mapper)
            if self.label == 'codo_pvc' else self.last_det.lateral_vec_world
        )
        return replace(
            self.last_det,
            raw_class=raw_cls,
            confidence=round(float(self.confidence), 3),
            u=round(fu, 1),
            v=round(fv, 1),
            x_cm=x_cm,
            y_cm=y_cm,
            yaw_deg=self.yaw_deg,
            bbox=shifted_bbox,
            polygon=shifted_poly,
            lateral_vec_world=lat_vec,
            bbox_center_world=compute_bbox_center_world(shifted_bbox, mapper),
        )

    def metadata(self) -> Dict[str, Any]:
        vu, vv = self.kf.velocity
        return {
            'track_id': self.track_id,
            'label': self.label,
            'hits': self.hits,
            'age': self.age,
            'missed': self.missed,
            'predicted': self.predicted_only,
            'vel_u_px_s': round(vu, 1),
            'vel_v_px_s': round(vv, 1),
            'pos_std_px': round(self.kf.pos_std_px, 2),
            'raw_u': round(self.last_raw_u, 1),
            'raw_v': round(self.last_raw_v, 1),
        }


class PvcKalmanTracker:
    """Rastreador Kalman multi-clase para piezas PVC 1/2\" (codo, unión, tee y tubo)."""

    def __init__(self, config: Optional[KalmanTrackerConfig] = None) -> None:
        self.cfg = config or KalmanTrackerConfig()
        self._tracks: Dict[str, List[_PvcTrack]] = {lbl: [] for lbl in ALL_PVC_LABELS}
        self._next_id = 1
        self._last_ts: Optional[float] = None

    def reset(self) -> None:
        for lbl in ALL_PVC_LABELS:
            self._tracks[lbl].clear()
        self._last_ts = None

    def step(
        self,
        detections: Sequence[PvcDetection],
        mapper: HomographyMapper,
        timestamp_s: Optional[float] = None,
        dt_override: Optional[float] = None,
    ) -> Tuple[List[PvcDetection], List[PvcDetection], Dict[str, Any]]:
        """Ejecuta predicción + asociación + actualización Kalman y devuelve (mejores, todas, meta)."""
        if not self.cfg.enabled:
            best: Dict[str, PvcDetection] = {}
            for d in detections:
                if d.label in ALL_PVC_LABELS:
                    prev = best.get(d.label)
                    if prev is None or d.confidence > prev.confidence:
                        best[d.label] = d
            best_list = [best[k] for k in ALL_PVC_LABELS if k in best]
            return best_list, list(detections), {'enabled': False, 'confirmed_tracks': len(best_list), 'tracks': []}

        if dt_override is not None:
            dt = max(0.01, min(0.5, float(dt_override)))
        elif timestamp_s is not None and self._last_ts is not None:
            dt = max(0.01, min(0.5, float(timestamp_s - self._last_ts)))
        else:
            dt = 0.05
        if timestamp_s is not None:
            self._last_ts = float(timestamp_s)

        # Separar detecciones inciertas (pasan directo sin crear pistas falsas)
        uncertain_dets = [d for d in detections if d.label not in ALL_PVC_LABELS]
        by_label: Dict[str, List[PvcDetection]] = {lbl: [] for lbl in ALL_PVC_LABELS}
        for d in detections:
            if d.label in by_label:
                by_label[d.label].append(d)

        filtered_all: List[PvcDetection] = []
        best_by_label: Dict[str, Tuple[PvcDetection, _PvcTrack]] = {}
        tracks_meta: List[Dict[str, Any]] = []

        for label in ALL_PVC_LABELS:
            tracks = self._tracks[label]
            meas = by_label[label]

            # 1. Predecir todas las pistas activas de esta clase
            for tr in tracks:
                tr.predict(dt)

            # 2. Asociación greedy por menor distancia euclidiana dentro de compuerta Mahalanobis + max_gate_px
            pairs: List[Tuple[float, int, int]] = []
            for ti, tr in enumerate(tracks):
                tu, tv = tr.kf.position
                prev_yaw = math.degrees(math.atan2(tr.yaw_sin, tr.yaw_cos))
                for mi, det in enumerate(meas):
                    euclid = math.hypot(det.u - tu, det.v - tv)
                    if euclid > self.cfg.max_gate_px:
                        continue
                    maha = tr.kf.mahalanobis_distance(det.u, det.v)
                    yaw_diff = abs(((det.yaw_deg - prev_yaw + 180.0) % 360.0) - 180.0)
                    is_elbow_branch_switch = (label == 'codo_pvc' and yaw_diff > 55.0 and euclid > 12.0)
                    if (
                        maha <= self.cfg.gate_mahalanobis
                        or euclid <= (self.cfg.measurement_noise_px * 2.5)
                        or is_elbow_branch_switch
                    ):
                        pairs.append((euclid, ti, mi))

            pairs.sort(key=lambda item: item[0])
            used_t = set()
            used_m = set()
            for _, ti, mi in pairs:
                if ti in used_t or mi in used_m:
                    continue
                tracks[ti].update(meas[mi], self.cfg)
                used_t.add(ti)
                used_m.add(mi)

            # 3. Decaimiento para pistas sin medición en este frame (coasting)
            for ti, tr in enumerate(tracks):
                if ti not in used_t:
                    tr.decay_confidence(self.cfg)

            # 4. Crear nuevas pistas tentativas para mediciones no asociadas
            for mi, det in enumerate(meas):
                if mi not in used_m:
                    tracks.append(_PvcTrack(self._next_id, det, self.cfg))
                    self._next_id += 1

            # 5. Podar pistas vencidas o tentativas que desaparecieron antes de confirmarse
            alive: List[_PvcTrack] = []
            for tr in tracks:
                if tr.hits < self.cfg.min_hits and tr.missed > 1:
                    continue
                if tr.missed > self.cfg.max_missed_frames:
                    continue
                alive.append(tr)
            self._tracks[label] = alive

            # 6. Emitir únicamente pistas confirmadas (hits >= min_hits) dentro del ROI
            for tr in alive:
                if tr.hits < self.cfg.min_hits:
                    continue
                fu, fv = tr.kf.position
                fdet = tr.to_detection(mapper)
                bx1, by1, bx2, by2 = fdet.bbox
                bbox_in_roi = mapper.is_inside_roi(0.5 * (bx1 + bx2), 0.5 * (by1 + by2))
                if not (mapper.is_inside_roi(fu, fv) or bbox_in_roi):
                    continue
                filtered_all.append(fdet)
                tracks_meta.append(tr.metadata())
                prev = best_by_label.get(label)
                # Priorizar pista actualizada (no coasting), mayor historial de estabilidad y confianza
                if prev is None:
                    best_by_label[label] = (fdet, tr)
                else:
                    prev_det, prev_tr = prev
                    score_new = (1.0 if not tr.predicted_only else 0.0, min(tr.hits, 30), fdet.confidence)
                    score_old = (1.0 if not prev_tr.predicted_only else 0.0, min(prev_tr.hits, 30), prev_det.confidence)
                    if score_new > score_old:
                        best_by_label[label] = (fdet, tr)

        filtered_all.extend(uncertain_dets)
        best_list = [best_by_label[k][0] for k in ALL_PVC_LABELS if k in best_by_label]
        meta = {
            'enabled': True,
            'confirmed_tracks': len(tracks_meta),
            'tracks': tracks_meta,
        }
        return best_list, filtered_all, meta
