"""Pruebas unitarias para el Filtro de Kalman 2D multi-pieza (estabilidad, rechazo de outliers, coasting y yaw)."""

import math
import numpy as np

from pincher_vision.kalman_tracker import (
    KalmanPoint2D,
    KalmanTrackerConfig,
    PvcKalmanTracker,
)
from pincher_vision.pvc_detector import HomographyMapper, PvcDetection


def _make_det(label: str, u: float, v: float, yaw: float = 0.0, conf: float = 0.85, poly=None) -> PvcDetection:
    return PvcDetection(
        label=label,
        raw_class=f'opencv_{label}',
        confidence=conf,
        u=u,
        v=v,
        x_cm=14.5,
        y_cm=0.0,
        z_cm=6.0 if label != 'tubo_pvc' else 8.5,
        yaw_deg=yaw,
        bbox=(int(u - 20), int(v - 20), int(u + 20), int(v + 20)),
        area_px=2500.0,
        solidity=0.86,
        aspect_ratio=1.2,
        source='opencv',
        circularity=0.60,
        defects_count=1 if label == 'codo_pvc' else 0,
        polygon=poly,
    )


def test_kalman_reduces_measurement_jitter_significantly():
    rng = np.random.default_rng(42)
    mapper = HomographyMapper(px_center_u=274.0, px_center_v=228.0, roi_radius_px=225.0)
    tracker = PvcKalmanTracker(KalmanTrackerConfig(min_hits=3, measurement_noise_px=6.0))

    raw_us, raw_vs = [], []
    kf_us, kf_vs = [], []
    for i in range(40):
        ru = 210.0 + float(rng.normal(0.0, 6.0))
        rv = 260.0 + float(rng.normal(0.0, 6.0))
        raw_us.append(ru)
        raw_vs.append(rv)
        best, _, meta = tracker.step([_make_det('codo_pvc', ru, rv, yaw=12.0)], mapper, dt_override=0.06)
        if i >= 5:
            assert len(best) == 1
            kf_us.append(best[0].u)
            kf_vs.append(best[0].v)

    assert np.std(kf_us) < np.std(raw_us) * 0.55, f'Kalman debe reducir std u: kf={np.std(kf_us):.2f} raw={np.std(raw_us):.2f}'
    assert np.std(kf_vs) < np.std(raw_vs) * 0.55, f'Kalman debe reducir std v: kf={np.std(kf_vs):.2f} raw={np.std(raw_vs):.2f}'
    assert abs(float(np.mean(kf_us)) - 210.0) < 2.0
    assert abs(float(np.mean(kf_vs)) - 260.0) < 2.0


def test_kalman_rejects_transient_false_positive_and_coasts_brief_dropout():
    mapper = HomographyMapper(px_center_u=274.0, px_center_v=228.0, roi_radius_px=225.0)
    tracker = PvcKalmanTracker(KalmanTrackerConfig(min_hits=3, max_missed_frames=4))

    # Confirmar codo real en (175, 280) durante 5 frames
    for _ in range(5):
        best, all_d, _ = tracker.step([_make_det('codo_pvc', 175.0, 280.0, conf=0.82)], mapper, dt_override=0.06)
    assert len(best) == 1 and abs(best[0].u - 175.0) < 2.0

    # Inyectar un falso positivo de 1 solo frame con confianza mayor (0.96) lejos en (360, 214)
    best, all_d, _ = tracker.step(
        [_make_det('codo_pvc', 175.0, 280.0, conf=0.82), _make_det('codo_pvc', 360.0, 214.0, conf=0.96)],
        mapper,
        dt_override=0.06,
    )
    assert len(best) == 1, 'El falso positivo de 1 frame no debe confirmarse ni reemplazar al codo real'
    assert abs(best[0].u - 175.0) < 3.0

    # Oclusión breve de 2 frames -> debe mantenerse por coasting (predicción)
    for _ in range(2):
        best, _, meta = tracker.step([], mapper, dt_override=0.06)
        assert len(best) == 1
        assert meta['tracks'][0]['predicted'] is True
        assert abs(best[0].u - 175.0) < 4.0

    # Tras superar max_missed_frames (5 frames sin detección), la pista debe expirar limpiamente
    for _ in range(4):
        best, _, _ = tracker.step([], mapper, dt_override=0.06)
    assert len(best) == 0


def test_kalman_handles_yaw_wraparound_at_180_degrees():
    mapper = HomographyMapper(px_center_u=274.0, px_center_v=228.0, roi_radius_px=225.0)
    tracker = PvcKalmanTracker(KalmanTrackerConfig(min_hits=2, yaw_alpha=0.35))

    poly = [[480, 190], [635, 190], [635, 225], [480, 225]]
    yaws_in = [178.0, -179.0, 179.0, -178.0, 179.5, -179.5]
    out_yaws = []
    for y in yaws_in:
        best, _, _ = tracker.step([_make_det('tubo_pvc', 240.0, 210.0, yaw=y, poly=poly)], mapper, dt_override=0.06)
        if best:
            out_yaws.append(best[0].yaw_deg)

    assert len(out_yaws) >= 4
    # Todos los ángulos suavizados deben quedar cerca de ±180°, nunca promediados hacia 0°
    assert all(abs(y) > 170.0 for y in out_yaws), f'Discontinuidad en ±180° detectada: {out_yaws}'


def test_kalman_point2d_tracks_moving_target():
    kf = KalmanPoint2D(100.0, 100.0, process_noise_accel=40.0, measurement_noise_px=3.0, velocity_damping=0.95)
    for step in range(1, 20):
        kf.predict(0.05)
        u_meas = 100.0 + step * 3.0
        v_meas = 100.0 - step * 1.5
        kf.update(u_meas, v_meas)
    u_est, v_est = kf.position
    vu, vv = kf.velocity
    assert abs(u_est - (100.0 + 19 * 3.0)) < 4.5
    assert abs(v_est - (100.0 - 19 * 1.5)) < 4.5
    assert vu > 20.0 and vv < -10.0


def test_kalman_snaps_on_elbow_branch_switch_instead_of_averaging_to_bbox_center():
    mapper = HomographyMapper(px_center_u=280.0, px_center_v=205.0, roi_radius_px=225.0)
    tracker = PvcKalmanTracker(KalmanTrackerConfig(enabled=True, min_hits=3, max_gate_px=58.0))

    # Rama A en (372, 279), yaw=34°; Rama B a 90° en (411, 273), yaw=124° (centro vacío en 391, 276)
    for step in range(4):
        det_a = _make_det('codo_pvc', 372.0, 279.0, yaw=34.0)
        best, _, _ = tracker.step([det_a], mapper, dt_override=0.05)
    assert len(best) == 1
    assert math.hypot(best[0].u - 372.0, best[0].v - 279.0) < 2.0

    # Al cambiar de rama (salto de 90° y ~39 px), Kalman debe hacer snap a Rama B sin quedar en el centro vacío
    det_b = _make_det('codo_pvc', 411.0, 273.0, yaw=124.0)
    best_after, _, _ = tracker.step([det_b], mapper, dt_override=0.05)
    assert len(best_after) == 1
    assert math.hypot(best_after[0].u - 411.0, best_after[0].v - 273.0) < 1.5, (
        f'Kalman promedió hacia el centro en vez de hacer snap a la rama lateral: ({best_after[0].u}, {best_after[0].v})'
    )
    assert abs(best_after[0].yaw_deg - 124.0) < 2.0
    assert best_after[0].lateral_vec_world is not None and len(best_after[0].lateral_vec_world) == 2
