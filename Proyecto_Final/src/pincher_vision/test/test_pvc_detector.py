"""Pruebas unitarias para homografía, clasificación de 4 piezas PVC, exclusión de base blanca/pinza y vistas."""

import math

import cv2
import numpy as np

from pincher_vision.pvc_detector import (
    HomographyMapper,
    OpenCvPvcConfig,
    detect_pvc_opencv,
    detect_pvc_opencv_detailed,
    draw_pvc_overlays,
    estimate_arena_center,
    generate_synthetic_pvc_frame,
    map_yolo_class_to_pvc_target,
    verify_assembly_scene,
)


def _draw_realistic_curved_elbow(frame: np.ndarray, center_u: float, center_v: float, color=(248, 248, 250)) -> None:
    """Dibuja un codo PVC 1/2" realista con curva externa (solidez ~0.89-0.91 y 1 escote interior)."""
    pts = np.array([
        [-30, -45],
        [8, -45],
        [24, -36],
        [34, -18],
        [34, 8],
        [20, 26],
        [-10, 42],
        [-30, 12],
        [-6, -2],
        [-22, -22],
    ], dtype=np.float32)
    pts = np.round(pts + np.array([center_u, center_v])).astype(np.int32)
    cv2.fillPoly(frame, [pts], color)


def test_homography_round_trip():
    mapper = HomographyMapper(
        px_center_u=320.0,
        px_center_v=240.0,
        world_center_x_cm=14.5,
        world_center_y_cm=0.0,
    )
    for x_cm, y_cm in [(14.5, 0.0), (13.5, -5.0), (15.5, 5.5), (12.0, 2.5)]:
        u, v = mapper.world_cm_to_pixel(x_cm, y_cm)
        x_back, y_back = mapper.pixel_to_world_cm(u, v)
        assert abs(x_back - x_cm) < 0.05
        assert abs(y_back - y_cm) < 0.05


def test_synthetic_opencv_detects_all_four_pvc_classes():
    mapper = HomographyMapper()
    codo_gt = (13.5, -5.0)
    union_gt = (11.0, -1.0)
    tee_gt = (17.0, -2.5)
    tubo_gt = (14.5, 5.5)

    frame = generate_synthetic_pvc_frame(
        mapper,
        codo_cm=codo_gt,
        tubo_cm=tubo_gt,
        union_cm=union_gt,
        tee_cm=tee_gt,
    )
    best, all_dets, mask = detect_pvc_opencv_detailed(frame, mapper, OpenCvPvcConfig())

    by_label = {d.label: d for d in best}
    assert 'codo_pvc' in by_label, f'No se detectó codo_pvc: {all_dets}'
    assert 'union_pvc' in by_label, f'No se detectó union_pvc: {all_dets}'
    assert 'tee_pvc' in by_label, f'No se detectó tee_pvc: {all_dets}'
    assert 'tubo_pvc' in by_label, f'No se detectó tubo_pvc: {all_dets}'

    assert math.hypot(by_label['codo_pvc'].x_cm - codo_gt[0], by_label['codo_pvc'].y_cm - codo_gt[1]) < 2.2
    assert math.hypot(by_label['union_pvc'].x_cm - union_gt[0], by_label['union_pvc'].y_cm - union_gt[1]) < 1.0
    assert math.hypot(by_label['tee_pvc'].x_cm - tee_gt[0], by_label['tee_pvc'].y_cm - tee_gt[1]) < 1.0
    assert math.hypot(by_label['tubo_pvc'].x_cm - tubo_gt[0], by_label['tubo_pvc'].y_cm - tubo_gt[1]) < 1.0

    verif = verify_assembly_scene(all_dets, 'E2', tubo_gt)
    assert verif['decision'] == 'APROBADO'

    for vmode in ('rgb', 'mask', 'split'):
        overlay = draw_pvc_overlays(
            frame,
            all_dets,
            mapper,
            status_text='TEST',
            fixture_tubo_cm=tubo_gt,
            hsv_mask=mask,
            view_mode=vmode,
            ignored_bases=[(320.0, 355.0, 108.0)],
        )
        assert overlay.shape == frame.shape


def test_legacy_two_piece_detection_remains_compatible():
    mapper = HomographyMapper()
    frame = generate_synthetic_pvc_frame(mapper, codo_cm=(13.5, -5.0), tubo_cm=(14.5, 5.5))
    detections = detect_pvc_opencv(frame, mapper, OpenCvPvcConfig())
    labels = {d.label for d in detections}
    assert 'codo_pvc' in labels
    assert 'tubo_pvc' in labels


def test_ignores_large_white_circular_base_and_gripper_border():
    mapper = HomographyMapper()
    frame = np.full((480, 640, 3), (20, 22, 26), dtype=np.uint8)

    # Espuma verde donde descansa el codo real
    cv2.rectangle(frame, (120, 90), (290, 250), (165, 205, 138), -1)
    # Codo curvo realista (solidez ~0.89-0.91, 1 escote)
    codo_gt = (11.5, -4.5)
    cu, cv_p = mapper.world_cm_to_pixel(codo_gt[0], codo_gt[1])
    _draw_realistic_curved_elbow(frame, cu, cv_p, color=(250, 250, 252))

    # Base circular blanca grande (~216 px diámetro, > 36,000 px²)
    cv2.circle(frame, (325, 355), 108, (250, 215, 232), -1)

    # Dedos grisáceos de la pinza entrando desde el borde inferior sobre la base blanca
    cv2.rectangle(frame, (260, 360), (298, 479), (185, 152, 178), -1)
    cv2.rectangle(frame, (362, 360), (400, 479), (170, 140, 162), -1)
    cv2.rectangle(frame, (240, 445), (420, 479), (35, 35, 38), -1)

    meta = {}
    best, all_dets, _ = detect_pvc_opencv_detailed(frame, mapper, OpenCvPvcConfig(), out_meta=meta)
    by_label = {d.label: d for d in best}

    assert 'codo_pvc' in by_label, f'Debe detectar el codo curvo realista: {all_dets}'
    assert 'tubo_pvc' not in by_label, f'No debe confundir base blanca ni pinza con tubo_pvc: {all_dets}'
    assert sum(1 for d in all_dets if d.label == 'incierta') == 0, f'No debe generar inciertas por base/pinza: {all_dets}'
    assert len(meta.get('ignored_bases', [])) == 1


def test_detects_white_elbow_on_white_circular_base():
    mapper = HomographyMapper()
    frame = np.full((480, 640, 3), (20, 22, 26), dtype=np.uint8)

    # Base circular blanca con ligero tinte frío (igual que la base real de laboratorio)
    disk_center = (290, 185)
    cv2.circle(frame, disk_center, 108, (228, 200, 184), -1)

    # Sombra proyectada a la izquierda + codo PVC blanco más puro sobre el disco blanco
    codo_gt = (11.5, -1.5)
    cu, cv_p = mapper.world_cm_to_pixel(codo_gt[0], codo_gt[1])
    _draw_realistic_curved_elbow(frame, cu - 12, cv_p + 10, color=(135, 122, 118))
    _draw_realistic_curved_elbow(frame, cu, cv_p, color=(248, 240, 236))

    meta = {}
    best, all_dets, _ = detect_pvc_opencv_detailed(frame, mapper, OpenCvPvcConfig(), out_meta=meta)
    by_label = {d.label: d for d in best}

    assert len(meta.get('ignored_bases', [])) == 1
    assert 'codo_pvc' in by_label, f'Debe detectar codo blanco apoyado sobre base blanca: {all_dets}'
    assert 'tubo_pvc' not in by_label, f'No debe clasificar base blanca como tubo_pvc: {all_dets}'
    assert math.hypot(by_label['codo_pvc'].x_cm - codo_gt[0], by_label['codo_pvc'].y_cm - codo_gt[1]) < 2.5


def test_background_reference_subtraction_isolates_elbow_on_white_base():
    mapper = HomographyMapper()
    bg = np.full((480, 640, 3), (20, 22, 26), dtype=np.uint8)
    cv2.circle(bg, (300, 220), 108, (220, 195, 180), -1)

    cur = bg.copy()
    codo_gt = (13.5, -1.0)
    cu, cv_p = mapper.world_cm_to_pixel(codo_gt[0], codo_gt[1])
    _draw_realistic_curved_elbow(cur, cu, cv_p, color=(252, 250, 248))

    meta = {}
    best, all_dets, _ = detect_pvc_opencv_detailed(cur, mapper, OpenCvPvcConfig(), background_bgr=bg, out_meta=meta)
    by_label = {d.label: d for d in best}

    assert 'codo_pvc' in by_label, f'Con fondo fijo debe detectar codo sobre base blanca: {all_dets}'
    assert 'tubo_pvc' not in by_label
    assert math.hypot(by_label['codo_pvc'].x_cm - codo_gt[0], by_label['codo_pvc'].y_cm - codo_gt[1]) < 2.2


def test_detects_elbow_touching_white_base_rim():
    mapper = HomographyMapper()
    frame = np.full((480, 640, 3), (20, 22, 26), dtype=np.uint8)

    # Espuma azul y base circular blanca de ~106 px de radio
    cv2.rectangle(frame, (20, 210), (270, 410), (220, 75, 55), -1)
    cv2.circle(frame, (275, 166), 106, (232, 218, 210), -1)

    # Codo PVC real sobre la espuma azul tocando directamente el borde inferior-izquierdo del disco blanco
    _draw_realistic_curved_elbow(frame, 185.0, 268.0, color=(250, 248, 248))

    meta = {}
    best, all_dets, _ = detect_pvc_opencv_detailed(frame, mapper, OpenCvPvcConfig(), out_meta=meta)
    by_label = {d.label: d for d in best}

    assert len(meta.get('ignored_bases', [])) == 1, f'Debe aislar el disco blanco aunque el codo toque el borde: {meta}'
    assert 'codo_pvc' in by_label, f'Debe despegar y detectar el codo tocando el borde: {all_dets}'
    assert 'tubo_pvc' not in by_label, f'No debe confundir el disco ni el borde con tubo_pvc: {all_dets}'
    assert sum(1 for d in all_dets if d.label == 'incierta') == 0


def test_detects_edge_entering_pvc_pipe_from_right_and_bottom():
    mapper = HomographyMapper()

    # Sub-caso A: tubo PVC recto entrando desde el borde DERECHO + codo sobre base blanca
    frame_r = np.full((480, 640, 3), (20, 22, 26), dtype=np.uint8)
    cv2.circle(frame_r, (280, 175), 106, (228, 200, 184), -1)
    cu, cv_p = mapper.world_cm_to_pixel(11.5, -1.5)
    _draw_realistic_curved_elbow(frame_r, cu - 12, cv_p + 10, color=(135, 122, 118))
    _draw_realistic_curved_elbow(frame_r, cu, cv_p, color=(248, 240, 236))
    cv2.rectangle(frame_r, (455, 220), (639, 258), (242, 232, 224), -1)

    best_r, all_r, _ = detect_pvc_opencv_detailed(frame_r, mapper, OpenCvPvcConfig())
    by_r = {d.label: d for d in best_r}
    assert 'codo_pvc' in by_r, f'Debe detectar codo sobre base blanca junto con tubo: {all_r}'
    assert 'tubo_pvc' in by_r, f'Debe detectar tubo recto entrando por la derecha: {all_r}'
    assert 455.0 <= by_r['tubo_pvc'].u <= 485.0, f'El punto del tubo debe estar en la boca libre: {by_r["tubo_pvc"]}'
    assert sum(1 for d in all_r if d.label == 'incierta') == 0

    # Sub-caso B: tubo PVC recto entrando desde el borde INFERIOR
    frame_b = np.full((480, 640, 3), (20, 22, 26), dtype=np.uint8)
    cv2.rectangle(frame_b, (315, 315), (355, 479), (240, 232, 225), -1)

    best_b, all_b, _ = detect_pvc_opencv_detailed(frame_b, mapper, OpenCvPvcConfig())
    by_b = {d.label: d for d in best_b}
    assert 'tubo_pvc' in by_b, f'Debe detectar tubo recto entrando por abajo: {all_b}'
    assert 315.0 <= by_b['tubo_pvc'].v <= 345.0, f'El punto del tubo debe estar en la boca superior libre: {by_b["tubo_pvc"]}'


def test_edge_pipe_extending_over_white_base_does_not_spawn_fake_elbow():
    mapper = HomographyMapper(px_center_u=274.0, px_center_v=228.0, roi_radius_px=225.0)
    frame = np.full((480, 640, 3), (20, 22, 26), dtype=np.uint8)
    # 4 cajas de colores + base circular blanca centradas en u~274, v~228
    cv2.rectangle(frame, (0, 0), (165, 110), (70, 200, 210), -1)
    cv2.rectangle(frame, (385, 0), (565, 125), (85, 105, 225), -1)
    cv2.rectangle(frame, (10, 200), (265, 420), (220, 75, 55), -1)
    cv2.rectangle(frame, (275, 210), (545, 430), (130, 195, 115), -1)
    cv2.circle(frame, (275, 166), 106, (226, 206, 194), -1)

    # Codo real sobre espuma azul tocando borde del disco
    _draw_realistic_curved_elbow(frame, 185.0, 268.0, color=(250, 248, 248))

    # Tubo PVC recto desde la derecha que invade la base circular blanca hasta u=298
    cv2.rectangle(frame, (298, 206), (639, 216), (135, 125, 120), -1)
    cv2.rectangle(frame, (298, 168), (639, 206), (246, 240, 236), -1)
    cv2.rectangle(frame, (298, 168), (305, 206), (170, 165, 162), -1)

    meta = {}
    best, all_dets, _ = detect_pvc_opencv_detailed(frame, mapper, OpenCvPvcConfig(), out_meta=meta)
    codos = [d for d in all_dets if d.label == 'codo_pvc']
    tubos = [d for d in all_dets if d.label == 'tubo_pvc']

    assert len(meta.get('ignored_bases', [])) == 1
    assert len(codos) == 1, f'No debe duplicar codo sobre la punta del tubo: {all_dets}'
    assert codos[0].u < 230.0, f'El codo detectado debe ser el real en la espuma azul: {codos[0]}'
    assert len(tubos) == 1, f'Debe detectar 1 tubo extendido sobre la base blanca: {all_dets}'
    assert 295.0 <= tubos[0].u <= 330.0, f'La punta del tubo debe extenderse sobre el disco blanco: {tubos[0]}'
    assert sum(1 for d in all_dets if d.label == 'incierta') == 0

    ctr = estimate_arena_center(frame, meta['ignored_bases'])
    assert ctr is not None
    assert 255.0 <= ctr[0] <= 290.0 and 205.0 <= ctr[1] <= 255.0, f'Centro de arena inesperado: {ctr}'


def test_diagonal_edge_pipe_crossing_white_base_with_shadow_and_touching_elbow():
    mapper = HomographyMapper(px_center_u=274.0, px_center_v=228.0, roi_radius_px=225.0)
    frame = np.full((480, 640, 3), (20, 22, 26), dtype=np.uint8)

    # 4 cajas de colores + base circular blanca
    cv2.rectangle(frame, (0, 0), (165, 110), (70, 200, 210), -1)
    cv2.rectangle(frame, (385, 0), (565, 125), (85, 105, 225), -1)
    cv2.rectangle(frame, (10, 200), (265, 420), (220, 75, 55), -1)
    cv2.rectangle(frame, (275, 210), (545, 430), (130, 195, 115), -1)
    cv2.circle(frame, (275, 166), 106, (215, 195, 185), -1)

    # Codo PVC real sobre la espuma azul tocando el borde inferior-izquierdo del disco blanco
    _draw_realistic_curved_elbow(frame, 182.0, 268.0, color=(250, 248, 248))

    # Sombra oscura proyectada más allá de la boca del tubo sobre el disco blanco
    cv2.line(frame, (270, 182), (218, 232), (140, 130, 125), 32)
    # Tubo PVC recto diagonal entrando desde el borde superior (458, 0) hasta su boca real en (275, 180)
    cv2.line(frame, (458, 0), (275, 180), (246, 242, 238), 32)

    meta = {}
    best, all_dets, _ = detect_pvc_opencv_detailed(frame, mapper, OpenCvPvcConfig(), out_meta=meta)
    codos = [d for d in all_dets if d.label == 'codo_pvc']
    tubos = [d for d in all_dets if d.label == 'tubo_pvc']

    assert len(meta.get('ignored_bases', [])) == 1, f'Debe aislar el disco blanco pese a tubo diagonal y codo: {meta}'
    assert len(codos) == 1, f'Debe detectar solo el codo real en espuma azul: {all_dets}'
    assert codos[0].u < 225.0 and codos[0].v > 235.0, f'Codo inesperado: {codos[0]}'
    assert len(tubos) == 1, f'Debe detectar el tubo diagonal entrando desde el borde superior: {all_dets}'
    assert tubos[0].polygon is not None and len(tubos[0].polygon) == 4
    assert 115.0 <= tubos[0].yaw_deg <= 155.0, f'Ángulo yaw diagonal inesperado: {tubos[0].yaw_deg}'
    assert 255.0 <= tubos[0].u <= 300.0 and 160.0 <= tubos[0].v <= 205.0, (
        f'La boca del tubo debe detenerse en el cuerpo PVC y no seguir la sombra: {tubos[0]}'
    )
    assert sum(1 for d in all_dets if d.label == 'incierta') == 0

    # Centrado de arena funciona con base blanca y también como respaldo solo con cajas de colores
    ctr_full = estimate_arena_center(frame, meta['ignored_bases'])
    ctr_fallback = estimate_arena_center(frame, [])
    assert ctr_full is not None and 255.0 <= ctr_full[0] <= 295.0 and 205.0 <= ctr_full[1] <= 255.0
    assert ctr_fallback is not None and 220.0 <= ctr_fallback[0] <= 330.0 and 200.0 <= ctr_fallback[1] <= 280.0


def test_interior_rotated_pipe_detected_as_rotated_rectangle_with_tip():
    mapper = HomographyMapper(px_center_u=274.0, px_center_v=228.0, roi_radius_px=225.0)
    frame = np.full((480, 640, 3), (20, 22, 26), dtype=np.uint8)

    # Tubo PVC diagonal completamente interior (sin tocar bordes) desde (430, 120) hasta la punta (310, 220)
    cv2.line(frame, (430, 120), (310, 220), (245, 242, 238), 30)

    best, all_dets, _ = detect_pvc_opencv_detailed(frame, mapper, OpenCvPvcConfig())
    tubos = [d for d in all_dets if d.label == 'tubo_pvc']
    assert len(tubos) == 1, f'Debe detectar tubo diagonal interior: {all_dets}'
    t = tubos[0]
    assert t.polygon is not None and len(t.polygon) == 4, f'Debe incluir rectángulo rotado de 4 vértices: {t}'

    # Verificar que el polígono NO es un rectángulo ortogonal alineado a X/Y
    xs = sorted(set(p[0] for p in t.polygon))
    ys = sorted(set(p[1] for p in t.polygon))
    assert len(xs) >= 3 and len(ys) >= 3, f'El rectángulo debe estar rotado, no ortogonal: {t.polygon}'

    # La punta debe apuntar al extremo más cercano al centro (310, 220), no al centroide (370, 170)
    assert math.hypot(t.u - 310.0, t.v - 220.0) < 28.0, f'Punta del tubo incorrecta: ({t.u}, {t.v})'
    assert 120.0 <= t.yaw_deg <= 160.0, f'Yaw de tubo diagonal interior inesperado: {t.yaw_deg}'


def test_yolo_class_mapping_all_four_classes():
    assert map_yolo_class_to_pvc_target('codo_pvc') == 'codo_pvc'
    assert map_yolo_class_to_pvc_target('PVC Elbow 90') == 'codo_pvc'
    assert map_yolo_class_to_pvc_target('union_pvc') == 'union_pvc'
    assert map_yolo_class_to_pvc_target('cople 1/2') == 'union_pvc'
    assert map_yolo_class_to_pvc_target('tee_pvc') == 'tee_pvc'
    assert map_yolo_class_to_pvc_target('pvc-tee') == 'tee_pvc'
    assert map_yolo_class_to_pvc_target('tubo_pvc') == 'tubo_pvc'
    assert map_yolo_class_to_pvc_target('pvc-pipe') == 'tubo_pvc'
    assert map_yolo_class_to_pvc_target('fondo_mesa') is None


def test_use_separate_hsv_runs_without_name_error():
    mapper = HomographyMapper(px_center_u=320.0, px_center_v=240.0, roi_radius_px=220.0)
    frame = generate_synthetic_pvc_frame(
        mapper,
        codo_cm=(13.5, -5.0),
        tubo_cm=(14.5, 5.5),
        union_cm=None,
        tee_cm=None,
    )
    cfg = OpenCvPvcConfig(use_separate_hsv=True)
    best, all_dets, mask = detect_pvc_opencv_detailed(frame, mapper, cfg)
    assert mask.shape == (480, 640)
    assert isinstance(best, list) and isinstance(all_dets, list)


def test_occluded_white_base_still_ignored_without_false_positives():
    mapper = HomographyMapper(px_center_u=280.0, px_center_v=205.0, roi_radius_px=225.0)
    frame = np.full((480, 640, 3), (24, 26, 30), dtype=np.uint8)
    # Disco blanco grande parcialmente cubierto en la zona superior por un brazo/pinza oscura
    cv2.circle(frame, (276, 164), 104, (220, 218, 215), -1)
    cv2.rectangle(frame, (190, 50), (360, 145), (32, 34, 38), -1)
    meta = {}
    _, all_dets, _ = detect_pvc_opencv_detailed(frame, mapper, OpenCvPvcConfig(), out_meta=meta)
    assert len(meta.get('ignored_bases', [])) >= 1, f'La base blanca ocluida debe seguir detectándose: {meta}'
    assert all_dets == [], f'No debe generar falsos positivos por base blanca ocluida: {all_dets}'


def test_elbow_favorable_sense_aligns_within_45_deg_of_base_to_tcp():
    mapper = HomographyMapper(px_center_u=280.0, px_center_v=205.0, roi_radius_px=225.0)
    frame = generate_synthetic_pvc_frame(
        mapper,
        codo_cm=(15.5, -6.5),
        tubo_cm=None,
        union_cm=None,
        tee_cm=None,
    )
    best, _, _ = detect_pvc_opencv_detailed(frame, mapper, OpenCvPvcConfig())
    by_label = {d.label: d for d in best}
    assert 'codo_pvc' in by_label
    codo = by_label['codo_pvc']
    assert codo.approach_align_err_deg is not None
    assert codo.approach_align_err_deg <= 45.0, f'El sentido favorable debe quedar <= 45° del vector base->TCP: {codo}'


def test_grasp_point_is_on_parallel_leg_not_bbox_center_and_pipe_has_world_dir():
    mapper = HomographyMapper(px_center_u=280.0, px_center_v=205.0, roi_radius_px=225.0)
    frame = np.full((480, 640, 3), (20, 22, 26), dtype=np.uint8)
    # Codo PVC en L sobre zona izquierda
    _draw_realistic_curved_elbow(frame, 180, 250)
    # Tubo PVC entrando desde la derecha
    cv2.rectangle(frame, (390, 195), (639, 232), (242, 238, 235), -1)

    best, _, _ = detect_pvc_opencv_detailed(frame, mapper, OpenCvPvcConfig())
    by_label = {d.label: d for d in best}
    assert 'codo_pvc' in by_label and 'tubo_pvc' in by_label

    codo = by_label['codo_pvc']
    bx_ctr = 0.5 * (codo.bbox[0] + codo.bbox[2])
    by_ctr = 0.5 * (codo.bbox[1] + codo.bbox[3])
    # El punto de agarre debe desplazarse fuera del centro del cuadrado hacia el lado paralelo conveniente
    assert math.hypot(codo.u - bx_ctr, codo.v - by_ctr) >= 4.0, (
        f'El punto de agarre sigue en el centro del cuadrado: ({codo.u},{codo.v}) vs bbox_ctr=({bx_ctr},{by_ctr})'
    )
    assert codo.approach_align_err_deg is not None and codo.approach_align_err_deg <= 45.0

    tubo = by_label['tubo_pvc']
    assert tubo.pipe_world_dir is not None and len(tubo.pipe_world_dir) == 2
    assert abs(math.hypot(tubo.pipe_world_dir[0], tubo.pipe_world_dir[1]) - 1.0) < 0.05


def test_known_white_base_memory_blocks_false_positive_under_heavy_arm_occlusion():
    mapper = HomographyMapper(px_center_u=280.0, px_center_v=205.0, roi_radius_px=225.0)
    frame = np.full((480, 640, 3), (24, 26, 30), dtype=np.uint8)
    # Disco blanco cubierto en más del 60% por el brazo negro del robot
    cv2.circle(frame, (278, 170), 102, (226, 224, 222), -1)
    cv2.rectangle(frame, (170, 0), (390, 210), (26, 28, 32), -1)

    meta = {}
    _, all_dets, _ = detect_pvc_opencv_detailed(
        frame,
        mapper,
        OpenCvPvcConfig(),
        out_meta=meta,
        known_white_bases=[(278.0, 170.0, 102.0)],
    )
    assert len(meta.get('ignored_bases', [])) == 1, 'Debe recuperar la base blanca desde memoria bajo oclusión fuerte'
    assert all_dets == [], f'No debe generar falsos positivos por media luna del disco blanco ocluido: {all_dets}'


def test_true_l_fitter_aligns_with_rotated_leg_not_minarearect_diagonal():
    mapper = HomographyMapper(px_center_u=280.0, px_center_v=205.0, roi_radius_px=225.0)
    frame = np.full((480, 640, 3), (20, 22, 26), dtype=np.uint8)

    # Construir un codo PVC en L rotado ~35° (caso donde minAreaRect se inclina ~45° hacia la hipotenusa)
    cx, cy = 445.0, 325.0
    th = math.radians(35.0)
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]], dtype=np.float32)
    leg1 = np.array([[-12, -10], [42, -10], [42, 12], [-12, 12]], dtype=np.float32)
    leg2 = np.array([[-12, -10], [10, -10], [10, 44], [-12, 44]], dtype=np.float32)
    for poly in (leg1, leg2):
        rot = np.round((poly @ R.T) + np.array([cx, cy])).astype(np.int32)
        cv2.fillPoly(frame, [rot], (242, 242, 244))

    best, _, mask = detect_pvc_opencv_detailed(frame, mapper, OpenCvPvcConfig())
    by = {d.label: d for d in best}
    assert 'codo_pvc' in by, f'No detectó codo rotado 35°: {best}'
    codo = by['codo_pvc']
    assert codo.approach_align_err_deg is not None and codo.approach_align_err_deg <= 45.0
    # El punto de agarre debe caer dentro del cuerpo sólido blanco (cresta medial), nunca en fondo negro
    gi, gj = int(round(codo.u)), int(round(codo.v))
    assert mask[gj, gi] > 0, f'El punto de agarre ({gi},{gj}) cayó fuera del codo PVC'
    assert codo.lateral_vec_world is not None and len(codo.lateral_vec_world) == 2
    assert abs(math.hypot(codo.lateral_vec_world[0], codo.lateral_vec_world[1]) - 1.0) < 0.05
    assert codo.bbox_center_world is not None and len(codo.bbox_center_world) == 2


def test_separate_hsv_also_targets_lateral_leg_not_bbox_center():
    mapper = HomographyMapper(px_center_u=280.0, px_center_v=205.0, roi_radius_px=225.0)
    frame = generate_synthetic_pvc_frame(mapper, codo_cm=(18.5, 5.5), tubo_cm=None)
    cfg = OpenCvPvcConfig(use_separate_hsv=True)
    best, _, mask = detect_pvc_opencv_detailed(frame, mapper, cfg)
    codos = [d for d in best if d.label == 'codo_pvc']
    assert codos, 'Debe detectar codo_pvc con use_separate_hsv=True'
    codo = codos[0]
    x1, y1, x2, y2 = codo.bbox
    bcu, bcv = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
    assert math.hypot(codo.u - bcu, codo.v - bcv) >= 5.0, 'No debe apuntar al centro geométrico del bbox'
    assert mask[int(round(codo.v)), int(round(codo.u))] > 0
    assert codo.lateral_vec_world is not None
