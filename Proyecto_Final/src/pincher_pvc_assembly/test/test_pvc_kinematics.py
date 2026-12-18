"""Pruebas unitarias para cinemática Lab_5.py, offsets de cero, límites AX-12A e interpolación."""

import math

from pincher_pvc_assembly.pvc_kinematics import (
    JointLimits,
    OFFSETS_CERO_DEFAULT,
    RobotGeometry,
    ZFloorZoneMap,
    aplicar_offsets_y_revisar,
    cinematica_inversa,
    forward_kinematics,
    interpolar,
    limitar_paso_articular,
    quintic_interpolate,
    solve_ik_adaptive,
    validar_trayectoria_segura,
    verificar_altura_z_segura,
)


def test_ik_workspace_respects_samuel_limits_and_fk_accuracy():
    geom = RobotGeometry(L1=0.137, L2=0.105, L3=0.105, L4=0.108)
    limits = JointLimits()

    test_points_cm = [
        (13.5, -5.0, 6.0, 50.0),
        (13.5, -5.0, 12.0, 50.0),
        (13.5, -5.0, 14.5, 38.0),
        (14.5, 5.5, 15.0, 38.0),
        (14.5, 5.5, 8.5, 38.0),
        (14.5, 5.5, 15.0, 50.0),
        (12.0, 0.0, 6.0, 50.0),
        (16.0, -4.0, 8.5, 38.0),
        (16.0, 4.0, 8.5, 38.0),
    ]

    for x_cm, y_cm, z_cm, grip_deg in test_points_cm:
        q_sol, pitch_used, info = solve_ik_adaptive(
            x_cm,
            y_cm,
            z_cm,
            geom=geom,
            limits=limits,
            gripper_deg=grip_deg,
            elbow_mode='arriba',
        )
        assert q_sol is not None, f'Fallo IK en ({x_cm}, {y_cm}, {z_cm}): {info}'
        assert pitch_used is not None
        ok, jname, val, lo, hi = limits.check_limits(q_sol)
        assert ok, f'Solución violó límite {jname}={val} [{lo}, {hi}]'
        assert abs(q_sol[4] - grip_deg) < 1e-6

        fx, fy, fz, _ = forward_kinematics(q_sol[0], q_sol[1], q_sol[2], q_sol[3], geom=geom)
        err_m = math.sqrt((fx - x_cm / 100.0) ** 2 + (fy - y_cm / 100.0) ** 2 + (fz - z_cm / 100.0) ** 2)
        assert err_m < 0.0015, f'Error FK {err_m*1000:.2f} mm excede 1.5 mm para {(x_cm, y_cm, z_cm)}'


def test_lab5_elbow_classification_and_offsets_cero():
    mejor, todas, detalle = cinematica_inversa(0.20, 0.0, 0.15, -45.0, modo='arriba')
    assert mejor is not None, detalle
    assert mejor['tipo'] == 'arriba'
    assert any(s['tipo'] == 'arriba' for s in todas)

    # Offsets de cero de Actividad 5 (Lab_5.py)
    pos_ok, msg = aplicar_offsets_y_revisar([0.0, 0.0, 0.0, 0.0, 0.0], offsets_deg=OFFSETS_CERO_DEFAULT, usar_offset=True)
    assert pos_ok is not None and msg == 'OK'
    assert all(abs(a - b) < 1e-6 for a, b in zip(pos_ok, OFFSETS_CERO_DEFAULT))

    # Bloqueo estricto si supera el límite seguro anti-overload (shoulder > 45°)
    pos_bad, msg_bad = aplicar_offsets_y_revisar([0.0, 60.0, 0.0, 0.0, 0.0], offsets_deg=OFFSETS_CERO_DEFAULT, bloquear=True)
    assert pos_bad is None
    assert 'Bloqueado' in msg_bad


def test_unreachable_target_returns_none():
    q_sol, pitch_used, reason = solve_ik_adaptive(45.0, 0.0, 40.0)
    assert q_sol is None
    assert pitch_used is None
    assert 'Sin solución IK' in reason


def test_named_poses_and_gripper_values_are_safe():
    limits = JointLimits()
    for pose in (
        [0.0, 0.0, 0.0, 0.0, 50.0],
        [0.0, -55.0, 100.0, 45.0, 50.0],
        [0.0, -30.0, 75.0, 40.0, 50.0],
        [0.0, 0.0, 0.0, 0.0, 38.0],
    ):
        ok, jname, val, lo, hi = limits.check_limits(pose)
        assert ok, f'Pose {pose} fuera de límite {jname}={val} [{lo}, {hi}]'


def test_interpolation_methods_endpoints_and_midpoint():
    q0 = [0.0, 0.0, 0.0, 0.0, 50.0]
    qf = [20.0, -30.0, 80.0, 40.0, 38.0]
    for met in ('lineal', 'cubica', 'quintica'):
        assert interpolar(q0, qf, 0.0, metodo=met) == q0
        assert interpolar(q0, qf, 1.0, metodo=met) == qf
        mid = interpolar(q0, qf, 0.5, metodo=met)
        assert all(abs(m - (a + b) * 0.5) < 1e-6 for m, a, b in zip(mid, q0, qf))
    assert quintic_interpolate(q0, qf, 0.5) == interpolar(q0, qf, 0.5, metodo='quintica')


def test_trajectory_safety_validator_and_tracking_step_limiter():
    geom = RobotGeometry()
    limits = JointLimits()
    q_scan = [0.0, -55.0, 100.0, 45.0, 50.0]
    q_pick, _, info = solve_ik_adaptive(17.0, -4.9, 6.0, geom=geom, limits=limits, gripper_deg=50.0, elbow_mode='arriba')
    assert q_pick is not None, info

    ok, z_min, msg = validar_trayectoria_segura(
        q_scan, q_pick, geom=geom, limits=limits, offsets_deg=OFFSETS_CERO_DEFAULT, usar_offset=True, z_min_safe_cm=3.5
    )
    assert ok, msg
    assert z_min >= 5.5

    # Rechazar trayectoria que viole el límite seguro anti-overload (shoulder > 45°)
    ok_bad, _, msg_bad = validar_trayectoria_segura(
        q_scan, [0.0, 60.0, 0.0, 0.0, 50.0], geom=geom, limits=limits, offsets_deg=OFFSETS_CERO_DEFAULT
    )
    assert not ok_bad
    assert 'fuera de límites' in msg_bad

    # Limitador de paso articular para seguimiento suave
    q_step = limitar_paso_articular([0.0, 0.0, 0.0, 0.0, 50.0], [20.0, -10.0, 40.0, 10.0, 50.0], max_step_deg=4.0)
    assert max(abs(a - b) for a, b in zip(q_step, [0.0, 0.0, 0.0, 0.0, 50.0])) <= 4.0 + 1e-6
    assert abs(q_step[2] - 4.0) < 1e-6 and abs(q_step[0] - 2.0) < 1e-6


def test_evaluar_verificacion_destino_uses_actual_dest_xy():
    from pincher_pvc_assembly.pvc_assembly_node import evaluar_verificacion_destino

    # Tubo detectado en vivo en (12.0, -3.5) cm, distinto al fixture por defecto (14.5, 5.5)
    payload = {
        'all_detections': [
            {'label': 'tubo_pvc', 'x_cm': 12.2, 'y_cm': -3.2, 'confidence': 0.90},
            {'label': 'codo_pvc', 'x_cm': 12.5, 'y_cm': -3.0, 'confidence': 0.88},
        ],
        'verification': {'decision': 'RECHAZADO', 'reason': 'Lejos de fixture estático'},
    }
    res_ok = evaluar_verificacion_destino(payload, 'E2', dest_xy_cm=(12.0, -3.5), tolerance_cm=5.0)
    assert res_ok['decision'] == 'APROBADO', res_ok
    assert res_ok['offset_cm'] is not None and res_ok['offset_cm'] < 1.0

    # Escena vacía -> RECHAZADO
    res_empty = evaluar_verificacion_destino({'all_detections': []}, 'E2', dest_xy_cm=(12.0, -3.5))
    assert res_empty['decision'] == 'RECHAZADO'

    # Escena con pieza incierta fuera de destino -> REPROCESO
    res_unc = evaluar_verificacion_destino(
        {'all_detections': [{'label': 'incierta', 'x_cm': 19.0, 'y_cm': 6.0}]},
        'E2',
        dest_xy_cm=(12.0, -3.5),
    )
    assert res_unc['decision'] == 'REPROCESO'


def test_top_down_approach_covers_real_logged_points_without_shoulder_overload():
    geom = RobotGeometry()
    limits = JointLimits()  # shoulder <= 45° para evitar Overload en AX-12A ID 2
    q_scan = [0.0, -55.0, 100.0, 45.0, 50.0]

    # Todos los puntos reales que antes disparaban Overload en shoulder (>65°) o fuera de rango
    real_points_xy = [
        (17.1, -7.0),
        (16.2, 7.0),
        (19.2, -4.4),
        (19.9, -4.8),
        (19.5, 6.0),
        (13.6, 1.4),
        (8.5, 7.0),
        (7.5, 7.4),
        (16.6, -7.2),
        (14.5, 5.5),
        (12.7, -0.2),
    ]
    for x_cm, y_cm in real_points_xy:
        q_app, _, info_app = solve_ik_adaptive(
            x_cm, y_cm, 13.5, geom=geom, limits=limits, gripper_deg=50.0, elbow_mode='arriba', z_min_safe_cm=3.5
        )
        assert q_app is not None, f'Debe alcanzar approach por arriba en ({x_cm}, {y_cm}): {info_app}'

        # Descenso no invasivo desde arriba (6.5 cm nominal, elevación adaptativa hasta +4 cm si está muy cerca)
        q_pick = None
        for dz in (0.0, 1.0, 2.0, 3.0, 4.0):
            q_try, _, _ = solve_ik_adaptive(
                x_cm, y_cm, 6.5 + dz, geom=geom, limits=limits, q_current=q_app,
                gripper_deg=50.0, elbow_mode='arriba', z_min_safe_cm=3.5
            )
            if q_try is not None:
                q_pick = q_try
                break
        assert q_pick is not None, f'Debe resolver pick por arriba en ({x_cm}, {y_cm})'
        assert q_pick[1] <= 52.0, f'shoulder excede tope anti-overload en ({x_cm}, {y_cm}): {q_pick}'

        ok_s1, z1, m1 = validar_trayectoria_segura(
            q_scan, q_app, geom=geom, limits=limits, offsets_deg=OFFSETS_CERO_DEFAULT, z_min_safe_cm=3.5
        )
        assert ok_s1 and z1 >= 3.5, f'Segmento SCAN->app inseguro en ({x_cm}, {y_cm}): {m1}'
        ok_s2, z2, m2 = validar_trayectoria_segura(
            q_app, q_pick, geom=geom, limits=limits, offsets_deg=OFFSETS_CERO_DEFAULT, z_min_safe_cm=3.5
        )
        assert ok_s2 and z2 >= 3.5, f'Segmento app->pick inseguro en ({x_cm}, {y_cm}): {m2}'

    # Piso Z duro: rechazar cualquier objetivo bajo z_min_safe_cm (3.5 cm)
    q_low, _, reason_low = solve_ik_adaptive(16.0, 0.0, 2.0, geom=geom, limits=limits, z_min_safe_cm=3.5)
    assert q_low is None and 'z_min_safe' in reason_low

    # Piso Z duro en poses directas
    q_dive = [0.0, 45.0, 115.0, 60.0, 50.0]
    ok_dive, z_dive, _ = verificar_altura_z_segura(q_dive, geom=geom, z_min_safe_cm=3.5)
    assert (not ok_dive) or z_dive >= 3.5


def test_two_zone_z_floor_optional_mode_and_coaxial_compatibility():
    geom = RobotGeometry()
    wide_limits = JointLimits(waist=(-140.0, 140.0), shoulder=(-100.0, 105.0), elbow=(-125.0, 125.0))
    zones = ZFloorZoneMap(
        z_min_colored_boxes_cm=-2.0,
        z_min_white_base_cm=-7.0,
        white_base_center_cm=(12.7, -0.2),
        white_base_radius_cm=5.1,
        white_base_safety_margin_cm=0.8,
    )

    # Cajas de colores: mínimo -20 mm (-2.0 cm), bloquea -2.2 cm
    q_box_ok, _, info_box = solve_ik_adaptive(
        14.5, -9.0, -2.0, geom=geom, limits=wide_limits, max_pitch_deg=-25.0, elbow_mode='auto', z_zones=zones
    )
    assert q_box_ok is not None, info_box
    q_box_bad, _, reason_box = solve_ik_adaptive(
        14.5, -9.0, -2.2, geom=geom, limits=wide_limits, max_pitch_deg=-25.0, elbow_mode='auto', z_zones=zones
    )
    assert q_box_bad is None and 'cajas_colores' in reason_box, reason_box

    # Tapa blanca: mínimo -70 mm (-7.0 cm), bloquea -7.2 cm
    q_wb_ok, _, info_wb = solve_ik_adaptive(
        12.7, -0.2, -7.0, geom=geom, limits=wide_limits, max_pitch_deg=-25.0, elbow_mode='auto', z_zones=zones
    )
    assert q_wb_ok is not None, info_wb
    ok_z, _, z_msg = verificar_altura_z_segura(q_wb_ok, geom=geom, z_zones=zones)
    assert ok_z, z_msg

    q_wb_bad, _, reason_wb = solve_ik_adaptive(
        12.7, -0.2, -7.2, geom=geom, limits=wide_limits, max_pitch_deg=-25.0, elbow_mode='auto', z_zones=zones
    )
    assert q_wb_bad is None and 'base_blanca' in reason_wb, reason_wb


def test_vertical_pitch_priority_and_hover_pick_low_lateral_drift():
    geom = RobotGeometry()
    limits = JointLimits()

    for x_cm, y_cm, z_cm, max_p in ((19.0, 0.0, 5.5, -75.0), (21.0, 0.0, 5.5, -70.0), (20.4, 8.2, 5.5, -65.0)):
        q_pick, pitch_pick, info = solve_ik_adaptive(
            x_cm, y_cm, z_cm, geom=geom, limits=limits, preferred_pitch_deg=-85.0, elbow_mode='arriba'
        )
        assert q_pick is not None, info
        assert pitch_pick is not None and pitch_pick <= max_p, (
            f'Debía priorizar ataque vertical (pitch <= {max_p}°) en ({x_cm},{y_cm},{z_cm}), obtuvo {pitch_pick}°'
        )
        assert q_pick[1] <= limits.shoulder[1]

        q_hov, _, info_h = solve_ik_adaptive(
            x_cm, y_cm, z_cm + 3.5, geom=geom, limits=limits, preferred_pitch_deg=pitch_pick, q_current=q_pick, elbow_mode='arriba'
        )
        assert q_hov is not None, info_h
        # Verificar mínima deriva lateral (< 0.8 cm) en el punto medio de hover_pick -> pick
        q_mid = interpolar(q_hov, q_pick, 0.5, metodo='quintica')
        mx, my, _, _ = forward_kinematics(q_mid[0], q_mid[1], q_mid[2], q_mid[3], geom=geom)
        drift_cm = math.hypot(mx * 100.0 - x_cm, my * 100.0 - y_cm)
        assert drift_cm < 0.8, f'Deriva lateral excesiva hover_pick->pick: {drift_cm:.2f} cm en ({x_cm},{y_cm})'
