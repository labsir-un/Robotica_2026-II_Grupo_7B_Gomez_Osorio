"""Cinemática directa, inversa analítica, límites seguros y trayectorias alineadas con Lab_5.py / UI CI.py."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


NOMBRES_JUNTAS = ('waist', 'shoulder', 'elbow', 'wrist', 'gripper')

# Offsets de calibración de cero medidos en Actividad 5 (Lab_5.py / UI CI.py)
OFFSETS_CERO_DEFAULT: Tuple[float, float, float, float, float] = (0.12, 0.14, 0.20, -0.32, 0.25)


@dataclass(frozen=True)
class RobotGeometry:
    """Longitudes cinemáticas medidas del PhantomX Pincher X100 AX-12A (Lab_5.py)."""

    L1: float = 0.137  # Altura base -> eje del hombro (J2) [m]
    L2: float = 0.105  # Hombro (J2) -> Codo (J3) [m]
    L3: float = 0.105  # Codo (J3) -> Muñeca (J4) [m]
    L4: float = 0.108  # Muñeca (J4) -> TCP punta pinza [m]


@dataclass(frozen=True)
class JointLimits:
    """Límites articulares seguros (alineados con Lab_5.py y margen anti-overload AX-12A ID 2)."""

    waist: Tuple[float, float] = (-125.0, 110.0)
    shoulder: Tuple[float, float] = (-70.0, 52.0)
    elbow: Tuple[float, float] = (-110.0, 115.0)
    wrist: Tuple[float, float] = (-80.0, 82.0)
    gripper: Tuple[float, float] = (-55.0, 55.0)

    def as_dict(self) -> Dict[str, Tuple[float, float]]:
        return {
            'waist': self.waist,
            'shoulder': self.shoulder,
            'elbow': self.elbow,
            'wrist': self.wrist,
            'gripper': self.gripper,
        }

    def check_limits(
        self,
        q_deg: Sequence[float],
    ) -> Tuple[bool, Optional[str], Optional[float], Optional[float], Optional[float]]:
        bounds = (self.waist, self.shoulder, self.elbow, self.wrist, self.gripper)
        for name, val, (lo, hi) in zip(NOMBRES_JUNTAS, q_deg, bounds):
            if val < lo - 1e-6 or val > hi + 1e-6:
                return False, name, float(val), float(lo), float(hi)
        return True, None, None, None, None

    def clamp_all(self, q_deg: Sequence[float]) -> List[float]:
        bounds = (self.waist, self.shoulder, self.elbow, self.wrist, self.gripper)
        return [max(lo, min(hi, float(val))) for val, (lo, hi) in zip(q_deg, bounds)]

    def clamp_gripper(self, deg: float) -> float:
        return max(self.gripper[0], min(self.gripper[1], float(deg)))


def normalize_deg(angle_deg: float) -> float:
    rad = math.radians(angle_deg)
    return math.degrees(math.atan2(math.sin(rad), math.cos(rad)))


def aplicar_offsets_y_revisar(
    posicion_deg: Sequence[float],
    limits: Optional[JointLimits] = None,
    offsets_deg: Optional[Sequence[float]] = None,
    usar_offset: bool = True,
    bloquear: bool = True,
) -> Tuple[Optional[List[float]], str]:
    """Valida límites seguros y aplica corrección de cero exactamente como Lab_5.py / UI CI.py."""
    lim = limits or JointLimits()
    ok, jname, val, lo, hi = lim.check_limits(posicion_deg)
    if not ok:
        if bloquear:
            return None, f'Bloqueado: {jname}={val:.1f}° fuera de [{lo:.0f}°, {hi:.0f}°]'
        base_pos = lim.clamp_all(posicion_deg)
    else:
        base_pos = [float(v) for v in posicion_deg]

    if usar_offset and offsets_deg is not None and len(offsets_deg) == len(base_pos):
        pos_envio = [a + float(e) for a, e in zip(base_pos, offsets_deg)]
        # Recorte mínimo si el offset (~0.3°) roza el límite exacto (igual que UI CI.py)
        pos_envio = lim.clamp_all(pos_envio)
    else:
        pos_envio = base_pos

    return pos_envio, 'OK'


def dh_matrix(a: float, alpha: float, d: float, theta: float) -> np.ndarray:
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array([
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=float)


def forward_kinematics(
    q1_deg: float,
    q2_deg: float,
    q3_deg: float,
    q4_deg: float,
    geom: Optional[RobotGeometry] = None,
) -> Tuple[float, float, float, float]:
    """Cinemática directa (x_m, y_m, z_m, theta_deg) idéntica a Lab_5.py / UI CI.py."""
    g = geom or RobotGeometry()
    q1, q2, q3, q4 = map(math.radians, (q1_deg, q2_deg, q3_deg, q4_deg))
    t1 = dh_matrix(0.0, -math.pi / 2.0, g.L1, q1)
    t2 = dh_matrix(g.L2, 0.0, 0.0, q2 - math.pi / 2.0)
    t3 = dh_matrix(g.L3, 0.0, 0.0, q3)
    t4 = dh_matrix(g.L4, 0.0, 0.0, q4)
    t = t1 @ t2 @ t3 @ t4
    x, y, z = float(t[0, 3]), float(t[1, 3]), float(t[2, 3])
    theta_deg = 90.0 - abs(normalize_deg(q2_deg + q3_deg + q4_deg))
    return x, y, z, theta_deg


@dataclass(frozen=True)
class ZFloorZoneMap:
    """Mapa espacial de piso Z seguro (Z=0 en base del robot): cajas de colores vs base circular blanca."""

    z_min_colored_boxes_cm: float = -2.0       # -20 mm por debajo de la base (cajas de colores / por defecto)
    z_min_white_base_cm: float = -7.0          # -70 mm por debajo de la base (tapa circular blanca)
    white_base_center_cm: Optional[Tuple[float, float]] = (12.7, -0.2)
    white_base_radius_cm: float = 5.1
    white_base_safety_margin_cm: float = 0.8   # margen interior para no golpear cajas vecinas al borde

    def z_min_at_xy(self, x_cm: float, y_cm: float) -> Tuple[float, str]:
        if self.white_base_center_cm is not None:
            eff_r = max(0.0, float(self.white_base_radius_cm) - max(0.0, float(self.white_base_safety_margin_cm)))
            if eff_r > 0.0:
                d = math.hypot(float(x_cm) - float(self.white_base_center_cm[0]), float(y_cm) - float(self.white_base_center_cm[1]))
                if d <= eff_r:
                    return float(self.z_min_white_base_cm), 'base_blanca'
        return float(self.z_min_colored_boxes_cm), 'cajas_colores'


def forward_kinematics_links_3d(
    q1_deg: float,
    q2_deg: float,
    q3_deg: float,
    q4_deg: float,
    geom: Optional[RobotGeometry] = None,
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]:
    """Devuelve coordenadas 3D (x_cm, y_cm, z_cm) de (codo, muñeca, TCP) respecto a la base del robot."""
    g = geom or RobotGeometry()
    q1, q2, q3, q4 = map(math.radians, (q1_deg, q2_deg, q3_deg, q4_deg))
    t1 = dh_matrix(0.0, -math.pi / 2.0, g.L1, q1)
    t2 = t1 @ dh_matrix(g.L2, 0.0, 0.0, q2 - math.pi / 2.0)
    t3 = t2 @ dh_matrix(g.L3, 0.0, 0.0, q3)
    t4 = t3 @ dh_matrix(g.L4, 0.0, 0.0, q4)
    p_codo = (float(t2[0, 3]) * 100.0, float(t2[1, 3]) * 100.0, float(t2[2, 3]) * 100.0)
    p_muneca = (float(t3[0, 3]) * 100.0, float(t3[1, 3]) * 100.0, float(t3[2, 3]) * 100.0)
    p_tcp = (float(t4[0, 3]) * 100.0, float(t4[1, 3]) * 100.0, float(t4[2, 3]) * 100.0)
    return p_codo, p_muneca, p_tcp


def forward_kinematics_links(
    q1_deg: float,
    q2_deg: float,
    q3_deg: float,
    q4_deg: float,
    geom: Optional[RobotGeometry] = None,
) -> Tuple[float, float, float]:
    """Devuelve alturas (z_codo_cm, z_muneca_cm, z_tcp_cm) respecto a la base del robot (Z=0)."""
    p_codo, p_muneca, p_tcp = forward_kinematics_links_3d(q1_deg, q2_deg, q3_deg, q4_deg, geom=geom)
    return p_codo[2], p_muneca[2], p_tcp[2]


def verificar_altura_z_segura(
    q_deg: Sequence[float],
    geom: Optional[RobotGeometry] = None,
    z_min_safe_cm: float = -2.0,
    z_zones: Optional[ZFloorZoneMap] = None,
) -> Tuple[bool, float, str]:
    """Verifica que codo, muñeca y TCP respeten el piso Z seguro (por zona cajas/blanco o uniforme)."""
    g = geom or RobotGeometry()
    p_codo, p_muneca, p_tcp = forward_kinematics_links_3d(q_deg[0], q_deg[1], q_deg[2], q_deg[3], geom=g)
    z_min = min(p_codo[2], p_muneca[2], p_tcp[2])

    for nombre, (lx, ly, lz) in (('TCP', p_tcp), ('muñeca', p_muneca), ('codo', p_codo)):
        if z_zones is not None:
            z_lim, zona = z_zones.z_min_at_xy(lx, ly)
            tag = f' [{zona}]'
        else:
            z_lim = float(z_min_safe_cm)
            tag = ''
        if lz < z_lim - 1e-6:
            return False, round(z_min, 2), f'z_{nombre}={lz:.1f} cm < {z_lim:.1f} cm{tag}'

    return True, round(z_min, 2), 'OK'


def _evaluar_comodidad_ik(
    sol: Dict,
    theta_deg: float,
    x_cm: float,
    y_cm: float,
    z_cm: float,
    geom: RobotGeometry,
    limits: JointLimits,
    q_actual: Optional[Sequence[float]] = None,
    preferred_pitch_deg: float = -85.0,
) -> float:
    """Puntúa soluciones IK (menor es mejor) priorizando aproximación vertical por arriba y bajo torque en shoulder."""
    q = sol['q']
    # 1. Evitar configuraciones invertidas hacia atrás (mantener el brazo al frente)
    dir_pen = 0.0 if sol.get('orientacion') == 'frente' else 80.0

    # 2. Priorizar fuertemente ataque vertical limpio por arriba (evita golpear/volcar el codo de lado)
    pitch_pen = 1.80 * abs(float(theta_deg) - float(preferred_pitch_deg))

    # 3. Proteger el servo AX-12A ID 2 (shoulder) como desempate suave sin sacrificar la verticalidad
    sh_deg = float(q[1])
    shoulder_pen = 0.35 * max(0.0, sh_deg - 25.0) + 0.08 * abs(sh_deg)

    # 4. Margen respecto a topes articulares (sin castigar el uso natural de la muñeca al apuntar hacia abajo)
    bounds = (limits.waist, limits.shoulder, limits.elbow, limits.wrist)
    norm_uses = []
    for val, (lo, hi) in zip(q[:4], bounds):
        mid = 0.5 * (lo + hi)
        half = max(1.0, 0.5 * (hi - lo))
        norm_uses.append(abs(float(val) - mid) / half)
    comfort_pen = 10.0 * max(norm_uses) + 4.0 * (sum(u * u for u in norm_uses) / 4.0)

    # 5. Priorizar codo arriba (mantiene eslabones despejados sobre las cajas y evita choques laterales)
    codo_pen = 0.0 if sol.get('tipo') == 'arriba' else 18.0

    # 6. Continuidad suave respecto a la postura actual
    smooth_pen = 0.0
    if q_actual is not None and len(q_actual) >= 4:
        smooth_pen = 0.03 * sum(abs(float(a) - float(b)) for a, b in zip(q[:4], q_actual[:4]))

    return dir_pen + pitch_pen + shoulder_pen + comfort_pen + codo_pen + smooth_pen


def cinematica_inversa(
    x_m: float,
    y_m: float,
    z_m: float,
    theta_deg: float,
    geom: Optional[RobotGeometry] = None,
    limits: Optional[JointLimits] = None,
    q_actual: Optional[Sequence[float]] = None,
    gripper_deg: float = 50.0,
    modo: str = 'arriba',
    z_min_safe_cm: float = -2.0,
    z_zones: Optional[ZFloorZoneMap] = None,
    preferred_pitch_deg: float = -85.0,
) -> Tuple[Optional[Dict], List[Dict], str]:
    """Cinemática inversa analítica 4-DOF con selección favorable de codo y piso Z por zonas."""
    g = geom or RobotGeometry()
    lim = limits or JointLimits()
    x_cm, y_cm, z_cm = float(x_m) * 100.0, float(y_m) * 100.0, float(z_m) * 100.0
    if z_zones is not None:
        z_floor, zona = z_zones.z_min_at_xy(x_cm, y_cm)
        if z_cm < z_floor - 1e-6:
            return None, [], f'Objetivo bloqueado por piso Z [{zona}]: z={z_cm:.1f} cm < {z_floor:.1f} cm'
    elif z_cm < float(z_min_safe_cm) - 1e-6:
        return None, [], f'Objetivo bloqueado por piso Z seguro: z={z_cm:.1f} cm < {float(z_min_safe_cm):.1f} cm'
    grip_clamped = lim.clamp_gripper(gripper_deg)

    q1_base = math.atan2(y_m, x_m)
    r_mag = math.hypot(x_m, y_m)
    theta = math.radians(theta_deg)

    soluciones: List[Dict] = []

    for direccion, etiqueta_dir in ((+1.0, 'frente'), (-1.0, 'atrás')):
        q1 = q1_base if direccion > 0.0 else q1_base + math.pi
        r_obj = direccion * r_mag
        phi = direccion * ((math.pi / 2.0) - theta)

        r_w = r_obj - g.L4 * math.sin(phi)
        z_w = (z_m - g.L1) - g.L4 * math.cos(phi)

        cos_q3 = (r_w ** 2 + z_w ** 2 - g.L2 ** 2 - g.L3 ** 2) / (2.0 * g.L2 * g.L3)
        if abs(cos_q3) > 1.0:
            continue

        cos_q3 = max(-1.0, min(1.0, cos_q3))
        par: List[Dict] = []
        for signo in (+1.0, -1.0):
            sin_q3 = signo * math.sqrt(max(0.0, 1.0 - cos_q3 ** 2))
            q3 = math.atan2(sin_q3, cos_q3)
            q2 = math.atan2(r_w, z_w) - math.atan2(g.L3 * sin_q3, g.L2 + g.L3 * cos_q3)
            q4 = phi - q2 - q3

            q_deg = [
                normalize_deg(math.degrees(q1)),
                normalize_deg(math.degrees(q2)),
                normalize_deg(math.degrees(q3)),
                normalize_deg(math.degrees(q4)),
                grip_clamped,
            ]
            par.append({
                'q': q_deg,
                'z_codo': g.L1 + g.L2 * math.cos(q2),
                'dir': direccion,
                'orientacion': etiqueta_dir,
            })

        if par[0]['z_codo'] >= par[1]['z_codo']:
            par[0]['tipo'], par[1]['tipo'] = 'arriba', 'abajo'
        else:
            par[0]['tipo'], par[1]['tipo'] = 'abajo', 'arriba'

        soluciones.extend(par)

    if not soluciones:
        return None, [], 'Punto fuera del alcance geométrico'

    validas: List[Dict] = []
    motivos: List[str] = []
    for sol in soluciones:
        ok, junta, val, li, ls = lim.check_limits(sol['q'])
        if not ok:
            sol['valida'] = False
            sol['motivo'] = f'{junta}={val:.1f}° fuera [{li:.0f}, {ls:.0f}]'
            motivos.append(f"{sol['orientacion']}/codo {sol['tipo']}: {sol['motivo']}")
            continue
        ok_z, _, z_msg = verificar_altura_z_segura(sol['q'], geom=g, z_min_safe_cm=z_min_safe_cm, z_zones=z_zones)
        if not ok_z:
            sol['valida'] = False
            sol['motivo'] = f'Colisión Z ({z_msg})'
            motivos.append(f"{sol['orientacion']}/codo {sol['tipo']}: {sol['motivo']}")
            continue
        sol['valida'] = True
        sol['score'] = _evaluar_comodidad_ik(
            sol, theta_deg, x_cm, y_cm, z_cm, g, lim, q_actual=q_actual, preferred_pitch_deg=preferred_pitch_deg
        )
        validas.append(sol)

    if not validas:
        return None, soluciones, ' | '.join(motivos[:2])

    if modo in ('arriba', 'abajo'):
        candidatas = [s for s in validas if s['tipo'] == modo]
        if not candidatas:
            return None, soluciones, f'Sin solución válida con codo {modo}'
        mejor = min(candidatas, key=lambda s: float(s['score']))
        return mejor, soluciones, f"OK (Codo {modo}, brazo hacia {mejor['orientacion']}, pitch={theta_deg:.1f}°)"

    mejor = min(validas, key=lambda s: float(s['score']))
    return mejor, soluciones, f"OK (Auto -> Codo {mejor['tipo']}, brazo hacia {mejor['orientacion']}, pitch={theta_deg:.1f}°)"


def solve_ik_fixed_pitch(
    x_m: float,
    y_m: float,
    z_m: float,
    pitch_deg: float,
    geom: Optional[RobotGeometry] = None,
    limits: Optional[JointLimits] = None,
    q_current: Optional[Sequence[float]] = None,
    gripper_deg: float = 50.0,
    elbow_mode: str = 'arriba',
    z_min_safe_cm: float = -2.0,
    z_zones: Optional[ZFloorZoneMap] = None,
) -> Tuple[Optional[List[float]], str]:
    """Wrapper compatible sobre cinematica_inversa con piso Z por zonas y comodidad de enfoque."""
    mejor, _, info = cinematica_inversa(
        x_m,
        y_m,
        z_m,
        pitch_deg,
        geom=geom,
        limits=limits,
        q_actual=q_current,
        gripper_deg=gripper_deg,
        modo=elbow_mode,
        z_min_safe_cm=z_min_safe_cm,
        z_zones=z_zones,
    )
    if mejor is None:
        return None, info
    return mejor['q'], info


def solve_ik_adaptive(
    x_cm: float,
    y_cm: float,
    z_cm: float,
    geom: Optional[RobotGeometry] = None,
    limits: Optional[JointLimits] = None,
    preferred_pitch_deg: float = -85.0,
    min_pitch_deg: float = -90.0,
    max_pitch_deg: float = -40.0,
    step_deg: float = 5.0,
    q_current: Optional[Sequence[float]] = None,
    gripper_deg: float = 50.0,
    elbow_mode: str = 'arriba',
    z_min_safe_cm: float = -2.0,
    z_zones: Optional[ZFloorZoneMap] = None,
) -> Tuple[Optional[List[float]], Optional[float], str]:
    """Busca globalmente el sentido de codo y ángulo de ataque más cómodos alineados con el vector approach del TCP."""
    if z_zones is not None:
        z_floor, zona = z_zones.z_min_at_xy(x_cm, y_cm)
        if float(z_cm) < z_floor - 1e-6:
            return (
                None,
                None,
                f'Sin solución IK segura para ({x_cm:.1f}, {y_cm:.1f}, {z_cm:.1f}) cm: '
                f'z={float(z_cm):.1f} cm < z_min_safe={z_floor:.1f} cm [{zona}]',
            )
    elif float(z_cm) < float(z_min_safe_cm) - 1e-6:
        return (
            None,
            None,
            f'Sin solución IK segura para ({x_cm:.1f}, {y_cm:.1f}, {z_cm:.1f}) cm: '
            f'z={float(z_cm):.1f} cm < z_min_safe={float(z_min_safe_cm):.1f} cm',
        )

    x_m = float(x_cm) / 100.0
    y_m = float(y_cm) / 100.0
    z_m = float(z_cm) / 100.0

    step = max(1.0, abs(float(step_deg)))
    pitches: List[float] = []
    cur = float(min_pitch_deg)
    while cur <= float(max_pitch_deg) + 1e-6:
        pitches.append(round(cur, 2))
        cur += step

    if preferred_pitch_deg not in pitches and min_pitch_deg <= preferred_pitch_deg <= max_pitch_deg:
        pitches.append(round(float(preferred_pitch_deg), 2))

    pitches.sort(key=lambda p: (abs(p - preferred_pitch_deg), p))

    modes_to_try = [elbow_mode] if elbow_mode == 'auto' else [elbow_mode, 'auto']
    last_reason = 'Sin solución IK'
    for mode in modes_to_try:
        best_choice: Optional[Tuple[float, List[float], float, str]] = None
        for pitch in pitches:
            mejor, _, info = cinematica_inversa(
                x_m,
                y_m,
                z_m,
                pitch,
                geom=geom,
                limits=limits,
                q_actual=q_current,
                gripper_deg=gripper_deg,
                modo=mode,
                z_min_safe_cm=z_min_safe_cm,
                z_zones=z_zones,
                preferred_pitch_deg=preferred_pitch_deg,
            )
            if mejor is not None:
                sc = float(mejor.get('score', 0.0))
                if best_choice is None or sc < best_choice[0]:
                    best_choice = (sc, mejor['q'], pitch, info)
            else:
                last_reason = info
        if best_choice is not None:
            return best_choice[1], best_choice[2], best_choice[3]

    return None, None, f'Sin solución IK segura para ({x_cm:.1f}, {y_cm:.1f}, {z_cm:.1f}) cm: {last_reason}'


def interpolar(q_start: Sequence[float], q_end: Sequence[float], tau: float, metodo: str = 'quintica') -> List[float]:
    """Interpolación articular (lineal, cubica, quintica) idéntica a Lab_5.py."""
    t = max(0.0, min(1.0, float(tau)))
    m = metodo.lower().strip()
    if m == 'lineal':
        s = t
    elif m == 'cubica':
        s = 3.0 * (t ** 2) - 2.0 * (t ** 3)
    else:
        s = 10.0 * (t ** 3) - 15.0 * (t ** 4) + 6.0 * (t ** 5)
    return [float(a) + (float(b) - float(a)) * s for a, b in zip(q_start, q_end)]


def quintic_interpolate(q_start: Sequence[float], q_end: Sequence[float], tau: float) -> List[float]:
    """Interpolación polinómica quíntica (alias compatible)."""
    return interpolar(q_start, q_end, tau, metodo='quintica')


def limitar_paso_articular(
    q_actual: Sequence[float],
    q_objetivo: Sequence[float],
    max_step_deg: float = 4.0,
) -> List[float]:
    """Limita el desplazamiento articular por ciclo para seguimiento visual suave y sin sacudidas."""
    paso_max = max(0.2, float(max_step_deg))
    deltas = [float(b) - float(a) for a, b in zip(q_actual, q_objetivo)]
    mayor = max((abs(d) for d in deltas), default=0.0)
    if mayor <= paso_max or mayor < 1e-9:
        return [float(b) for b in q_objetivo]
    escala = paso_max / mayor
    return [float(a) + d * escala for a, d in zip(q_actual, deltas)]


def validar_trayectoria_segura(
    q_start: Sequence[float],
    q_end: Sequence[float],
    geom: Optional[RobotGeometry] = None,
    limits: Optional[JointLimits] = None,
    offsets_deg: Optional[Sequence[float]] = None,
    usar_offset: bool = True,
    metodo: str = 'quintica',
    muestras: int = 24,
    z_min_safe_cm: float = -2.0,
    z_zones: Optional[ZFloorZoneMap] = None,
) -> Tuple[bool, float, str]:
    """Valida todos los puntos intermedios contra límites articulares y piso seguro Z en codo, muñeca y TCP."""
    g = geom or RobotGeometry()
    lim = limits or JointLimits()
    n = max(4, int(muestras))
    z_min_cm = float('inf')

    for k in range(n + 1):
        tau = k / float(n)
        qk = interpolar(q_start, q_end, tau, metodo=metodo)
        pos_envio, motivo = aplicar_offsets_y_revisar(
            qk,
            limits=lim,
            offsets_deg=offsets_deg,
            usar_offset=usar_offset,
            bloquear=True,
        )
        if pos_envio is None:
            return False, z_min_cm, f'Paso intermedio {k}/{n} fuera de límites: {motivo}'

        ok_z, z_link_min, z_motivo = verificar_altura_z_segura(pos_envio, geom=g, z_min_safe_cm=z_min_safe_cm, z_zones=z_zones)
        if z_link_min < z_min_cm:
            z_min_cm = z_link_min
        if not ok_z:
            return (
                False,
                z_min_cm,
                f'Colisión potencial con mesa en paso {k}/{n}: {z_motivo}',
            )

    return True, round(z_min_cm, 2), 'OK'
