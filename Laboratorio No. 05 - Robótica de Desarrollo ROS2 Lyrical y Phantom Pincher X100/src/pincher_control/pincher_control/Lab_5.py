import math
import time
import yaml
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
import matplotlib.pyplot as plt
import os

# ==============================================================================
# CONFIGURACIÓN GLOBAL DEL ROBOT (Ajustar L1..L4 con tus medidas de Actividad 3)
# ==============================================================================
NOMBRES_JUNTAS = ['waist', 'shoulder', 'elbow', 'wrist', 'gripper']

DISTANCIA_SEGURA = {
    'waist':    (-125.0, 110.0),
    'shoulder': ( -70.0,  32.0),
    'elbow':    (-110.0, 115.0),
    'wrist':    ( -80.0,  82.0),
    'gripper':  ( -55.0,  40.0),
}

# Longitudes de eslabones en metros (PhantomX Pincher X100)
L1 = 0.137  # Altura desde la base hasta el eje del hombro (J2)
L2 = 0.105  # Hombro (J2) -> Codo (J3)
L3 = 0.105  # Codo (J3) -> Muñeca (J4)
L4 = 0.108  # Muñeca (J4) -> TCP (punta de la pinza)

DIR_SCRIPT = os.path.dirname(os.path.abspath(__file__))

# ==============================================================================
# MONITOR LOCAL Y UTILIDADES BASE
# ==============================================================================
class MonitorLocal(Node):
    def __init__(self):
        super().__init__('monitor_local')
        self.angulos_deg = {}
        self.create_subscription(JointState, '/joint_states', self._guardar, 10)

    def _guardar(self, msg: JointState):
        self.angulos_deg = {
            nombre: math.degrees(rad)
            for nombre, rad in zip(msg.name, msg.position)
        }

    def leer_junta(self, nombre_junta: str = None):
        if nombre_junta is None:
            while not self.angulos_deg and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.1)
            rclpy.spin_once(self, timeout_sec=0.05)
            return self.angulos_deg.copy()
        else:
            while nombre_junta not in self.angulos_deg and rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.1)
            rclpy.spin_once(self, timeout_sec=0.05)
            return self.angulos_deg[nombre_junta]

    def leer_lista_deg(self):
        datos = self.leer_junta()
        return [datos[n] for n in NOMBRES_JUNTAS]


def dentro_de_limites(posicion_deg):
    for nombre, ang in zip(NOMBRES_JUNTAS, posicion_deg):
        lim_inf, lim_sup = DISTANCIA_SEGURA[nombre]
        if ang < lim_inf or ang > lim_sup:
            return False, nombre, ang, lim_inf, lim_sup
    return True, None, None, None, None


def revision(nodo, posicion, bloquear=True):
    """Valida límites seguros. Si bloquear=True impide el envío devolviendo None."""
    msg = JointState()
    msg.header.stamp = nodo.get_clock().now().to_msg()
    msg.name = NOMBRES_JUNTAS.copy()
    pos_final = list(posicion)

    for i, k in enumerate(msg.name):
        lim_inf, lim_sup = DISTANCIA_SEGURA[k]
        if pos_final[i] < lim_inf or pos_final[i] > lim_sup:
            if bloquear:
                print(
                    f"[BLOQUEADO] {k.upper()} = {pos_final[i]:.2f}° fuera de "
                    f"[{lim_inf}°, {lim_sup}°]. No se envía el comando."
                )
                return None
            else:
                nuevo = max(lim_inf, min(lim_sup, pos_final[i]))
                print(
                    f"[AJUSTADO] {k.upper()} fuera de rango ({pos_final[i]:.2f}°), "
                    f"se cambió a {nuevo:.2f}°"
                )
                pos_final[i] = nuevo

    msg.position = [math.radians(g) for g in pos_final]
    return msg


def enviar_posicion(nodo, pub, posicion, err=None, bloquear=True):
    """Valida límites seguros, aplica corrección de cero (opcional) y publica."""
    ok, junta, val, li, ls = dentro_de_limites(posicion)
    if not ok and bloquear:
        print(
            f"[BLOQUEADO] {junta.upper()} = {val:.2f}° fuera de "
            f"[{li}°, {ls}°]. No se envía el comando."
        )
        return None

    if err is not None:
        pos_envio = [a + e for a, e in zip(posicion, err)]
    else:
        pos_envio = list(posicion)

    # Recorte mínimo por si el pequeño offset (~0.3°) hace que un ángulo válido toque el borde
    pos_envio = [
        max(DISTANCIA_SEGURA[n][0], min(DISTANCIA_SEGURA[n][1], v))
        for n, v in zip(NOMBRES_JUNTAS, pos_envio)
    ]

    msg = revision(nodo, pos_envio, bloquear=bloquear)
    if msg is None:
        return None
    pub.publish(msg)
    return msg


def esperar_posicion(monitor, nombres, objetivo_deg, tolerancia=3.0, pausa=1.5, timeout=6.0):
    inicio = time.time()
    while rclpy.ok() and (time.time() - inicio) < timeout:
        rclpy.spin_once(monitor, timeout_sec=0.05)
        if all(
            n in monitor.angulos_deg and abs(obj - monitor.angulos_deg[n]) <= tolerancia
            for n, obj in zip(nombres, objetivo_deg)
        ):
            break

    # Pausa manteniendo actualizada la suscripción
    fin = time.time() + pausa
    while time.time() < fin and rclpy.ok():
        rclpy.spin_once(monitor, timeout_sec=0.05)


def cambiar_torque(nodo, activar: bool):
    """Activa o desactiva el torque mediante el servicio /pincher/torque_enable."""
    cliente = nodo.create_client(SetBool, '/pincher/torque_enable')
    if not cliente.wait_for_service(timeout_sec=1.5):
        print("Servicio /pincher/torque_enable no disponible.")
        return False
    req = SetBool.Request()
    req.data = activar
    futuro = cliente.call_async(req)
    rclpy.spin_until_future_complete(nodo, futuro, timeout_sec=2.0)
    if futuro.result() is not None:
        estado = "ON" if activar else "OFF"
        print(f"Torque {estado}: {futuro.result().message}")
        return futuro.result().success
    return False


def interpolar(q0, qf, tau, metodo='lineal'):
    if metodo == 'lineal':
        s = tau
    elif metodo == 'cubica':
        s = 3 * tau**2 - 2 * tau**3
    elif metodo == 'quintica':
        s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    else:
        raise ValueError("Método no válido")
    return [a + (b - a) * s for a, b in zip(q0, qf)]


def ejecutar_trayectoria(
    nodo, monitor, pub, err, q0, qf,
    T=4.0, dt=0.05, metodo='lineal', esperar_inicio=True
):
    # Acota q0 a límites seguros por si la lectura física inicial tiene una leve deriva
    q0_seguro = [
        max(DISTANCIA_SEGURA[n][0], min(DISTANCIA_SEGURA[n][1], v))
        for n, v in zip(NOMBRES_JUNTAS, q0)
    ]

    if esperar_inicio:
        msg_ini = enviar_posicion(nodo, pub, q0_seguro, err)
        if msg_ini is None:
            return [], {}, {}
        esperar_posicion(monitor, NOMBRES_JUNTAS, q0_seguro)

    tiempos = []
    q_deseada = {n: [] for n in NOMBRES_JUNTAS}
    q_medida = {n: [] for n in NOMBRES_JUNTAS}

    pasos = max(1, int(T / dt))
    t_inicio = time.perf_counter()

    for k in range(pasos + 1):
        t_obj = k * dt
        tau = k / pasos
        q_k = interpolar(q0_seguro, qf, tau, metodo=metodo)

        msg = enviar_posicion(nodo, pub, q_k, err)
        if msg is None:
            print("Trayectoria detenida por seguridad.")
            break

        while (time.perf_counter() - t_inicio) < t_obj + dt:
            rclpy.spin_once(monitor, timeout_sec=0.01)

        t_real = time.perf_counter() - t_inicio
        tiempos.append(t_real)
        for i, n in enumerate(NOMBRES_JUNTAS):
            q_deseada[n].append(q_k[i])
            q_medida[n].append(monitor.angulos_deg.get(n, float('nan')))

    return tiempos, q_deseada, q_medida


# ==============================================================================
# ACTIVIDAD 4: Movimiento individual de articulaciones
# ==============================================================================
def actividad_4(nodo, monitor, pub, err):
    home = [0.0, 0.0, 0.0, 0.0, 0.0]
    pruebas_por_junta = {
        'waist':    [-45.0, 30.0, 60.0],
        'shoulder': [-40.0, -15.0, 20.0],
        'elbow':    [-50.0, 25.0, 60.0],
        'wrist':    [-45.0, 20.0, 45.0],
        'gripper':  [-35.0, 15.0, 30.0],
    }

    enviar_posicion(nodo, pub, home, err)
    esperar_posicion(monitor, NOMBRES_JUNTAS, home)

    while rclpy.ok():
        print("\n--- Actividad 4: Movimiento individual ---")
        print("1. Manual (seleccionar articulación y ángulo)")
        print("2. Secuencia automática (3 posiciones por junta + regreso a 0°)")
        print("3. Regresar a posición de referencia (HOME)")
        print("0. Volver al menú")
        modo = input("Opción: ").strip()

        if modo == '1':
            print("Articulaciones:", ", ".join(NOMBRES_JUNTAS))
            junta = input("Seleccione articulación: ").strip().lower()
            if junta not in NOMBRES_JUNTAS:
                print(f"Articulación '{junta}' no válida.")
                continue
            li, ls = DISTANCIA_SEGURA[junta]
            try:
                angulo = float(input(f"Ángulo en grados para {junta} [{li}° a {ls}°]: "))
            except ValueError:
                print("Valor numérico inválido.")
                continue
            pos = monitor.leer_lista_deg()
            pos[NOMBRES_JUNTAS.index(junta)] = angulo
            if enviar_posicion(nodo, pub, pos, err) is not None:
                esperar_posicion(monitor, NOMBRES_JUNTAS, pos)
                print(f"  {junta} -> deseado: {angulo:.2f}° | medido: {monitor.leer_junta(junta):.2f}°")
        elif modo == '2':
            print("Articulaciones:", ", ".join(NOMBRES_JUNTAS), "| 'todas'")
            eleccion = input("Seleccione articulación: ").strip().lower()
            juntas = NOMBRES_JUNTAS if eleccion == 'todas' else [eleccion]
            for junta in juntas:
                if junta not in pruebas_por_junta:
                    print(f"Articulación '{junta}' no válida.")
                    continue
                idx = NOMBRES_JUNTAS.index(junta)
                print(f"\nProbando {junta.upper()}...")
                for angulo in pruebas_por_junta[junta]:
                    pos = home.copy()
                    pos[idx] = angulo
                    if enviar_posicion(nodo, pub, pos, err) is not None:
                        esperar_posicion(monitor, NOMBRES_JUNTAS, pos)
                        print(f"  {junta} -> deseado: {angulo}° | medido: {monitor.leer_junta(junta):.2f}°")
                enviar_posicion(nodo, pub, home, err)
                esperar_posicion(monitor, NOMBRES_JUNTAS, home)
        elif modo == '3':
            enviar_posicion(nodo, pub, home, err)
            esperar_posicion(monitor, NOMBRES_JUNTAS, home)
        elif modo == '0':
            break


# ==============================================================================
# ACTIVIDAD 5: Calibración de cero y error articular
# ==============================================================================
def correccion_errores(nodo, monitor, pub, posiciones, plot=False):
    errores = {j: [] for j in NOMBRES_JUNTAS}

    for posicion in posiciones:
        msg = enviar_posicion(nodo, pub, posicion, err=None)
        if msg is None:
            continue
        try:
            esperar_posicion(monitor, msg.name, posicion)
            lectura = monitor.leer_junta()
        except KeyboardInterrupt:
            break
        for i, j in enumerate(msg.name):
            error = posicion[i] - float(lectura[j])
            errores[j].append(round(error, 6))

    error_correc = {}
    for articulacion in errores:
        serie = errores[articulacion][1:-1] if len(errores[articulacion]) > 2 else errores[articulacion]
        prom = round(sum(serie) / len(serie), 4)
        err_max = round(max(abs(e) for e in serie), 4)
        error_correc[articulacion] = prom
        print(f"{articulacion.upper():8s} | Error máx: {err_max:.4f}° | Promedio: {prom:+.4f}°")

        if plot:
            fig, ax = plt.subplots()
            bar = ax.bar([f'Posición {i+1}' for i in range(len(serie))], serie)
            ax.bar_label(bar, padding=3)
            margen = (max(serie) - min(serie)) * 0.25 or 0.5
            ax.set_ylim(min(min(serie), 0) - margen, max(max(serie), 0) + margen)
            ax.axhline(y=prom, color="crimson", linestyle="--", linewidth=1.5, label=f"Promedio: {prom:.2f}°")
            ax.axhline(0, color="black", linewidth=1)
            ax.set_title(articulacion.upper())
            ax.set_xlabel("Posiciones")
            ax.set_ylabel("Error (°)")
            ax.legend()
    if plot:
        plt.show()
    return error_correc


# ==============================================================================
# ACTIVIDAD 7: Movimiento simultáneo
# ==============================================================================
def actividad_7(nodo, monitor, pub, err):
    # Nota: Hombro en config 3 ajustado de 35° a 30° por límite seguro de 32°
    posiciones_7 = [
        [  0.0,   0.0,   0.0,   0.0, 0.0],
        [ 25.0,  25.0,  20.0, -20.0, 0.0],
        [-35.0,  30.0, -30.0,  30.0, 0.0],
        [ 85.0, -20.0,  55.0,  25.0, 0.0],
        [ 80.0, -35.0,  55.0, -45.0, 0.0],
    ]

    for w in posiciones_7:
        msg7 = enviar_posicion(nodo, pub, w, err)
        if msg7 is not None:
            esperar_posicion(monitor, msg7.name, w)
            print("Alcanzado:", monitor.leer_junta())


# ==============================================================================
# ACTIVIDAD 8: Movimiento secuencial
# ==============================================================================
def actividad_8(nodo, monitor, pub, err):
    pos_ant =  [-35.0,  30.0, -30.0, 30.0, 0.0]
    pos_busc = [ 85.0, -20.0,  55.0, 25.0, 0.0]
    pos_tr = pos_ant.copy()

    msg_ant = enviar_posicion(nodo, pub, pos_ant, err)
    if msg_ant is None:
        return
    esperar_posicion(monitor, msg_ant.name, pos_ant)

    t0 = time.perf_counter()
    for i, y in enumerate(pos_busc):
        pos_tr[i] = y
        msg_tran = enviar_posicion(nodo, pub, pos_tr, err)
        if msg_tran is not None:
            esperar_posicion(monitor, msg_tran.name, pos_tr)
            print(f"Paso {i+1} ({NOMBRES_JUNTAS[i]}): {monitor.leer_junta()}")
    print(f"Tiempo total secuencial: {time.perf_counter() - t0:.2f} s")


# ==============================================================================
# ACTIVIDAD 9: Interpolación de trayectorias (Lineal vs. Quíntica)
# ==============================================================================
def actividad_9(nodo, monitor, pub, err, posiciones, graficar=True):
    q_ini, q_fin = posiciones[0], posiciones[1]
    t_lin, des_lin, med_lin = ejecutar_trayectoria(nodo, monitor, pub, err, q_ini, q_fin, metodo='lineal')
    t_qui, des_qui, med_qui = ejecutar_trayectoria(nodo, monitor, pub, err, q_ini, q_fin, metodo='quintica')

    if graficar:
        for articulacion in med_lin:
            fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.5), sharey=True)

            datos = (
                med_lin[articulacion] + des_lin[articulacion] +
                med_qui[articulacion] + des_qui[articulacion]
            )
            margen = (max(datos) - min(datos)) * 0.15 or 5.0
            y_lim = (min(datos) - margen, max(datos) + margen)

            ax1.plot(t_lin, med_lin[articulacion], linewidth=1.8, label="Medida")
            ax1.plot(t_lin, des_lin[articulacion], color="tab:orange", linestyle="--", linewidth=1.8, label="Deseada")
            ax1.axhline(0, color="black", linewidth=1)
            ax1.set_ylim(y_lim)
            ax1.set_xlim(0, t_lin[-1])
            ax1.set_title("Interpolación Lineal")
            ax1.set_xlabel("Tiempo (s)")
            ax1.set_ylabel("Posición (°)")
            ax1.legend()

            ax2.plot(t_qui, med_qui[articulacion], color="crimson", linewidth=1.8, label="Medida")
            ax2.plot(t_qui, des_qui[articulacion], color="tab:green", linestyle="--", linewidth=1.8, label="Deseada")
            ax2.axhline(0, color="black", linewidth=1)
            ax2.set_ylim(y_lim)
            ax2.set_xlim(0, t_qui[-1])
            ax2.set_title("Interpolación Quíntica")
            ax2.set_xlabel("Tiempo (s)")
            ax2.legend()

            fig.suptitle(articulacion.upper())
            fig.tight_layout()
        plt.show()


# ==============================================================================
# ACTIVIDAD 10: Trayectoria sinusoidal de una articulación
# ==============================================================================
def actividad_10(nodo, monitor, pub, err, articulacion='waist', q0=0.0, graficar=True):
    idx = NOMBRES_JUNTAS.index(articulacion)
    amplitudes = [20.0, 40.0]    # Grados (dentro de límites seguros)
    frecuencias = [0.2, 0.5]     # Hz
    dt = 0.05

    pruebas = [(A, f) for A in amplitudes for f in frecuencias]
    fig, axes = plt.subplots(2, 2, figsize=(11, 7.5)) if graficar else (None, None)

    print(f"\n--- Actividad 10: Trayectoria sinusoidal en {articulacion.upper()} ---")
    for k, (A, f) in enumerate(pruebas):
        # Llevar a postura base q0
        base = [0.0, 0.0, 0.0, 0.0, 0.0]
        base[idx] = q0
        enviar_posicion(nodo, pub, base, err)
        esperar_posicion(monitor, NOMBRES_JUNTAS, base)

        T = max(6.0, 2.0 / f)  # Al menos 2 ciclos completos
        pasos = int(T / dt)
        tiempos, q_des, q_med = [], [], []
        t_inicio = time.perf_counter()

        for paso in range(pasos + 1):
            t_obj = paso * dt
            angulo = q0 + A * math.sin(2.0 * math.pi * f * t_obj)
            pos = base.copy()
            pos[idx] = angulo

            if enviar_posicion(nodo, pub, pos, err) is None:
                break

            while (time.perf_counter() - t_inicio) < t_obj + dt:
                rclpy.spin_once(monitor, timeout_sec=0.01)

            tiempos.append(time.perf_counter() - t_inicio)
            q_des.append(angulo)
            q_med.append(monitor.angulos_deg.get(articulacion, float('nan')))

        errores = [d - m for d, m in zip(q_des, q_med)]
        err_max = max(abs(e) for e in errores)
        rmse = math.sqrt(sum(e**2 for e in errores) / len(errores))
        print(f"Prueba {k+1} | A={A:4.1f}°, f={f:.2f} Hz | Error máx: {err_max:.2f}° | RMSE: {rmse:.2f}°")

        if graficar:
            ax = axes[k // 2][k % 2]
            ax.plot(tiempos, q_med, color="tab:blue", linewidth=1.8, label="Medida")
            ax.plot(tiempos, q_des, color="crimson", linestyle="--", linewidth=1.5, label="Deseada")
            ax.axhline(0, color="black", linewidth=0.8)
            ax.set_title(f"A = {A}°, f = {f} Hz | Máx: {err_max:.2f}° | RMSE: {rmse:.2f}°")
            ax.set_xlabel("Tiempo (s)")
            ax.set_ylabel("Posición (°)")
            ax.legend()

    if graficar:
        fig.suptitle(f"Trayectoria Sinusoidal - {articulacion.upper()}")
        fig.tight_layout()
        plt.show()


# ==============================================================================
# ACTIVIDAD 11: Cinemática directa (Denavit-Hartenberg)
# ==============================================================================
def matriz_dh(a, alpha, d, theta):
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ])


def cinematica_directa(q1_deg, q2_deg, q3_deg, q4_deg):
    """
    Tabla DH estándar para PhantomX Pincher X100 (HOME [0,0,0,0] vertical en +Z):
      i |  a_i | alpha_i | d_i | theta_i
      1 |   0  |  -pi/2  | L1  | q1
      2 |  L2  |    0    |  0  | q2 - pi/2
      3 |  L3  |    0    |  0  | q3
      4 |  L4  |    0    |  0  | q4
    Devuelve (x, y, z [m], roll, pitch, yaw [°], T_total).
    """
    q1, q2, q3, q4 = map(math.radians, [q1_deg, q2_deg, q3_deg, q4_deg])

    T1 = matriz_dh(0.0, -math.pi / 2, L1, q1)
    T2 = matriz_dh(L2,   0.0,         0.0, q2 - math.pi / 2)
    T3 = matriz_dh(L3,   0.0,         0.0, q3)
    T4 = matriz_dh(L4,   0.0,         0.0, q4)

    T = T1 @ T2 @ T3 @ T4
    x, y, z = T[0, 3], T[1, 3], T[2, 3]

    # Extracción de ángulos de Euler ZYX (Roll, Pitch, Yaw)
    R = T[:3, :3]
    pitch = math.atan2(-R[2, 0], math.sqrt(R[0, 0]**2 + R[1, 0]**2))
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = 0.0
        yaw = math.atan2(-R[0, 1], R[1, 1])

    return (
        x, y, z,
        math.degrees(roll), math.degrees(pitch), math.degrees(yaw),
        T
    )


def actividad_11(nodo=None, monitor=None, pub=None, err=None, ejecutar_robot=False):
    posiciones_7 = [
        [  0.0,   0.0,   0.0,   0.0, 0.0],
        [ 25.0,  25.0,  20.0, -20.0, 0.0],
        [-35.0,  30.0, -30.0,  30.0, 0.0],
        [ 85.0, -20.0,  55.0,  25.0, 0.0],
        [ 80.0, -35.0,  55.0, -45.0, 0.0],
    ]

    print("\n--- Actividad 11: Cinemática Directa (Configuraciones Actividad 7) ---")
    print(f"{'Config':^6} | {'x (m)':^8} {'y (m)':^8} {'z (m)':^8} | {'Roll°':^8} {'Pitch°':^8} {'Yaw°':^8}")
    print("-" * 68)

    for idx, q in enumerate(posiciones_7, start=1):
        x, y, z, r, p, yw, _ = cinematica_directa(q[0], q[1], q[2], q[3])
        print(f"{idx:^6} | {x:+8.4f} {y:+8.4f} {z:+8.4f} | {r:+8.2f} {p:+8.2f} {yw:+8.2f}")

        if ejecutar_robot and nodo is not None:
            if enviar_posicion(nodo, pub, q, err) is not None:
                esperar_posicion(monitor, NOMBRES_JUNTAS, q)


# ==============================================================================
# ACTIVIDAD 12: Cinemática inversa
# ==============================================================================
def _normalizar_deg(ang):
    return math.degrees(math.atan2(math.sin(math.radians(ang)), math.cos(math.radians(ang))))


def cinematica_inversa(x, y, z, theta_deg, q_actual=None, gripper_deg=0.0, modo='auto'):
    q1_base = math.atan2(y, x)
    r_mag = math.hypot(x, y)
    theta = math.radians(theta_deg)

    soluciones = []

    # Evalúa tanto base de frente (+1) como brazo inclinado hacia atrás (-1)
    for direccion, etiqueta_dir in ((+1.0, 'frente'), (-1.0, 'atrás')):
        q1 = q1_base if direccion > 0 else q1_base + math.pi
        r_obj = direccion * r_mag
        phi = direccion * ((math.pi / 2.0) - theta)

        r_w = r_obj - L4 * math.sin(phi)
        z_w = (z - L1) - L4 * math.cos(phi)

        cos_q3 = (r_w**2 + z_w**2 - L2**2 - L3**2) / (2.0 * L2 * L3)
        if abs(cos_q3) > 1.0:
            continue

        par = []
        for signo in (+1.0, -1.0):
            sin_q3 = signo * math.sqrt(max(0.0, 1.0 - cos_q3**2))
            q3 = math.atan2(sin_q3, cos_q3)
            q2 = math.atan2(r_w, z_w) - math.atan2(L3 * sin_q3, L2 + L3 * cos_q3)
            q4 = phi - q2 - q3
            q_deg = [
                _normalizar_deg(math.degrees(q1)),
                _normalizar_deg(math.degrees(q2)),
                _normalizar_deg(math.degrees(q3)),
                _normalizar_deg(math.degrees(q4)),
                gripper_deg,
            ]
            par.append({
                'q': q_deg,
                'z_codo': L1 + L2 * math.cos(q2),
                'dir': direccion,
                'orientacion': etiqueta_dir,
            })

        if par[0]['z_codo'] >= par[1]['z_codo']:
            par[0]['tipo'], par[1]['tipo'] = 'arriba', 'abajo'
        else:
            par[0]['tipo'], par[1]['tipo'] = 'abajo', 'arriba'

        soluciones.extend(par)

    if not soluciones:
        return None, [], "Punto fuera del alcance geométrico"

    validas = []
    motivos = []
    for sol in soluciones:
        ok, junta, val, li, ls = dentro_de_limites(sol['q'])
        sol['valida'] = ok
        if ok:
            validas.append(sol)
        else:
            sol['motivo'] = f"{junta}={val:.1f}° fuera [{li:.0f}, {ls:.0f}]"
            motivos.append(f"{sol['orientacion']}/codo {sol['tipo']}: {sol['motivo']}")

    if not validas:
        return None, soluciones, " | ".join(motivos[:2])

    if q_actual is None:
        q_actual = [0.0, 0.0, 0.0, 0.0, gripper_deg]

    if modo in ('arriba', 'abajo'):
        candidatas = [s for s in validas if s['tipo'] == modo]
        if not candidatas:
            return None, soluciones, f"Sin solución válida con codo {modo}"
        mejor = min(candidatas, key=lambda s: sum(abs(a - b) for a, b in zip(s['q'][:4], q_actual[:4])))
        return mejor, soluciones, f"OK (Codo {modo}, brazo hacia {mejor['orientacion']})"

    mejor = min(validas, key=lambda s: sum(abs(a - b) for a, b in zip(s['q'][:4], q_actual[:4])))
    return mejor, soluciones, f"OK (Auto -> Codo {mejor['tipo']}, brazo hacia {mejor['orientacion']})"


def actividad_12(nodo, monitor, pub, err):
    # 5 posiciones cartesianas alcanzables dentro de límites seguros + 1 inalcanzable de verificación
    puntos_prueba = [
        (0.24,  0.00, 0.24,   0.0),
        (0.21,  0.12, 0.25,   0.0),
        (0.18, -0.10, 0.17, -30.0),
        (0.20,  0.00, 0.15, -45.0),
        (0.19,  0.08, 0.22, -15.0),
        (0.55,  0.00, 0.40,   0.0),  # Punto intencionalmente inalcanzable
    ]

    print("\n--- Actividad 12: Cinemática Inversa ---")
    for i, (x, y, z, th) in enumerate(puntos_prueba, start=1):
        q_actual = monitor.leer_lista_deg()
        print(f"\nPunto {i}: x={x:.3f} m, y={y:.3f} m, z={z:.3f} m, theta={th:.1f}°")
        mejor, todas, detalle = cinematica_inversa(x, y, z, th, q_actual=q_actual)

        for s in todas:
            estado = "VÁLIDA" if s['valida'] else f"DESCARTADA ({s['motivo']})"
            ang_txt = [round(v, 2) for v in s['q'][:4]]
            print(f"  {s['orientacion']:6s} / codo {s['tipo']:6s}: {ang_txt} -> {estado}")

        if mejor is not None:
            print(f"  -> Ejecutando {detalle}: {[round(v, 2) for v in mejor['q']]}")
            ejecutar_trayectoria(
                nodo, monitor, pub, err,
                q_actual, mejor['q'], T=2.5, metodo='quintica', esperar_inicio=False
            )
            esperar_posicion(monitor, NOMBRES_JUNTAS, mejor['q'], pausa=1.0)
        else:
            print(f"  -> [NO EJECUTADO] {detalle}")


# ==============================================================================
# ACTIVIDAD 13: Enseñanza y repetición de poses (YAML)
# ==============================================================================
def actividad_13(nodo, monitor, pub, err, archivo_yaml='poses_pincher.yaml'):
    poses = []
    tiempo_transicion = 2.5

    def guardar_yaml():
        datos = {'tiempo_transicion': tiempo_transicion, 'poses': poses}
        with open(archivo_yaml, 'w', encoding='utf-8') as f:
            yaml.safe_dump(datos, f, sort_keys=False, allow_unicode=True)
        print(f"Guardado en {archivo_yaml} ({len(poses)} poses).")

    while True:
        print("\n--- Actividad 13: Enseñanza y Repetición de Poses ---")
        print(f"Poses en memoria: {len(poses)} (mínimo 8) | Tiempo transición: {tiempo_transicion} s")
        print("1. Torque OFF (mover robot manualmente)")
        print("2. Torque ON")
        print("3. Mover robot digitando ángulos")
        print("4. Guardar configuración actual con nombre")
        print("5. Ver poses guardadas")
        print("6. Modificar tiempo de transición")
        print("7. Reproducir poses en orden (Ctrl+C para detener)")
        print("8. Cargar poses desde YAML")
        print("0. Salir")

        op = input("Opción: ").strip()

        if op == '1':
            cambiar_torque(nodo, False)
        elif op == '2':
            cambiar_torque(nodo, True)
        elif op == '3':
            try:
                entrada = input("Ingrese 5 ángulos separados por coma (waist,shoulder,elbow,wrist,gripper): ")
                angulos = [float(v.strip()) for v in entrada.split(',')]
                if len(angulos) == 5:
                    q_act = monitor.leer_lista_deg()
                    ejecutar_trayectoria(
                        nodo, monitor, pub, err,
                        q_act, angulos, T=tiempo_transicion, metodo='quintica', esperar_inicio=False
                    )
            except ValueError:
                print("Formato inválido.")
        elif op == '4':
            nombre = input("Nombre de la pose: ").strip() or f"pose_{len(poses)+1}"
            q_actual = [round(v, 2) for v in monitor.leer_lista_deg()]
            poses.append({'nombre': nombre, 'angulos_deg': q_actual})
            guardar_yaml()
        elif op == '5':
            for idx, p in enumerate(poses, start=1):
                print(f"  {idx}. {p['nombre']}: {p['angulos_deg']}")
        elif op == '6':
            try:
                nuevo_t = float(input("Nuevo tiempo entre poses (segundos, ej. 2.0): "))
                if nuevo_t > 0.2:
                    tiempo_transicion = nuevo_t
                    guardar_yaml()
            except ValueError:
                print("Valor inválido.")
        elif op == '7':
            if not poses:
                print("No hay poses registradas.")
                continue
            cambiar_torque(nodo, True)
            print("Reproduciendo poses... Presione Ctrl+C para detener.")
            try:
                for p in poses:
                    print(f"  -> Yendo a '{p['nombre']}': {p['angulos_deg']}")
                    q_act = monitor.leer_lista_deg()
                    ejecutar_trayectoria(
                        nodo, monitor, pub, err,
                        q_act, p['angulos_deg'],
                        T=tiempo_transicion, metodo='quintica', esperar_inicio=False
                    )
            except KeyboardInterrupt:
                print("\nReproducción detenida por el usuario.")
        elif op == '8':
            try:
                with open(archivo_yaml, 'r', encoding='utf-8') as f:
                    datos = yaml.safe_load(f) or {}
                poses = datos.get('poses', [])
                tiempo_transicion = float(datos.get('tiempo_transicion', 2.5))
                print(f"Cargadas {len(poses)} poses desde {archivo_yaml}.")
            except FileNotFoundError:
                print(f"No existe el archivo {archivo_yaml}.")
        elif op == '0':
            break


# ==============================================================================
# ACTIVIDAD 14: Trazado de una figura (con Cinemática Inversa + Marker en RViz)
# ==============================================================================
def _publicar_marker_trazo(nodo, pub_marker, puntos_xyz):
    marker = Marker()
    marker.header.frame_id = 'world'
    marker.header.stamp = nodo.get_clock().now().to_msg()
    marker.ns = 'trazo_figura'
    marker.id = 0
    marker.type = Marker.LINE_STRIP
    marker.action = Marker.ADD
    marker.scale.x = 0.004
    marker.color.r = 0.9
    marker.color.g = 0.1
    marker.color.b = 0.2
    marker.color.a = 1.0
    marker.points = [Point(x=float(px), y=float(py), z=float(pz)) for px, py, pz in puntos_xyz]
    pub_marker.publish(marker)

def actividad_14(nodo, monitor, pub, err, figura='cuadrado'):
    ruta_yaml = os.path.join(DIR_SCRIPT, 'actividad_14.yaml')
    if not os.path.exists(ruta_yaml):
        print(f"No se encontró el archivo: {ruta_yaml}")
        return

    with open(ruta_yaml, 'r', encoding='utf-8') as f:
        datos = yaml.safe_load(f) or {}

    figuras = datos.get('figuras', {})
    if figura not in figuras:
        print(f"Figura '{figura}' no encontrada en actividad_14.yaml. Disponibles: {list(figuras.keys())}")
        return

    z_dibujo = float(datos.get('z_dibujo', 0.105))
    z_seguro = float(datos.get('z_seguro', 0.145))
    theta_dibujo = float(datos.get('theta_deg', -44.0))
    gripper_marcador = float(datos.get('gripper_deg', -10.0))
    duracion_paso = float(datos.get('duracion_paso', 0.25))

    cfg_fig = figuras[figura]
    pasos_segmento = int(cfg_fig.get('pasos_segmento', 10))
    vertices = [(float(p['x']), float(p['y'])) for p in cfg_fig.get('puntos', [])]
    if len(vertices) < 2:
        print(f"La figura '{figura}' no tiene suficientes puntos en actividad_14.yaml.")
        return

    pub_marker = nodo.create_publisher(Marker, '/pincher/trazo_figura', 10)
    print(f"\n--- Actividad 14: Trazado de '{figura}' desde actividad_14.yaml ---")

    # 1. Aproximación sobre el primer vértice y descenso al plano
    x0, y0 = vertices[0]
    q_act = monitor.leer_lista_deg()
    sol_arriba, _, msg_a = cinematica_inversa(
        x0, y0, z_seguro, theta_dibujo,
        q_actual=q_act, gripper_deg=gripper_marcador, modo='arriba'
    )
    if sol_arriba is None:
        print(f"No se pudo aproximar arriba: {msg_a}")
        return

    sol_inicio, _, msg_i = cinematica_inversa(
        x0, y0, z_dibujo, theta_dibujo,
        q_actual=sol_arriba['q'], gripper_deg=gripper_marcador, modo='arriba'
    )
    if sol_inicio is None:
        print(f"No se pudo bajar al inicio: {msg_i}")
        return

    ejecutar_trayectoria(
        nodo, monitor, pub, err,
        q_act, sol_arriba['q'], T=2.5, metodo='quintica', esperar_inicio=False
    )
    ejecutar_trayectoria(
        nodo, monitor, pub, err,
        sol_arriba['q'], sol_inicio['q'], T=1.5, metodo='quintica', esperar_inicio=False
    )

    # 2. Trazado interpolando entre los puntos leídos del YAML
    q_prev = sol_inicio['q']
    trazo_rviz = [(x0, y0, z_dibujo)]

    for i in range(len(vertices) - 1):
        xa, ya = vertices[i]
        xb, yb = vertices[i + 1]
        for s in range(1, pasos_segmento + 1):
            u = s / pasos_segmento
            xt = xa + (xb - xa) * u
            yt = ya + (yb - ya) * u
            sol, _, msg_p = cinematica_inversa(
                xt, yt, z_dibujo, theta_dibujo,
                q_actual=q_prev, gripper_deg=gripper_marcador, modo='arriba'
            )
            if sol is None:
                print(f"Punto omitido ({xt:.3f}, {yt:.3f}): {msg_p}")
                continue
            ejecutar_trayectoria(
                nodo, monitor, pub, err,
                q_prev, sol['q'], T=duracion_paso, dt=0.05, metodo='lineal', esperar_inicio=False
            )
            q_prev = sol['q']
            trazo_rviz.append((xt, yt, z_dibujo))
            _publicar_marker_trazo(nodo, pub_marker, trazo_rviz)

    # 3. Levantar marcador y regresar a postura segura sin soltarlo
    ejecutar_trayectoria(
        nodo, monitor, pub, err,
        q_prev, sol_arriba['q'], T=1.5, metodo='quintica', esperar_inicio=False
    )
    home_marcador = [0.0, 0.0, 0.0, 0.0, gripper_marcador]
    ejecutar_trayectoria(
        nodo, monitor, pub, err,
        sol_arriba['q'], home_marcador, T=2.5, metodo='quintica', esperar_inicio=False
    )
    print(f"Trazado de '{figura}' finalizado.")



def actividad_15(nodo, monitor, pub, err):
    ruta_yaml = os.path.join(DIR_SCRIPT, 'actividad_15.yaml')
    if not os.path.exists(ruta_yaml):
        print(f"No se encontró el archivo: {ruta_yaml}")
        return

    with open(ruta_yaml, 'r', encoding='utf-8') as f:
        datos = yaml.safe_load(f) or {}

    poses = datos.get('poses', [])
    if not poses:
        print("actividad_15.yaml no contiene poses.")
        return

    tiempo_def = float(datos.get('tiempo_transicion', 2.0))
    metodo_def = datos.get('metodo', 'quintica')
    home = [0.0, 0.0, 0.0, 0.0, 0.0]

    print(f"\n--- Actividad 15: Coreografía desde actividad_15.yaml ({len(poses)} poses) ---")
    enviar_posicion(nodo, pub, home, err)
    esperar_posicion(monitor, NOMBRES_JUNTAS, home, pausa=1.0)

    q_anterior = home
    t_global = time.perf_counter()

    for idx, pose in enumerate(poses, start=1):
        etiqueta = pose.get('nombre', f'Pose {idx}')
        q_destino = [float(v) for v in pose['angulos_deg']]
        duracion = float(pose.get('duracion', tiempo_def))
        metodo = pose.get('metodo', metodo_def)

        transcurrido = time.perf_counter() - t_global
        print(f"[{transcurrido:5.1f} s] ({idx}/{len(poses)}) {etiqueta}")
        ejecutar_trayectoria(
            nodo, monitor, pub, err,
            q_anterior, q_destino,
            T=duracion, dt=0.05, metodo=metodo, esperar_inicio=False
        )
        q_anterior = q_destino

    print(f"Coreografía completada en {time.perf_counter() - t_global:.2f} s.")

# ==============================================================================
# PROGRAMA PRINCIPAL
# ==============================================================================
def main():
    posiciones_prueba = [
        [  0.0,   0.0,   0.0,   0.0,   0.0],
        [  8.0, -30.0,  16.0, -18.0,   4.0],
        [-28.0,  19.0, -36.0,  24.0, -10.0],
        [ 50.0, -34.0,  28.0, -42.0,   8.0],
        [ 35.0,  30.0,  19.5,  10.0,   0.0],
        [-11.0, -21.0,  -8.0, -14.0,  -4.0],
        [  0.0,   0.0,   0.0,   0.0,   0.0],
    ]

    err = list({
        'waist':    0.12,
        'shoulder': 0.14,
        'elbow':    0.20,
        'wrist':   -0.32,
        'gripper':  0.25,
    }.values())

    rclpy.init()
    nodo = Node('emisor_posiciones')
    pub = nodo.create_publisher(JointState, '/pincher/command', 10)

    print("Esperando conexión con control_servo (/pincher/command)...")
    while pub.get_subscription_count() == 0 and rclpy.ok():
        time.sleep(0.1)

    monitor = MonitorLocal()

    try:
        while rclpy.ok():
            print("\n========== LABORATORIO 05 - PHANTOM X PINCHER ==========")
            print(" 4. Movimiento individual de articulaciones")
            print(" 5. Calibración de cero y error articular")
            print(" 7. Movimiento simultáneo")
            print(" 8. Movimiento secuencial")
            print(" 9. Interpolación de trayectorias (Lineal vs Quíntica)")
            print("10. Trayectoria sinusoidal (4 pruebas)")
            print("11. Cinemática directa (DH)")
            print("12. Cinemática inversa (5 puntos + 1 inalcanzable)")
            print("13. Enseñanza y repetición de poses (YAML)")
            print("14. Trazado de figura (Cuadrado / Triángulo / Círculo)")
            print("15. Coreografía robótica ('Pedro, Pedro, Pe-')")
            print(" 0. Salir")

            op = input("Seleccione actividad: ").strip()

            if op == '4':
                actividad_4(nodo, monitor, pub, err)
            elif op == '5':
                correccion_errores(nodo, monitor, pub, posiciones_prueba, plot=True)
            elif op == '7':
                actividad_7(nodo, monitor, pub, err)
            elif op == '8':
                actividad_8(nodo, monitor, pub, err)
            elif op == '9':
                q0 = [ 35.0,  30.0,  19.5,  10.0,  0.0]
                qf = [-11.0, -21.0,  -8.0, -14.0, -4.0]
                actividad_9(nodo, monitor, pub, err, [q0, qf], graficar=True)
            elif op == '10':
                actividad_10(nodo, monitor, pub, err, articulacion='waist', q0=0.0, graficar=True)
            elif op == '11':
                mover = input("¿Mover también el robot a cada pose para ver en RViz? (s/n): ").strip().lower() == 's'
                actividad_11(nodo, monitor, pub, err, ejecutar_robot=mover)
            elif op == '12':
                actividad_12(nodo, monitor, pub, err)
            elif op == '13':
                actividad_13(nodo, monitor, pub, err)
            elif op == '14':
                fig = input("Figura (cuadrado / triangulo / circulo): ").strip().lower() or 'cuadrado'
                actividad_14(nodo, monitor, pub, err, figura=fig)
            elif op == '15':
                actividad_15(nodo, monitor, pub, err)
            elif op == '0':
                break
            else:
                print("Opción no válida.")
    except KeyboardInterrupt:
        pass
    finally:
        time.sleep(0.2)
        monitor.destroy_node()
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()