import math
import time
import threading
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import yaml
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool


# ==============================================================================
# CONFIGURACIÓN GLOBAL (mismos parámetros de Laboratorio_5.py)
# ==============================================================================
NOMBRES_JUNTAS = ['waist', 'shoulder', 'elbow', 'wrist', 'gripper']

DISTANCIA_SEGURA = {
    'waist':    (-125.0, 110.0),
    'shoulder': ( -70.0,  32.0),
    'elbow':    (-110.0, 115.0),
    'wrist':    ( -80.0,  82.0),
    'gripper':  ( -55.0,  40.0),
}

OFFSETS_CERO = [0.12, 0.14, 0.20, -0.32, 0.25]

# Longitudes en metros (actualizar con tus medidas de la Actividad 3)
L1 = 0.137
L2 = 0.105
L3 = 0.105
L4 = 0.108

POSES_PREDEFINIDAS = {
    'HOME (0, 0, 0, 0, 0)':         [  0.0,   0.0,   0.0,   0.0,   0.0],
    'Act 7 - Config 2':             [ 25.0,  25.0,  20.0, -20.0,   0.0],
    'Act 7 - Config 3 (ajustada)':  [-35.0,  30.0, -30.0,  30.0,   0.0],
    'Act 7 - Config 4':             [ 85.0, -20.0,  55.0,  25.0,   0.0],
    'Act 7 - Config 5':             [ 80.0, -35.0,  55.0, -45.0,   0.0],
    'Postura Frente':               [  0.0, -20.0,  65.0,  45.0,   0.0],
    'Postura Recoger':              [  0.0,  15.0,  85.0,  35.0,  25.0],
    'Reposo Plegado':               [  0.0, -55.0, 105.0,  40.0, -35.0],
}


# ==============================================================================
# CINEMÁTICA DIRECTA, INVERSA E INTERPOLACIÓN
# ==============================================================================
def _normalizar_deg(ang):
    return math.degrees(math.atan2(math.sin(math.radians(ang)), math.cos(math.radians(ang))))


def dentro_de_limites(posicion_deg):
    for nombre, ang in zip(NOMBRES_JUNTAS, posicion_deg):
        lim_inf, lim_sup = DISTANCIA_SEGURA[nombre]
        if ang < lim_inf or ang > lim_sup:
            return False, nombre, ang, lim_inf, lim_sup
    return True, None, None, None, None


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
    q1, q2, q3, q4 = map(math.radians, [q1_deg, q2_deg, q3_deg, q4_deg])
    T1 = matriz_dh(0.0, -math.pi / 2, L1, q1)
    T2 = matriz_dh(L2,   0.0,         0.0, q2 - math.pi / 2)
    T3 = matriz_dh(L3,   0.0,         0.0, q3)
    T4 = matriz_dh(L4,   0.0,         0.0, q4)
    T = T1 @ T2 @ T3 @ T4
    x, y, z = float(T[0, 3]), float(T[1, 3]), float(T[2, 3])
    theta_deg = 90.0 - abs(_normalizar_deg(q2_deg + q3_deg + q4_deg))
    return x, y, z, theta_deg


def puntos_cadena_planar(q2_deg, q3_deg, q4_deg):
    """Devuelve coordenadas (r, z) de [Base, Hombro, Codo, Muñeca, TCP] para el visor 2D."""
    q2, q3, q4 = map(math.radians, [q2_deg, q3_deg, q4_deg])
    p0 = (0.0, 0.0)
    p1 = (0.0, L1)
    r2 = L2 * math.sin(q2)
    z2 = L1 + L2 * math.cos(q2)
    r3 = r2 + L3 * math.sin(q2 + q3)
    z3 = z2 + L3 * math.cos(q2 + q3)
    r4 = r3 + L4 * math.sin(q2 + q3 + q4)
    z4 = z3 + L4 * math.cos(q2 + q3 + q4)
    return [p0, p1, (r2, z2), (r3, z3), (r4, z4)]


def cinematica_inversa(x, y, z, theta_deg, q_actual=None, gripper_deg=0.0, modo='auto'):
    q1_base = math.atan2(y, x)
    r_mag = math.hypot(x, y)
    theta = math.radians(theta_deg)

    soluciones = []

    # Probar base de frente (dir=+1) y base invertida / brazo hacia atrás (dir=-1)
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


def interpolar(q0, qf, tau, metodo='quintica'):
    if metodo == 'lineal':
        s = tau
    elif metodo == 'cubica':
        s = 3 * tau**2 - 2 * tau**3
    else:
        s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    return [a + (b - a) * s for a, b in zip(q0, qf)]


# ==============================================================================
# NODO ROS 2 DE LA INTERFAZ
# ==============================================================================
class NodoInterfazPincher(Node):
    def __init__(self):
        super().__init__('interfaz_pincher_ik')
        self.angulos_deg = {n: 0.0 for n in NOMBRES_JUNTAS}
        self.tiene_lectura = False
        self.pub_cmd = self.create_publisher(JointState, '/pincher/command', 10)
        self.sub_js = self.create_subscription(JointState, '/joint_states', self._cb_joint_states, 10)
        self.cli_torque = self.create_client(SetBool, '/pincher/torque_enable')

    def _cb_joint_states(self, msg: JointState):
        for nombre, rad in zip(msg.name, msg.position):
            if nombre in self.angulos_deg:
                self.angulos_deg[nombre] = math.degrees(rad)
        self.tiene_lectura = True

    def leer_lista_deg(self):
        return [self.angulos_deg[n] for n in NOMBRES_JUNTAS]

    def conectado(self):
        return self.pub_cmd.get_subscription_count() > 0

    def publicar_seguro(self, posicion_deg, usar_offset=True):
        ok, junta, val, li, ls = dentro_de_limites(posicion_deg)
        if not ok:
            return False, f"Bloqueado: {junta}={val:.1f}° fuera de [{li}, {ls}]"

        if usar_offset:
            pos_envio = [a + e for a, e in zip(posicion_deg, OFFSETS_CERO)]
            # Recorte mínimo por si el pequeño offset (~0.3°) toca el borde exacto
            pos_envio = [
                max(DISTANCIA_SEGURA[n][0], min(DISTANCIA_SEGURA[n][1], v))
                for n, v in zip(NOMBRES_JUNTAS, pos_envio)
            ]
        else:
            pos_envio = list(posicion_deg)

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = NOMBRES_JUNTAS.copy()
        msg.position = [math.radians(v) for v in pos_envio]
        self.pub_cmd.publish(msg)
        return True, "Enviado"

    def cambiar_torque(self, activar: bool):
        if not self.cli_torque.wait_for_service(timeout_sec=0.5):
            return False, "Servicio /pincher/torque_enable no disponible"
        req = SetBool.Request()
        req.data = activar
        futuro = self.cli_torque.call_async(req)
        fin = time.time() + 1.5
        while not futuro.done() and time.time() < fin:
            rclpy.spin_once(self, timeout_sec=0.05)
        if futuro.done() and futuro.result() is not None:
            return futuro.result().success, futuro.result().message
        return False, "Tiempo agotado esperando respuesta de torque"


# ==============================================================================
# INTERFAZ GRÁFICA (TKINTER)
# ==============================================================================
class InterfazPincherApp:
    def __init__(self, root: tk.Tk, nodo: NodoInterfazPincher):
        self.root = root
        self.nodo = nodo
        self.root.title("Control PhantomX Pincher X100 - ROS 2 Lyrical (IK + Poses)")
        self.root.geometry("1120x740")
        self.root.minsize(1000, 680)

        # Estado de ejecución en segundo plano
        self.stop_event = threading.Event()
        self.hilo_movimiento = None
        self.ultimo_envio_rt = 0.0
        self.ultima_sol_ik = None
        self.poses_guardadas = []
        self.archivo_yaml_actual = "poses_pincher.yaml"

        # Variables de configuración global
        self.var_usar_offset = tk.BooleanVar(value=True)
        self.var_metodo = tk.StringVar(value="quintica")
        self.var_tiempo = tk.DoubleVar(value=2.5)
        self.var_modo_ik = tk.StringVar(value="auto")
        self.var_tiempo_real = tk.BooleanVar(value=False)

        # Variables sliders IK
        self.var_x = tk.DoubleVar(value=0.20)
        self.var_y = tk.DoubleVar(value=0.00)
        self.var_z = tk.DoubleVar(value=0.20)
        self.var_theta = tk.DoubleVar(value=0.0)
        self.var_gripper_ik = tk.DoubleVar(value=0.0)

        # Variables sliders Articular
        self.vars_juntas = {n: tk.DoubleVar(value=0.0) for n in NOMBRES_JUNTAS}

        self._construir_ui()
        self._actualizar_ik_preview()
        self._ciclo_ros()

    # --------------------------------------------------------------------------
    # CONSTRUCCIÓN DE LA INTERFAZ
    # --------------------------------------------------------------------------
    def _construir_ui(self):
        # Barra superior (Estado + Controles de Seguridad)
        barra = ttk.Frame(self.root, padding=8)
        barra.pack(fill=tk.X)

        self.lbl_conexion = tk.Label(
            barra, text=" DESCONECTADO ", bg="#b91c1c", fg="white",
            font=("Segoe UI", 9, "bold"), padx=8, pady=4
        )
        self.lbl_conexion.pack(side=tk.LEFT, padx=(0, 10))

        ttk.Button(barra, text="Torque ON", command=lambda: self._accion_torque(True)).pack(side=tk.LEFT, padx=3)
        ttk.Button(barra, text="Torque OFF", command=lambda: self._accion_torque(False)).pack(side=tk.LEFT, padx=3)
        ttk.Button(barra, text="HOME Seguro", command=self._ir_home).pack(side=tk.LEFT, padx=3)
        ttk.Button(barra, text="Sincronizar Sliders", command=self._sincronizar_desde_robot).pack(side=tk.LEFT, padx=3)

        tk.Button(
            barra, text="DETENER (STOP)", bg="#dc2626", fg="white",
            activebackground="#991b1b", activeforeground="white",
            font=("Segoe UI", 9, "bold"), padx=12, pady=3,
            command=self._detener_movimiento
        ).pack(side=tk.RIGHT, padx=4)

        ttk.Checkbutton(barra, text="Corrección cero", variable=self.var_usar_offset).pack(side=tk.RIGHT, padx=8)

        # Configuración de trayectoria compartida
        cfg_bar = ttk.Frame(self.root, padding=(8, 0, 8, 6))
        cfg_bar.pack(fill=tk.X)
        ttk.Label(cfg_bar, text="Interpolación:").pack(side=tk.LEFT)
        ttk.Combobox(
            cfg_bar, textvariable=self.var_metodo,
            values=["quintica", "cubica", "lineal"], state="readonly", width=10
        ).pack(side=tk.LEFT, padx=(4, 14))

        ttk.Label(cfg_bar, text="Duración T (s):").pack(side=tk.LEFT)
        ttk.Spinbox(
            cfg_bar, from_=0.4, to=10.0, increment=0.2,
            textvariable=self.var_tiempo, width=6
        ).pack(side=tk.LEFT, padx=(4, 14))

        self.lbl_estado_global = ttk.Label(cfg_bar, text="Listo.", foreground="#1d4ed8")
        self.lbl_estado_global.pack(side=tk.LEFT, padx=10)

        # Contenedor principal dividido en 2 columnas
        cuerpo = ttk.Frame(self.root, padding=8)
        cuerpo.pack(fill=tk.BOTH, expand=True)

        panel_izq = ttk.Frame(cuerpo)
        panel_izq.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 8))

        panel_der = ttk.Frame(cuerpo, width=410)
        panel_der.pack(side=tk.RIGHT, fill=tk.BOTH)
        panel_der.pack_propagate(False)

        # Pestañas en columna izquierda
        self.notebook = ttk.Notebook(panel_izq)
        self.notebook.pack(fill=tk.BOTH, expand=True)

        self._construir_tab_ik()
        self._construir_tab_articular()
        self._construir_tab_poses()

        # Columna derecha: Visor 2D + Telemetría en vivo
        self._construir_panel_derecho(panel_der)

    def _construir_tab_ik(self):
        tab = ttk.Frame(self.notebook, padding=10)
        self.notebook.add(tab, text=" Cinemática Inversa (IK) ")

        sliders_cfg = [
            ("X (m)",        self.var_x,         -0.25,  0.32, 0.005),
            ("Y (m)",        self.var_y,         -0.30,  0.30, 0.005),
            ("Z (m)",        self.var_z,          0.04,  0.44, 0.005),
            ("Theta (°)",    self.var_theta,     -90.0,  90.0, 1.0),
            ("Pinza (°)",    self.var_gripper_ik, DISTANCIA_SEGURA['gripper'][0], DISTANCIA_SEGURA['gripper'][1], 1.0),
        ]

        self.lbls_ik_val = {}
        for fila, (etiqueta, var, vmin, vmax, paso) in enumerate(sliders_cfg):
            ttk.Label(tab, text=etiqueta, width=12).grid(row=fila, column=0, sticky=tk.W, pady=6)
            escala = tk.Scale(
                tab, from_=vmin, to=vmax, resolution=paso,
                orient=tk.HORIZONTAL, variable=var, length=340, showvalue=False,
                command=lambda _v: self._on_slider_ik()
            )
            escala.grid(row=fila, column=1, sticky=tk.EW, padx=6)

            lbl_val = ttk.Label(tab, text=f"{var.get():.3f}", width=9, anchor=tk.E)
            lbl_val.grid(row=fila, column=2, padx=(4, 0))
            self.lbls_ik_val[etiqueta] = (lbl_val, var)

        tab.columnconfigure(1, weight=1)

        # Modo de codo + tiempo real
        opciones = ttk.LabelFrame(tab, text="Opciones de solución IK", padding=8)
        opciones.grid(row=6, column=0, columnspan=3, sticky=tk.EW, pady=(12, 8))

        ttk.Radiobutton(opciones, text="Automático (más cercana)", variable=self.var_modo_ik,
                        value="auto", command=self._on_slider_ik).pack(side=tk.LEFT, padx=6)
        ttk.Radiobutton(opciones, text="Codo arriba", variable=self.var_modo_ik,
                        value="arriba", command=self._on_slider_ik).pack(side=tk.LEFT, padx=6)
        ttk.Radiobutton(opciones, text="Codo abajo", variable=self.var_modo_ik,
                        value="abajo", command=self._on_slider_ik).pack(side=tk.LEFT, padx=6)

        # Caja de estado IK
        self.lbl_ik_estado = tk.Label(
            tab, text="Calculando IK...", bg="#e5e7eb", fg="#111827",
            font=("Segoe UI", 9, "bold"), anchor=tk.W, padx=8, pady=6, wraplength=540, justify=tk.LEFT
        )
        self.lbl_ik_estado.grid(row=7, column=0, columnspan=3, sticky=tk.EW, pady=6)

        self.lbl_ik_angulos = ttk.Label(tab, text="Solución: --", font=("Consolas", 10))
        self.lbl_ik_angulos.grid(row=8, column=0, columnspan=3, sticky=tk.W, pady=4)

        # Acciones IK
        acciones = ttk.Frame(tab)
        acciones.grid(row=9, column=0, columnspan=3, sticky=tk.EW, pady=(10, 4))

        ttk.Button(acciones, text="Ir al punto (Interpolado)", command=self._mover_ik_interpolado).pack(side=tk.LEFT, padx=4)
        ttk.Button(acciones, text="Ir directo", command=self._mover_ik_directo).pack(side=tk.LEFT, padx=4)
        ttk.Checkbutton(
            acciones, text="Seguimiento en tiempo real al mover sliders",
            variable=self.var_tiempo_real
        ).pack(side=tk.LEFT, padx=12)

        # Atajos cartesianos rápidos (puntos validados de Actividad 12)
        atajos = ttk.LabelFrame(tab, text="Puntos cartesianos de prueba", padding=8)
        atajos.grid(row=10, column=0, columnspan=3, sticky=tk.EW, pady=(12, 0))
        puntos_rapidos = [
            ("Frente (0.24, 0, 0.24)",     (0.24,  0.00, 0.24,   0.0)),
            ("Izq (0.21, 0.12, 0.25)",     (0.21,  0.12, 0.25,   0.0)),
            ("Der Bajo (0.18, -0.10, 0.17)", (0.18, -0.10, 0.17, -30.0)),
            ("Mesa (0.20, 0, 0.15)",       (0.20,  0.00, 0.15, -45.0)),
        ]
        for i, (texto, coords) in enumerate(puntos_rapidos):
            ttk.Button(
                atajos, text=texto,
                command=lambda c=coords: self._cargar_punto_ik(*c)
            ).grid(row=i // 2, column=i % 2, sticky=tk.EW, padx=4, pady=3)
        atajos.columnconfigure(0, weight=1)
        atajos.columnconfigure(1, weight=1)

    def _construir_tab_articular(self):
        tab = ttk.Frame(self.notebook, padding=10)
        self.notebook.add(tab, text=" Control Articular ")

        self.lbls_juntas_val = {}
        for fila, nombre in enumerate(NOMBRES_JUNTAS):
            li, ls = DISTANCIA_SEGURA[nombre]
            ttk.Label(tab, text=f"{nombre.upper()} ({li:.0f}° a {ls:.0f}°)", width=22).grid(
                row=fila, column=0, sticky=tk.W, pady=8
            )
            escala = tk.Scale(
                tab, from_=li, to=ls, resolution=0.5,
                orient=tk.HORIZONTAL, variable=self.vars_juntas[nombre],
                length=300, showvalue=False,
                command=lambda _v, n=nombre: self._on_slider_articular(n)
            )
            escala.grid(row=fila, column=1, sticky=tk.EW, padx=6)

            lbl = ttk.Label(tab, text="0.0°", width=8, anchor=tk.E)
            lbl.grid(row=fila, column=2)
            self.lbls_juntas_val[nombre] = lbl

        tab.columnconfigure(1, weight=1)

        self.var_art_rt = tk.BooleanVar(value=False)
        fila_btn = ttk.Frame(tab)
        fila_btn.grid(row=6, column=0, columnspan=3, sticky=tk.EW, pady=(14, 6))
        ttk.Button(fila_btn, text="Enviar Articular (Interpolado)", command=self._mover_articular_interpolado).pack(side=tk.LEFT, padx=4)
        ttk.Button(fila_btn, text="Enviar Directo", command=self._mover_articular_directo).pack(side=tk.LEFT, padx=4)
        ttk.Checkbutton(fila_btn, text="Envío en tiempo real", variable=self.var_art_rt).pack(side=tk.LEFT, padx=10)

        # Control rápido de pinza
        pinza_box = ttk.LabelFrame(tab, text="Acciones rápidas de pinza", padding=8)
        pinza_box.grid(row=7, column=0, columnspan=3, sticky=tk.EW, pady=10)
        ttk.Button(pinza_box, text="Abrir Pinza (+35°)", command=lambda: self._mover_solo_pinza(35.0)).pack(side=tk.LEFT, padx=6)
        ttk.Button(pinza_box, text="Pinza Neutra (0°)", command=lambda: self._mover_solo_pinza(0.0)).pack(side=tk.LEFT, padx=6)
        ttk.Button(pinza_box, text="Cerrar Pinza (-45°)", command=lambda: self._mover_solo_pinza(-45.0)).pack(side=tk.LEFT, padx=6)

    def _construir_tab_poses(self):
        tab = ttk.Frame(self.notebook, padding=10)
        self.notebook.add(tab, text=" Posiciones y YAML ")

        # Bloque superior: Posiciones predefinidas
        pre = ttk.LabelFrame(tab, text="Posiciones predefinidas seguras", padding=8)
        pre.pack(fill=tk.X, pady=(0, 10))
        for i, (nombre, q) in enumerate(POSES_PREDEFINIDAS.items()):
            ttk.Button(
                pre, text=nombre,
                command=lambda target=q, nom=nombre: self._lanzar_trayectoria_desde_actual(target, f"Yendo a {nom}")
            ).grid(row=i // 2, column=i % 2, sticky=tk.EW, padx=4, pady=3)
        pre.columnconfigure(0, weight=1)
        pre.columnconfigure(1, weight=1)

        # Bloque inferior: Enseñanza de poses (Actividad 13)
        ens = ttk.LabelFrame(tab, text="Enseñanza y repetición de poses (YAML)", padding=8)
        ens.pack(fill=tk.BOTH, expand=True)

        fila_nom = ttk.Frame(ens)
        fila_nom.pack(fill=tk.X, pady=(0, 6))
        ttk.Label(fila_nom, text="Nombre pose:").pack(side=tk.LEFT)
        self.entry_nombre_pose = ttk.Entry(fila_nom, width=24)
        self.entry_nombre_pose.pack(side=tk.LEFT, padx=6)
        ttk.Button(fila_nom, text="Capturar pose actual", command=self._capturar_pose).pack(side=tk.LEFT, padx=4)

        self.listbox_poses = tk.Listbox(ens, height=8, font=("Consolas", 9))
        self.listbox_poses.pack(fill=tk.BOTH, expand=True, pady=4)

        btns_yaml = ttk.Frame(ens)
        btns_yaml.pack(fill=tk.X, pady=(4, 0))
        ttk.Button(btns_yaml, text="Ir a seleccionada", command=self._ir_pose_seleccionada).pack(side=tk.LEFT, padx=3)
        ttk.Button(btns_yaml, text="Reproducir todas", command=self._reproducir_poses).pack(side=tk.LEFT, padx=3)
        ttk.Button(btns_yaml, text="Eliminar", command=self._eliminar_pose).pack(side=tk.LEFT, padx=3)
        ttk.Button(btns_yaml, text="Guardar YAML", command=self._guardar_yaml).pack(side=tk.RIGHT, padx=3)
        ttk.Button(btns_yaml, text="Cargar YAML", command=self._cargar_yaml).pack(side=tk.RIGHT, padx=3)

    def _construir_panel_derecho(self, padre):
        # Visor 2D (perfil lateral + planta superior)
        visor = ttk.LabelFrame(padre, text="Vista previa 2D (Azul: Real | Verde/Rojo: Objetivo IK)", padding=6)
        visor.pack(fill=tk.BOTH, expand=True, pady=(0, 8))

        self.canvas_perfil = tk.Canvas(visor, bg="#ffffff", height=230, highlightthickness=1, highlightbackground="#d1d5db")
        self.canvas_perfil.pack(fill=tk.BOTH, expand=True, pady=(0, 6))

        self.canvas_top = tk.Canvas(visor, bg="#ffffff", height=175, highlightthickness=1, highlightbackground="#d1d5db")
        self.canvas_top.pack(fill=tk.BOTH, expand=True)

        # Telemetría en vivo
        tel = ttk.LabelFrame(padre, text="Estado actual del robot (/joint_states + FK)", padding=8)
        tel.pack(fill=tk.X)

        self.lbl_tel_juntas = ttk.Label(tel, text="Esperando /joint_states...", font=("Consolas", 9), justify=tk.LEFT)
        self.lbl_tel_juntas.pack(anchor=tk.W)

        ttk.Separator(tel, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=6)

        self.lbl_tel_fk = ttk.Label(tel, text="TCP: x=--  y=--  z=--  θ=--", font=("Consolas", 9, "bold"))
        self.lbl_tel_fk.pack(anchor=tk.W)

    # --------------------------------------------------------------------------
    # LÓGICA DE SLIDERS Y CINEMÁTICA INVERSA
    # --------------------------------------------------------------------------
    def _on_slider_ik(self):
        self._actualizar_ik_preview()
        if self.var_tiempo_real.get() and self.ultima_sol_ik is not None:
            ahora = time.time()
            if (ahora - self.ultimo_envio_rt) >= 0.05:
                self.ultimo_envio_rt = ahora
                ok, msg = self.nodo.publicar_seguro(self.ultima_sol_ik['q'], self.var_usar_offset.get())
                if not ok:
                    self.lbl_estado_global.config(text=msg)

    def _actualizar_ik_preview(self):
        for etiq, (lbl, var) in self.lbls_ik_val.items():
            fmt = "{:.1f}°" if "°" in etiq else "{:.3f}"
            lbl.config(text=fmt.format(var.get()))

        x, y, z = self.var_x.get(), self.var_y.get(), self.var_z.get()
        th, grip = self.var_theta.get(), self.var_gripper_ik.get()
        q_act = self.nodo.leer_lista_deg()

        mejor, _, detalle = cinematica_inversa(
            x, y, z, th, q_actual=q_act, gripper_deg=grip, modo=self.var_modo_ik.get()
        )
        self.ultima_sol_ik = mejor

        if mejor is not None:
            self.lbl_ik_estado.config(text=f"ALCANZABLE: {detalle}", bg="#dcfce7", fg="#166534")
            q = mejor['q']
            self.lbl_ik_angulos.config(
                text=f"q1={q[0]:+6.1f}°  q2={q[1]:+6.1f}°  q3={q[2]:+6.1f}°  q4={q[3]:+6.1f}°  pinza={q[4]:+5.1f}°"
            )
        else:
            self.lbl_ik_estado.config(text=f"NO VÁLIDO: {detalle}", bg="#fee2e2", fg="#991b1b")
            self.lbl_ik_angulos.config(text="Solución: --")

        self._dibujar_visores()

    def _cargar_punto_ik(self, x, y, z, th):
        self.var_x.set(x)
        self.var_y.set(y)
        self.var_z.set(z)
        self.var_theta.set(th)
        self._actualizar_ik_preview()

    def _mover_ik_interpolado(self):
        if self.ultima_sol_ik is None:
            messagebox.showwarning("IK no válida", "El punto actual no tiene una solución dentro de los límites seguros.")
            return
        self._lanzar_trayectoria_desde_actual(self.ultima_sol_ik['q'], "Ejecutando trayectoria IK...")

    def _mover_ik_directo(self):
        if self.ultima_sol_ik is None:
            messagebox.showwarning("IK no válida", "El punto actual no es alcanzable o supera los límites.")
            return
        self._detener_movimiento()
        ok, msg = self.nodo.publicar_seguro(self.ultima_sol_ik['q'], self.var_usar_offset.get())
        self.lbl_estado_global.config(text=msg if ok else f"Error: {msg}")

    # --------------------------------------------------------------------------
    # LÓGICA ARTICULAR
    # --------------------------------------------------------------------------
    def _on_slider_articular(self, nombre):
        self.lbls_juntas_val[nombre].config(text=f"{self.vars_juntas[nombre].get():+.1f}°")
        if self.var_art_rt.get():
            ahora = time.time()
            if (ahora - self.ultimo_envio_rt) >= 0.05:
                self.ultimo_envio_rt = ahora
                q = [self.vars_juntas[n].get() for n in NOMBRES_JUNTAS]
                self.nodo.publicar_seguro(q, self.var_usar_offset.get())

    def _mover_articular_interpolado(self):
        q = [self.vars_juntas[n].get() for n in NOMBRES_JUNTAS]
        self._lanzar_trayectoria_desde_actual(q, "Moviendo a postura articular...")

    def _mover_articular_directo(self):
        self._detener_movimiento()
        q = [self.vars_juntas[n].get() for n in NOMBRES_JUNTAS]
        ok, msg = self.nodo.publicar_seguro(q, self.var_usar_offset.get())
        self.lbl_estado_global.config(text=msg)

    def _mover_solo_pinza(self, angulo_pinza):
        q = self.nodo.leer_lista_deg()
        q[4] = angulo_pinza
        self.vars_juntas['gripper'].set(angulo_pinza)
        self.var_gripper_ik.set(angulo_pinza)
        self.lbls_juntas_val['gripper'].config(text=f"{angulo_pinza:+.1f}°")
        self._lanzar_trayectoria_desde_actual(q, f"Pinza -> {angulo_pinza:+.0f}°", duracion_forzada=0.8)

    def _sincronizar_desde_robot(self):
        q = self.nodo.leer_lista_deg()
        for n, val in zip(NOMBRES_JUNTAS, q):
            self.vars_juntas[n].set(round(val, 1))
            self.lbls_juntas_val[n].config(text=f"{val:+.1f}°")
        x, y, z, th = cinematica_directa(q[0], q[1], q[2], q[3])
        self.var_x.set(round(x, 3))
        self.var_y.set(round(y, 3))
        self.var_z.set(round(z, 3))
        self.var_theta.set(round(th, 1))
        self.var_gripper_ik.set(round(q[4], 1))
        self._actualizar_ik_preview()
        self.lbl_estado_global.config(text="Sliders sincronizados con la posición real del robot.")

    # --------------------------------------------------------------------------
    # POSES Y YAML (ACTIVIDAD 13)
    # --------------------------------------------------------------------------
    def _refrescar_listbox(self):
        self.listbox_poses.delete(0, tk.END)
        for i, p in enumerate(self.poses_guardadas, start=1):
            angs = ", ".join(f"{v:+5.1f}" for v in p['angulos_deg'])
            self.listbox_poses.insert(tk.END, f"{i:2d}. {p['nombre']:16s} | [{angs}]")

    def _capturar_pose(self):
        nombre = self.entry_nombre_pose.get().strip() or f"pose_{len(self.poses_guardadas)+1}"
        q = [round(v, 2) for v in self.nodo.leer_lista_deg()]
        self.poses_guardadas.append({'nombre': nombre, 'angulos_deg': q})
        self.entry_nombre_pose.delete(0, tk.END)
        self._refrescar_listbox()
        self.lbl_estado_global.config(text=f"Pose '{nombre}' capturada.")

    def _ir_pose_seleccionada(self):
        sel = self.listbox_poses.curselection()
        if not sel:
            return
        pose = self.poses_guardadas[sel[0]]
        self._lanzar_trayectoria_desde_actual(pose['angulos_deg'], f"Yendo a '{pose['nombre']}'...")

    def _eliminar_pose(self):
        sel = self.listbox_poses.curselection()
        if not sel:
            return
        eliminada = self.poses_guardadas.pop(sel[0])
        self._refrescar_listbox()
        self.lbl_estado_global.config(text=f"Pose '{eliminada['nombre']}' eliminada.")

    def _reproducir_poses(self):
        if not self.poses_guardadas:
            messagebox.showinfo("Sin poses", "Primero captura o carga al menos una pose.")
            return
        secuencia = [(p['nombre'], p['angulos_deg']) for p in self.poses_guardadas]
        self._lanzar_secuencia_poses(secuencia)

    def _guardar_yaml(self):
        ruta = filedialog.asksaveasfilename(
            defaultextension=".yaml", initialfile=self.archivo_yaml_actual,
            filetypes=[("Archivos YAML", "*.yaml *.yml")]
        )
        if not ruta:
            return
        datos = {
            'tiempo_transicion': float(self.var_tiempo.get()),
            'poses': self.poses_guardadas,
        }
        with open(ruta, 'w', encoding='utf-8') as f:
            yaml.safe_dump(datos, f, sort_keys=False, allow_unicode=True)
        self.archivo_yaml_actual = ruta
        self.lbl_estado_global.config(text=f"YAML guardado ({len(self.poses_guardadas)} poses).")

    def _cargar_yaml(self):
        ruta = filedialog.askopenfilename(filetypes=[("Archivos YAML", "*.yaml *.yml")])
        if not ruta:
            return
        try:
            with open(ruta, 'r', encoding='utf-8') as f:
                datos = yaml.safe_load(f) or {}
            self.poses_guardadas = datos.get('poses', [])
            if 'tiempo_transicion' in datos:
                self.var_tiempo.set(float(datos['tiempo_transicion']))
            self.archivo_yaml_actual = ruta
            self._refrescar_listbox()
            self.lbl_estado_global.config(text=f"Cargadas {len(self.poses_guardadas)} poses.")
        except Exception as e:
            messagebox.showerror("Error al cargar YAML", str(e))

    # --------------------------------------------------------------------------
    # EJECUCIÓN DE TRAYECTORIAS EN HILO SECUNDARIO (NO CONGELA LA GUI)
    # --------------------------------------------------------------------------
    def _detener_movimiento(self):
        self.stop_event.set()
        self.lbl_estado_global.config(text="Movimiento detenido.")

    def _ir_home(self):
        self._lanzar_trayectoria_desde_actual([0.0, 0.0, 0.0, 0.0, 0.0], "Regresando a HOME seguro...")

    def _accion_torque(self, activar: bool):
        if not activar:
            self._detener_movimiento()
        ok, msg = self.nodo.cambiar_torque(activar)
        estado = "ON" if activar else "OFF"
        self.lbl_estado_global.config(text=f"Torque {estado}: {msg}" if ok else f"Aviso torque: {msg}")

    def _lanzar_trayectoria_desde_actual(self, q_destino, mensaje, duracion_forzada=None):
        self._lanzar_secuencia_poses([(mensaje, q_destino)], duracion_forzada=duracion_forzada)

    def _lanzar_secuencia_poses(self, secuencia, duracion_forzada=None):
        self._detener_movimiento()
        if self.hilo_movimiento is not None and self.hilo_movimiento.is_alive():
            self.hilo_movimiento.join(timeout=0.3)

        self.stop_event.clear()
        T = float(duracion_forzada if duracion_forzada is not None else self.var_tiempo.get())
        metodo = self.var_metodo.get()
        usar_offset = self.var_usar_offset.get()

        def trabajador():
            q_origen = self.nodo.leer_lista_deg()
            dt = 0.04
            pasos = max(1, int(T / dt))

            for etiqueta, q_fin in secuencia:
                if self.stop_event.is_set():
                    break
                self.root.after(0, lambda t=etiqueta: self.lbl_estado_global.config(text=t))
                t_ini = time.perf_counter()

                for k in range(pasos + 1):
                    if self.stop_event.is_set():
                        break
                    tau = k / pasos
                    q_k = interpolar(q_origen, q_fin, tau, metodo=metodo)
                    ok, err_msg = self.nodo.publicar_seguro(q_k, usar_offset=usar_offset)
                    if not ok:
                        self.root.after(0, lambda m=err_msg: self.lbl_estado_global.config(text=m))
                        return
                    restante = (k + 1) * dt - (time.perf_counter() - t_ini)
                    if restante > 0:
                        time.sleep(restante)

                q_origen = list(q_fin)

            if not self.stop_event.is_set():
                self.root.after(0, lambda: self.lbl_estado_global.config(text="Movimiento completado."))

        self.hilo_movimiento = threading.Thread(target=trabajador, daemon=True)
        self.hilo_movimiento.start()

    # --------------------------------------------------------------------------
    # VISOR 2D Y BUCLE PERIODICO DE ROS 2
    # --------------------------------------------------------------------------
    def _dibujar_visores(self):
        # 1. Perfil lateral (r, z) centrado para ver frente (+r) y atrás (-r)
        cp = self.canvas_perfil
        cp.delete("all")
        w, h = max(cp.winfo_width(), 380), max(cp.winfo_height(), 210)
        ox, oy = w * 0.50, h * 0.88
        escala = min(w * 0.44 / 0.36, h * 0.78 / 0.45)

        # Ejes de referencia
        cp.create_line(15, oy, w - 15, oy, fill="#9ca3af")
        cp.create_line(ox, 15, ox, h - 10, fill="#9ca3af")
        cp.create_text(w - 28, oy - 10, text="r (m)", fill="#6b7280", font=("Segoe UI", 8))
        cp.create_text(ox + 22, 18, text="z (m)", fill="#6b7280", font=("Segoe UI", 8))

        def a_px(r, z):
            return ox + r * escala, oy - z * escala

        # Robot real (azul punteado)
        q_real = self.nodo.leer_lista_deg()
        pts_real = [a_px(r, z) for r, z in puntos_cadena_planar(q_real[1], q_real[2], q_real[3])]
        for i in range(len(pts_real) - 1):
            cp.create_line(*pts_real[i], *pts_real[i + 1], fill="#2563eb", width=2, dash=(4, 3))

        # Objetivo IK (verde sólido)
        if self.ultima_sol_ik is not None:
            q_ik = self.ultima_sol_ik['q']
            pts_ik = [a_px(r, z) for r, z in puntos_cadena_planar(q_ik[1], q_ik[2], q_ik[3])]
            for i in range(len(pts_ik) - 1):
                cp.create_line(*pts_ik[i], *pts_ik[i + 1], fill="#16a34a", width=3)
            for px, py in pts_ik[1:]:
                cp.create_oval(px - 3, py - 3, px + 3, py + 3, fill="#15803d", outline="")

        # Punto deseado (r_obj, z_obj)
        signo_r = self.ultima_sol_ik['dir'] if self.ultima_sol_ik is not None else (1.0 if self.var_x.get() >= 0 else -1.0)
        r_obj = signo_r * math.hypot(self.var_x.get(), self.var_y.get())
        tx, ty = a_px(r_obj, self.var_z.get())
        color_obj = "#16a34a" if self.ultima_sol_ik is not None else "#dc2626"
        cp.create_oval(tx - 5, ty - 5, tx + 5, ty + 5, outline=color_obj, width=2)

        # 2. Vista superior (x, y)
        ct = self.canvas_top
        ct.delete("all")
        wt, ht = max(ct.winfo_width(), 380), max(ct.winfo_height(), 165)
        cx, cy = wt * 0.5, ht * 0.52
        esc_t = min(wt, ht) * 0.42 / 0.34

        ct.create_line(15, cy, wt - 15, cy, fill="#e5e7eb")
        ct.create_line(cx, 12, cx, ht - 12, fill="#e5e7eb")
        ct.create_text(wt - 25, cy - 10, text="+X", fill="#6b7280", font=("Segoe UI", 8))
        ct.create_text(cx + 14, 16, text="+Y", fill="#6b7280", font=("Segoe UI", 8))

        # Alcance aproximado
        r_alc = 0.31 * esc_t
        ct.create_oval(cx - r_alc, cy - r_alc, cx + r_alc, cy + r_alc, outline="#e5e7eb", dash=(3, 3))

        # Proyección real
        xr, yr, _, _ = cinematica_directa(q_real[0], q_real[1], q_real[2], q_real[3])
        ct.create_line(cx, cy, cx + xr * esc_t, cy - yr * esc_t, fill="#2563eb", width=2, dash=(4, 3))

        # Proyección objetivo IK
        ox_t, oy_t = cx + self.var_x.get() * esc_t, cy - self.var_y.get() * esc_t
        ct.create_line(cx, cy, ox_t, oy_t, fill=color_obj, width=2)
        ct.create_oval(ox_t - 4, oy_t - 4, ox_t + 4, oy_t + 4, fill=color_obj, outline="")

    def _ciclo_ros(self):
        if rclpy.ok():
            rclpy.spin_once(self.nodo, timeout_sec=0.0)

            if self.nodo.conectado():
                self.lbl_conexion.config(text=" CONECTADO ", bg="#15803d")
            else:
                self.lbl_conexion.config(text=" SIN CONTROLADOR ", bg="#b91c1c")

            q = self.nodo.leer_lista_deg()
            texto_j = (
                f"waist:    {q[0]:+6.2f}°   |  shoulder: {q[1]:+6.2f}°\n"
                f"elbow:    {q[2]:+6.2f}°   |  wrist:    {q[3]:+6.2f}°\n"
                f"gripper:  {q[4]:+6.2f}°"
            )
            self.lbl_tel_juntas.config(text=texto_j)

            x, y, z, th = cinematica_directa(q[0], q[1], q[2], q[3])
            self.lbl_tel_fk.config(text=f"TCP: x={x:+.3f}m  y={y:+.3f}m  z={z:+.3f}m  θ={th:+.1f}°")
            self._dibujar_visores()

        self.root.after(40, self._ciclo_ros)


def main():
    rclpy.init()
    nodo = NodoInterfazPincher()
    root = tk.Tk()
    app = InterfazPincherApp(root, nodo)

    def al_cerrar():
        app._detener_movimiento()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", al_cerrar)
    try:
        root.mainloop()
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()