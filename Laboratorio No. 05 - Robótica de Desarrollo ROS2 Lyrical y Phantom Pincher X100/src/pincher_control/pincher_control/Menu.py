import os
import sys
import math
import time
import queue
import threading
import subprocess
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import yaml
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import matplotlib.pyplot as plt

# Asegurar importación de Lab_5.py desde la misma carpeta
DIR_ACTUAL = os.path.dirname(os.path.abspath(__file__))
if DIR_ACTUAL not in sys.path:
    sys.path.insert(0, DIR_ACTUAL)

import Lab_5 as lab


# ==============================================================================
# UTILIDADES DE CONTROL (STOP SEGURO + REDIRECCIÓN DE CONSOLA + WRAPPER IK)
# ==============================================================================
class MovimientoDetenido(Exception):
    """Excepción interna para abortar cualquier actividad de Lab_5.py con STOP."""


class PubControlado:
    """Envuelve el publicador ROS 2 para bloquear envíos al pulsar DETENER."""
    def __init__(self, pub_real, stop_event: threading.Event):
        self._pub = pub_real
        self._stop = stop_event

    def publish(self, msg):
        if self._stop.is_set():
            raise MovimientoDetenido("Ejecución detenida por el usuario.")
        self._pub.publish(msg)

    def __getattr__(self, item):
        return getattr(self._pub, item)


class RedireccionConsola:
    """Redirige stdout (prints de Lab_5.py) de forma segura hacia la GUI."""
    def __init__(self, cola: queue.Queue, original):
        self.cola = cola
        self.original = original

    def write(self, texto):
        if texto:
            self.cola.put(texto)
            if self.original is not None:
                try:
                    self.original.write(texto)
                except Exception:
                    pass

    def flush(self):
        if self.original is not None:
            try:
                self.original.flush()
            except Exception:
                pass


def llamar_ik_segura(x, y, z, theta_deg, q_actual=None, gripper_deg=0.0, modo='auto'):
    """Compatible tanto con la cinematica_inversa de 2 retornos como la de 3 retornos."""
    try:
        res = lab.cinematica_inversa(
            x, y, z, theta_deg,
            q_actual=q_actual, gripper_deg=gripper_deg, modo=modo
        )
    except TypeError:
        res = lab.cinematica_inversa(
            x, y, z, theta_deg,
            q_actual=q_actual, gripper_deg=gripper_deg
        )

    if len(res) == 3:
        return res[0], res[1], res[2]
    mejor, todas = res
    detalle = f"OK ({mejor['tipo']})" if mejor is not None else "Punto inalcanzable o fuera de límites"
    return mejor, todas, detalle


# ==============================================================================
# APLICACIÓN PRINCIPAL: MENÚ INTERACTIVO DE ACTIVIDADES (4 A 15)
# ==============================================================================
class MenuActividadesApp:
    ACTIVIDADES = [
        ("act4",  "Actividad 4  — Movimiento individual"),
        ("act5",  "Actividad 5  — Calibración de cero y error"),
        ("act6",  "Actividad 6  — Límites seguros"),
        ("act7",  "Actividad 7  — Movimiento simultáneo"),
        ("act8",  "Actividad 8  — Movimiento secuencial"),
        ("act9",  "Actividad 9  — Interpolación (Lineal / Quíntica)"),
        ("act10", "Actividad 10 — Trayectoria sinusoidal"),
        ("act11", "Actividad 11 — Cinemática directa (DH)"),
        ("act12", "Actividad 12 — Cinemática inversa (IK)"),
        ("act13", "Actividad 13 — Enseñanza y poses (YAML) ★"),
        ("act14", "Actividad 14 — Trazado de figura"),
        ("act15", "Actividad 15 — Coreografía robótica"),
    ]

    def __init__(self, root: tk.Tk, nodo: Node, monitor, pub_real):
        self.root = root
        self.nodo = nodo
        self.monitor = monitor
        self.pub_real = pub_real

        self.stop_event = threading.Event()
        self.pub_ctrl = PubControlado(pub_real, self.stop_event)
        self.hilo_activo = None
        self.ocupado = False
        self.ultimo_envio_rt = 0.0

        # Offsets activos de calibración (se pueden actualizar con la Actividad 5)
        self.err = [0.12, 0.14, 0.20, -0.32, 0.25]

        # Estado de la Actividad 13 (Enseñanza YAML)
        self.poses_act13 = []
        self.archivo_yaml_act13 = os.path.join(DIR_ACTUAL, "poses_pincher.yaml")
        self.ultima_sol_ik_13 = None

        # Cola de mensajes para consola integrada
        self.cola_log = queue.Queue()
        self._stdout_original = sys.stdout
        sys.stdout = RedireccionConsola(self.cola_log, self._stdout_original)

        self.root.title("Menú de Actividades — Laboratorio 05 PhantomX Pincher X100")
        self.root.geometry("1240x800")
        self.root.minsize(1100, 720)

        self.paneles = {}
        self.actividad_actual = None

        self._construir_interfaz()
        self._seleccionar_actividad("act13")  # Inicia enfocada en la Actividad 13
        self._ciclo_ros()

    # --------------------------------------------------------------------------
    # ESTRUCTURA GENERAL DE LA VENTANA
    # --------------------------------------------------------------------------
    def _construir_interfaz(self):
        # 1. Barra superior fija de estado y seguridad
        barra = ttk.Frame(self.root, padding=8)
        barra.pack(fill=tk.X)

        self.lbl_conexion = tk.Label(
            barra, text=" SIN CONTROLADOR ", bg="#b91c1c", fg="white",
            font=("Segoe UI", 9, "bold"), padx=8, pady=4
        )
        self.lbl_conexion.pack(side=tk.LEFT, padx=(0, 8))

        self.lbl_estado = tk.Label(
            barra, text=" Listo ", bg="#e0f2fe", fg="#075985",
            font=("Segoe UI", 9, "bold"), padx=8, pady=4
        )
        self.lbl_estado.pack(side=tk.LEFT, padx=(0, 12))

        ttk.Button(barra, text="Torque ON", command=lambda: self._accion_torque(True)).pack(side=tk.LEFT, padx=3)
        ttk.Button(barra, text="Torque OFF", command=lambda: self._accion_torque(False)).pack(side=tk.LEFT, padx=3)
        ttk.Button(barra, text="HOME Seguro", command=self._ir_home).pack(side=tk.LEFT, padx=3)
        ttk.Button(barra, text="Abrir Interfaz IK 2D", command=self._abrir_interfaz_ik_externa).pack(side=tk.LEFT, padx=8)

        tk.Button(
            barra, text="DETENER (STOP)", bg="#dc2626", fg="white",
            activebackground="#991b1b", activeforeground="white",
            font=("Segoe UI", 9, "bold"), padx=14, pady=3,
            command=self._detener_todo
        ).pack(side=tk.RIGHT, padx=4)

        ttk.Separator(self.root, orient=tk.HORIZONTAL).pack(fill=tk.X)

        # 2. Zona central: Menú ordenado (izq) + Panel dinámico (centro) + Telemetría (der)
        cuerpo = ttk.Frame(self.root, padding=8)
        cuerpo.pack(fill=tk.BOTH, expand=True)

        # Columna izquierda: Menú en orden de la guía
        col_menu = ttk.LabelFrame(cuerpo, text="Actividades (Orden del Lab 05)", padding=6, width=280)
        col_menu.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))
        col_menu.pack_propagate(False)

        self.botones_menu = {}
        for clave, titulo in self.ACTIVIDADES:
            btn = tk.Button(
                col_menu, text=titulo, anchor=tk.W, relief=tk.FLAT,
                padx=8, pady=7, font=("Segoe UI", 9),
                bg="#f3f4f6", fg="#111827", activebackground="#dbeafe",
                command=lambda c=clave: self._seleccionar_actividad(c)
            )
            btn.pack(fill=tk.X, pady=2)
            self.botones_menu[clave] = btn

        # Columna central: Contenedor de paneles de cada actividad
        self.contenedor_central = ttk.Frame(cuerpo)
        self.contenedor_central.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 8))

        # Columna derecha: Telemetría en vivo + Consola de salida
        col_der = ttk.Frame(cuerpo, width=330)
        col_der.pack(side=tk.RIGHT, fill=tk.Y)
        col_der.pack_propagate(False)

        tel_box = ttk.LabelFrame(col_der, text="Telemetría (/joint_states + FK)", padding=8)
        tel_box.pack(fill=tk.X, pady=(0, 8))

        self.lbl_tel_juntas = ttk.Label(tel_box, text="Esperando /joint_states...", font=("Consolas", 9), justify=tk.LEFT)
        self.lbl_tel_juntas.pack(anchor=tk.W)
        ttk.Separator(tel_box, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=5)
        self.lbl_tel_fk = ttk.Label(tel_box, text="TCP: x=--  y=--  z=--", font=("Consolas", 9, "bold"), justify=tk.LEFT)
        self.lbl_tel_fk.pack(anchor=tk.W)
        ttk.Separator(tel_box, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=5)
        self.lbl_offsets = ttk.Label(tel_box, text=self._texto_offsets(), font=("Consolas", 8), foreground="#4b5563")
        self.lbl_offsets.pack(anchor=tk.W)

        log_box = ttk.LabelFrame(col_der, text="Consola de ejecución (Lab_5.py)", padding=6)
        log_box.pack(fill=tk.BOTH, expand=True)

        self.txt_log = tk.Text(
            log_box, height=20, font=("Consolas", 8), wrap=tk.WORD,
            bg="#0f172a", fg="#e2e8f0", state=tk.DISABLED
        )
        scroll_log = ttk.Scrollbar(log_box, command=self.txt_log.yview)
        self.txt_log.configure(yscrollcommand=scroll_log.set)
        scroll_log.pack(side=tk.RIGHT, fill=tk.Y)
        self.txt_log.pack(fill=tk.BOTH, expand=True)

        ttk.Button(log_box, text="Limpiar consola", command=self._limpiar_log).pack(fill=tk.X, pady=(4, 0))

        # Construir todos los paneles en orden
        self._construir_panel_act4()
        self._construir_panel_act5()
        self._construir_panel_act6()
        self._construir_panel_act7()
        self._construir_panel_act8()
        self._construir_panel_act9()
        self._construir_panel_act10()
        self._construir_panel_act11()
        self._construir_panel_act12()
        self._construir_panel_act13()
        self._construir_panel_act14()
        self._construir_panel_act15()

    def _seleccionar_actividad(self, clave):
        if self.actividad_actual in self.paneles:
            self.paneles[self.actividad_actual].pack_forget()
        for k, b in self.botones_menu.items():
            if k == clave:
                b.config(bg="#1d4ed8", fg="white", font=("Segoe UI", 9, "bold"))
            else:
                b.config(bg="#f3f4f6", fg="#111827", font=("Segoe UI", 9))
        self.paneles[clave].pack(fill=tk.BOTH, expand=True)
        self.actividad_actual = clave

    def _texto_offsets(self):
        pares = [f"{n[0].upper()}:{v:+.2f}°" for n, v in zip(lab.NOMBRES_JUNTAS, self.err)]
        return "Offsets cero: " + " ".join(pares)

    # --------------------------------------------------------------------------
    # GESTIÓN DE TAREAS EN SEGUNDO PLANO (CONEXIÓN SEGURA CON Lab_5.py)
    # --------------------------------------------------------------------------
    def _lanzar_tarea(self, nombre_tarea, funcion_objetivo, callback_fin=None):
        if self.ocupado:
            messagebox.showwarning("Robot ocupado", "Espera a que termine la actividad actual o pulsa DETENER (STOP).")
            return

        self.stop_event.clear()
        self.ocupado = True
        self.lbl_estado.config(text=f" Ejecutando: {nombre_tarea} ", bg="#fef3c7", fg="#92400e")
        print(f"\n>>> Iniciando: {nombre_tarea}")

        def trabajador():
            resultado = None
            error_capturado = None
            detenido = False
            try:
                resultado = funcion_objetivo()
            except MovimientoDetenido:
                detenido = True
                print("<<< Ejecución detenida por el usuario (STOP).")
            except Exception as exc:
                error_capturado = exc
                print(f"[ERROR] {nombre_tarea}: {exc}")
            finally:
                def al_terminar():
                    self.ocupado = False
                    if detenido:
                        self.lbl_estado.config(text=" Detenido ", bg="#fee2e2", fg="#991b1b")
                    elif error_capturado is not None:
                        self.lbl_estado.config(text=" Error en ejecución ", bg="#fee2e2", fg="#991b1b")
                    else:
                        self.lbl_estado.config(text=" Listo ", bg="#dcfce7", fg="#166534")
                        if callback_fin is not None:
                            callback_fin(resultado)
                self.root.after(0, al_terminar)

        self.hilo_activo = threading.Thread(target=trabajador, daemon=True)
        self.hilo_activo.start()

    def _detener_todo(self):
        self.stop_event.set()
        self.lbl_estado.config(text=" Deteniendo... ", bg="#fee2e2", fg="#991b1b")

    def _accion_torque(self, activar: bool):
        if not activar:
            self.stop_event.set()
        if self.ocupado:
            messagebox.showinfo("Aviso", "Espera un instante a que se detenga la rutina antes de cambiar torque.")
            return
        self._lanzar_tarea(
            "Torque ON" if activar else "Torque OFF",
            lambda: lab.cambiar_torque(self.nodo, activar)
        )

    def _ir_home(self):
        home = [0.0, 0.0, 0.0, 0.0, 0.0]
        def tarea():
            q_act = self.monitor.leer_lista_deg()
            lab.ejecutar_trayectoria(
                self.nodo, self.monitor, self.pub_ctrl, self.err,
                q_act, home, T=2.0, metodo='quintica', esperar_inicio=False
            )
        self._lanzar_tarea("HOME Seguro", tarea)

    def _abrir_interfaz_ik_externa(self):
        ruta = os.path.join(DIR_ACTUAL, "interfaz_pincher.py")
        if not os.path.exists(ruta):
            messagebox.showinfo("Archivo no encontrado", f"No se encontró {ruta} en esta carpeta.")
            return
        subprocess.Popen([sys.executable, ruta])
        print("Se abrió interfaz_pincher.py en una ventana independiente.")

    # --------------------------------------------------------------------------
    # PANEL ACTIVIDAD 4 — MOVIMIENTO INDIVIDUAL
    # --------------------------------------------------------------------------
    def _construir_panel_act4(self):
        p = ttk.LabelFrame(self.contenedor_central, text="Actividad 4 — Movimiento individual de articulaciones", padding=12)
        self.paneles["act4"] = p

        ttk.Label(p, text="Selecciona una articulación y su ángulo objetivo o ejecuta la secuencia de 3 posiciones + regreso a referencia.").pack(anchor=tk.W, pady=(0, 10))

        self.var_junta_4 = tk.StringVar(value="waist")
        self.var_ang_4 = tk.DoubleVar(value=0.0)

        fila1 = ttk.Frame(p)
        fila1.pack(fill=tk.X, pady=6)
        ttk.Label(fila1, text="Articulación:", width=14).pack(side=tk.LEFT)
        cb = ttk.Combobox(fila1, textvariable=self.var_junta_4, values=lab.NOMBRES_JUNTAS, state="readonly", width=16)
        cb.pack(side=tk.LEFT, padx=6)
        cb.bind("<<ComboboxSelected>>", lambda _e: self._actualizar_rango_act4())

        self.lbl_rango_4 = ttk.Label(fila1, text="")
        self.lbl_rango_4.pack(side=tk.LEFT, padx=8)

        fila2 = ttk.Frame(p)
        fila2.pack(fill=tk.X, pady=8)
        ttk.Label(fila2, text="Ángulo (°):", width=14).pack(side=tk.LEFT)
        self.slider_act4 = tk.Scale(
            fila2, from_=-125, to=110, resolution=1.0,
            orient=tk.HORIZONTAL, variable=self.var_ang_4, length=380
        )
        self.slider_act4.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=6)

        btns = ttk.Frame(p)
        btns.pack(fill=tk.X, pady=12)
        ttk.Button(btns, text="Mover articulación seleccionada", command=self._ejecutar_act4_manual).pack(side=tk.LEFT, padx=4)
        ttk.Button(btns, text="Secuencia 3 poses (esta junta)", command=lambda: self._ejecutar_act4_auto(False)).pack(side=tk.LEFT, padx=4)
        ttk.Button(btns, text="Secuencia completa (todas las juntas)", command=lambda: self._ejecutar_act4_auto(True)).pack(side=tk.LEFT, padx=4)

        self._actualizar_rango_act4()

    def _actualizar_rango_act4(self):
        j = self.var_junta_4.get()
        li, ls = lab.DISTANCIA_SEGURA[j]
        self.slider_act4.config(from_=li, to=ls)
        self.var_ang_4.set(max(li, min(ls, self.var_ang_4.get())))
        self.lbl_rango_4.config(text=f"Rango seguro: [{li:.1f}°, {ls:.1f}°]")

    def _ejecutar_act4_manual(self):
        junta = self.var_junta_4.get()
        angulo = float(self.var_ang_4.get())
        def tarea():
            pos = self.monitor.leer_lista_deg()
            pos[lab.NOMBRES_JUNTAS.index(junta)] = angulo
            if lab.enviar_posicion(self.nodo, self.pub_ctrl, pos, self.err) is not None:
                lab.esperar_posicion(self.monitor, lab.NOMBRES_JUNTAS, pos)
                print(f"Act 4 | {junta.upper()} -> deseado: {angulo:.1f}° | medido: {self.monitor.leer_junta(junta):.2f}°")
        self._lanzar_tarea(f"Act 4 ({junta}={angulo:.0f}°)", tarea)

    def _ejecutar_act4_auto(self, todas: bool):
        pruebas = {
            'waist':    [-45.0, 30.0, 60.0],
            'shoulder': [-40.0, -15.0, 20.0],
            'elbow':    [-50.0, 25.0, 60.0],
            'wrist':    [-45.0, 20.0, 45.0],
            'gripper':  [-35.0, 15.0, 30.0],
        }
        juntas = lab.NOMBRES_JUNTAS if todas else [self.var_junta_4.get()]
        home = [0.0, 0.0, 0.0, 0.0, 0.0]

        def tarea():
            lab.enviar_posicion(self.nodo, self.pub_ctrl, home, self.err)
            lab.esperar_posicion(self.monitor, lab.NOMBRES_JUNTAS, home)
            for j in juntas:
                idx = lab.NOMBRES_JUNTAS.index(j)
                print(f"\nProbando {j.upper()}...")
                for ang in pruebas[j]:
                    pos = home.copy()
                    pos[idx] = ang
                    if lab.enviar_posicion(self.nodo, self.pub_ctrl, pos, self.err) is not None:
                        lab.esperar_posicion(self.monitor, lab.NOMBRES_JUNTAS, pos)
                        print(f"  {j}: deseado={ang:.1f}° | medido={self.monitor.leer_junta(j):.2f}°")
                lab.enviar_posicion(self.nodo, self.pub_ctrl, home, self.err)
                lab.esperar_posicion(self.monitor, lab.NOMBRES_JUNTAS, home)

        self._lanzar_tarea("Act 4 (Secuencia automática)", tarea)

    # --------------------------------------------------------------------------
    # PANEL ACTIVIDAD 5 — CALIBRACIÓN DE CERO Y ERROR ARTICULAR
    # --------------------------------------------------------------------------
    def _construir_panel_act5(self):
        p = ttk.LabelFrame(self.contenedor_central, text="Actividad 5 — Calibración de cero y error articular", padding=12)
        self.paneles["act5"] = p

        ttk.Label(p, text="Ejecuta las 5 posiciones de calibración, calcula error máximo, promedio y actualiza los offsets de cero.").pack(anchor=tk.W, pady=(0, 10))
        self.var_plot_act5 = tk.BooleanVar(value=True)
        self.var_aplicar_err_5 = tk.BooleanVar(value=True)
        ttk.Checkbutton(p, text="Mostrar gráficas de error al finalizar", variable=self.var_plot_act5).pack(anchor=tk.W, pady=2)
        ttk.Checkbutton(p, text="Aplicar nuevos offsets promedio en todo el menú", variable=self.var_aplicar_err_5).pack(anchor=tk.W, pady=2)

        ttk.Button(p, text="Ejecutar calibración (Actividad 5)", command=self._ejecutar_act5).pack(anchor=tk.W, pady=12)

    def _ejecutar_act5(self):
        posiciones = [
            [  0.0,   0.0,   0.0,   0.0,   0.0],
            [  8.0, -30.0,  16.0, -18.0,   4.0],
            [-28.0,  19.0, -36.0,  24.0, -10.0],
            [ 50.0, -34.0,  28.0, -42.0,   8.0],
            [ 35.0,  30.0,  19.5,  10.0,   0.0],
            [-11.0, -21.0,  -8.0, -14.0,  -4.0],
            [  0.0,   0.0,   0.0,   0.0,   0.0],
        ]

        def tarea():
            errores = {j: [] for j in lab.NOMBRES_JUNTAS}
            for pos in posiciones:
                msg = lab.enviar_posicion(self.nodo, self.pub_ctrl, pos, err=None)
                if msg is None:
                    continue
                lab.esperar_posicion(self.monitor, msg.name, pos)
                lectura = self.monitor.leer_junta()
                for i, j in enumerate(msg.name):
                    errores[j].append(round(pos[i] - float(lectura[j]), 6))

            resumen = {}
            for art, lista in errores.items():
                serie = lista[1:-1] if len(lista) > 2 else lista
                prom = round(sum(serie) / len(serie), 4)
                emax = round(max(abs(e) for e in serie), 4)
                resumen[art] = (serie, prom, emax)
                print(f"{art.upper():8s} | Máx: {emax:.4f}° | Promedio (offset): {prom:+.4f}°")
            return resumen

        def al_terminar(resumen):
            if not resumen:
                return
            if self.var_aplicar_err_5.get():
                self.err = [resumen[j][1] for j in lab.NOMBRES_JUNTAS]
                self.lbl_offsets.config(text=self._texto_offsets())
                print("Offsets actualizados:", self.err)
            if self.var_plot_act5.get():
                for art, (serie, prom, _emax) in resumen.items():
                    fig, ax = plt.subplots()
                    bar = ax.bar([f"Posición {i+1}" for i in range(len(serie))], serie)
                    ax.bar_label(bar, padding=3)
                    margen = (max(serie) - min(serie)) * 0.25 or 0.5
                    ax.set_ylim(min(min(serie), 0) - margen, max(max(serie), 0) + margen)
                    ax.axhline(y=prom, color="crimson", linestyle="--", linewidth=1.5, label=f"Promedio: {prom:.2f}°")
                    ax.axhline(0, color="black", linewidth=1)
                    ax.set_title(art.upper())
                    ax.set_xlabel("Posiciones")
                    ax.set_ylabel("Error (°)")
                    ax.legend()
                plt.show()

        self._lanzar_tarea("Actividad 5 (Calibración)", tarea, callback_fin=al_terminar)

    # --------------------------------------------------------------------------
    # PANEL ACTIVIDAD 6 — LÍMITES SEGUROS Y PRUEBA DE BLOQUEO
    # --------------------------------------------------------------------------
    def _construir_panel_act6(self):
        p = ttk.LabelFrame(self.contenedor_central, text="Actividad 6 — Límites seguros y protección por software", padding=12)
        self.paneles["act6"] = p

        cols = ("art", "inf", "sup")
        tabla = ttk.Treeview(p, columns=cols, show="headings", height=6)
        tabla.heading("art", text="Articulación")
        tabla.heading("inf", text="Límite inferior (°)")
        tabla.heading("sup", text="Límite superior (°)")
        for j in lab.NOMBRES_JUNTAS:
            li, ls = lab.DISTANCIA_SEGURA[j]
            tabla.insert("", tk.END, values=(j.upper(), f"{li:.1f}°", f"{ls:.1f}°"))
        tabla.pack(fill=tk.X, pady=(0, 12))

        prueba = ttk.LabelFrame(p, text="Prueba interactiva de bloqueo (revision con bloquear=True)", padding=10)
        prueba.pack(fill=tk.X)
        self.var_j6 = tk.StringVar(value="shoulder")
        self.var_a6 = tk.DoubleVar(value=50.0)
        ttk.Label(prueba, text="Articulación:").pack(side=tk.LEFT)
        ttk.Combobox(prueba, textvariable=self.var_j6, values=lab.NOMBRES_JUNTAS, state="readonly", width=12).pack(side=tk.LEFT, padx=6)
        ttk.Label(prueba, text="Ángulo de prueba (°):").pack(side=tk.LEFT)
        ttk.Entry(prueba, textvariable=self.var_a6, width=8).pack(side=tk.LEFT, padx=6)
        ttk.Button(prueba, text="Intentar enviar", command=self._probar_bloqueo_act6).pack(side=tk.LEFT, padx=8)

    def _probar_bloqueo_act6(self):
        j = self.var_j6.get()
        ang = float(self.var_a6.get())
        pos = [0.0, 0.0, 0.0, 0.0, 0.0]
        pos[lab.NOMBRES_JUNTAS.index(j)] = ang
        msg = lab.revision(self.nodo, pos, bloquear=True)
        if msg is None:
            messagebox.showinfo("Bloqueo verificado", f"El sistema bloqueó correctamente {j.upper()} = {ang:.1f}°.")
        else:
            messagebox.showinfo("Dentro de rango", f"{j.upper()} = {ang:.1f}° está dentro de límites seguros (no se envió movimiento).")

    # --------------------------------------------------------------------------
    # PANEL ACTIVIDAD 7 — MOVIMIENTO SIMULTÁNEO
    # --------------------------------------------------------------------------
    def _construir_panel_act7(self):
        p = ttk.LabelFrame(self.contenedor_central, text="Actividad 7 — Movimiento simultáneo", padding=12)
        self.paneles["act7"] = p
        texto = (
            "Ejecuta las 5 configuraciones definidas en Lab_5.actividad_7():\n"
            "  1. [  0,   0,   0,   0, 0]\n"
            "  2. [ 25,  25,  20, -20, 0]\n"
            "  3. [-35,  30, -30,  30, 0]  (hombro ajustado a límite seguro)\n"
            "  4. [ 85, -20,  55,  25, 0]\n"
            "  5. [ 80, -35,  55, -45, 0]"
        )
        ttk.Label(p, text=texto, font=("Consolas", 10), justify=tk.LEFT).pack(anchor=tk.W, pady=(0, 14))
        ttk.Button(
            p, text="Ejecutar Actividad 7 (Lab_5.py)",
            command=lambda: self._lanzar_tarea(
                "Actividad 7 (Simultáneo)",
                lambda: lab.actividad_7(self.nodo, self.monitor, self.pub_ctrl, self.err)
            )
        ).pack(anchor=tk.W)

    # --------------------------------------------------------------------------
    # PANEL ACTIVIDAD 8 — MOVIMIENTO SECUENCIAL
    # --------------------------------------------------------------------------
    def _construir_panel_act8(self):
        p = ttk.LabelFrame(self.contenedor_central, text="Actividad 8 — Movimiento secuencial", padding=12)
        self.paneles["act8"] = p
        texto = (
            "Ejecuta Lab_5.actividad_8() moviendo articulación por articulación en el orden:\n"
            "  1. Base (waist) -> 2. Hombro (shoulder) -> 3. Codo (elbow) -> 4. Muñeca (wrist) -> 5. Pinza (gripper)"
        )
        ttk.Label(p, text=texto, justify=tk.LEFT).pack(anchor=tk.W, pady=(0, 14))
        ttk.Button(
            p, text="Ejecutar Actividad 8 (Lab_5.py)",
            command=lambda: self._lanzar_tarea(
                "Actividad 8 (Secuencial)",
                lambda: lab.actividad_8(self.nodo, self.monitor, self.pub_ctrl, self.err)
            )
        ).pack(anchor=tk.W)

    # --------------------------------------------------------------------------
    # PANEL ACTIVIDAD 9 — INTERPOLACIÓN DE TRAYECTORIAS
    # --------------------------------------------------------------------------
    def _construir_panel_act9(self):
        p = ttk.LabelFrame(self.contenedor_central, text="Actividad 9 — Interpolación Lineal vs. Quíntica", padding=12)
        self.paneles["act9"] = p

        self.var_q0_9 = tk.StringVar(value="35.0, 30.0, 19.5, 10.0, 0.0")
        self.var_qf_9 = tk.StringVar(value="-11.0, -21.0, -8.0, -14.0, -4.0")
        self.var_T_9 = tk.DoubleVar(value=4.0)
        self.var_plot_9 = tk.BooleanVar(value=True)

        for lbl, var in [("Pose inicial q0 (°):", self.var_q0_9), ("Pose final qf (°):", self.var_qf_9)]:
            f = ttk.Frame(p)
            f.pack(fill=tk.X, pady=4)
            ttk.Label(f, text=lbl, width=18).pack(side=tk.LEFT)
            ttk.Entry(f, textvariable=var, width=38).pack(side=tk.LEFT, padx=6)

        f3 = ttk.Frame(p)
        f3.pack(fill=tk.X, pady=6)
        ttk.Label(f3, text="Duración T (s):", width=18).pack(side=tk.LEFT)
        ttk.Spinbox(f3, from_=1.0, to=10.0, increment=0.5, textvariable=self.var_T_9, width=8).pack(side=tk.LEFT, padx=6)
        ttk.Checkbutton(f3, text="Graficar subplots (Lineal vs Quíntica)", variable=self.var_plot_9).pack(side=tk.LEFT, padx=14)

        ttk.Button(p, text="Ejecutar Actividad 9", command=self._ejecutar_act9).pack(anchor=tk.W, pady=12)

    def _ejecutar_act9(self):
        try:
            q0 = [float(x.strip()) for x in self.var_q0_9.get().split(",")]
            qf = [float(x.strip()) for x in self.var_qf_9.get().split(",")]
            if len(q0) != 5 or len(qf) != 5:
                raise ValueError
        except ValueError:
            messagebox.showerror("Formato inválido", "Ingresa exactamente 5 números separados por comas.")
            return
        T = float(self.var_T_9.get())

        def tarea():
            t_lin, des_lin, med_lin = lab.ejecutar_trayectoria(
                self.nodo, self.monitor, self.pub_ctrl, self.err, q0, qf, T=T, metodo='lineal'
            )
            t_qui, des_qui, med_qui = lab.ejecutar_trayectoria(
                self.nodo, self.monitor, self.pub_ctrl, self.err, q0, qf, T=T, metodo='quintica'
            )
            return t_lin, des_lin, med_lin, t_qui, des_qui, med_qui

        def al_terminar(datos_graf):
            if not datos_graf or not self.var_plot_9.get():
                return
            t_lin, des_lin, med_lin, t_qui, des_qui, med_qui = datos_graf
            for art in med_lin:
                fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.5), sharey=True)
                todos = med_lin[art] + des_lin[art] + med_qui[art] + des_qui[art]
                margen = (max(todos) - min(todos)) * 0.15 or 5.0
                ylim = (min(todos) - margen, max(todos) + margen)

                ax1.plot(t_lin, med_lin[art], linewidth=1.8, label="Medida")
                ax1.plot(t_lin, des_lin[art], color="tab:orange", linestyle="--", linewidth=1.8, label="Deseada")
                ax1.axhline(0, color="black", linewidth=1)
                ax1.set_ylim(ylim)
                ax1.set_title("Interpolación Lineal")
                ax1.set_xlabel("Tiempo (s)")
                ax1.set_ylabel("Posición (°)")
                ax1.legend()

                ax2.plot(t_qui, med_qui[art], color="crimson", linewidth=1.8, label="Medida")
                ax2.plot(t_qui, des_qui[art], color="tab:green", linestyle="--", linewidth=1.8, label="Deseada")
                ax2.axhline(0, color="black", linewidth=1)
                ax2.set_ylim(ylim)
                ax2.set_title("Interpolación Quíntica")
                ax2.set_xlabel("Tiempo (s)")
                ax2.legend()

                fig.suptitle(art.upper())
                fig.tight_layout()
            plt.show()

        self._lanzar_tarea("Actividad 9 (Interpolación)", tarea, callback_fin=al_terminar)

    # --------------------------------------------------------------------------
    # PANEL ACTIVIDAD 10 — TRAYECTORIA SINUSOIDAL
    # --------------------------------------------------------------------------
    def _construir_panel_act10(self):
        p = ttk.LabelFrame(self.contenedor_central, text="Actividad 10 — Trayectoria sinusoidal (4 pruebas)", padding=12)
        self.paneles["act10"] = p

        self.var_j10 = tk.StringVar(value="waist")
        self.var_q0_10 = tk.DoubleVar(value=0.0)
        self.var_amp_10 = tk.StringVar(value="20.0, 40.0")
        self.var_frec_10 = tk.StringVar(value="0.2, 0.5")
        self.var_plot_10 = tk.BooleanVar(value=True)

        f1 = ttk.Frame(p)
        f1.pack(fill=tk.X, pady=4)
        ttk.Label(f1, text="Articulación:", width=18).pack(side=tk.LEFT)
        ttk.Combobox(f1, textvariable=self.var_j10, values=lab.NOMBRES_JUNTAS, state="readonly", width=14).pack(side=tk.LEFT, padx=6)
        ttk.Label(f1, text="Centro q0 (°):").pack(side=tk.LEFT, padx=(12, 4))
        ttk.Entry(f1, textvariable=self.var_q0_10, width=8).pack(side=tk.LEFT)

        for lbl, var in [("2 Amplitudes (°):", self.var_amp_10), ("2 Frecuencias (Hz):", self.var_frec_10)]:
            f = ttk.Frame(p)
            f.pack(fill=tk.X, pady=4)
            ttk.Label(f, text=lbl, width=18).pack(side=tk.LEFT)
            ttk.Entry(f, textvariable=var, width=22).pack(side=tk.LEFT, padx=6)

        ttk.Checkbutton(p, text="Graficar las 4 pruebas con Error máx y RMSE", variable=self.var_plot_10).pack(anchor=tk.W, pady=6)
        ttk.Button(p, text="Ejecutar Actividad 10", command=self._ejecutar_act10).pack(anchor=tk.W, pady=8)

    def _ejecutar_act10(self):
        art = self.var_j10.get()
        q0 = float(self.var_q0_10.get())
        try:
            amps = [float(x.strip()) for x in self.var_amp_10.get().split(",")]
            frecs = [float(x.strip()) for x in self.var_frec_10.get().split(",")]
            if len(amps) != 2 or len(frecs) != 2:
                raise ValueError
        except ValueError:
            messagebox.showerror("Formato inválido", "Ingresa exactamente 2 amplitudes y 2 frecuencias separadas por coma.")
            return

        def tarea():
            idx = lab.NOMBRES_JUNTAS.index(art)
            dt = 0.05
            pruebas = [(A, f) for A in amps for f in frecs]
            resultados = []
            for k, (A, f) in enumerate(pruebas):
                base = [0.0, 0.0, 0.0, 0.0, 0.0]
                base[idx] = q0
                lab.enviar_posicion(self.nodo, self.pub_ctrl, base, self.err)
                lab.esperar_posicion(self.monitor, lab.NOMBRES_JUNTAS, base)

                T = max(6.0, 2.0 / f)
                pasos = int(T / dt)
                tiempos, q_des, q_med = [], [], []
                t_ini = time.perf_counter()

                for paso in range(pasos + 1):
                    t_obj = paso * dt
                    ang = q0 + A * math.sin(2.0 * math.pi * f * t_obj)
                    pos = base.copy()
                    pos[idx] = ang
                    if lab.enviar_posicion(self.nodo, self.pub_ctrl, pos, self.err) is None:
                        break
                    while (time.perf_counter() - t_ini) < t_obj + dt:
                        rclpy.spin_once(self.monitor, timeout_sec=0.01)
                    tiempos.append(time.perf_counter() - t_ini)
                    q_des.append(ang)
                    q_med.append(self.monitor.angulos_deg.get(art, float('nan')))

                errores = [d - m for d, m in zip(q_des, q_med)]
                emax = max(abs(e) for e in errores)
                rmse = math.sqrt(sum(e**2 for e in errores) / len(errores))
                print(f"Prueba {k+1} | A={A:.1f}°, f={f:.2f} Hz | Máx: {emax:.2f}° | RMSE: {rmse:.2f}°")
                resultados.append((A, f, tiempos, q_des, q_med, emax, rmse))
            return resultados

        def al_terminar(resultados):
            if not resultados or not self.var_plot_10.get():
                return
            fig, axes = plt.subplots(2, 2, figsize=(11, 7.5))
            for k, (A, f, t, qd, qm, emax, rmse) in enumerate(resultados):
                ax = axes[k // 2][k % 2]
                ax.plot(t, qm, color="tab:blue", linewidth=1.8, label="Medida")
                ax.plot(t, qd, color="crimson", linestyle="--", linewidth=1.5, label="Deseada")
                ax.axhline(0, color="black", linewidth=0.8)
                ax.set_title(f"A={A}°, f={f} Hz | Máx={emax:.2f}° | RMSE={rmse:.2f}°")
                ax.set_xlabel("Tiempo (s)")
                ax.set_ylabel("Posición (°)")
                ax.legend()
            fig.suptitle(f"Trayectoria Sinusoidal — {art.upper()}")
            fig.tight_layout()
            plt.show()

        self._lanzar_tarea(f"Actividad 10 ({art})", tarea, callback_fin=al_terminar)

    # --------------------------------------------------------------------------
    # PANEL ACTIVIDAD 11 — CINEMÁTICA DIRECTA (DH)
    # --------------------------------------------------------------------------
    def _construir_panel_act11(self):
        p = ttk.LabelFrame(self.contenedor_central, text="Actividad 11 — Cinemática directa (Denavit-Hartenberg)", padding=12)
        self.paneles["act11"] = p

        self.var_mover_11 = tk.BooleanVar(value=False)
        ttk.Checkbutton(p, text="Mover también el robot a las 5 poses de la Actividad 7", variable=self.var_mover_11).pack(anchor=tk.W, pady=4)
        ttk.Button(
            p, text="Evaluar las 5 configuraciones (Lab_5.actividad_11)",
            command=lambda: self._lanzar_tarea(
                "Actividad 11 (FK)",
                lambda: lab.actividad_11(self.nodo, self.monitor, self.pub_ctrl, self.err, ejecutar_robot=self.var_mover_11.get())
            )
        ).pack(anchor=tk.W, pady=(4, 14))

        calc = ttk.LabelFrame(p, text="Calculadora rápida FK (q1, q2, q3, q4 -> x, y, z, R, P, Y)", padding=10)
        calc.pack(fill=tk.X)
        self.vars_fk_11 = [tk.DoubleVar(value=0.0) for _ in range(4)]
        fila = ttk.Frame(calc)
        fila.pack(fill=tk.X, pady=4)
        for i, nom in enumerate(["q1 (°):", "q2 (°):", "q3 (°):", "q4 (°):"]):
            ttk.Label(fila, text=nom).pack(side=tk.LEFT, padx=(6, 2))
            ttk.Entry(fila, textvariable=self.vars_fk_11[i], width=7).pack(side=tk.LEFT)
        ttk.Button(fila, text="Calcular", command=self._calcular_fk_manual).pack(side=tk.LEFT, padx=10)
        self.lbl_res_fk_11 = ttk.Label(calc, text="Resultado: --", font=("Consolas", 9, "bold"))
        self.lbl_res_fk_11.pack(anchor=tk.W, pady=(8, 0))

    def _calcular_fk_manual(self):
        q = [v.get() for v in self.vars_fk_11]
        res = lab.cinematica_directa(q[0], q[1], q[2], q[3])
        x, y, z, r, p, yw = res[0], res[1], res[2], res[3], res[4], res[5]
        txt = f"x={x:+.4f}m  y={y:+.4f}m  z={z:+.4f}m  |  Roll={r:+.2f}°  Pitch={p:+.2f}°  Yaw={yw:+.2f}°"
        self.lbl_res_fk_11.config(text=txt)
        print(f"FK {q} -> {txt}")

    # --------------------------------------------------------------------------
    # PANEL ACTIVIDAD 12 — CINEMÁTICA INVERSA
    # --------------------------------------------------------------------------
    def _construir_panel_act12(self):
        p = ttk.LabelFrame(self.contenedor_central, text="Actividad 12 — Cinemática inversa (IK)", padding=12)
        self.paneles["act12"] = p

        ttk.Button(
            p, text="Ejecutar rutina de 5 puntos + inalcanzable (Lab_5.actividad_12)",
            command=lambda: self._lanzar_tarea(
                "Actividad 12 (IK)",
                lambda: lab.actividad_12(self.nodo, self.monitor, self.pub_ctrl, self.err)
            )
        ).pack(anchor=tk.W, pady=(0, 14))

        prueba = ttk.LabelFrame(p, text="Prueba interactiva de punto cartesiano", padding=10)
        prueba.pack(fill=tk.X)
        self.v12_x = tk.DoubleVar(value=-0.22)
        self.v12_y = tk.DoubleVar(value=0.00)
        self.v12_z = tk.DoubleVar(value=0.15)
        self.v12_th = tk.DoubleVar(value=-45.0)
        self.v12_modo = tk.StringVar(value="auto")

        fila = ttk.Frame(prueba)
        fila.pack(fill=tk.X, pady=4)
        for lbl, var in [("X(m):", self.v12_x), ("Y(m):", self.v12_y), ("Z(m):", self.v12_z), ("θ(°):", self.v12_th)]:
            ttk.Label(fila, text=lbl).pack(side=tk.LEFT, padx=(6, 2))
            ttk.Entry(fila, textvariable=var, width=7).pack(side=tk.LEFT)
        ttk.Combobox(fila, textvariable=self.v12_modo, values=["auto", "arriba", "abajo"], state="readonly", width=8).pack(side=tk.LEFT, padx=8)
        ttk.Button(fila, text="Calcular e Ir", command=self._ir_punto_act12).pack(side=tk.LEFT, padx=6)

        self.lbl_res_ik_12 = ttk.Label(prueba, text="Solución: --", font=("Consolas", 9))
        self.lbl_res_ik_12.pack(anchor=tk.W, pady=(8, 0))

    def _ir_punto_act12(self):
        x, y, z, th = self.v12_x.get(), self.v12_y.get(), self.v12_z.get(), self.v12_th.get()
        modo = self.v12_modo.get()
        q_act = self.monitor.leer_lista_deg()
        mejor, _todas, detalle = llamar_ik_segura(x, y, z, th, q_actual=q_act, gripper_deg=q_act[4], modo=modo)
        if mejor is None:
            self.lbl_res_ik_12.config(text=f"NO VÁLIDO: {detalle}")
            messagebox.showwarning("IK no válida", detalle)
            return
        q_dest = mejor['q']
        self.lbl_res_ik_12.config(text=f"{detalle} -> {[round(v, 1) for v in q_dest]}")
        self._lanzar_tarea(
            "Act 12 (Punto IK)",
            lambda: lab.ejecutar_trayectoria(
                self.nodo, self.monitor, self.pub_ctrl, self.err,
                q_act, q_dest, T=2.5, metodo='quintica', esperar_inicio=False
            )
        )

    # --------------------------------------------------------------------------
    # PANEL ACTIVIDAD 13 — ENSEÑANZA Y REPETICIÓN DE POSES (INTERACTIVA COMPLETA)
    # --------------------------------------------------------------------------
    def _construir_panel_act13(self):
        p = ttk.LabelFrame(self.contenedor_central, text="Actividad 13 — Enseñanza y repetición de poses (YAML)", padding=10)
        self.paneles["act13"] = p

        # Dividido en 2 bloques: Izquierda (posicionar robot) | Derecha (gestión y reproducción YAML)
        mitad_izq = ttk.Frame(p)
        mitad_izq.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 8))

        mitad_der = ttk.Frame(p)
        mitad_der.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        # ---- BLOQUE IZQUIERDO: MOVER EL ROBOT (Manual / Articular / IK) ----
        manual_box = ttk.LabelFrame(mitad_izq, text="1. Posicionar el robot (Manual o Sliders)", padding=8)
        manual_box.pack(fill=tk.BOTH, expand=True)

        fila_man = ttk.Frame(manual_box)
        fila_man.pack(fill=tk.X, pady=(0, 6))
        ttk.Button(fila_man, text="Torque OFF (Mover a mano)", command=lambda: self._accion_torque(False)).pack(side=tk.LEFT, padx=2)
        ttk.Button(fila_man, text="Torque ON", command=lambda: self._accion_torque(True)).pack(side=tk.LEFT, padx=2)
        ttk.Button(fila_man, text="Sincronizar sliders", command=self._sincronizar_sliders_act13).pack(side=tk.RIGHT, padx=2)

        nb13 = ttk.Notebook(manual_box)
        nb13.pack(fill=tk.BOTH, expand=True)

        # Subpestaña A: Sliders articulares
        tab_art = ttk.Frame(nb13, padding=8)
        nb13.add(tab_art, text=" Articular ")
        self.vars_art_13 = {}
        self.lbls_art_13 = {}
        for fila, nom in enumerate(lab.NOMBRES_JUNTAS):
            li, ls = lab.DISTANCIA_SEGURA[nom]
            var = tk.DoubleVar(value=0.0)
            self.vars_art_13[nom] = var
            ttk.Label(tab_art, text=nom.upper(), width=10).grid(row=fila, column=0, sticky=tk.W, pady=5)
            tk.Scale(
                tab_art, from_=li, to=ls, resolution=0.5, orient=tk.HORIZONTAL,
                variable=var, showvalue=False, length=180,
                command=lambda _v, n=nom: self._on_slider_art_13(n)
            ).grid(row=fila, column=1, sticky=tk.EW, padx=4)
            lbl = ttk.Label(tab_art, text="0.0°", width=7, anchor=tk.E)
            lbl.grid(row=fila, column=2)
            self.lbls_art_13[nom] = lbl
        tab_art.columnconfigure(1, weight=1)

        self.var_rt_art_13 = tk.BooleanVar(value=False)
        f_ab = ttk.Frame(tab_art)
        f_ab.grid(row=6, column=0, columnspan=3, sticky=tk.EW, pady=(10, 0))
        ttk.Button(f_ab, text="Mover suave", command=self._mover_art_13_suave).pack(side=tk.LEFT, padx=2)
        ttk.Button(f_ab, text="Directo", command=self._mover_art_13_directo).pack(side=tk.LEFT, padx=2)
        ttk.Checkbutton(f_ab, text="Tiempo real", variable=self.var_rt_art_13).pack(side=tk.LEFT, padx=8)

        # Subpestaña B: Sliders IK
        tab_ik = ttk.Frame(nb13, padding=8)
        nb13.add(tab_ik, text=" Cinemática Inversa (IK) ")
        self.v13_x = tk.DoubleVar(value=-0.22)
        self.v13_y = tk.DoubleVar(value=0.00)
        self.v13_z = tk.DoubleVar(value=0.14)
        self.v13_th = tk.DoubleVar(value=-45.0)
        self.v13_grip = tk.DoubleVar(value=0.0)
        self.v13_modo_ik = tk.StringVar(value="auto")
        self.var_rt_ik_13 = tk.BooleanVar(value=False)

        cfg_ik = [
            ("X (m)",     self.v13_x,   -0.26,  0.30, 0.005),
            ("Y (m)",     self.v13_y,   -0.28,  0.28, 0.005),
            ("Z (m)",     self.v13_z,    0.05,  0.42, 0.005),
            ("Theta (°)", self.v13_th,  -90.0,  90.0, 1.0),
            ("Pinza (°)", self.v13_grip, lab.DISTANCIA_SEGURA['gripper'][0], lab.DISTANCIA_SEGURA['gripper'][1], 1.0),
        ]
        self.lbls_ik_13 = {}
        for fila, (etiq, var, vmin, vmax, res) in enumerate(cfg_ik):
            ttk.Label(tab_ik, text=etiq, width=10).grid(row=fila, column=0, sticky=tk.W, pady=4)
            tk.Scale(
                tab_ik, from_=vmin, to=vmax, resolution=res, orient=tk.HORIZONTAL,
                variable=var, showvalue=False, length=180,
                command=lambda _v: self._on_slider_ik_13()
            ).grid(row=fila, column=1, sticky=tk.EW, padx=4)
            lbl = ttk.Label(tab_ik, text=f"{var.get():.2f}", width=7, anchor=tk.E)
            lbl.grid(row=fila, column=2)
            self.lbls_ik_13[etiq] = (lbl, var)
        tab_ik.columnconfigure(1, weight=1)

        f_m = ttk.Frame(tab_ik)
        f_m.grid(row=5, column=0, columnspan=3, sticky=tk.W, pady=4)
        for txt, val in [("Auto", "auto"), ("Codo arriba", "arriba"), ("Codo abajo", "abajo")]:
            ttk.Radiobutton(f_m, text=txt, variable=self.v13_modo_ik, value=val, command=self._on_slider_ik_13).pack(side=tk.LEFT, padx=4)

        self.lbl_ik13_estado = tk.Label(tab_ik, text="Listo", bg="#e5e7eb", fg="#111827", anchor=tk.W, padx=6, pady=4, wraplength=290)
        self.lbl_ik13_estado.grid(row=6, column=0, columnspan=3, sticky=tk.EW, pady=4)

        f_ib = ttk.Frame(tab_ik)
        f_ib.grid(row=7, column=0, columnspan=3, sticky=tk.EW, pady=4)
        ttk.Button(f_ib, text="Ir suave (IK)", command=self._mover_ik_13_suave).pack(side=tk.LEFT, padx=2)
        ttk.Checkbutton(f_ib, text="Tiempo real", variable=self.var_rt_ik_13).pack(side=tk.LEFT, padx=8)

        # ---- BLOQUE DERECHO: CAPTURA, LISTA DE 8+ POSES, REPRODUCCIÓN Y YAML ----
        cap_box = ttk.LabelFrame(mitad_der, text="2. Guardar y reproducir poses (YAML)", padding=8)
        cap_box.pack(fill=tk.BOTH, expand=True)

        fila_nom = ttk.Frame(cap_box)
        fila_nom.pack(fill=tk.X, pady=(0, 6))
        ttk.Label(fila_nom, text="Nombre:").pack(side=tk.LEFT)
        self.entry_nom_13 = ttk.Entry(fila_nom, width=18)
        self.entry_nom_13.pack(side=tk.LEFT, padx=5, fill=tk.X, expand=True)
        ttk.Button(fila_nom, text="+ Capturar pose actual", command=self._capturar_pose_13).pack(side=tk.LEFT)

        self.lbl_contador_13 = tk.Label(
            cap_box, text="Poses registradas: 0 / 8 (mínimo requerido)",
            bg="#fef3c7", fg="#92400e", font=("Segoe UI", 9, "bold"), pady=4
        )
        self.lbl_contador_13.pack(fill=tk.X, pady=(0, 6))

        self.lista_poses_13 = tk.Listbox(cap_box, height=11, font=("Consolas", 8))
        self.lista_poses_13.pack(fill=tk.BOTH, expand=True, pady=(0, 6))

        # Botones de edición de lista
        f_ed = ttk.Frame(cap_box)
        f_ed.pack(fill=tk.X, pady=(0, 8))
        ttk.Button(f_ed, text="▲ Subir", width=8, command=lambda: self._mover_item_13(-1)).pack(side=tk.LEFT, padx=2)
        ttk.Button(f_ed, text="▼ Bajar", width=8, command=lambda: self._mover_item_13(1)).pack(side=tk.LEFT, padx=2)
        ttk.Button(f_ed, text="Ir a pose", command=self._ir_pose_sel_13).pack(side=tk.LEFT, padx=4)
        ttk.Button(f_ed, text="Eliminar", command=self._eliminar_pose_13).pack(side=tk.RIGHT, padx=2)

        # Parámetros de reproducción
        f_rep = ttk.Frame(cap_box)
        f_rep.pack(fill=tk.X, pady=(0, 8))
        self.var_t_trans_13 = tk.DoubleVar(value=2.0)
        self.var_met_13 = tk.StringVar(value="quintica")
        self.var_bucle_13 = tk.BooleanVar(value=False)

        ttk.Label(f_rep, text="Tiempo (s):").pack(side=tk.LEFT)
        ttk.Spinbox(f_rep, from_=0.4, to=10.0, increment=0.2, textvariable=self.var_t_trans_13, width=5).pack(side=tk.LEFT, padx=4)
        ttk.Combobox(f_rep, textvariable=self.var_met_13, values=["quintica", "cubica", "lineal"], state="readonly", width=9).pack(side=tk.LEFT, padx=4)
        ttk.Checkbutton(f_rep, text="Bucle", variable=self.var_bucle_13).pack(side=tk.LEFT, padx=6)

        # Reproducir / Detener
        f_play = ttk.Frame(cap_box)
        f_play.pack(fill=tk.X, pady=(0, 8))
        tk.Button(
            f_play, text="▶ Reproducir en orden", bg="#15803d", fg="white",
            font=("Segoe UI", 9, "bold"), pady=4, command=self._reproducir_poses_13
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        tk.Button(
            f_play, text="■ Detener", bg="#dc2626", fg="white",
            font=("Segoe UI", 9, "bold"), pady=4, command=self._detener_todo
        ).pack(side=tk.RIGHT, padx=(4, 0))

        # Guardar / Cargar YAML
        f_yaml = ttk.Frame(cap_box)
        f_yaml.pack(fill=tk.X)
        ttk.Button(f_yaml, text="Guardar YAML", command=self._guardar_yaml_13).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 3))
        ttk.Button(f_yaml, text="Cargar YAML", command=self._cargar_yaml_13).pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=(3, 0))

        self._on_slider_ik_13()

    # ---- Callbacks Actividad 13 ----
    def _on_slider_art_13(self, nombre):
        self.lbls_art_13[nombre].config(text=f"{self.vars_art_13[nombre].get():+.1f}°")
        if self.var_rt_art_13.get() and not self.ocupado:
            ahora = time.time()
            if (ahora - self.ultimo_envio_rt) >= 0.05:
                self.ultimo_envio_rt = ahora
                q = [self.vars_art_13[n].get() for n in lab.NOMBRES_JUNTAS]
                lab.enviar_posicion(self.nodo, self.pub_real, q, self.err)

    def _mover_art_13_directo(self):
        if self.ocupado:
            return
        q = [self.vars_art_13[n].get() for n in lab.NOMBRES_JUNTAS]
        lab.enviar_posicion(self.nodo, self.pub_real, q, self.err)

    def _mover_art_13_suave(self):
        q_dest = [self.vars_art_13[n].get() for n in lab.NOMBRES_JUNTAS]
        T = float(self.var_t_trans_13.get())
        met = self.var_met_13.get()
        def tarea():
            q_act = self.monitor.leer_lista_deg()
            lab.ejecutar_trayectoria(
                self.nodo, self.monitor, self.pub_ctrl, self.err,
                q_act, q_dest, T=T, metodo=met, esperar_inicio=False
            )
        self._lanzar_tarea("Act 13 (Mover articular)", tarea)

    def _on_slider_ik_13(self):
        for etiq, (lbl, var) in self.lbls_ik_13.items():
            lbl.config(text=f"{var.get():.1f}°" if "°" in etiq else f"{var.get():.3f}")
        q_act = self.monitor.leer_lista_deg() if self.monitor.angulos_deg else [0.0]*5
        mejor, _todas, detalle = llamar_ik_segura(
            self.v13_x.get(), self.v13_y.get(), self.v13_z.get(),
            self.v13_th.get(), q_actual=q_act, gripper_deg=self.v13_grip.get(),
            modo=self.v13_modo_ik.get()
        )
        self.ultima_sol_ik_13 = mejor
        if mejor is not None:
            q = [round(v, 1) for v in mejor['q']]
            self.lbl_ik13_estado.config(text=f"{detalle} | {q}", bg="#dcfce7", fg="#166534")
            if self.var_rt_ik_13.get() and not self.ocupado:
                ahora = time.time()
                if (ahora - self.ultimo_envio_rt) >= 0.05:
                    self.ultimo_envio_rt = ahora
                    lab.enviar_posicion(self.nodo, self.pub_real, mejor['q'], self.err)
        else:
            self.lbl_ik13_estado.config(text=f"NO VÁLIDO: {detalle}", bg="#fee2e2", fg="#991b1b")

    def _mover_ik_13_suave(self):
        if self.ultima_sol_ik_13 is None:
            messagebox.showwarning("IK no válida", "Ajusta los sliders hasta una posición alcanzable.")
            return
        q_dest = list(self.ultima_sol_ik_13['q'])
        T = float(self.var_t_trans_13.get())
        met = self.var_met_13.get()
        def tarea():
            q_act = self.monitor.leer_lista_deg()
            lab.ejecutar_trayectoria(
                self.nodo, self.monitor, self.pub_ctrl, self.err,
                q_act, q_dest, T=T, metodo=met, esperar_inicio=False
            )
        self._lanzar_tarea("Act 13 (Mover IK)", tarea)

    def _sincronizar_sliders_act13(self):
        if not self.monitor.angulos_deg:
            return
        q = [self.monitor.angulos_deg.get(n, 0.0) for n in lab.NOMBRES_JUNTAS]
        for n, v in zip(lab.NOMBRES_JUNTAS, q):
            self.vars_art_13[n].set(round(v, 1))
            self.lbls_art_13[n].config(text=f"{v:+.1f}°")
        fk = lab.cinematica_directa(q[0], q[1], q[2], q[3])
        self.v13_x.set(round(fk[0], 3))
        self.v13_y.set(round(fk[1], 3))
        self.v13_z.set(round(fk[2], 3))
        self.v13_grip.set(round(q[4], 1))
        self._on_slider_ik_13()

    def _refrescar_lista_13(self):
        self.lista_poses_13.delete(0, tk.END)
        for i, p in enumerate(self.poses_act13, start=1):
            angs = ", ".join(f"{v:+5.1f}" for v in p['angulos_deg'])
            self.lista_poses_13.insert(tk.END, f"{i:2d}. {p['nombre']:14s} [{angs}]")
        n = len(self.poses_act13)
        if n >= 8:
            self.lbl_contador_13.config(text=f"Poses registradas: {n} / 8 (requisito cumplido)", bg="#dcfce7", fg="#166534")
        else:
            self.lbl_contador_13.config(text=f"Poses registradas: {n} / 8 (faltan {8 - n})", bg="#fef3c7", fg="#92400e")

    def _capturar_pose_13(self):
        if not self.monitor.angulos_deg:
            messagebox.showwarning("Sin datos", "Aún no llegan lecturas de /joint_states.")
            return
        nombre = self.entry_nom_13.get().strip() or f"pose_{len(self.poses_act13) + 1}"
        q = [round(self.monitor.angulos_deg.get(n, 0.0), 2) for n in lab.NOMBRES_JUNTAS]
        self.poses_act13.append({'nombre': nombre, 'angulos_deg': q})
        self.entry_nom_13.delete(0, tk.END)
        self._refrescar_lista_13()
        print(f"Act 13 | Pose capturada '{nombre}': {q}")

    def _mover_item_13(self, delta):
        sel = self.lista_poses_13.curselection()
        if not sel:
            return
        i = sel[0]
        j = i + delta
        if 0 <= j < len(self.poses_act13):
            self.poses_act13[i], self.poses_act13[j] = self.poses_act13[j], self.poses_act13[i]
            self._refrescar_lista_13()
            self.lista_poses_13.selection_set(j)

    def _eliminar_pose_13(self):
        sel = self.lista_poses_13.curselection()
        if not sel:
            return
        borrada = self.poses_act13.pop(sel[0])
        self._refrescar_lista_13()
        print(f"Act 13 | Pose eliminada: '{borrada['nombre']}'")

    def _ir_pose_sel_13(self):
        sel = self.lista_poses_13.curselection()
        if not sel:
            return
        pose = self.poses_act13[sel[0]]
        T = float(self.var_t_trans_13.get())
        met = self.var_met_13.get()
        def tarea():
            q_act = self.monitor.leer_lista_deg()
            lab.ejecutar_trayectoria(
                self.nodo, self.monitor, self.pub_ctrl, self.err,
                q_act, pose['angulos_deg'], T=T, metodo=met, esperar_inicio=False
            )
        self._lanzar_tarea(f"Act 13 -> {pose['nombre']}", tarea)

    def _reproducir_poses_13(self):
        if not self.poses_act13:
            messagebox.showinfo("Sin poses", "Captura o carga al menos una pose antes de reproducir.")
            return
        copia_poses = list(self.poses_act13)
        bucle = self.var_bucle_13.get()

        def tarea():
            lab.cambiar_torque(self.nodo, True)
            q_prev = self.monitor.leer_lista_deg()
            while True:
                for idx, p in enumerate(copia_poses, start=1):
                    if self.stop_event.is_set():
                        raise MovimientoDetenido()
                    T = max(0.3, float(self.var_t_trans_13.get()))
                    met = self.var_met_13.get()
                    print(f"Act 13 [{idx}/{len(copia_poses)}] -> '{p['nombre']}' ({T:.1f}s): {p['angulos_deg']}")
                    lab.ejecutar_trayectoria(
                        self.nodo, self.monitor, self.pub_ctrl, self.err,
                        q_prev, p['angulos_deg'], T=T, metodo=met, esperar_inicio=False
                    )
                    q_prev = list(p['angulos_deg'])
                if not bucle:
                    break

        self._lanzar_tarea("Actividad 13 (Reproducción)", tarea)

    def _guardar_yaml_13(self):
        ruta = filedialog.asksaveasfilename(
            defaultextension=".yaml", initialfile=os.path.basename(self.archivo_yaml_act13),
            initialdir=DIR_ACTUAL, filetypes=[("YAML", "*.yaml *.yml")]
        )
        if not ruta:
            return
        datos = {
            'tiempo_transicion': float(self.var_t_trans_13.get()),
            'poses': self.poses_act13,
        }
        with open(ruta, 'w', encoding='utf-8') as f:
            yaml.safe_dump(datos, f, sort_keys=False, allow_unicode=True)
        self.archivo_yaml_act13 = ruta
        print(f"Act 13 | YAML guardado en {ruta} ({len(self.poses_act13)} poses).")

    def _cargar_yaml_13(self):
        ruta = filedialog.askopenfilename(initialdir=DIR_ACTUAL, filetypes=[("YAML", "*.yaml *.yml")])
        if not ruta:
            return
        try:
            with open(ruta, 'r', encoding='utf-8') as f:
                datos = yaml.safe_load(f) or {}
            self.poses_act13 = datos.get('poses', [])
            if 'tiempo_transicion' in datos:
                self.var_t_trans_13.set(float(datos['tiempo_transicion']))
            self.archivo_yaml_act13 = ruta
            self._refrescar_lista_13()
            print(f"Act 13 | Cargadas {len(self.poses_act13)} poses desde {ruta}.")
        except Exception as exc:
            messagebox.showerror("Error al cargar YAML", str(exc))

    # --------------------------------------------------------------------------
    # PANEL ACTIVIDAD 14 — TRAZADO DE FIGURA
    # --------------------------------------------------------------------------
    def _construir_panel_act14(self):
        p = ttk.LabelFrame(self.contenedor_central, text="Actividad 14 — Trazado de figura (IK + Marker RViz)", padding=12)
        self.paneles["act14"] = p

        self.var_fig_14 = tk.StringVar(value="cuadrado")
        ttk.Label(p, text="Selecciona la figura definida en Lab_5.actividad_14() y ejecútala sobre el plano calibrado:").pack(anchor=tk.W, pady=(0, 10))
        fila = ttk.Frame(p)
        fila.pack(anchor=tk.W, pady=6)
        for fig in ["cuadrado", "triangulo", "circulo"]:
            ttk.Radiobutton(fila, text=fig.capitalize(), variable=self.var_fig_14, value=fig).pack(side=tk.LEFT, padx=10)

        ttk.Button(
            p, text="Ejecutar trazado (Lab_5.actividad_14)",
            command=lambda: self._lanzar_tarea(
                f"Actividad 14 ({self.var_fig_14.get()})",
                lambda: lab.actividad_14(self.nodo, self.monitor, self.pub_ctrl, self.err, figura=self.var_fig_14.get())
            )
        ).pack(anchor=tk.W, pady=12)

    # --------------------------------------------------------------------------
    # PANEL ACTIVIDAD 15 — COREOGRAFÍA ROBÓTICA
    # --------------------------------------------------------------------------
    def _construir_panel_act15(self):
        p = ttk.LabelFrame(self.contenedor_central, text="Actividad 15 — Reto final: Coreografía robótica", padding=12)
        self.paneles["act15"] = p

        texto = (
            "Ejecuta Lab_5.actividad_15() sin intervención manual:\n"
            "  • Canción: 'Pedro, Pedro, Pe-'\n"
            "  • Duración aproximada: 50 segundos (mínimo 45 s)\n"
            "  • Inicia y finaliza en HOME [0, 0, 0, 0, 0] usando las 5 articulaciones."
        )
        ttk.Label(p, text=texto, justify=tk.LEFT).pack(anchor=tk.W, pady=(0, 14))
        tk.Button(
            p, text="▶ Iniciar Coreografía (Lab_5.actividad_15)",
            bg="#7c3aed", fg="white", font=("Segoe UI", 10, "bold"),
            padx=14, pady=6,
            command=lambda: self._lanzar_tarea(
                "Actividad 15 (Coreografía)",
                lambda: lab.actividad_15(self.nodo, self.monitor, self.pub_ctrl, self.err)
            )
        ).pack(anchor=tk.W)

    # --------------------------------------------------------------------------
    # BUCLE PERIÓDICO ROS 2 + TELEMETRÍA + CONSOLA
    # --------------------------------------------------------------------------
    def _limpiar_log(self):
        self.txt_log.config(state=tk.NORMAL)
        self.txt_log.delete("1.0", tk.END)
        self.txt_log.config(state=tk.DISABLED)

    def _ciclo_ros(self):
        if rclpy.ok():
            # Solo hace spin_once aquí cuando Lab_5.py NO está haciendo spin_once en segundo plano
            if not self.ocupado:
                rclpy.spin_once(self.monitor, timeout_sec=0.0)

            if self.pub_real.get_subscription_count() > 0:
                self.lbl_conexion.config(text=" CONECTADO ", bg="#15803d")
            else:
                self.lbl_conexion.config(text=" SIN CONTROLADOR ", bg="#b91c1c")

            if self.monitor.angulos_deg:
                q = [self.monitor.angulos_deg.get(n, 0.0) for n in lab.NOMBRES_JUNTAS]
                self.lbl_tel_juntas.config(
                    text=(
                        f"waist:    {q[0]:+6.2f}° | shoulder: {q[1]:+6.2f}°\n"
                        f"elbow:    {q[2]:+6.2f}° | wrist:    {q[3]:+6.2f}°\n"
                        f"gripper:  {q[4]:+6.2f}°"
                    )
                )
                fk = lab.cinematica_directa(q[0], q[1], q[2], q[3])
                self.lbl_tel_fk.config(text=f"TCP: x={fk[0]:+.3f}m  y={fk[1]:+.3f}m  z={fk[2]:+.3f}m")

        # Vaciar cola de consola en el widget Text
        if not self.cola_log.empty():
            self.txt_log.config(state=tk.NORMAL)
            while not self.cola_log.empty():
                self.txt_log.insert(tk.END, self.cola_log.get_nowait())
            self.txt_log.see(tk.END)
            self.txt_log.config(state=tk.DISABLED)

        self.root.after(50, self._ciclo_ros)

    def cerrar(self):
        self.stop_event.set()
        sys.stdout = self._stdout_original


def main():
    rclpy.init()
    nodo = Node('menu_actividades_pincher')
    pub = nodo.create_publisher(JointState, '/pincher/command', 10)
    monitor = lab.MonitorLocal()

    root = tk.Tk()
    app = MenuActividadesApp(root, nodo, monitor, pub)

    def al_cerrar():
        app.cerrar()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", al_cerrar)
    try:
        root.mainloop()
    finally:
        app.cerrar()
        monitor.destroy_node()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()