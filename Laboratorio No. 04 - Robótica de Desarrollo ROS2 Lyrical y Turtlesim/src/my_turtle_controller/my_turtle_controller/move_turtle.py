#!/usr/bin/env python3
# ==============================================================================
# Laboratorio No. 04 - Robótica de Desarrollo (2026-II)
# Introducción a ROS 2 Lyrical Luth - Turtlesim
# Grupo 7B: Santiago Gómez Camargo (S G C) y Samuel David Osorio Gutiérrez (S D O G)
# Nodo: /turtle_controller (move_turtle.py)
# ==============================================================================

import math
import os
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import Empty
from turtlesim_msgs.msg import Pose
from turtlesim_msgs.srv import SetPen, TeleportAbsolute


MENU_CONTROLES = """
======================================================================
   CONTROLADOR TURTLESIM - ROS 2 LYRICAL LUTH (Lab 04 - UNAL LabSIR)
======================================================================
  Control manual (turtle1):
    Flecha ↑ / ↓    : Avanzar / Retroceder
    Flecha ← / →    : Girar a la izquierda / derecha

  Acciones y trayectorias automáticas:
    s (minúscula)   : Dibujar un cuadrado
    t               : Dibujar un triángulo equilátero
    r               : Reiniciar posición de turtle1 al centro
    p               : Activar / desactivar el lápiz de dibujo
    a               : Trayectoria automática con evasión de bordes
    q               : Detener completamente el movimiento
    x               : Limpiar los trazos de la pantalla (/clear)

  Iniciales del equipo (S G C  y  S D O G):
    S (Shift + S)   : Dibujar la letra S
    g               : Dibujar la letra G
    c               : Dibujar la letra C
    d               : Dibujar la letra D
    o               : Dibujar la letra O
    1               : Dibujar iniciales S - G - C en secuencia
    2               : Dibujar iniciales S - D - O - G en secuencia

  Salir:
    Ctrl + C        : Apagado seguro del nodo
======================================================================
"""


class TurtleController(Node):
    """
    Nodo ROS 2 para controlar la tortuga principal (turtle1) en Turtlesim.

    Implementa:
    - Publicación continua en /turtle1/cmd_vel (geometry_msgs/msg/Twist).
    - Suscripción a /turtle1/pose (turtlesim_msgs/msg/Pose).
    - Llamadas asíncronas a servicios /turtle1/set_pen, /turtle1/teleport_absolute
      y /clear (turtlesim_msgs/srv y std_srvs/srv).
    - Parámetros ROS 2 configurables en tiempo de ejecución.
    - Lectura de teclado no bloqueante y ejecución concurrente de trayectorias
      sin bloquear el executor (rclpy.spin).
    """

    ARENA_SIZE = 11.088889
    CENTER_POS = 5.544445

    def __init__(self):
        super().__init__('turtle_controller')

        # ------------------------------------------------------------------
        # 1. PARÁMETROS ROS 2 (configurables con --ros-args o ros2 param)
        # ------------------------------------------------------------------
        self.declare_parameter('linear_speed', 1.8)
        self.declare_parameter('angular_speed', 2.0)
        self.declare_parameter('manual_timeout', 0.55)
        self.declare_parameter('border_margin', 1.2)

        # ------------------------------------------------------------------
        # 2. PUBLICADORES Y SUSCRIPTORES (Tópicos)
        # ------------------------------------------------------------------
        self.publisher_ = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.pose_subscriber = self.create_subscription(
            Pose,
            '/turtle1/pose',
            self.pose_callback,
            10,
        )

        # ------------------------------------------------------------------
        # 3. CLIENTES DE SERVICIOS (Request / Response)
        # ------------------------------------------------------------------
        self.teleport_client = self.create_client(
            TeleportAbsolute,
            '/turtle1/teleport_absolute',
        )
        self.set_pen_client = self.create_client(SetPen, '/turtle1/set_pen')
        self.clear_client = self.create_client(Empty, '/clear')

        # ------------------------------------------------------------------
        # 4. ESTADO INTERNO Y SINCRONIZACIÓN DE HILOS
        # ------------------------------------------------------------------
        self.current_pose = None
        self.pen_enabled = True

        self._motion_lock = threading.Lock()
        self.motion_active = False
        self.current_twist = Twist()
        self.last_manual_time = 0.0

        self._traj_lock = threading.Lock()
        self._active_stop_event = None
        self._active_thread = None

        self._shutdown_event = threading.Event()
        self._border_turn_sign = 1.0

        # ------------------------------------------------------------------
        # 5. TEMPORIZADOR DE CONTROL MANUAL (50 Hz)
        # ------------------------------------------------------------------
        self.motion_timer = self.create_timer(0.02, self.publish_current_motion)

        # ------------------------------------------------------------------
        # 6. HILO DEDICADO PARA LECTURA DE TECLADO NO BLOQUEANTE
        # ------------------------------------------------------------------
        self.keyboard_thread = threading.Thread(
            target=self.escuchar_teclado,
            daemon=True,
        )
        self.keyboard_thread.start()

        self.get_logger().info('Nodo /turtle_controller iniciado correctamente en ROS 2 Lyrical.')
        print(MENU_CONTROLES, flush=True)

    # ======================================================================
    # CALLBACKS DE TÓPICOS Y TIMERS
    # ======================================================================

    def pose_callback(self, msg: Pose):
        """Almacena la pose más reciente publicada en /turtle1/pose."""
        self.current_pose = msg

    def publish_current_motion(self):
        """
        Publica el comando de velocidad manual mientras el usuario mantenga
        presionada una flecha. Incluye watchdog de seguridad para detener la
        tortuga automáticamente al soltar la tecla.
        """
        with self._motion_lock:
            if not self.motion_active:
                return

            timeout = float(self.get_parameter('manual_timeout').value)
            if (time.monotonic() - self.last_manual_time) > timeout:
                self.motion_active = False
                self.current_twist = Twist()
                self._stop_turtle()
                return

            twist_to_pub = Twist()
            twist_to_pub.linear.x = self.current_twist.linear.x
            twist_to_pub.angular.z = self.current_twist.angular.z

        self.publisher_.publish(twist_to_pub)

    # ======================================================================
    # UTILIDADES DE MOVIMIENTO Y SERVICIOS (MODULARES)
    # ======================================================================

    def _stop_turtle(self):
        """Publica velocidad lineal y angular cero en /turtle1/cmd_vel."""
        if rclpy.ok():
            self.publisher_.publish(Twist())

    def _cancelar_trayectoria_activa(self):
        """Señaliza la interrupción inmediata de cualquier trayectoria en curso."""
        with self._traj_lock:
            if self._active_stop_event is not None:
                self._active_stop_event.set()

    def iniciar_trayectoria(self, target_func):
        """
        Ejecuta una trayectoria automática en un hilo secundario sin bloquear
        el bucle principal de ROS 2, garantizando que no existan dos
        trayectorias superpuestas simultáneamente.
        """
        with self._motion_lock:
            self.motion_active = False
            self.current_twist = Twist()

        with self._traj_lock:
            prev_event = self._active_stop_event
            prev_thread = self._active_thread
            if prev_event is not None:
                prev_event.set()

            new_event = threading.Event()
            self._active_stop_event = new_event

            def worker():
                if prev_thread is not None and prev_thread.is_alive():
                    prev_thread.join(timeout=1.5)
                if not new_event.is_set() and rclpy.ok():
                    try:
                        target_func(new_event)
                    except Exception as exc:
                        self.get_logger().error(f'Error ejecutando trayectoria: {exc}')
                    finally:
                        with self._motion_lock:
                            manual_on = self.motion_active
                        if not manual_on:
                            self._stop_turtle()

            thread = threading.Thread(target=worker, daemon=True)
            self._active_thread = thread
            thread.start()

    def _publish_vel_for_duration(
        self,
        linear_x: float,
        angular_z: float,
        duration: float,
        stop_event: threading.Event,
    ) -> bool:
        """
        Publica una velocidad (lineal y/o angular) a 50 Hz durante exactamente
        `duration` segundos usando reloj monotónico. Retorna False si fue
        interrumpida por el usuario.
        """
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)

        period = 0.02  # 50 Hz
        end_time = time.monotonic() + max(0.0, duration)

        while rclpy.ok() and not stop_event.is_set() and not self._shutdown_event.is_set():
            remaining = end_time - time.monotonic()
            if remaining <= 0.0:
                break
            self.publisher_.publish(msg)
            stop_event.wait(timeout=min(period, remaining))

        self._stop_turtle()
        return not stop_event.is_set() and not self._shutdown_event.is_set()

    def _mover_recto(self, speed: float, duration: float, stop_event: threading.Event) -> bool:
        """Desplaza a turtle1 en línea recta."""
        return self._publish_vel_for_duration(speed, 0.0, duration, stop_event)

    def _girar(self, angular_speed: float, duration: float, stop_event: threading.Event) -> bool:
        """Gira a turtle1 sobre su propio eje."""
        return self._publish_vel_for_duration(0.0, angular_speed, duration, stop_event)

    def _mover_arco(
        self,
        linear_speed: float,
        angular_speed: float,
        duration: float,
        stop_event: threading.Event,
    ) -> bool:
        """Describe un arco circular de radio R = linear_speed / |angular_speed|."""
        return self._publish_vel_for_duration(linear_speed, angular_speed, duration, stop_event)

    def _llamar_set_pen(self, enable: bool, wait: bool = False) -> bool:
        """
        Llama de forma asíncrona al servicio /turtle1/set_pen.
        Si `wait=True`, espera determinísticamente la respuesta desde un hilo worker.
        """
        if not self.set_pen_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('Servicio /turtle1/set_pen no disponible.')
            return False

        req = SetPen.Request()
        req.r = 26
        req.g = 115
        req.b = 232
        req.width = 3
        req.off = 0 if enable else 1

        done_event = threading.Event()
        result_ok = [True]

        def on_done(future):
            try:
                future.result()
            except Exception as exc:
                result_ok[0] = False
                self.get_logger().error(f'Error en /turtle1/set_pen: {exc}')
            finally:
                done_event.set()

        future = self.set_pen_client.call_async(req)
        future.add_done_callback(on_done)

        if wait:
            done_event.wait(timeout=2.0)
        return result_ok[0]

    def _teletransportar_sin_trazo(
        self,
        x: float,
        y: float,
        theta: float = 0.0,
        reactivar_lapiz: bool = True,
    ) -> bool:
        """
        Levanta el lápiz, teletransporta a turtle1 mediante /turtle1/teleport_absolute
        y opcionalmente reactiva el lápiz al finalizar.
        """
        if not self.teleport_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('Servicio /turtle1/teleport_absolute no disponible.')
            return False

        # 1. Desactivar lápiz antes del desplazamiento
        self._llamar_set_pen(False, wait=True)

        # 2. Llamar al servicio TeleportAbsolute
        req = TeleportAbsolute.Request()
        req.x = float(x)
        req.y = float(y)
        req.theta = float(theta)

        done_event = threading.Event()
        result_ok = [True]

        def on_done(future):
            try:
                future.result()
            except Exception as exc:
                result_ok[0] = False
                self.get_logger().error(f'Error en /turtle1/teleport_absolute: {exc}')
            finally:
                done_event.set()

        future = self.teleport_client.call_async(req)
        future.add_done_callback(on_done)
        done_event.wait(timeout=2.0)

        # 3. Restaurar o activar lápiz si corresponde
        if result_ok[0] and reactivar_lapiz:
            self._llamar_set_pen(True, wait=True)

        return result_ok[0]

    # ======================================================================
    # 1. CONTROL DE MOVIMIENTO MANUAL (FLECHAS DEL TECLADO)
    # ======================================================================

    def mover_lineal(self, direction: float):
        """Aplica velocidad lineal manual (+1 adelante, -1 atrás)."""
        self._cancelar_trayectoria_activa()
        speed = float(self.get_parameter('linear_speed').value)
        with self._motion_lock:
            self.current_twist = Twist()
            self.current_twist.linear.x = direction * speed
            self.current_twist.angular.z = 0.0
            self.motion_active = True
            self.last_manual_time = time.monotonic()

    def mover_angular(self, direction: float):
        """Aplica velocidad angular manual (+1 izquierda, -1 derecha)."""
        self._cancelar_trayectoria_activa()
        speed = float(self.get_parameter('angular_speed').value)
        with self._motion_lock:
            self.current_twist = Twist()
            self.current_twist.linear.x = 0.0
            self.current_twist.angular.z = direction * speed
            self.motion_active = True
            self.last_manual_time = time.monotonic()

    # ======================================================================
    # 2. ACCIONES COMPLEMENTARIAS Y TRAYECTORIAS AUTOMÁTICAS
    # ======================================================================

    def dibujar_cuadrado(self, stop_event: threading.Event):
        """Tecla s: Dibuja un cuadrado de lado 2.0 unidades (4 giros de 90°)."""
        self.get_logger().info('Ejecutando trayectoria: Cuadrado (tecla s)')
        v_lin = 2.0
        w_ang = math.pi / 2.0  # 90 grados/s -> 1.0 s por giro

        for _ in range(4):
            if not self._mover_recto(v_lin, 1.0, stop_event):
                return
            if not self._girar(w_ang, 1.0, stop_event):
                return

        self.get_logger().info('Cuadrado completado.')

    def dibujar_triangulo(self, stop_event: threading.Event):
        """Tecla t: Dibuja un triángulo equilátero (3 giros exteriores de 120°)."""
        self.get_logger().info('Ejecutando trayectoria: Triángulo equilátero (tecla t)')
        v_lin = 2.0
        w_ang = 2.0 * math.pi / 3.0  # 120 grados/s -> 1.0 s por giro

        for _ in range(3):
            if not self._mover_recto(v_lin, 1.0, stop_event):
                return
            if not self._girar(w_ang, 1.0, stop_event):
                return

        self.get_logger().info('Triángulo equilátero completado.')

    def reiniciar_posicion(self, stop_event: threading.Event):
        """
        Tecla r: Reinicia la posición de turtle1 al centro exacto de la ventana
        mediante /turtle1/teleport_absolute sin afectar a turtle2.
        """
        if stop_event.is_set():
            return
        self.get_logger().info('Reiniciando posición de turtle1 al centro (tecla r)...')
        ok = self._teletransportar_sin_trazo(
            self.CENTER_POS,
            self.CENTER_POS,
            0.0,
            reactivar_lapiz=self.pen_enabled,
        )
        if ok:
            self.get_logger().info('Posición de turtle1 reiniciada.')

    def alternar_lapiz(self):
        """Tecla p: Activa o desactiva el lápiz de dibujo de turtle1."""
        self.pen_enabled = not self.pen_enabled
        self._llamar_set_pen(self.pen_enabled, wait=False)
        estado = 'activado' if self.pen_enabled else 'desactivado'
        self.get_logger().info(f'Lápiz de turtle1 {estado} (tecla p).')

    def limpiar_pantalla(self):
        """Tecla x: Borra los trazos dibujados en Turtlesim mediante /clear."""
        if not self.clear_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('Servicio /clear no disponible.')
            return
        future = self.clear_client.call_async(Empty.Request())
        future.add_done_callback(
            lambda f: self.get_logger().info('Pantalla de Turtlesim limpiada (tecla x).')
            if not f.exception()
            else self.get_logger().error(f'Error en /clear: {f.exception()}')
        )

    def trayectoria_autonoma_bordes(self, stop_event: threading.Event):
        """
        Tecla a: Ejecuta una trayectoria automática continua leyendo /turtle1/pose
        en lazo cerrado para evitar que la tortuga salga de los límites.
        """
        # Esperar brevemente si aún no llega la primera pose
        wait_limit = time.monotonic() + 2.0
        while self.current_pose is None and time.monotonic() < wait_limit and not stop_event.is_set():
            stop_event.wait(0.05)

        if self.current_pose is None:
            self.get_logger().warning('No se ha recibido /turtle1/pose. Verifique turtlesim_node.')
            return

        self.get_logger().info('Iniciando trayectoria automática con evasión de bordes (tecla a)...')
        start_t = time.monotonic()

        while rclpy.ok() and not stop_event.is_set() and not self._shutdown_event.is_set():
            margin = float(self.get_parameter('border_margin').value)
            pose = self.current_pose
            near_border = (
                pose.x < margin
                or pose.x > (self.ARENA_SIZE - margin)
                or pose.y < margin
                or pose.y > (self.ARENA_SIZE - margin)
            )

            if near_border:
                self.get_logger().info(
                    f'Borde detectado en ({pose.x:.2f}, {pose.y:.2f}). Corrigiendo rumbo hacia el interior...'
                )
                # Calcular ángulo hacia el centro con ligero desvío alternante para explorar el plano
                dx = self.CENTER_POS - pose.x
                dy = self.CENTER_POS - pose.y
                target_angle = math.atan2(dy, dx) + self._border_turn_sign * 0.35
                self._border_turn_sign *= -1.0

                # Girar en lazo cerrado hasta apuntar al interior seguro
                turn_deadline = time.monotonic() + 3.0
                while rclpy.ok() and not stop_event.is_set() and time.monotonic() < turn_deadline:
                    err = target_angle - self.current_pose.theta
                    err = math.atan2(math.sin(err), math.cos(err))
                    if abs(err) < 0.15:
                        break
                    msg = Twist()
                    msg.angular.z = max(min(4.0 * err, 3.5), -3.5)
                    self.publisher_.publish(msg)
                    stop_event.wait(0.02)

                # Avanzar hacia el interior para salir de la zona de margen
                if not self._mover_recto(2.0, 0.5, stop_event):
                    return
            else:
                # Trayectoria suave de exploración dentro del área segura
                elapsed = time.monotonic() - start_t
                msg = Twist()
                msg.linear.x = 2.0
                msg.angular.z = 0.35 * math.sin(0.8 * elapsed)
                self.publisher_.publish(msg)
                stop_event.wait(0.05)

    def detener_tortuga(self):
        """Tecla q: Detiene de inmediato cualquier movimiento manual o automático."""
        self._cancelar_trayectoria_activa()
        with self._motion_lock:
            self.motion_active = False
            self.current_twist = Twist()
        self._stop_turtle()
        self.get_logger().info('Movimiento detenido completamente (tecla q).')

    # ======================================================================
    # 3. DIBUJO AUTOMÁTICO DE LETRAS PERSONALIZADAS (S, G, C, D, O)
    #    Integrante 1: S G C  |  Integrante 2: S D O G
    # ======================================================================

    def dibujar_letra_s(self, stop_event: threading.Event):
        """
        Tecla S (Shift + S): Dibuja la letra S mediante dos arcos circulares
        tangentes continuos (superior antihorario e inferior horario).
        Ubicación en ventana: fila superior izquierda, x in [1.65, 2.75], y in [6.50, 8.70].
        """
        self.get_logger().info('Dibujando letra S (tecla Shift+S)...')
        r = 0.55
        cx, cy_top = 2.2, 8.15
        x0 = cx + r * math.cos(math.pi / 6.0)
        y0 = cy_top + r * math.sin(math.pi / 6.0)
        theta0 = 2.0 * math.pi / 3.0  # Tangente antihoraria en +30°

        if not self._teletransportar_sin_trazo(x0, y0, theta0, reactivar_lapiz=True):
            return

        # Arco superior antihorario de 240° (4*pi/3 rad), R = 1.1 / 2.0 = 0.55
        if not self._mover_arco(1.1, 2.0, 2.0 * math.pi / 3.0, stop_event):
            return
        # Arco inferior horario de 240° (4*pi/3 rad), R = 1.1 / 2.0 = 0.55
        if not self._mover_arco(1.1, -2.0, 2.0 * math.pi / 3.0, stop_event):
            return

        self.pen_enabled = True
        self.get_logger().info('Letra S completada.')

    def dibujar_letra_g(self, stop_event: threading.Event):
        """
        Tecla g: Dibuja la letra G con arco circular antihorario de 315° y
        barra horizontal interior hacia la izquierda.
        Ubicación en ventana: fila superior centro, x in [4.30, 6.30], y in [6.60, 8.60].
        """
        self.get_logger().info('Dibujando letra G (tecla g)...')
        r = 1.0
        cx, cy = 5.3, 7.6
        x0 = cx + r * math.cos(math.pi / 4.0)
        y0 = cy + r * math.sin(math.pi / 4.0)
        theta0 = 3.0 * math.pi / 4.0  # Tangente antihoraria en +45°

        if not self._teletransportar_sin_trazo(x0, y0, theta0, reactivar_lapiz=True):
            return

        # Arco antihorario de 315° (7*pi/4 rad), R = 2.0 / 2.0 = 1.0 -> termina en (6.3, 7.6) mirando arriba
        if not self._mover_arco(2.0, 2.0, 7.0 * math.pi / 8.0, stop_event):
            return
        # Giro de 90° a la izquierda para apuntar hacia el interior de la G
        if not self._girar(2.0, math.pi / 4.0, stop_event):
            return
        # Trazo horizontal interior de longitud 0.9 unidades
        if not self._mover_recto(1.8, 0.5, stop_event):
            return

        self.pen_enabled = True
        self.get_logger().info('Letra G completada.')

    def dibujar_letra_c(self, stop_event: threading.Event):
        """
        Tecla c: Dibuja la letra C mediante un arco circular antihorario de 270°.
        Ubicación en ventana: fila superior derecha, x in [7.50, 9.21], y in [6.60, 8.60].
        """
        self.get_logger().info('Dibujando letra C (tecla c)...')
        r = 1.0
        cx, cy = 8.5, 7.6
        x0 = cx + r * math.cos(math.pi / 4.0)
        y0 = cy + r * math.sin(math.pi / 4.0)
        theta0 = 3.0 * math.pi / 4.0

        if not self._teletransportar_sin_trazo(x0, y0, theta0, reactivar_lapiz=True):
            return

        # Arco antihorario de 270° (3*pi/2 rad), R = 1.0
        if not self._mover_arco(2.0, 2.0, 3.0 * math.pi / 4.0, stop_event):
            return

        self.pen_enabled = True
        self.get_logger().info('Letra C completada.')

    def dibujar_letra_d(self, stop_event: threading.Event):
        """
        Tecla d: Dibuja la letra D con trazo vertical izquierdo y semicírculo derecho.
        Ubicación en ventana: fila inferior izquierda, x in [3.00, 4.30], y in [2.30, 4.30].
        """
        self.get_logger().info('Dibujando letra D (tecla d)...')
        if not self._teletransportar_sin_trazo(3.0, 2.3, math.pi / 2.0, reactivar_lapiz=True):
            return

        # Trazo vertical hacia arriba (altura 2.0)
        if not self._mover_recto(2.0, 1.0, stop_event):
            return
        # Giro de 90° a la derecha
        if not self._girar(-2.0, math.pi / 4.0, stop_event):
            return
        # Pequeño segmento superior horizontal (0.3)
        if not self._mover_recto(1.5, 0.2, stop_event):
            return
        # Semicírculo horario de radio R = 1.0 (180° = pi rad)
        if not self._mover_arco(2.0, -2.0, math.pi / 2.0, stop_event):
            return
        # Segmento inferior de cierre hacia la izquierda (0.3)
        if not self._mover_recto(1.5, 0.2, stop_event):
            return

        self.pen_enabled = True
        self.get_logger().info('Letra D completada.')

    def dibujar_letra_o(self, stop_event: threading.Event):
        """
        Tecla o: Dibuja la letra O mediante una circunferencia completa cerrada.
        Ubicación en ventana: fila inferior derecha, x in [6.30, 8.30], y in [2.30, 4.30].
        """
        self.get_logger().info('Dibujando letra O (tecla o)...')
        if not self._teletransportar_sin_trazo(7.3, 2.3, 0.0, reactivar_lapiz=True):
            return

        # Circunferencia completa antihoraria de radio R = 1.0 (360° = 2*pi rad)
        if not self._mover_arco(2.0, 2.0, math.pi, stop_event):
            return

        self.pen_enabled = True
        self.get_logger().info('Letra O completada.')

    def dibujar_iniciales_grupo_1(self, stop_event: threading.Event):
        """Tecla 1: Dibuja secuencialmente las iniciales del Integrante 1 (S, G, C)."""
        self.get_logger().info('Dibujando iniciales del Integrante 1: S G C')
        for fn in (self.dibujar_letra_s, self.dibujar_letra_g, self.dibujar_letra_c):
            if stop_event.is_set():
                return
            fn(stop_event)

    def dibujar_iniciales_grupo_2(self, stop_event: threading.Event):
        """Tecla 2: Dibuja secuencialmente las iniciales del Integrante 2 (S, D, O, G)."""
        self.get_logger().info('Dibujando iniciales del Integrante 2: S D O G')
        for fn in (
            self.dibujar_letra_s,
            self.dibujar_letra_d,
            self.dibujar_letra_o,
            self.dibujar_letra_g,
        ):
            if stop_event.is_set():
                return
            fn(stop_event)

    # ======================================================================
    # 4. LECTURA DE TECLADO Y ENRUTAMIENTO DE COMANDOS
    # ======================================================================

    def escuchar_teclado(self):
        """
        Lee pulsaciones del teclado sin bloqueo usando termios en modo cbreak
        (preserva el formato de salida de los logs y permite Ctrl+C limpio).
        """
        if not sys.stdin.isatty():
            self.get_logger().error(
                'La entrada estándar no es una terminal interactiva (TTY). '
                'Ejecute este nodo directamente en una terminal.'
            )
            return

        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setcbreak(fd)
            while rclpy.ok() and not self._shutdown_event.is_set():
                ready, _, _ = select.select([fd], [], [], 0.1)
                if not ready:
                    continue

                first_byte = os.read(fd, 1)
                if not first_byte:
                    continue

                if first_byte == b'\x1b':
                    # Leer secuencia ANSI de 3 bytes para flechas del teclado
                    ready_rest, _, _ = select.select([fd], [], [], 0.02)
                    if ready_rest:
                        rest = os.read(fd, 2)
                        seq = (first_byte + rest).decode('utf-8', errors='ignore')
                    else:
                        seq = '\x1b'
                else:
                    seq = first_byte.decode('utf-8', errors='ignore')

                if seq == '\x03':  # Ctrl+C
                    self._shutdown_event.set()
                    if rclpy.ok():
                        rclpy.shutdown()
                    break

                # Flechas de dirección
                if seq == '\x1b[A':
                    self.mover_lineal(1.0)
                elif seq == '\x1b[B':
                    self.mover_lineal(-1.0)
                elif seq == '\x1b[C':
                    self.mover_angular(-1.0)
                elif seq == '\x1b[D':
                    self.mover_angular(1.0)
                elif len(seq) == 1:
                    self.procesar_tecla(seq)
        except Exception as exc:
            self.get_logger().error(f'Error en el hilo de lectura de teclado: {exc}')
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

    def procesar_tecla(self, key: str):
        """
        Enruta cada tecla a su acción modular correspondiente.
        Nota: 's' (minúscula) dibuja el cuadrado y 'S' (Shift+S) dibuja la letra S,
        resolviendo el conflicto entre la tecla del cuadrado y la inicial del equipo.
        """
        if key == 's':
            self.iniciar_trayectoria(self.dibujar_cuadrado)
        elif key == 'S':
            self.iniciar_trayectoria(self.dibujar_letra_s)
        elif key in ('t', 'T'):
            self.iniciar_trayectoria(self.dibujar_triangulo)
        elif key in ('r', 'R'):
            self.iniciar_trayectoria(self.reiniciar_posicion)
        elif key in ('p', 'P'):
            self.alternar_lapiz()
        elif key in ('a', 'A'):
            self.iniciar_trayectoria(self.trayectoria_autonoma_bordes)
        elif key in ('q', 'Q'):
            self.detener_tortuga()
        elif key in ('x', 'X'):
            self.limpiar_pantalla()
        elif key in ('g', 'G'):
            self.iniciar_trayectoria(self.dibujar_letra_g)
        elif key in ('c', 'C'):
            self.iniciar_trayectoria(self.dibujar_letra_c)
        elif key in ('d', 'D'):
            self.iniciar_trayectoria(self.dibujar_letra_d)
        elif key in ('o', 'O'):
            self.iniciar_trayectoria(self.dibujar_letra_o)
        elif key == '1':
            self.iniciar_trayectoria(self.dibujar_iniciales_grupo_1)
        elif key == '2':
            self.iniciar_trayectoria(self.dibujar_iniciales_grupo_2)

    def apagado_seguro(self):
        """Detiene hilos, cancela trayectorias y publica velocidad cero."""
        self._shutdown_event.set()
        self.detener_tortuga()


def main(args=None):
    rclpy.init(args=args)
    node = TurtleController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Cierre solicitado por usuario (Ctrl+C).')
    finally:
        node.apagado_seguro()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
