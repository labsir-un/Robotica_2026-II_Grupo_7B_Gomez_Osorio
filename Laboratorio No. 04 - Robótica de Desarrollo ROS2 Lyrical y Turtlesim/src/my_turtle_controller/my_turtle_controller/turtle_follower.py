#!/usr/bin/env python3
# ==============================================================================
# Laboratorio No. 04 - Robótica de Desarrollo (2026-II)
# Introducción a ROS 2 Lyrical Luth - Turtlesim
# Grupo 7B: Santiago Gómez Camargo y Samuel David Osorio Gutiérrez
# Nodo: /turtle_follower (turtle_follower.py)
# Descripción: Sistema líder-seguidor con controlador proporcional en lazo cerrado
# ==============================================================================

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim_msgs.msg import Pose
from turtlesim_msgs.srv import SetPen, Spawn


class TurtleFollower(Node):
    """
    Nodo ROS 2 independiente encargado del comportamiento líder-seguidor.

    Responsabilidades (1 nodo por función, según arquitectura ROS 2 Graph):
    1. Crear la segunda tortuga (turtle2) usando el servicio /spawn (turtlesim_msgs/srv/Spawn).
    2. Configurar un color distintivo de lápiz para turtle2 (/turtle2/set_pen).
    3. Suscribirse a /turtle1/pose y /turtle2/pose (turtlesim_msgs/msg/Pose).
    4. Calcular distancia euclidiana y error de orientación relativa normalizado en [-pi, pi].
    5. Publicar comandos de velocidad proporcionales en /turtle2/cmd_vel (geometry_msgs/msg/Twist).
    """

    def __init__(self):
        super().__init__('turtle_follower')

        # ------------------------------------------------------------------
        # 1. PARÁMETROS ROS 2 (ajustables dinámicamente con ros2 param set)
        # ------------------------------------------------------------------
        self.declare_parameter('leader_name', 'turtle1')
        self.declare_parameter('follower_name', 'turtle2')
        self.declare_parameter('spawn_x', 2.0)
        self.declare_parameter('spawn_y', 2.0)
        self.declare_parameter('spawn_theta', 0.0)
        self.declare_parameter('kp_linear', 1.5)
        self.declare_parameter('kp_angular', 5.0)
        self.declare_parameter('safe_distance', 1.2)
        self.declare_parameter('max_linear_speed', 3.0)
        self.declare_parameter('max_angular_speed', 4.0)
        self.declare_parameter('pen_off', False)

        self.leader_name = str(self.get_parameter('leader_name').value)
        self.follower_name = str(self.get_parameter('follower_name').value)

        # ------------------------------------------------------------------
        # 2. ESTADO DE POSES Y DISPONIBILIDAD DE TURTLE2
        # ------------------------------------------------------------------
        self.leader_pose = None
        self.follower_pose = None
        self.follower_ready = False
        self._spawn_requested = False
        self._pen_configured = False
        self._pen_timer = None

        # ------------------------------------------------------------------
        # 3. CLIENTES DE SERVICIOS (/spawn y /turtle2/set_pen)
        # ------------------------------------------------------------------
        self.spawn_client = self.create_client(Spawn, '/spawn')
        self.pen_client = self.create_client(
            SetPen,
            f'/{self.follower_name}/set_pen',
        )

        # ------------------------------------------------------------------
        # 4. SUSCRIPTORES Y PUBLICADOR (Tópicos)
        # ------------------------------------------------------------------
        self.leader_sub = self.create_subscription(
            Pose,
            f'/{self.leader_name}/pose',
            self.leader_pose_callback,
            10,
        )
        self.follower_sub = self.create_subscription(
            Pose,
            f'/{self.follower_name}/pose',
            self.follower_pose_callback,
            10,
        )
        self.cmd_vel_pub = self.create_publisher(
            Twist,
            f'/{self.follower_name}/cmd_vel',
            10,
        )

        # ------------------------------------------------------------------
        # 5. TEMPORIZADORES (Inicialización de spawn + Controlador 20 Hz)
        # ------------------------------------------------------------------
        self.init_timer = self.create_timer(0.5, self._ensure_follower_spawned)
        self.control_timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            f'Nodo /turtle_follower iniciado. Esperando servicio /spawn para crear "{self.follower_name}"...'
        )

    # ======================================================================
    # CALLBACKS DE SUSCRIPCIÓN
    # ======================================================================

    def leader_pose_callback(self, msg: Pose):
        """Recibe la pose actual de la tortuga líder (/turtle1/pose)."""
        self.leader_pose = msg

    def follower_pose_callback(self, msg: Pose):
        """Recibe la pose actual de la tortuga seguidora (/turtle2/pose)."""
        self.follower_pose = msg
        # Si ya recibimos poses de turtle2 (por ejemplo, creada previamente), habilitamos el control
        if not self.follower_ready and self._spawn_requested:
            self.follower_ready = True

    # ======================================================================
    # GESTIÓN DE SERVICIOS (/spawn y /turtle2/set_pen)
    # ======================================================================

    def _ensure_follower_spawned(self):
        """Solicita la creación de turtle2 en cuanto el servicio /spawn esté disponible."""
        if self._spawn_requested:
            self.init_timer.cancel()
            return

        if not self.spawn_client.service_is_ready():
            self.get_logger().info('Esperando a que turtlesim_node exponga /spawn...')
            return

        self._spawn_requested = True
        self.init_timer.cancel()

        # Si ya llegan poses de turtle2, no es necesario volver a invocar /spawn
        if self.follower_pose is not None:
            self.follower_ready = True
            self.get_logger().info(
                f'"{self.follower_name}" ya existe en la simulación. Seguimiento activado.'
            )
            self._configure_follower_pen()
            return

        req = Spawn.Request()
        req.x = float(self.get_parameter('spawn_x').value)
        req.y = float(self.get_parameter('spawn_y').value)
        req.theta = float(self.get_parameter('spawn_theta').value)
        req.name = self.follower_name

        future = self.spawn_client.call_async(req)
        future.add_done_callback(self._on_spawn_done)

    def _on_spawn_done(self, future):
        """Callback asíncrono al completarse la llamada al servicio /spawn."""
        try:
            response = future.result()
            self.follower_ready = True
            self.get_logger().info(
                f'Tortuga seguidora "{response.name}" creada exitosamente. Seguimiento activo.'
            )
            self._configure_follower_pen()
        except Exception as exc:
            # Si turtle2 ya existía en la ventana, el seguidor aún puede controlarla
            self.get_logger().warning(
                f'No se pudo crear "{self.follower_name}" vía /spawn ({exc}). '
                'Si ya existe en Turtlesim, el seguimiento continuará automáticamente.'
            )
            self.follower_ready = True
            self._configure_follower_pen()

    def _configure_follower_pen(self):
        """Programa de forma no bloqueante la configuración del lápiz de turtle2."""
        if self._pen_configured or self._pen_timer is not None:
            return
        self._pen_timer = self.create_timer(0.2, self._try_configure_follower_pen)

    def _try_configure_follower_pen(self):
        """Configura un color rojo distintivo (o apaga el lápiz) cuando /turtle2/set_pen esté listo."""
        if self._pen_configured:
            if self._pen_timer is not None:
                self._pen_timer.cancel()
            return

        if not self.pen_client.service_is_ready():
            return

        self._pen_configured = True
        if self._pen_timer is not None:
            self._pen_timer.cancel()

        req = SetPen.Request()
        req.r = 220
        req.g = 45
        req.b = 45
        req.width = 2
        req.off = 1 if bool(self.get_parameter('pen_off').value) else 0

        future = self.pen_client.call_async(req)
        future.add_done_callback(
            lambda f: self.get_logger().info(
                f'Lápiz de "{self.follower_name}" configurado '
                f'({"desactivado" if req.off else "rojo activo"}).'
            )
            if not f.exception()
            else self.get_logger().warning(
                f'No se pudo configurar el lápiz de {self.follower_name}: {f.exception()}'
            )
        )

    # ======================================================================
    # CÁLCULO GEOMÉTRICO Y CONTROL PROPORCIONAL (20 Hz)
    # ======================================================================

    @staticmethod
    def calcular_distancia_y_error_angular(leader: Pose, follower: Pose):
        """
        Calcula la distancia euclidiana y el error angular normalizado en [-pi, pi]
        entre la tortuga líder y la seguidora.
        """
        dx = leader.x - follower.x
        dy = leader.y - follower.y
        distance = math.hypot(dx, dy)

        target_angle = math.atan2(dy, dx)
        angle_error = target_angle - follower.theta
        # Normalización al rango [-pi, pi] para tomar siempre el giro más corto
        angle_error = math.atan2(math.sin(angle_error), math.cos(angle_error))

        return distance, angle_error

    def control_loop(self):
        """
        Lazo de control proporcional (P) ejecutado a 20 Hz.
        Aproxima progresivamente a turtle2 hacia turtle1 respetando una distancia
        de seguridad para evitar colisiones.
        """
        if not self.follower_ready or self.leader_pose is None or self.follower_pose is None:
            return

        kp_linear = float(self.get_parameter('kp_linear').value)
        kp_angular = float(self.get_parameter('kp_angular').value)
        safe_distance = float(self.get_parameter('safe_distance').value)
        max_v = float(self.get_parameter('max_linear_speed').value)
        max_w = float(self.get_parameter('max_angular_speed').value)

        distance, angle_error = self.calcular_distancia_y_error_angular(
            self.leader_pose,
            self.follower_pose,
        )

        cmd = Twist()
        if distance > safe_distance:
            # Factor cos(angle_error) reduce el avance cuando la seguidora apunta en dirección opuesta
            alignment_factor = max(0.0, math.cos(angle_error))
            linear_vel = kp_linear * (distance - safe_distance) * alignment_factor
            angular_vel = kp_angular * angle_error

            cmd.linear.x = min(linear_vel, max_v)
            cmd.angular.z = max(min(angular_vel, max_w), -max_w)
        else:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

        self.cmd_vel_pub.publish(cmd)

    def detener_seguidor(self):
        """Publica velocidad nula en /turtle2/cmd_vel antes de cerrar el nodo."""
        if rclpy.ok():
            self.cmd_vel_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = TurtleFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Cerrando nodo /turtle_follower por teclado (Ctrl+C).')
    finally:
        node.detener_seguidor()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
