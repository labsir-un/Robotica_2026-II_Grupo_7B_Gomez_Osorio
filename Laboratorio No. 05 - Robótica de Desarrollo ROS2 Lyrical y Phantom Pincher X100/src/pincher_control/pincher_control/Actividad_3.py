import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

class MonitorLocal(Node):
    def __init__(self):
        super().__init__('monitor_local')
        # Variable interna donde vivirá el último dato (empieza vacía)
        self.angulos_deg = {}

        self.create_subscription(JointState, '/joint_states', self._guardar, 10)

    def _guardar(self, msg: JointState):
        # Silencioso: NO imprime nada, solo actualiza la variable interna
        self.angulos_deg = {
            nombre: math.degrees(rad)
            for nombre, rad in zip(msg.name, msg.position)
        }

    def leer_junta(self, nombre_junta: str = None) -> float:
        # Espera hasta tener al menos un dato fresco y devuelve un solo float
        if nombre_junta == None:
            rclpy.spin_once(self, timeout_sec=0.1)
            return self.angulos_deg
        else:
            while nombre_junta not in self.angulos_deg:
                rclpy.spin_once(self, timeout_sec=0.1)
                return self.angulos_deg[nombre_junta]

    
class LectorPosiciones(Node):
    def __init__(self):
        super().__init__('lector_posiciones')
        self.ultimas_posiciones_deg = {}

        # Suscripción al tópico que publica control_servo.py
        self.create_subscription(
            JointState,
            '/joint_states',
            self.callback_posicion,
            10,
        )

    def callback_posicion(self, msg: JointState):
        # Empareja cada nombre de junta con su posición convertida a grados
        self.ultimas_posiciones_deg = {
            nombre: round(math.degrees(rad), 2)
            for nombre, rad in zip(msg.name, msg.position)
        }
        self.get_logger().info(f'Real (deg): {self.ultimas_posiciones_deg}')

def main():
    rclpy.init()
    nodo = LectorPosiciones()
    monitor = MonitorLocal()

    try:
        for i in range(6):
            # Refresca la variable interna procesando lo que haya llegado por DDS
            rclpy.spin_once(monitor, timeout_sec=0.2)

            # Ya es un número normal en una variable local
            angulo_codo = monitor.leer_junta()
            print(f'Ángulo actual: {angulo_codo}°')
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()