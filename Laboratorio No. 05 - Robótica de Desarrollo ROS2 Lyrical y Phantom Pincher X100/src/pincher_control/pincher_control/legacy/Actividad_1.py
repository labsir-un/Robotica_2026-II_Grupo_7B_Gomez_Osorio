import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import matplotlib.pyplot as plt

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




def correccion_errores(nodo, monitor, pub, posiciones, plot = False):
    error = []
    errores = {}

    for posicion in posiciones:

        msg = revision(nodo, posicion)        
        # 5. Enviar el mensaje
        pub.publish(msg)

        try:
            esperar_posicion(monitor, msg.name, posicion)
            # Ya es un número normal en una variable local
            lectura = monitor.leer_junta()
                
        except KeyboardInterrupt:
            pass
        finally:
            for j in msg.name:
                error = posicion[msg.name.index(j)]-float(lectura[j])
                if posiciones.index(posicion) == 0 and j not in errores:
                    errores[j] = [round(error, 6)]
                else:
                    errores[j].append(round(error, 6))

    error_correc = {}
    for articulacion in errores:
        prom = round(sum(errores[articulacion][1:-1])/len(errores[articulacion][1:-1]), 4)
        error_correc[articulacion] = prom
        if plot:
            fig, ax = plt.subplots()
            bar = ax.bar([f'Posición {i+1}' for i in range(len(list(errores.keys())))], errores[articulacion][1:-1])
            ax.bar_label(bar, padding=3)
            ax.set_ylim(min(errores[articulacion][1:-1]) * 1.25, max(errores[articulacion][1:-1]) * 1.25)
            ax.axhline(
            y=prom,
            color="crimson",
            linestyle="--",
            linewidth=1.5,
            label=f"Promedio: {prom:.2f}"
            )
            ax.axhline(0, color="black", linewidth=1)
            ax.set_title(articulacion.upper())
            ax.set_xlabel("Posiciones")
            ax.set_ylabel("Errores")
            ax.legend()
    if plot:
        plt.show()
    return error_correc
    

def revision(nodo, posicion):
    distancia_segura = {
    'waist':    (-125, 110),
    'shoulder': ( -70,  32),
    'elbow':    (-110, 115),
    'wrist':    ( -80,  82),
    'gripper':  ( -55,  40),
    }
    # 4. Armar el mensaje JointState (siempre en RADIANES)
    msg = JointState()
    msg.header.stamp = nodo.get_clock().now().to_msg()

    # Puedes enviar las 5 juntas o solo una (gracias a _command_pairs en control_servo.py)
    msg.name = ['waist', 'shoulder', 'elbow', 'wrist', 'gripper']
    msg.position = [math.radians(g) for g in posicion]
    
    for k in msg.name:
        if msg.position[msg.name.index(k)] < math.radians(distancia_segura[k][0]):
            msg.position[msg.name.index(k)] = math.radians(distancia_segura[k][0])
            print("Posición de la articulacuión " + k.upper() + " esta fuera del rango seguro, por lo que se cambió a " + str(distancia_segura[k][0]) + "°")
        elif msg.position[msg.name.index(k)] > math.radians(distancia_segura[k][1]):
            msg.position[msg.name.index(k)] = math.radians(distancia_segura[k][1])
            print("Posición de la articulacuión " + k.upper() + " esta fuera del rango seguro, por lo que se cambió a " + str(distancia_segura[k][1]) + "°")
        return msg

def esperar_posicion(monitor, nombres, objetivo_deg, tolerancia=3.0):
    while rclpy.ok():
        rclpy.spin_once(monitor, timeout_sec=0.1)
        if all(
            n in monitor.angulos_deg and abs(obj - monitor.angulos_deg[n]) <= tolerancia
            for n, obj in zip(nombres, objetivo_deg)
        ):
            time.sleep(3)
            break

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

def ejecutar_trayectoria(nodo, monitor, pub, err, q0, qf, T=4.0, dt=0.05, metodo='lineal'):
    nombres = ['waist', 'shoulder', 'elbow', 'wrist', 'gripper']

    # 1. Llevar el brazo al punto inicial antes de arrancar el cronómetro
    msg_ini = revision(nodo, [a + e for a, e in zip(q0, err)])
    pub.publish(msg_ini)
    esperar_posicion(monitor, nombres, q0)

    tiempos = []
    q_deseada = {n: [] for n in nombres}
    q_medida = {n: [] for n in nombres}

    # 2. Barrido temporal desde t = 0 hasta t = T
    pasos = int(T / dt)
    t_inicio = time.perf_counter()

    for k in range(pasos + 1):
        t_obj = k * dt
        tau = k / pasos
        q_k = interpolar(q0, qf, tau, metodo=metodo)

        msg = revision(nodo, [a + e for a, e in zip(q_k, err)])
        pub.publish(msg)

        # Esperar hasta el siguiente instante manteniendo vivo /joint_states
        while (time.perf_counter() - t_inicio) < t_obj + dt:
            rclpy.spin_once(monitor, timeout_sec=0.01)

        t_real = time.perf_counter() - t_inicio
        tiempos.append(t_real)
        for i, n in enumerate(nombres):
            q_deseada[n].append(q_k[i])
            q_medida[n].append(monitor.angulos_deg.get(n, float('nan')))

    return tiempos, q_deseada, q_medida

def actividad_7(nodo, monitor, pub, err):
    posiciones_7 = [
                    [0, 0, 0, 0, 0],
                    [25, 25, 20, -20, 0],
                    [35, 35, -30, 30, 0],
                    [85, -20, 55, 25, 0],
                    [80, -35, 55, -45, 0]
                    ]
    
    for w in [[x + y for x, y in zip(fila, err)] for fila in posiciones_7]:
        msg7 = revision(nodo, w)
        pub.publish(msg7)
        esperar_posicion(monitor, msg7.name, w)
        print(monitor.leer_junta())

def actividad_8(nodo, monitor, pub, err):
    pos_ant =  [-35, 35, -30, 30, 0]
    pos_busc = [ 85, -20, 55, 25, 0]
    pos_tr = pos_ant.copy()
    msg_ant = revision(nodo, [o + n for o, n in zip(pos_ant, err)])
    pub.publish(msg_ant)
    esperar_posicion(monitor, msg_ant.name, pos_ant)
    for y in pos_busc:
        pos_tr[pos_busc.index(y)] = y
        msg_tran = revision(nodo, [q+p for q, p in zip(pos_tr, err)])
        pub.publish(msg_tran)
        print(monitor.leer_junta())
        esperar_posicion(monitor, msg_tran.name, pos_tr)

def actividad_9(nodo, monitor, pub, err, posiciones, graficar = False):
    q_ini = posiciones[0]
    q_fin = posiciones[1]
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

            # Gráfica izquierda: Lineal
            ax1.plot(
                t_lin,
                med_lin[articulacion],
                linewidth=1.8,
                label="Medida"
            )
            ax1.plot(
                t_lin,
                des_lin[articulacion],
                color="tab:orange",
                linestyle="--",
                linewidth=1.8,
                label="Deseada"
            )
            ax1.axhline(0, color="black", linewidth=1)
            ax1.set_ylim(y_lim)
            ax1.set_xlim(0, t_lin[-1])
            ax1.set_title("Interpolación Lineal")
            ax1.set_xlabel("Tiempo (s)")
            ax1.set_ylabel("Posición (°)")
            ax1.legend()

            # Gráfica derecha: Quíntica
            ax2.plot(
                t_qui,
                med_qui[articulacion],
                color="crimson",
                linewidth=1.8,
                label="Medida"
            )
            ax2.plot(
                t_qui,
                des_qui[articulacion],
                color="tab:green",
                linestyle="--",
                linewidth=1.8,
                label="Deseada"
            )
            ax2.axhline(0, color="black", linewidth=1)
            ax2.set_ylim(y_lim)
            ax2.set_xlim(0, t_qui[-1])
            ax2.set_title("Interpolación Quíntica")
            ax2.set_xlabel("Tiempo (s)")
            ax2.legend()

            fig.suptitle(articulacion.upper())
            fig.tight_layout()
        plt.show()

def main():
    posiciones_prueba = [
            [0.0, -0.0, 0.0, -0.0, 0.0],
            [8, -30.0, 16.0, -18.0, 4.0],
            [-28.0, 19.0, -36.0, 24.0, -10.0],
            [50.0, -34.0, 28.0, -42.0, 8.0],
            [35.0, 45.0, 19.5, 10.0, 0.0],
            [-11.0, -21.0, -8.0, -14.0, -4.0],
            [0.0, 0.0, 0.0, 0.0, 0.0],
                  ]
    # 1. Inicializar la librería cliente de ROS 2 y crear un nodo
    rclpy.init()
    nodo = Node('emisor_posiciones')

    # 2. Crear un publicador hacia el tópico que escucha control_servo.py
    pub = nodo.create_publisher(JointState, '/pincher/command', 10)

    # 3. Esperar a que DDS descubra a control_servo (si publicas al instante, el mensaje se pierde)
    while pub.get_subscription_count() == 0:
        time.sleep(0.1)
    
    monitor = MonitorLocal()
    # correccion_errores(nodo, monitor, pub, posiciones_prueba)
    err = list({
    'waist':    0.12,
    'shoulder': 0.14,
    'elbow':    0.20,
    'wrist':   -0.32,
    'gripper':  0.25,
    }.values())

    # actividad_7(nodo, monitor, pub, err)
    # actividad_8(nodo, monitor, pub, err)4
    q0 = [35.0, 45.0, 19.5, 10.0, 0.0]
    qf = [-11.0, -21.0, -8.0, -14.0, -4.0]
    actividad_9(nodo, monitor, pub, err, [q0, qf], True)
                         
    time.sleep(0.2)
    nodo.destroy_node()
    rclpy.shutdown()
if __name__ == '__main__':
    main()