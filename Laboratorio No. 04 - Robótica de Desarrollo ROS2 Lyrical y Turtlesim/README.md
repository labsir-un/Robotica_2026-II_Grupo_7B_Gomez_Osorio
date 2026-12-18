<div align="center">
<picture>
    <source srcset="https://imgur.com/5bYAzsb.png" media="(prefers-color-scheme: dark)">
    <source srcset="https://imgur.com/Os03JoE.png" media="(prefers-color-scheme: light)">
    <img src="https://imgur.com/Os03JoE.png" alt="Escudo UNAL" width="350px">
</picture>

<h3>Curso de Robótica 2026-II - Grupo 7B</h3>

<h1>Laboratorio No. 04: Robótica de Desarrollo</h1>
<h2>Introducción a ROS 2 Lyrical Luth - Turtlesim</h2>

<h4>Integrantes:<br>
    Samuel David Osorio Gutiérrez<br>
    Santiago Gómez Camargo</h4>

<h4>Profesores:<br>
    Pedro Fabián Cárdenas Herrera<br>
    Manuel Felipe Carranza Montenegro</h4>

<p>
  <img alt="Ubuntu 26.04 LTS" src="https://img.shields.io/badge/Ubuntu-26.04%20LTS-E95420?logo=ubuntu&logoColor=white">
  <img alt="ROS 2 Lyrical" src="https://img.shields.io/badge/ROS%202-Lyrical%20Luth-22314E?logo=ros&logoColor=white">
  <img alt="Package" src="https://img.shields.io/badge/Package-my__turtle__controller-2ea44f">
</p>

</div>

---

## Tabla de contenidos

1. [Descripción general y objetivos](#1-descripción-general-y-objetivos)
2. [Estructura del proyecto y código fuente](#2-estructura-del-proyecto-y-código-fuente)
3. [Trabajo en consola de Linux y Terminator](#3-trabajo-en-consola-de-linux-y-terminator)
4. [Control de movimiento manual](#4-control-de-movimiento-manual)
5. [Acciones complementarias y trayectorias automáticas](#5-acciones-complementarias-y-trayectorias-automáticas)
6. [Dibujo automático de letras personalizadas](#6-dibujo-automático-de-letras-personalizadas)
7. [Sistema líder-seguidor con dos tortugas](#7-sistema-líder-seguidor-con-dos-tortugas)
8. [Nodos, tópicos, servicios y parámetros en ROS 2 Lyrical](#8-nodos-tópicos-servicios-y-parámetros-en-ros-2-lyrical)
9. [Diagrama de flujo](#9-diagrama-de-flujo)
10. [Verificación de la arquitectura ROS 2](#10-verificación-de-la-arquitectura-ros-2)
11. [Evidencias de funcionamiento](#11-evidencias-de-funcionamiento)
12. [Compilación y ejecución](#12-compilación-y-ejecución)
13. [Video explicativo](#13-video-explicativo)
14. [Conclusiones](#14-conclusiones)

---

## 1. Descripción general y objetivos

En este cuarto laboratorio construimos una aplicación en Python con `rclpy` para controlar el simulador `turtlesim` sobre Ubuntu 26.04 LTS y ROS 2 Lyrical Luth. La idea central del ejercicio es dejar de usar `turtle_teleop_key` y escribir nuestros propios nodos para mover la tortuga principal desde el teclado, trazar figuras geométricas, dibujar las iniciales del grupo y controlar una segunda tortuga que persiga a la primera en lazo cerrado.

Como base técnica seguimos las guías del repositorio de LabSIR UN para ROS 2 Lyrical (`Robotica_2026-II_Turtlesim_ROS2_Lyrical` y `Robotica_2026-II_Arquitectura_Funcionamiento_ROS2_Graph`). De ahí tomamos dos decisiones que guiaron todo el diseño:

1. Separar el problema en dos nodos con responsabilidades claras (`/turtle_controller` y `/turtle_follower`), en lugar de meter todo en un solo script gigante. Así el grafo de ROS 2 queda limpio y fácil de depurar en `rqt_graph`.
2. Usar las interfaces propias de ROS 2 Lyrical (`turtlesim_msgs`), porque en esta distribución los mensajes `Pose` y los servicios `Spawn`, `SetPen` y `TeleportAbsolute` ya no viven dentro del paquete `turtlesim` como ocurría en Jazzy.

Los objetivos cubiertos en la práctica son:

- Manejar el flujo básico de terminal en Linux, compilación con `colcon` y carga de entornos en ROS 2 Lyrical.
- Implementar control manual y trayectorias automáticas sobre `turtle1` desde un nodo propio sin bloquear `rclpy.spin()`.
- Utilizar publicación/suscripción de tópicos, llamadas asíncronas a servicios y parámetros configurables en tiempo de ejecución.
- Desarrollar un sistema líder-seguidor entre `turtle1` y `turtle2` con un controlador proporcional.
- Inspeccionar la arquitectura real del sistema mediante las herramientas CLI de ROS 2 y `rqt_graph`.

---

## 2. Estructura del proyecto y código fuente

El código vive dentro del paquete de Python [my_turtle_controller](src/my_turtle_controller), con dos ejecutables registrados en [setup.py](src/my_turtle_controller/setup.py) y todas las dependencias declaradas en [package.xml](src/my_turtle_controller/package.xml):

```text
Laboratorio No. 04 - Robótica de Desarrollo ROS2 Lyrical y Turtlesim/
├── .gitignore
├── README.md
├── evidencias/
│   ├── 01_control_manual.jpg
│   ├── 02_lapiz_y_reinicio.jpg
│   ├── 03_figuras_geometricas.jpg
│   ├── 04_evasion_bordes.jpg
│   ├── 05_letras_personalizadas.jpg
│   ├── 06_lider_seguidor.jpg
│   ├── 07_rqt_graph.jpg
│   ├── 08_verificacion_nodos_topicos.jpg
│   └── 09_verificacion_echo_info_servicios.jpg
└── src/
    └── my_turtle_controller/
        ├── package.xml
        ├── setup.cfg
        ├── setup.py
        ├── resource/
        │   └── my_turtle_controller
        └── my_turtle_controller/
            ├── __init__.py
            ├── move_turtle.py
            └── turtle_follower.py
```

- [move_turtle.py](src/my_turtle_controller/my_turtle_controller/move_turtle.py): implementa el nodo `/turtle_controller` para el control manual, las trayectorias automáticas, los servicios de lápiz/reinicio/limpieza y las letras personalizadas.
- [turtle_follower.py](src/my_turtle_controller/my_turtle_controller/turtle_follower.py): implementa el nodo `/turtle_follower`, que crea a `turtle2` mediante `/spawn` y ejecuta el lazo de control de seguimiento.

---

## 3. Trabajo en consola de Linux y Terminator

Para correr al mismo tiempo el simulador, los dos nodos propios y la terminal de inspección usamos **Terminator**, que permite dividir una sola ventana en varios paneles sin perder de vista los logs de cada proceso. En la práctica los atajos que más nos sirvieron fueron:

| Atajo / Comando | Uso durante las pruebas |
| :--- | :--- |
| `Ctrl + Shift + E` / `Ctrl + Shift + O` | Dividir la terminal vertical u horizontalmente para tener `turtlesim_node`, `move_turtle`, `turtle_follower` y los comandos `ros2` visibles a la vez. |
| `Ctrl + Shift + W` | Cerrar un panel que ya no se necesita. |
| `Ctrl + Shift + Z` | Maximizar temporalmente un panel para leer la salida completa de `ros2 service list` o `ros2 topic list`. |
| `Ctrl + Shift + C` / `Ctrl + Shift + V` | Copiar y pegar comandos sin enviar `Ctrl + C` al nodo en ejecución. |
| `source /opt/ros/lyrical/setup.bash` | Cargar el entorno base de ROS 2 Lyrical antes de compilar o ejecutar nodos. |
| `colcon build --symlink-install` | Compilar el paquete enlazando los archivos `.py` para probar cambios rápidos sin recompilar todo. |
| `chmod +x src/.../*.py` | Dar permisos de ejecución a los scripts de Python. |

Al hacer las primeras pruebas notamos algo incómodo: el fondo por defecto de Turtlesim es azul y el trazo que configuramos para `turtle1` también era azul, así que apenas se distinguía el recorrido. En vez de quedarnos con poco contraste, aprovechamos los parámetros de `/turtlesim` desde la consola para aclarar el fondo a gris casi blanco (`245, 245, 245`) y refrescar con `/clear`:

```bash
ros2 param set /turtlesim background_r 245
ros2 param set /turtlesim background_g 245
ros2 param set /turtlesim background_b 245
ros2 service call /clear std_srvs/srv/Empty {}
```

Con eso el trazo azul de `turtle1` y el trazo rojo de `turtle2` quedaron nítidos en todas las pruebas.

---

## 4. Control de movimiento manual

El control manual de `turtle1` se gestiona desde [move_turtle.py](src/my_turtle_controller/my_turtle_controller/move_turtle.py) con las cuatro flechas del teclado:

- Flecha `↑`: avanzar hacia adelante (`linear.x = +1.8`).
- Flecha `↓`: retroceder (`linear.x = -1.8`).
- Flecha `←`: girar a la izquierda (`angular.z = +2.0`).
- Flecha `→`: girar a la derecha (`angular.z = -2.0`).

Leer el teclado en una terminal de Linux sin congelar ROS 2 tiene su truco. Si se usa `input()` o bucles bloqueantes dentro de un callback, el nodo deja de responder a los timers y a los servicios. Por eso lanzamos un hilo secundario (`keyboard_thread`) que consulta `sys.stdin` con `select.select` y `os.read`.

También preferimos `tty.setcbreak()` en lugar de `tty.setraw()`. Con `setraw` la consola desactiva el retorno de carro en la salida y los mensajes del logger salen escalonados; con `setcbreak` las teclas se leen al instante sin pulsar Enter, los logs se imprimen alineados y `Ctrl + C` sigue generando una interrupción limpia. Al cerrar el nodo, el bloque `finally` restaura siempre la configuración original de la terminal con `termios.tcsetattr`.

Un temporizador a 50 Hz (`motion_timer`) publica el mensaje `geometry_msgs/msg/Twist` en `/turtle1/cmd_vel`. Le añadimos un *watchdog* (`manual_timeout = 0.55 s`): mientras se mantiene presionada una flecha el movimiento es continuo, pero al soltarla la tortuga frena sola. Eso evita que el robot siga andando sin control si el operador deja de enviar comandos.

---

## 5. Acciones complementarias y trayectorias automáticas

Todas las acciones especiales están separadas en métodos independientes dentro de `TurtleController`. Para evitar que una trayectoria larga congele el nodo, `iniciar_trayectoria()` lanza cada rutina en un hilo *worker* con su propio `threading.Event` de parada y un `threading.Lock`. Si se presiona `q`, una flecha o cualquier otra tecla mientras corre una figura, el evento interrumpe el hilo anterior de inmediato y espera a que termine antes de arrancar el nuevo. Así nunca se pelean dos trayectorias por el mismo tópico `/turtle1/cmd_vel`.

Las velocidades temporizadas se controlan con `time.monotonic()` a 50 Hz en `_publish_vel_for_duration()`. Esto da giros y distancias mucho más repetibles que acumular llamadas cortas a `time.sleep()` en un contador fijo.

| Tecla | Acción | Cómo funciona internamente |
| :--- | :--- | :--- |
| `s` (minúscula) | Cuadrado | Cuatro ciclos de avance recto (`v = 2.0`, `1.0 s`) y giro de $\pi/2$ rad (`w = pi/2`, `1.0 s`). |
| `t` | Triángulo equilátero | Tres ciclos de avance recto (`v = 2.0`, `1.0 s`) y giro exterior de $2\pi/3$ rad ($120^\circ$, `1.0 s`). |
| `r` | Reiniciar posición | Levanta el lápiz, llama a `/turtle1/teleport_absolute` hacia `(5.544445, 5.544445, 0.0)` y devuelve el lápiz a su estado previo. Elegimos `teleport_absolute` en vez de `/reset` para no borrar a `turtle2` cuando el seguidor está activo. |
| `p` | Activar o desactivar lápiz | Invierte `self.pen_enabled` y llama de forma asíncrona a `/turtle1/set_pen` (`r=26, g=115, b=232, width=3`). |
| `a` | Trayectoria automática evitando bordes | Lee `/turtle1/pose` de forma continua. Dentro de la zona segura avanza con una ligera curva sinusoidal; cuando `x` o `y` se acercan a menos de `1.2` unidades de cualquier pared (la ventana mide `11.08 x 11.08`), calcula el ángulo hacia el centro más un desvío alternante de $\pm 0.35$ rad, gira en lazo cerrado y vuelve hacia el interior. |
| `q` | Detener movimiento | Activa el evento de parada, apaga el movimiento manual y publica `Twist(0, 0)` en `/turtle1/cmd_vel`. |
| `x` | Limpiar trazos (extra) | Llama al servicio `/clear` (`std_srvs/srv/Empty`) para limpiar la pantalla entre pruebas. |

---

## 6. Dibujo automático de letras personalizadas

Nuestros nombres completos son **S**antiago **G**ómez **C**amargo (**S, G, C**) y **S**amuel **D**avid **O**sorio **G**utiérrez (**S, D, O, G**). Tomando las iniciales sin repetir, el conjunto de letras a programar es **S, G, C, D y O**.

Aquí apareció un choque directo con el enunciado: la letra `S` ya está reservada para dibujar el cuadrado, pero ambos integrantes tenemos la inicial **S**. En lugar de mover el cuadrado, el reinicio o la evasión de bordes a otras teclas que no pide la guía, aprovechamos que la lectura por `termios` distingue mayúsculas de minúsculas:

- `s` (minúscula) dibuja el **cuadrado**.
- `S` (`Shift + S`) dibuja la **letra S**.

Las letras `g`, `c`, `d` y `o` funcionan igual en minúscula o mayúscula. Adicionalmente dejamos las teclas `1` y `2` como atajos para dibujar en secuencia `S G C` y `S D O G`.

Para que todas las letras se puedan ver juntas en pantalla sin montarse unas sobre otras, asignamos una zona distinta a cada una (fila superior: `S`, `G`, `C`; fila inferior: `D`, `O`). Antes de trazar cualquier letra, `_teletransportar_sin_trazo()` desactiva el lápiz con `/turtle1/set_pen`, mueve a `turtle1` al punto de arranque con `/turtle1/teleport_absolute` esperando el callback de respuesta del servicio, y vuelve a activar el lápiz. Como las cinco iniciales tienen curvas, usamos arcos circulares exactos aprovechando que en Turtlesim una velocidad lineal $v$ y una velocidad angular $\omega$ constantes describen un radio $R = v / |\omega|$:

| Tecla | Letra | Geometría del trazo | Zona en el plano |
| :--- | :--- | :--- | :--- |
| `S` (`Shift + S`) | **S** | Dos arcos circulares tangentes de $240^\circ$ ($R = 0.55$): superior antihorario (`v=1.1, w=2.0`) e inferior horario (`v=1.1, w=-2.0`). | `x ∈ [1.65, 2.75]`, `y ∈ [6.50, 8.70]` |
| `g` / `G` | **G** | Arco antihorario de $315^\circ$ ($R = 1.0$) desde $+45^\circ$ hasta $0^\circ$, giro de $90^\circ$ a la izquierda y barra horizontal hacia adentro de `0.9` unidades. | `x ∈ [4.30, 6.30]`, `y ∈ [6.60, 8.60]` |
| `c` / `C` | **C** | Arco circular antihorario de $270^\circ$ ($R = 1.0$) desde $+45^\circ$ hasta $315^\circ$, abierto hacia la derecha. | `x ∈ [7.50, 9.21]`, `y ∈ [6.60, 8.60]` |
| `d` / `D` | **D** | Mástil vertical de `2.0` unidades, giro derecho de $90^\circ$, remate superior de `0.3`, semicírculo horario ($R = 1.0$) y cierre inferior de `0.3`. | `x ∈ [3.00, 4.30]`, `y ∈ [2.30, 4.30]` |
| `o` / `O` | **O** | Circunferencia completa antihoraria de $360^\circ$ ($R = 1.0$, `v=2.0, w=2.0`, duración $\pi$ s). | `x ∈ [6.30, 8.30]`, `y ∈ [2.30, 4.30]` |

---

## 7. Sistema líder-seguidor con dos tortugas

El seguimiento corre en el nodo independiente `/turtle_follower` ([turtle_follower.py](src/my_turtle_controller/my_turtle_controller/turtle_follower.py)). Al arrancar, espera a que `/turtlesim` exponga el servicio `/spawn` y crea a `turtle2` en `(2.0, 2.0, 0.0)`. Si el nodo se reinicia cuando `turtle2` ya existía en la ventana, captura la excepción del servicio y continúa controlándola sin fallar. Una vez lista, configura su lápiz en rojo (`r=220, g=45, b=45, width=2`) mediante un temporizador no bloqueante para diferenciar su camino del de `turtle1` (o lo apaga si se lanza con `-p pen_off:=true`).

El nodo se suscribe a `/turtle1/pose` y `/turtle2/pose`, y ejecuta un controlador proporcional a 20 Hz:

$$d = \sqrt{(x_1 - x_2)^2 + (y_1 - y_2)^2}, \qquad \theta_{\text{obj}} = \text{atan2}(y_1 - y_2,\ x_1 - x_2)$$

$$e_\theta = \text{atan2}\big(\sin(\theta_{\text{obj}} - \theta_2),\ \cos(\theta_{\text{obj}} - \theta_2)\big) \in [-\pi, \pi]$$

Normalizar $e_\theta$ a $[-\pi, \pi]$ evita que `turtle2` dé vueltas de casi $360^\circ$ cuando cruza la discontinuidad de $\pm \pi$. Si $d$ supera la distancia de seguridad ($d_{\text{seg}} = 1.2$), se publican en `/turtle2/cmd_vel` las velocidades:

$$v = \min\big(K_{p,\text{lin}} \cdot (d - d_{\text{seg}}) \cdot \max(0,\ \cos e_\theta),\ v_{\max}\big)$$

$$\omega = \text{clamp}\big(K_{p,\text{ang}} \cdot e_\theta,\ -\omega_{\max},\ \omega_{\max}\big)$$

Con $K_{p,\text{lin}} = 1.5$, $K_{p,\text{ang}} = 5.0$, $v_{\max} = 3.0$ y $\omega_{\max} = 4.0$. El factor $\max(0, \cos e_\theta)$ hace que, cuando `turtle2` queda mirando en sentido opuesto a `turtle1`, primero gire casi en su sitio y solo acelere cuando ya apunta hacia el líder. Al entrar en el radio de $1.2$ unidades, publica velocidades nulas para frenar sin chocar ni oscilar.

---

## 8. Nodos, tópicos, servicios y parámetros en ROS 2 Lyrical

La tabla resume todos los elementos de comunicación de nuestra solución sobre ROS 2 Lyrical:

| Elemento | Nombre | Tipo / Interfaz | Función en el sistema |
| :--- | :--- | :--- | :--- |
| Nodo | `/turtlesim` | `turtlesim/turtlesim_node` | Simulador 2D de las tortugas. |
| Nodo | `/turtle_controller` | `my_turtle_controller/move_turtle` | Control manual, figuras, letras y evasión de bordes sobre `turtle1`. |
| Nodo | `/turtle_follower` | `my_turtle_controller/turtle_follower` | Creación y seguimiento proporcional de `turtle2` hacia `turtle1`. |
| Tópico | `/turtle1/cmd_vel` | `geometry_msgs/msg/Twist` | Comandos de velocidad enviados a `turtle1`. |
| Tópico | `/turtle1/pose` | `turtlesim_msgs/msg/Pose` | Posición y orientación de `turtle1` (leída por ambos nodos propios). |
| Tópico | `/turtle2/cmd_vel` | `geometry_msgs/msg/Twist` | Comandos de velocidad del controlador proporcional hacia `turtle2`. |
| Tópico | `/turtle2/pose` | `turtlesim_msgs/msg/Pose` | Posición y orientación de `turtle2` (leída por `/turtle_follower`). |
| Servicio | `/spawn` | `turtlesim_msgs/srv/Spawn` | Crea a `turtle2` en la ventana del simulador. |
| Servicio | `/turtle1/set_pen` y `/turtle2/set_pen` | `turtlesim_msgs/srv/SetPen` | Activa, desactiva y ajusta color/grosor del lápiz de cada tortuga. |
| Servicio | `/turtle1/teleport_absolute` | `turtlesim_msgs/srv/TeleportAbsolute` | Reubica a `turtle1` para el reinicio (`r`) y el inicio de cada letra. |
| Servicio | `/clear` | `std_srvs/srv/Empty` | Borra los trazos acumulados en pantalla (`x`). |
| Parámetros | `linear_speed`, `angular_speed`, `manual_timeout`, `border_margin` | Parámetros en `/turtle_controller` | Ajustan velocidades manuales, tiempo de seguridad y margen de bordes. |
| Parámetros | `kp_linear`, `kp_angular`, `safe_distance`, `max_linear_speed`, `max_angular_speed`, `pen_off` | Parámetros en `/turtle_follower` | Permiten sintonizar el controlador P o apagar el lápiz de `turtle2` en caliente. |

---

## 9. Diagrama de flujo

El siguiente diagrama en formato Mermaid muestra el ciclo completo del sistema: arranque de ambos nodos, lectura no bloqueante del teclado, selección entre control manual, figuras, letras, servicios o parada, intercambio de poses con `/turtlesim`, lazo de seguimiento de `turtle2` y cierre seguro con `Ctrl + C`.

```mermaid
flowchart TD
    Start([Inicio del sistema ROS 2]) --> InitCtrl["Iniciar nodo /turtle_controller (move_turtle.py)"]
    Start --> InitFol["Iniciar nodo /turtle_follower (turtle_follower.py)"]

    subgraph NodoControl ["/turtle_controller (control de turtle1)"]
        InitCtrl --> KeyLoop["Hilo secundario de teclado (tty.setcbreak + select)"]
        KeyLoop --> Branch{"Tecla presionada"}

        Branch -- "Flechas (Arriba, Abajo, Izq, Der)" --> Manual["Actualizar Twist manual y timer watchdog (50 Hz)"]
        Branch -- "s, t, a" --> Auto["Lanzar hilo worker con Event: cuadrado, triángulo o evasión de bordes"]
        Branch -- "Shift+S, g, c, d, o, 1, 2" --> Letras["Levantar lápiz, teletransportar a casilla y trazar inicial"]
        Branch -- "p, r, x" --> SvcCtrl["Llamar servicios asíncronos (/set_pen, /teleport_absolute, /clear)"]
        Branch -- "q" --> Stop1["Activar stop_event y publicar velocidad cero"]
        Branch -- "Ctrl+C" --> ExitCtrl["Apagado seguro: velocidad cero, restaurar terminal y destruir nodo"]

        Auto --> ReadPose1["Leer pose actual de /turtle1/pose"]
        ReadPose1 --> Pub1["Publicar Twist en /turtle1/cmd_vel"]
        Manual --> Pub1
        Letras --> Pub1
        Stop1 --> Pub1
    end

    subgraph Simulador ["/turtlesim"]
        Pub1 --> UpdateSim["Integrar cinemática de turtle1 y turtle2"]
        SvcCtrl --> UpdateSim
        UpdateSim --> Pose1["Publicar /turtle1/pose"]
        UpdateSim --> Pose2["Publicar /turtle2/pose"]
    end

    subgraph NodoSeguidor ["/turtle_follower (seguimiento de turtle2)"]
        InitFol --> Spawn["Llamar servicio /spawn para crear turtle2 y configurar lápiz rojo"]
        Spawn --> Loop20["Timer de control proporcional (20 Hz)"]
        Pose1 --> Loop20
        Pose2 --> Loop20
        Loop20 --> Calc["Calcular distancia d y error angular normalizado e_theta"]
        Calc --> DistCheck{"¿d > safe_distance (1.2)?"}
        DistCheck -- "Sí" --> CtrlP["Calcular v y w proporcionales con saturación"]
        DistCheck -- "No" --> Zero2["Fijar v = 0 y w = 0"]
        CtrlP --> Pub2["Publicar Twist en /turtle2/cmd_vel"]
        Zero2 --> Pub2
        Pub2 --> UpdateSim
        Loop20 -- "Ctrl+C" --> ExitFol["Apagado seguro: detener turtle2 y destruir nodo"]
    end

    Pose1 --> ReadPose1
    ExitCtrl --> End([Finalización segura del programa])
    ExitFol --> End
```

---

## 10. Verificación de la arquitectura ROS 2

Con `/turtlesim`, `/turtle_controller` y `/turtle_follower` ejecutándose en paralelo, inspeccionamos el grafo desde una terminal adicional.

### 10.1 `ros2 node list` y `ros2 topic list`

- **`ros2 node list`** muestra todos los nodos descubiertos en el dominio DDS activo. En la captura aparecen nuestros tres nodos principales: `/turtle_controller`, `/turtle_follower` y `/turtlesim`. *(En el mismo equipo estaban corriendo en segundo plano `/pincher_controller` y `/robot_state_publisher` de una prueba previa del Laboratorio 5 en el mismo `ROS_DOMAIN_ID`; ROS 2 los descubre automáticamente en la red local, aunque están desacoplados de Turtlesim).*
- **`ros2 topic list`** lista los canales de publicación y suscripción disponibles. Confirma que existen `/turtle1/cmd_vel`, `/turtle1/pose`, `/turtle1/color_sensor` y los equivalentes para `turtle2` (`/turtle2/cmd_vel`, `/turtle2/pose`, `/turtle2/color_sensor`), junto con los tópicos de sistema `/rosout` y `/parameter_events`.

![Verificación de ros2 node list y ros2 topic list](evidencias/08_verificacion_nodos_topicos.jpg)

### 10.2 `ros2 topic echo /turtle1/pose`, `ros2 topic info /turtle1/cmd_vel` y `ros2 service list`

- **`ros2 topic echo --once /turtle1/pose`** imprime una muestra en vivo del mensaje `turtlesim_msgs/msg/Pose` que publica el simulador. En esa captura la tortuga estaba detenida en `x = 5.4475`, `y = 7.6356`, `theta = 3.1130` rad (justo al terminar la barra horizontal hacia la izquierda de la letra **G**). Esta lectura continua es la que alimenta tanto la evasión de bordes como el controlador del seguidor.
- **`ros2 topic info /turtle1/cmd_vel`** confirma el tipo exacto del mensaje (`geometry_msgs/msg/Twist`) y la topología del tópico: `Publisher count: 1` (`/turtle_controller`) y `Subscription count: 1` (`/turtlesim`), probando que no hay ningún otro nodo (como `turtle_teleop_key`) interfiriendo en el control.
- **`ros2 service list`** lista los servicios activos en el grafo, entre ellos `/clear`, `/kill`, `/reset` y los servicios de parámetros y de cada tortuga (`/spawn`, `/turtle1/set_pen`, `/turtle1/teleport_absolute`, `/turtle2/set_pen`), lo que permite verificar el modelo cliente-servidor usado para acciones puntuales.

![Verificación de topic echo, topic info y service list](evidencias/09_verificacion_echo_info_servicios.jpg)

### 10.3 `rqt_graph`

La herramienta gráfica `rqt_graph` dibuja los nodos como óvalos y los tópicos como rectángulos con flechas dirigidas. En la parte inferior del grafo se distingue con claridad la arquitectura de nuestro laboratorio:

- `/turtle_controller` publica en `/turtle1/cmd_vel` hacia `/turtlesim` y recibe retroalimentación desde `/turtle1/pose`.
- `/turtle_follower` lee tanto `/turtle1/pose` como `/turtle2/pose` (publicados por `/turtlesim`) y cierra el lazo enviando comandos a `/turtle2/cmd_vel`.

![Grafo de comunicación en rqt_graph](evidencias/07_rqt_graph.jpg)

---

## 11. Evidencias de funcionamiento

A continuación se documentan las seis pruebas ejecutadas en Turtlesim sobre Ubuntu 26.04 LTS y ROS 2 Lyrical Luth.

### 11.1 Movimiento manual con las flechas del teclado
Desplazamiento libre de `turtle1` usando `↑`, `↓`, `←` y `→` desde la terminal donde corre `move_turtle`, verificando el frenado automático al soltar las teclas y la parada inmediata con `q`.

![Prueba de control manual de turtle1](evidencias/01_control_manual.jpg)

### 11.2 Activación/desactivación del lápiz (`p`) y reinicio de posición (`r`)
Prueba de alternancia del servicio `/turtle1/set_pen` y retorno al centro `(5.54, 5.54)` con `/turtle1/teleport_absolute`. En la consola inferior izquierda se registran las llamadas a las teclas `p` y `r`, mientras `turtle1` aparece centrada sin haber dejado trazos fantasma al moverse con el lápiz levantado.

![Prueba de lápiz y reinicio de posición](evidencias/02_lapiz_y_reinicio.jpg)

### 11.3 Dibujo de figuras geométricas (`s` y `t`)
Ejecución secuencial del cuadrado (`s`) y del triángulo equilátero (`t`). En los logs de `/turtle_controller` se confirma el inicio y cierre de ambas trayectorias con vértices cerrados y ángulos consistentes.

![Dibujo de cuadrado y triángulo equilátero](evidencias/03_figuras_geometricas.jpg)

### 11.4 Trayectoria automática con evasión de bordes (`a`)
Recorrido autónomo en lazo cerrado leyendo `/turtle1/pose`. Los logs registran cada detección de límite (`(9.94, 6.43)`, `(3.75, 9.96)`, `(9.92, 7.71)`, `(4.24, 9.94)`, `(9.94, 5.23)`) y el cambio de rumbo hacia el interior sin que la tortuga choque contra las paredes de la ventana.

![Trayectoria automática con evasión de bordes](evidencias/04_evasion_bordes.jpg)

### 11.5 Dibujo automático de letras personalizadas (`S`, `G`, `C`, `D`, `O`)
Resultado completo de las iniciales del Grupo 7B (**S G C** en la fila superior y **D O** en la fila inferior). Cada letra arranca en su casilla con el lápiz desactivado durante la teletransportación y traza los arcos y segmentos de forma limpia y legible.

![Dibujo de las iniciales S, G, C, D y O](evidencias/05_letras_personalizadas.jpg)

### 11.6 Sistema líder-seguidor con dos tortugas
Con `/turtle_follower` activo, `turtle1` (trazo azul) recorre la ventana mientras `turtle2` (trazo rojo) calcula continuamente la distancia y orientación relativa para alcanzarla y frenar a la distancia de seguridad de `1.2` unidades, como se ve en la esquina inferior izquierda donde ambas quedan alineadas sin colisionar.

![Sistema líder-seguidor con turtle1 y turtle2](evidencias/06_lider_seguidor.jpg)

---

## 12. Compilación y ejecución

Para reproducir el laboratorio en Ubuntu 26.04 LTS con ROS 2 Lyrical Luth:

1. **Instalar dependencias del simulador y herramientas de compilación (una sola vez):**
   ```bash
   sudo apt update
   sudo apt install -y ros-lyrical-turtlesim ros-lyrical-rqt ros-lyrical-rqt-graph python3-colcon-common-extensions
   ```

2. **Compilar el paquete dentro de esta carpeta:**
   ```bash
   source /opt/ros/lyrical/setup.bash
   chmod +x src/my_turtle_controller/my_turtle_controller/*.py
   colcon build --symlink-install
   source install/setup.bash
   ```

3. **Ejecutar cada nodo en una terminal (o panel de Terminator) independiente:**
   ```bash
   # Terminal 1: simulador
   source /opt/ros/lyrical/setup.bash
   ros2 run turtlesim turtlesim_node

   # Terminal 2: controlador manual, trayectorias y letras (turtle1)
   source /opt/ros/lyrical/setup.bash
   source install/setup.bash
   ros2 run my_turtle_controller move_turtle

   # Terminal 3: nodo seguidor (turtle2)
   source /opt/ros/lyrical/setup.bash
   source install/setup.bash
   ros2 run my_turtle_controller turtle_follower
   ```
   Si se prefiere ejecutar a `turtle2` sin dejar rastro de pintura, basta con pasar el parámetro en el lanzamiento:
   ```bash
   ros2 run my_turtle_controller turtle_follower --ros-args -p pen_off:=true
   ```

---

## 13. Video explicativo

- **Enlace al video (máximo 10 minutos, con introducción LabSIR, presentación del equipo, explicación de código, arquitectura ROS 2 y conclusiones):** *(pendiente de adjuntar enlace tras la subida)*

---

## 14. Conclusiones

- Dividir la solución en `/turtle_controller` y `/turtle_follower` hizo mucho más claro el trabajo con ROS 2. Cada nodo tiene un alcance pequeño, se puede probar por separado y al abrir `rqt_graph` se entiende de inmediato qué datos viajan por cada tópico.
- Pasar código escrito originalmente para ROS 2 Jazzy hacia ROS 2 Lyrical nos obligó a revisar las interfaces reales del entorno con `ros2 interface list` y `ros2 topic list -t`. Ahí confirmamos que `Pose`, `Spawn`, `SetPen` y `TeleportAbsolute` pertenecen ahora a `turtlesim_msgs`, y que declarar bien las dependencias en `package.xml` evita sorpresas al compilar en otra máquina.
- En el control por teclado aprendimos en la práctica por qué no conviene mezclar `time.sleep()` largos ni llamadas bloqueantes dentro del hilo de `rclpy.spin()`. Usar `tty.setcbreak`, eventos de cancelación por trayectoria y callbacks asíncronos en los servicios permitió cancelar cualquier figura con `q` en seco y evitar líneas fantasma al teletransportar la tortuga entre letras.
- En el sistema líder-seguidor, normalizar el error angular al intervalo $[-\pi, \pi]$ y modular la velocidad lineal con $\cos(e_\theta)$ resolvió los giros bruscos y las curvas demasiado abiertas que aparecían cuando `turtle2` quedaba de espaldas a `turtle1`.
