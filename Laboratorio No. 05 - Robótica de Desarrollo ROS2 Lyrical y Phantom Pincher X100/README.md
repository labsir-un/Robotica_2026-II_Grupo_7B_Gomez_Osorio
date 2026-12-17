# Laboratorio No. 05 — Cinemática y control del Phantom X Pincher X100 en ROS 2 Lyrical

| Información general | Detalle |
|---|---|
| **Asignatura** | Robótica (2026-II) |
| **Institución** | Universidad Nacional de Colombia, Sede Bogotá — LabSIR |
| **Profesores** | Pedro Fabián Cárdenas Herrera y Manuel Felipe Carranza Montenegro |
| **Integrantes (Grupo 7B)** | Samuel David Osorio Gutiérrez ([SamuelOsorio2023](https://github.com/SamuelOsorio2023)) y Santiago Gómez Camargo ([SantiagoBlitzkrieg](https://github.com/SantiagoBlitzkrieg)) |
| **Manipulador y entorno** | Phantom X Pincher X100 (AX-12A), ROS 2 Lyrical Luth, Ubuntu 26.04 LTS (WSL 2), RViz2 y Python 3 |

---

## 1. Introducción

En esta práctica desarrollamos el control completo del manipulador **Phantom X Pincher X100** sobre **ROS 2 Lyrical Luth**, combinando operación sobre hardware real (servomotores DYNAMIXEL AX-12A) y visualización tridimensional en **RViz2**.

El trabajo recorre todo el flujo de ingeniería del brazo: verificación de motores y levantamiento geométrico, compensación de errores articulares, medición experimental de límites mecánicos con protección por software, control articular simultáneo y secuencial, interpolación de trayectorias, modelos analíticos de cinemática directa e inversa, enseñanza de poses en YAML, trazado cartesiano de figuras y una coreografía robótica sincronizada con *"Pedro, Pedro, Pe-"*.

## 2. Objetivos

- Identificar los servomotores, IDs y sentidos de giro del Phantom X Pincher X100.
- Determinar las dimensiones geométricas del brazo y ajustar su modelo cinemático.
- Cuantificar el error articular y calcular offsets de calibración para las cinco juntas.
- Medir los límites físicos de operación y bloquear comandos fuera de rango por software.
- Implementar movimientos individuales, simultáneos, secuenciales e interpolados (lineal, cúbico y quíntico).
- Analizar el seguimiento de trayectorias sinusoidales bajo distintas amplitudes y frecuencias.
- Desarrollar los modelos matemáticos de cinemática directa (Denavit-Hartenberg) e inversa analítica.
- Implementar un sistema de captura, almacenamiento y reproducción de poses en YAML.
- Generar trayectorias cartesianas para el trazado de figuras geométricas con rastro en RViz2.
- Integrar el control completo en una coreografía autónoma con las cinco articulaciones.

## 3. Herramientas y estructura del paquete

| Herramienta | Función en el laboratorio |
|---|---|
| Ubuntu 26.04 LTS (WSL 2) | Entorno Linux para compilación y ejecución de ROS 2 |
| ROS 2 Lyrical Luth | Middleware de comunicación (`/pincher/command`, `/joint_states`, `/pincher/torque_enable`) |
| Python 3 (`rclpy`, `numpy`, `yaml`, `matplotlib`, `tkinter`) | Algoritmos de cinemática, control de trayectorias, gráficas e interfaces gráficas |
| RViz2 | Visualización del URDF/Xacro y del marcador de trazo `/pincher/trazo_figura` |
| Colcon | Compilación de los paquetes `pincher_control` y `pincher_description` |
| Phantom X Pincher X100 | Manipulador de 5 servos DYNAMIXEL AX-12A |

### Contenido de esta carpeta

```text
Laboratorio No. 05 - Robótica de Desarrollo ROS2 Lyrical y Phantom Pincher X100/
├── README.md
├── LICENSE
├── img/
│   ├── Figure_1.png                    # Error articular - Base (waist)
│   ├── Figure_2.png                    # Error articular - Hombro (shoulder)
│   ├── Figure_3.png                    # Error articular - Codo (elbow)
│   ├── Figure_4.png                    # Error articular - Muñeca (wrist)
│   └── Figure_5.png                    # Error articular - Pinza (gripper)
└── src/
    ├── pincher_control/
    │   ├── config/
    │   │   ├── ax12a.yaml              # Parámetros de hardware AX-12A (IDs, signos, home)
    │   │   └── xl430.yaml              # Perfil alternativo XL430
    │   ├── launch/
    │   │   └── pincher_system.launch.py
    │   └── pincher_control/
    │       ├── control_servo.py        # Nodo controlador DYNAMIXEL (base LabSIR UN)
    │       ├── dynamixel_profiles.py   # Perfiles de registros DYNAMIXEL (base LabSIR UN)
    │       ├── pincher_gui.py          # GUI articular base (base LabSIR UN)
    │       ├── scan_dynamixel.py       # Escáner de IDs (base LabSIR UN)
    │       ├── Actividad_1.py          # Script inicial de calibración e interpolación
    │       ├── Actividad_3.py          # Lectura y monitoreo de /joint_states
    │       ├── Lab_5.py                # Núcleo unificado de las actividades 4 a 15 (CLI)
    │       ├── Menu.py                 # Interfaz gráfica completa (Tkinter) para actividades 4 a 15
    │       ├── UI CI.py                # Interfaz dedicada de Cinemática Inversa con visor 2D
    │       ├── poses_pincher.yaml      # 8 poses capturadas en la Actividad 13
    │       ├── actividad_14.yaml       # Definición de cuadrado, triángulo y círculo
    │       └── actividad_15.yaml       # Coreografía "Pedro, Pedro, Pe-" (25 poses)
    └── pincher_description/
        ├── launch/                     # display.launch.py y display_gui.launch.py
        ├── meshes/                     # Mallas STL del PX100
        ├── rviz/                       # Configuración pincher.rviz
        └── urdf/robot.xacro            # Modelo cinemático Xacro
```

## 4. Repositorios de referencia

El paquete base de visualización, el controlador DYNAMIXEL y las guías de configuración provienen de la organización oficial del laboratorio ([LabSIR UN](https://github.com/labsir-un)):

- [Instalación y arquitectura general de ROS 2](https://github.com/labsir-un/Robotica_2026-II_Arquitectura_Funcionamiento_ROS2_Graph)
- [Visualización, control y modelos 3D del Phantom X Pincher X100 con ROS 2 Lyrical](https://github.com/labsir-un/Robotica_2026-II_PhantomX_Pincher_X100_ROS2_Lyrical)

---

## 5. Desarrollo del laboratorio

### Actividad 1. Preparación del robot

Seguimos el montaje indicado en clase omitiendo la Raspberry Pi y el módulo de visión de máquina, ya que no intervienen en esta práctica y solo reducen el área libre alrededor del brazo.

Antes de operar desde ROS 2 verificamos la comunicación y los IDs de los cinco servomotores AX-12A mediante **Dynamixel Wizard** y el nodo [`scan_dynamixel.py`](./src/pincher_control/pincher_control/scan_dynamixel.py). La configuración de hardware quedó definida en [`ax12a.yaml`](./src/pincher_control/config/ax12a.yaml) (`/dev/ttyUSB0`, `1000000` bps, `moving_speed: 100`, `torque_limit: 800` y `read_rate_hz: 10.0`). Luego levantamos el sistema con [`pincher_system.launch.py`](./src/pincher_control/launch/pincher_system.launch.py) y validamos la lectura de `/joint_states` tanto en RViz2 como desde consola usando [`Actividad_3.py`](./src/pincher_control/pincher_control/Actividad_3.py).

### Actividad 2. Identificación de motores y articulaciones

Tomando la posición de *home* (`512` en resolución de 10 bits para los AX-12A) como referencia y observando el brazo desde el frente habitual del montaje, identificamos los cinco actuadores y los signos configurados en `ax12a.yaml`:

| Articulación | Nombre en ROS 2 | ID DYNAMIXEL | Modelo | Signo (`joint_signs`) | Sentido positivo | Función |
|---|---|---:|---|---:|---|---|
| Base | `waist` | 1 | AX-12A | `+1.0` | Antihorario | Orientación global del brazo |
| Hombro | `shoulder` | 2 | AX-12A | `-1.0` | Hacia el soporte | Elevación e inclinación del primer segmento |
| Codo | `elbow` | 3 | AX-12A | `-1.0` | Hacia el soporte | Articulación del antebrazo |
| Muñeca | `wrist` | 4 | AX-12A | `-1.0` | Hacia el soporte | Inclinación del efector final |
| Pinza | `gripper` | 5 | AX-12A | `+1.0` | Cierre del gripper | Apertura y cierre de los dedos |

### Actividad 3. Medición del robot

Medimos directamente los segmentos del manipulador físico para contrastar la estructura real frente al modelo URDF/Xacro ([`robot.xacro`](./src/pincher_description/urdf/robot.xacro)) y fijar las longitudes cinemáticas usadas en Python ([`Lab_5.py`](./src/pincher_control/pincher_control/Lab_5.py) y [`UI CI.py`](./src/pincher_control/pincher_control/UI%20CI.py)).

| Parámetro geométrico | Medida física directa | Parámetro usado en cinemática (`Lab_5.py` / `UI CI.py`) |
|---|---:|---:|
| Altura de la base | 83 mm | $L_1 = 0.137\text{ m}$ (base hasta eje del hombro `J2`) |
| Primer eslabón | 45 mm | Incluido en la cota axial $L_1$ |
| Segundo eslabón (hombro a codo) | 110 mm | $L_2 = 0.105\text{ m}$ |
| Tercer eslabón (codo a muñeca) | 105 mm | $L_3 = 0.105\text{ m}$ |
| Distancia muñeca a TCP | 113 mm | $L_4 = 0.108\text{ m}$ |
| Ancho de la pinza | 28 mm | — |

En `robot.xacro` también se configuró el desplazamiento lateral en `Lm = 0.0` para corresponder con el montaje recto del Phantom X Pincher con AX-12A (sin el escalón de 31.5 mm propio del PX100 con XL430).

### Actividad 4. Movimiento individual de articulaciones

El movimiento independiente de cada junta quedó implementado tanto en modo consola (`actividad_4()` en [`Lab_5.py`](./src/pincher_control/pincher_control/Lab_5.py)) como en el panel interactivo de [`Menu.py`](./src/pincher_control/pincher_control/Menu.py). El nodo publica mensajes `sensor_msgs/JointState` (en radianes) en `/pincher/command` y verifica la llegada con `MonitorLocal` suscrito a `/joint_states` (tolerancia de $3^\circ$).

Cada articulación se prueba de forma aislada recorriendo tres ángulos objetivos dentro de sus límites seguros y volviendo a `HOME` `[0, 0, 0, 0, 0]` al terminar:

| Articulación | Secuencia de prueba (°) |
|---|---|
| `waist` | `-45.0`, `30.0`, `60.0` |
| `shoulder` | `-40.0`, `-15.0`, `20.0` |
| `elbow` | `-50.0`, `25.0`, `60.0` |
| `wrist` | `-45.0`, `20.0`, `45.0` |
| `gripper` | `-35.0`, `15.0`, `30.0` |

### Actividad 5. Calibración de cero y error articular

Para caracterizar la precisión real de los AX-12A implementamos `correccion_errores()` en [`Actividad_1.py`](./src/pincher_control/pincher_control/Actividad_1.py), [`Lab_5.py`](./src/pincher_control/pincher_control/Lab_5.py) y [`Menu.py`](./src/pincher_control/pincher_control/Menu.py). La rutina parte de `HOME`, lleva el brazo a cinco configuraciones de calibración y regresa a `HOME`, registrando en cada postura el error $e = q_{\text{deseado}} - q_{\text{medido}}$ reportado por `/joint_states`.

**Configuraciones de prueba evaluadas (grados):**
1. `[8.0, -30.0, 16.0, -18.0, 4.0]`
2. `[-28.0, 19.0, -36.0, 24.0, -10.0]`
3. `[50.0, -34.0, 28.0, -42.0, 8.0]`
4. `[35.0, 30.0, 19.5, 10.0, 0.0]` *(el hombro se acotó a `30°` en la versión final para respetar el límite seguro de `+32°`)*
5. `[-11.0, -21.0, -8.0, -14.0, -4.0]`

#### Resumen de errores medidos y offsets calculados

| Articulación | Posición 1 (°) | Posición 2 (°) | Posición 3 (°) | Posición 4 (°) | Posición 5 (°) | Error máx. abs. (°) | Promedio / Offset aplicado (°) |
|---|---:|---:|---:|---:|---:|---:|---:|
| Base (`waist`) | -0.2346 | +0.1525 | +0.1466 | +0.3959 | +0.1437 | 0.3959 | **+0.12** |
| Hombro (`shoulder`) | +1.0850 | -0.3548 | +1.4839 | -2.5073 | +0.9941 | 2.5073 | **+0.14** |
| Codo (`elbow`) | +0.4575 | +0.6569 | +0.7273 | -1.3211 | +0.5044 | 1.3211 | **+0.20** |
| Muñeca (`wrist`) | -0.1114 | -0.3402 | -0.0645 | -1.1437 | +0.0762 | 1.1437 | **-0.32** |
| Pinza (`gripper`) | -0.1056 | +0.5572 | -0.2111 | +0.5865 | +0.3988 | 0.5865 | **+0.25** |

El vector de compensación `err = [+0.12, +0.14, +0.20, -0.32, +0.25]` se incorporó en `Lab_5.py`, `Menu.py` y `UI CI.py` para corregir los comandos enviados en las actividades posteriores.

Al comparar las cinco juntas se nota claramente el efecto de la carga gravitacional: `waist` gira en un plano horizontal y nunca supera `0.40°` de error, mientras que `shoulder` y `elbow` cargan el peso de los eslabones distales y llegan a picos de `-2.51°` y `-1.32°` en la posición 4 (donde el brazo queda más extendido), sumando la caída por torque con la holgura de engranajes y la resolución nativa de `0.29°` por paso del AX-12A.

#### Gráficas de error articular por motor

<div align="center">
  <img src="./img/Figure_1.png" alt="Error articular - Base (WAIST)" width="48%" />
  <img src="./img/Figure_2.png" alt="Error articular - Hombro (SHOULDER)" width="48%" />
</div>
<div align="center">
  <img src="./img/Figure_3.png" alt="Error articular - Codo (ELBOW)" width="48%" />
  <img src="./img/Figure_4.png" alt="Error articular - Muñeca (WRIST)" width="48%" />
</div>
<div align="center">
  <img src="./img/Figure_5.png" alt="Error articular - Pinza (GRIPPER)" width="48%" />
</div>

### Actividad 6. Determinación de límites seguros

#### Metodología experimental

Con el controlador activo sobre el robot físico (`use_hardware:=true`), deshabilitamos el torque de los cinco motores (`Torque OFF` vía `/pincher/torque_enable`) para mover el brazo a mano sin forzar los engranajes. Antes de medir cada articulación dejamos las demás cerca de $0^\circ$ para evitar choques con la mesa o entre eslabones. Luego llevamos cada junta hacia ambos extremos hasta notar resistencia mecánica o tensión en los cables y anotamos las lecturas de `/joint_states`.

A cada tope físico se le descontó un margen de seguridad $m$:

$$
q_{\min,\text{seguro}} = q_{\min,\text{físico}} + m \qquad \text{y} \qquad q_{\max,\text{seguro}} = q_{\max,\text{físico}} - m
$$

Finalmente reactivamos el torque a baja velocidad y enviamos cada articulación a sus extremos seguros para confirmar que llegaba sin golpear topes ni disparar alarmas de sobrecarga.

#### Tabla de límites seguros

| Articulación | Límite inferior medido (°) | Límite superior medido (°) | Margen de seguridad $m$ (°) | Rango en validador (`DISTANCIA_SEGURA`) |
|---|---:|---:|---:|---|
| Base (`waist`) | -124.31 | +108.18 | 10.0 | `[-125.0°, +110.0°]` |
| Hombro (`shoulder`) | -70.94 | +31.94 | 10.0 | `[-70.0°, +32.0°]` |
| Codo (`elbow`) | -109.65 | +115.51 | 10.0 | `[-110.0°, +115.0°]` |
| Muñeca (`wrist`) | -79.10 | +82.32 | 8.0 | `[-80.0°, +82.0°]` |
| Pinza (`gripper`) | -55.70 | +39.57 | 5.0 | `[-55.0°, +40.0°]` |

#### Criterio de márgenes y protección por software

- **Base, hombro y codo (`10.0°`):** son las juntas que requieren mayor colchón. En la base evita que los cables se tensen o se enreden al girar; en el hombro y el codo absorbe la caída por peso del brazo (que en la actividad 5 superó los $2^\circ$ en el hombro). La asimetría del hombro (`-70.94°` a `+31.94°`) corresponde directamente a la interferencia física del montaje.
- **Muñeca (`8.0°`):** basta para impedir que el cuerpo del gripper choque contra el soporte del antebrazo en los extremos.
- **Pinza (`5.0°`):** al tener un recorrido útil corto, un margen menor permite aprovechar apertura y cierre sin bloquear el servo por sobrecorriente contra los topes de los dedos.

En [`Lab_5.py`](./src/pincher_control/pincher_control/Lab_5.py), la función `revision(..., bloquear=True)` revisa cada comando antes de publicarlo en `/pincher/command` y cancela el envío si alguna articulación queda fuera de `DISTANCIA_SEGURA`. El panel de la Actividad 6 en [`Menu.py`](./src/pincher_control/pincher_control/Menu.py) incluye una prueba interactiva para verificar ese bloqueo sin mover el robot.

### Actividad 7. Movimiento simultáneo

En `actividad_7()` ([`Lab_5.py`](./src/pincher_control/pincher_control/Lab_5.py)) se envían configuraciones completas de cinco ángulos para coordinar el desplazamiento simultáneo de los motores sobre las poses de la guía:

1. `[0.0, 0.0, 0.0, 0.0, 0.0]`
2. `[25.0, 25.0, 20.0, -20.0, 0.0]`
3. `[-35.0, 30.0, -30.0, 30.0, 0.0]` *(hombro ajustado de `35°` a `30°` para respetar el límite seguro de `+32°`)*
4. `[85.0, -20.0, 55.0, 25.0, 0.0]`
5. `[80.0, -35.0, 55.0, -45.0, 0.0]`

### Actividad 8. Movimiento secuencial

La función `actividad_8()` ejecuta el cambio entre dos configuraciones de la actividad anterior desplazando una articulación tras otra en orden estricto (`waist` $\rightarrow$ `shoulder` $\rightarrow$ `elbow` $\rightarrow$ `wrist` $\rightarrow$ `gripper`), esperando la estabilización de cada junta antes de pasar a la siguiente y midiendo el tiempo total con `time.perf_counter()`:

- **Configuración inicial:** `[-35.0, 30.0, -30.0, 30.0, 0.0]`
- **Configuración final:** `[85.0, -20.0, 55.0, 25.0, 0.0]`

Frente al envío simultáneo, el control secuencial multiplica el tiempo de ejecución porque acumula los tiempos de viaje y asentamiento de cada motor por separado, y hace que el TCP describa una trayectoria quebrada en cinco arcos independientes en lugar de un barrido continuo hacia el destino. En contrapartida, facilita aislar qué articulación podría acercarse a un obstáculo durante pruebas iniciales.

### Actividad 9. Interpolación de trayectorias

Implementamos `interpolar()` y `ejecutar_trayectoria()` en [`Lab_5.py`](./src/pincher_control/pincher_control/Lab_5.py) con tres perfiles normalizados en $\tau \in [0, 1]$:

- **Lineal:** $s(\tau) = \tau$
- **Cúbica:** $s(\tau) = 3\tau^2 - 2\tau^3$
- **Quíntica:** $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$

La rutina `actividad_9()` compara la trayectoria **lineal** contra la **quíntica** entre `q0 = [35.0, 30.0, 19.5, 10.0, 0.0]` y `qf = [-11.0, -21.0, -8.0, -14.0, -4.0]` con duración $T = 4.0\text{ s}$ y muestreo $\Delta t = 0.05\text{ s}$, generando subplots paralelos de ángulo deseado vs. medido para las cinco articulaciones. El perfil quíntico anula velocidad y aceleración en los extremos, reduciendo los tirones mecánicos en arranque y frenado frente a la rampa lineal.

### Actividad 10. Trayectoria sinusoidal de una articulación

En `actividad_10()` generamos oscilaciones periódicas sobre la base (`waist`, $q_0 = 0^\circ$) siguiendo:

$$
q(t) = q_0 + A\sin(2\pi f t)
$$

donde $q_0$ es el centro de oscilación, $A$ la amplitud, $f$ la frecuencia y $t$ el tiempo. Se ejecutan cuatro pruebas cruzando $A \in \{20^\circ, 40^\circ\}$ y $f \in \{0.2\text{ Hz}, 0.5\text{ Hz}\}$ con paso $\Delta t = 0.05\text{ s}$ y duración mínima de dos ciclos completos ($T = \max(6.0, 2/f)$). Para cada ensayo el script calcula el error máximo absoluto y el error cuadrático medio (**RMSE**) entre referencia y lectura de `/joint_states`, mostrando las cuatro curvas en una figura $2 \times 2$ para evaluar el retardo y la atenuación al aumentar la velocidad exigida al servo.

### Actividad 11. Cinemática directa

El modelo de cinemática directa en `matriz_dh()` y `cinematica_directa()` ([`Lab_5.py`](./src/pincher_control/pincher_control/Lab_5.py)) usa la convención estándar de **Denavit-Hartenberg** con la postura `HOME` `[0, 0, 0, 0]` vertical sobre $+Z$ y longitudes $L_1 = 0.137\text{ m}$, $L_2 = 0.105\text{ m}$, $L_3 = 0.105\text{ m}$ y $L_4 = 0.108\text{ m}$:

| Articulación $i$ | $a_i$ (m) | $\alpha_i$ (rad) | $d_i$ (m) | $\theta_i$ (rad) |
|---:|---:|---:|---:|---|
| 1 (`waist`) | $0$ | $-\pi/2$ | $L_1$ | $q_1$ |
| 2 (`shoulder`) | $L_2$ | $0$ | $0$ | $q_2 - \pi/2$ |
| 3 (`elbow`) | $L_3$ | $0$ | $0$ | $q_3$ |
| 4 (`wrist`) | $L_4$ | $0$ | $0$ | $q_4$ |

Multiplicando $T = T_1 T_2 T_3 T_4$ se obtienen las coordenadas cartesianas $(x, y, z)$ del TCP y su orientación en ángulos de Euler ZYX (`Roll`, `Pitch`, `Yaw`). Evaluando las cinco configuraciones de la actividad 7 el modelo arroja:

| Configuración | $(q_1, q_2, q_3, q_4)$ (°) | $x$ (m) | $y$ (m) | $z$ (m) | Roll (°) | Pitch (°) | Yaw (°) |
|---:|---|---:|---:|---:|---:|---:|---:|
| 1 | `(0, 0, 0, 0)` | `0.0000` | `0.0000` | `+0.4550` | `0.00` | `-90.00` | `-90.00` |
| 2 | `(25, 25, 20, -20)` | `+0.1489` | `+0.0694` | `+0.4043` | `-90.00` | `-65.00` | `+25.00` |
| 3 | `(-35, 30, -30, 30)` | `+0.0872` | `-0.0611` | `+0.4265` | `-90.00` | `-60.00` | `-35.00` |
| 4 | `(85, -20, 55, 25)` | `+0.0103` | `+0.1174` | `+0.3757` | `-90.00` | `-30.00` | `+85.00` |
| 5 | `(80, -35, 55, -45)` | `-0.0121` | `-0.0689` | `+0.4196` | `+90.00` | `-65.00` | `-100.00` |

En [`Menu.py`](./src/pincher_control/pincher_control/Menu.py) añadimos además una calculadora rápida de cinemática directa y telemetría continua del TCP en la barra lateral para contrastar en tiempo real con RViz2.

### Actividad 12. Cinemática inversa

La función `cinematica_inversa(x, y, z, theta_deg, ...)` resuelve el problema geométrico en el plano vertical del brazo evaluando tanto la orientación de frente como la base invertida (hacia atrás), junto con las dos ramas de codo (**codo arriba** y **codo abajo**). Cada candidata pasa por `dentro_de_limites()` y, entre las soluciones válidas, se elige la de menor distancia angular respecto a la postura actual (o filtrada por el modo seleccionado: `auto`, `arriba` o `abajo`).

En `actividad_12()` se validan cinco objetivos alcanzables más un punto intencionalmente fuera de alcance para verificar el rechazo sin enviar comandos al hardware:

| Prueba | $x$ (m) | $y$ (m) | $z$ (m) | $\theta$ (°) | Resultado esperado |
|---:|---:|---:|---:|---:|---|
| 1 | `0.24` | `0.00` | `0.24` | `0.0` | Alcanzable (ejecución con trayectoria quíntica) |
| 2 | `0.21` | `0.12` | `0.25` | `0.0` | Alcanzable |
| 3 | `0.18` | `-0.10` | `0.17` | `-30.0` | Alcanzable |
| 4 | `0.20` | `0.00` | `0.15` | `-45.0` | Alcanzable |
| 5 | `0.19` | `0.08` | `0.22` | `-15.0` | Alcanzable |
| 6 | `0.55` | `0.00` | `0.40` | `0.0` | Rechazado (fuera del alcance geométrico) |

Para explorar visualmente el espacio de trabajo también construimos [`UI CI.py`](./src/pincher_control/pincher_control/UI%20CI.py), una ventana Tkinter con sliders de $(x, y, z, \theta, \text{pinza})$ y un visor 2D en perfil lateral y planta que superpone el brazo real (azul) con la solución IK objetivo (verde).

### Actividad 13. Enseñanza y repetición de poses (YAML)

Implementamos el módulo de enseñanza de poses en `actividad_13()` (`Lab_5.py`), en el panel principal de `Menu.py` y en la pestaña *Posiciones y YAML* de `UI CI.py`. Permite desactivar el torque (`Torque OFF`) para acomodar el brazo a mano —o moverlo por sliders articulares e IK—, capturar cada postura con nombre, reordenar la lista, ajustar el tiempo de transición e interpolar la secuencia completa con perfil quíntico.

Las ocho poses registradas por el equipo quedaron guardadas en [`poses_pincher.yaml`](./src/pincher_control/pincher_control/poses_pincher.yaml) con `tiempo_transicion: 2.0 s`:

| Pose | `waist` (°) | `shoulder` (°) | `elbow` (°) | `wrist` (°) | `gripper` (°) |
|---|---:|---:|---:|---:|---:|
| `pose_1` | `33.72` | `-16.42` | `38.42` | `29.33` | `-7.33` |
| `pose_2` | `-59.24` | `4.99` | `29.91` | `18.18` | `-7.33` |
| `pose_3` | `-58.94` | `-27.27` | `85.04` | `33.43` | `-7.33` |
| `pose_4` | `-17.30` | `4.99` | `55.43` | `-2.64` | `-7.33` |
| `pose_5` | `-71.26` | `-54.25` | `24.63` | `-27.57` | `-7.33` |
| `pose_6` | `13.49` | `-12.32` | `106.16` | `-29.62` | `-7.33` |
| `pose_7` | `38.12` | `-12.90` | `-80.65` | `29.91` | `-7.33` |
| `pose_8` | `108.50` | `9.97` | `95.01` | `-29.03` | `-7.33` |

### Actividad 14. Trazado de una figura

La rutina `actividad_14()` lee los contornos desde [`actividad_14.yaml`](./src/pincher_control/pincher_control/actividad_14.yaml), donde dejamos parametrizadas tres figuras seleccionables desde CLI o desde `Menu.py`:

- **Cuadrado:** $40\text{ mm} \times 40\text{ mm}$ en $x \in [-0.240, -0.200]\text{ m}$, $y \in [-0.020, +0.020]\text{ m}$ (`10` pasos por segmento).
- **Triángulo:** vértices en `(-0.200, -0.025)`, `(-0.242, 0.000)` y `(-0.200, +0.025)` (`10` pasos por segmento).
- **Círculo:** 16 puntos perimetrales centrados en `(-0.220, 0.000)` con radio de `20 mm` (`2` pasos por segmento).

El trazado trabaja sobre el plano calibrado $z_{\text{dibujo}} = 0.105\text{ m}$ con aproximación y retracción seguras en $z_{\text{seguro}} = 0.145\text{ m}$, inclinación constante $\theta = -44^\circ$ y pinza cerrada en `-10.0°` sujetando el marcador físico. Cada punto intermedio se resuelve mediante cinemática inversa en modo `arriba` y, en paralelo, se publica un `visualization_msgs/Marker` (`LINE_STRIP`) en `/pincher/trazo_figura` para observar el trazo virtual en RViz2.

### Actividad 15. Reto final: coreografía robótica

**Canción seleccionada:** *"Pedro, Pedro, Pe-"* (Raffaella Carrà / remix Jaxomy & Agatino Romero).

La coreografía se ejecuta de forma completamente autónoma con `actividad_15()` leyendo [`actividad_15.yaml`](./src/pincher_control/pincher_control/actividad_15.yaml). Inicia y cierra en `HOME` `[0, 0, 0, 0, 0]`, emplea interpolación **quíntica** entre **25 poses** y tiene una duración aproximada de **50 segundos** (por encima del mínimo de 45 s), moviendo las cinco articulaciones en seis bloques rítmicos:

| Bloque | Poses | Movimiento característico |
|---|---:|---|
| **Intro** | 1 – 4 | Saludo inicial arriba, cierre de pinza y miradas laterales (`±45°`) |
| **Verso** | 5 – 9 | Pulsos alternados de base/hombro/codo y postura de preparación al coro |
| **Coro 1** | 10 – 15 | Giros amplios de base (`±90°`), rebotes al centro y olas de muñeca (`±55°`) |
| **Puente** | 16 – 19 | Diagonales alta izquierda / baja derecha y chasquidos sincronizados de pinza |
| **Coro 2** | 20 – 23 | Giros rápidos ampliados (`±95°`) y picos alto/bajo |
| **Cierre** | 24 – 25 | Reverencia final y retorno a `HOME` `[0, 0, 0, 0, 0]` |

**Video de demostración:**

Link: [PENDIENTE]

---

## 6. Arquitectura de software y ejecución rápida

Para no depender de scripts sueltos ni de la GUI básica durante las pruebas, centralizamos la lógica en tres módulos propios dentro de `pincher_control`:

- [`Lab_5.py`](./src/pincher_control/pincher_control/Lab_5.py): librería principal con monitoreo de `/joint_states`, validación de límites, interpoladores, DH, cinemática inversa y menú por terminal para las actividades 4 a 15.
- [`Menu.py`](./src/pincher_control/pincher_control/Menu.py): interfaz gráfica en Tkinter que integra todas las actividades en orden, muestra telemetría articular + TCP en vivo, redirige la consola a la ventana y envuelve el publicador con `PubControlado` para habilitar un botón de **DETENER (STOP)** en cualquier momento.
- [`UI CI.py`](./src/pincher_control/pincher_control/UI%20CI.py): interfaz dedicada para probar cinemática inversa, control articular y poses YAML con vista previa 2D en tiempo real.

### Compilación y lanzamiento en ROS 2 Lyrical

```bash
# Desde la raíz del workspace que contiene src/pincher_control y src/pincher_description
colcon build --symlink-install
source install/setup.bash

# 1. Lanzar controlador del robot físico y visualización en RViz2
ros2 launch pincher_control pincher_system.launch.py motor_model:=ax12a use_hardware:=true port:=/dev/ttyUSB0 use_meshes:=true start_gui:=false

# 2. En otra terminal, abrir el menú gráfico completo de actividades
python3 src/pincher_control/pincher_control/Menu.py
```

---

## 7. Conclusiones

- **Calibración y carga gravitacional:** medir el error articular en cinco poses reales dejó ver que el desvío no es uniforme entre ejes; mientras la base se mantiene bajo `0.40°`, el hombro y el codo superan `1.3°` y `2.5°` cuando el brazo se extiende. Compensar esos promedios en el emisor de comandos mejoró la repetibilidad en las pruebas de trayectorias y cinemática.
- **Límites medidos sobre hardware real:** apoyarse únicamente en la simulación no basta para proteger el manipulador. Medir los topes físicos con `Torque OFF`, descontar márgenes diferenciados (`10°`, `8°` y `5°`) y bloquear en software cualquier comando fuera de rango evitó sobrecargas en los AX-12A y nos obligó a ajustar poses de la guía (como la configuración 3 de la actividad 7) para operar de forma segura.
- **Suavidad y modularidad:** pasar de comandos por salto a interpolación quíntica redujo vibraciones y golpes en la estructura, especialmente durante el trazado de figuras y la coreografía de 50 segundos. Separar las poses y contornos en archivos YAML (`poses_pincher.yaml`, `actividad_14.yaml`, `actividad_15.yaml`) permitió iterar tiempos y coordenadas sin tocar la lógica de control.
- **Operación segura con interfaz propia:** construir `Menu.py` y `UI CI.py` con parada de emergencia (`STOP`), control de torque y telemetría FK en vivo agilizó considerablemente las pruebas de laboratorio frente a trabajar solo por línea de comandos.

---

## 8. Créditos y licencia (MIT)

Este laboratorio se distribuye bajo la **Licencia MIT** (disponible en [`./LICENSE`](./LICENSE) y en el archivo raíz [`../LICENSE`](../LICENSE)), dando reconocimiento expreso a los repositorios originales de **[LabSIR UN](https://github.com/labsir-un)** de la Universidad Nacional de Colombia:

- **Código y modelos base derivados de [LabSIR UN](https://github.com/labsir-un)** ([`Robotica_2026-II_PhantomX_Pincher_X100_ROS2_Lyrical`](https://github.com/labsir-un/Robotica_2026-II_PhantomX_Pincher_X100_ROS2_Lyrical) y [`Robotica_2026-II_Arquitectura_Funcionamiento_ROS2_Graph`](https://github.com/labsir-un/Robotica_2026-II_Arquitectura_Funcionamiento_ROS2_Graph)): paquete `pincher_description` (URDF/Xacro base, mallas STL, RViz y launch files) y estructura base de `pincher_control` (`control_servo.py`, `dynamixel_profiles.py`, `pincher_gui.py`, `scan_dynamixel.py`, archivos de configuración `config/*.yaml` y `pincher_system.launch.py`).
- **Desarrollos propios del Grupo 7B (Samuel David Osorio Gutiérrez y Santiago Gómez Camargo):** `Lab_5.py`, `Menu.py`, `UI CI.py`, `Actividad_1.py`, `Actividad_3.py`, los archivos de datos `poses_pincher.yaml`, `actividad_14.yaml` y `actividad_15.yaml`, el ajuste de `robot.xacro` (`Lm = 0.0`), el levantamiento de errores y límites seguros y la documentación de este informe.

```text
MIT License

Copyright (c) 2025 LabSIR UN (https://github.com/labsir-un)
Copyright (c) 2026 Samuel David Osorio Gutiérrez & Santiago Gómez Camargo (Grupo 7B)

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
