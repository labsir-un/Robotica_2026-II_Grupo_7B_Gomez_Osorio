# Laboratorio No. 05: Cinemática y control del PhantomX Pincher X100 en ROS 2 Lyrical

| Información general | Detalle |
| :--- | :--- |
| **Asignatura** | Robótica (2026-II) |
| **Institución** | Universidad Nacional de Colombia, Sede Bogotá — LabSIR |
| **Profesores** | Pedro Fabián Cárdenas Herrera y Manuel Felipe Carranza Montenegro |
| **Integrantes (Grupo 7B)** | Samuel David Osorio Gutiérrez ([SamuelOsorio2023](https://github.com/SamuelOsorio2023)) y Santiago Gómez Camargo ([SantiagoBlitzkrieg](https://github.com/SantiagoBlitzkrieg)) |
| **Entorno y hardware** | Ubuntu 26.04 LTS (WSL 2), ROS 2 Lyrical Luth, Python 3, RViz2 y PhantomX Pincher X100 (5× DYNAMIXEL AX-12A) |

---

## 1. Base del entorno en ROS 2 y créditos a LabSIR UN

La instalación de **ROS 2 Lyrical Luth**, el esquema de nodos y tópicos y los paquetes base de visualización y control serial salen de los repositorios oficiales del **Laboratorio LabSIR** ([github.com/labsir-un](https://github.com/labsir-un)). En esta entrega los usamos como punto de partida así:

| Repositorio oficial LabSIR UN | Uso dentro del proyecto |
| :--- | :--- |
| [**Robotica_2026-II_Turtlesim_ROS2_Lyrical**](https://github.com/labsir-un/Robotica_2026-II_Turtlesim_ROS2_Lyrical) | Guía para dejar listo ROS 2 Lyrical en Ubuntu 26.04 LTS, configurar `setup.bash`, compilar con `colcon` y verificar la comunicación básica entre nodos. |
| [**Robotica_2026-II_Arquitectura_Funcionamiento_ROS2_Graph**](https://github.com/labsir-un/Robotica_2026-II_Arquitectura_Funcionamiento_ROS2_Graph#81-preparación-carpeta-raíz-tests_ws) | Referencia para estructurar el espacio de trabajo y trabajar sobre el grafo DDS con mensajes `JointState`, servicios `SetBool`/`Trigger` y temporizadores. Ese mismo patrón gobierna `Lab_5.py`, `Menu.py` e `interfaz_pincher.py`. |
| [**Robotica_2026-II_PhantomX_Pincher_X100_ROS2_Lyrical**](https://github.com/labsir-un/Robotica_2026-II_PhantomX_Pincher_X100_ROS2_Lyrical) | Base del paquete `pincher_description` (modelo Xacro, mallas STL y escena RViz2) y del controlador de bajo nivel de `pincher_control` (`control_servo.py`, `dynamixel_profiles.py`, `pincher_gui.py` y `scan_dynamixel.py`). |

Todo el desarrollo propio del Grupo 7B —validación de seguridad, calibración de cero, cinemática directa e inversa, interpoladores, interfaces Tkinter, archivos YAML, diagramas, gráficas y scripts de soporte— vive organizado dentro de `src/pincher_control/pincher_control/`.

---

## 2. Estructura de paquetes y módulos desarrollados

```text
Laboratorio No. 05 - Robótica de Desarrollo ROS2 Lyrical y Phantom Pincher X100/
├── README.md                                           # Informe principal del laboratorio
├── LICENSE                                             # Licencia MIT (LabSIR UN y Grupo 7B)
├── .gitignore                                          # Excluye build/, install/, log/ y temporales
└── src/
    ├── pincher_control/
    │   ├── config/
    │   │   ├── ax12a.yaml                              # Parámetros AX-12A (IDs, signos, home=512)
    │   │   └── xl430.yaml                              # Perfil alternativo XL430
    │   ├── launch/
    │   │   └── pincher_system.launch.py                # Lanzador del driver y RViz2
    │   └── pincher_control/
    │       ├── Lab_5.py                                # Núcleo propio: seguridad, FK, IK y Act. 4–15
    │       ├── Menu.py                                 # Menú gráfico Tkinter (Act. 4–15 y Act. 13 YAML)
    │       ├── interfaz_pincher.py                     # Sliders IK/Articular + visor 2D en vivo
    │       ├── poses_pincher.yaml                      # 8 poses capturadas (Actividad 13)
    │       ├── actividad_14.yaml                       # Plano calibrado y figuras (Actividad 14)
    │       ├── actividad_15.yaml                       # Coreografía "Pedro, Pedro, Pe-" (25 poses, 50 s)
    │       ├── control_servo.py                        # Driver base LabSIR (ROS 2 <-> DynamixelSDK)
    │       ├── dynamixel_profiles.py                   # Perfiles de registros AX-12A / XL430 (LabSIR)
    │       ├── pincher_gui.py                          # GUI articular base (LabSIR)
    │       ├── scan_dynamixel.py                       # Escáner serial de IDs (LabSIR)
    │       ├── docs/
    │       │   ├── cinematica.md                       # Derivación de FK (DH), IK (4 ramas) y Jacobiano
    │       │   ├── guia_grabacion_rviz2.md             # Guía de grabación en RViz2 y unión de intro
    │       │   ├── pincher_lab5.rviz                   # Escena RViz2 con Marker /pincher/trazo_figura
    │       │   ├── diagramas/                          # Diagrama de flujo, geometría DH y plano de planta
    │       │   └── graficas/                           # Gráficas de calibración, interpolación y sinusoidal
    │       ├── scripts/
    │       │   ├── capturar_graficas_ros2.py           # Generador automático de gráficas PNG desde ROS 2
    │       │   └── grabar_rviz2.sh                     # Captura directa de RViz2 con ffmpeg en WSL2
    │       └── legacy/                                 # Scripts preliminares (Actividad_1.py, Actividad_3.py)
    └── pincher_description/
        ├── launch/                                     # display.launch.py y display_gui.launch.py
        ├── meshes/                                     # 8 mallas STL del PX100
        ├── rviz/                                       # pincher.rviz base
        └── urdf/robot.xacro                            # Modelo cinemático Xacro (Lm=0.0 para AX-12A)
```

### Archivos propios principales

| Archivo | Qué resuelve en el laboratorio | Componentes internos |
| :--- | :--- | :--- |
| [**`Lab_5.py`**](src/pincher_control/pincher_control/Lab_5.py) | Núcleo de control en Python. Lee `/joint_states`, bloquea comandos fuera de rango, aplica offsets de cero, interpola trayectorias y ejecuta las actividades 4 a 15 desde consola o importado por la GUI. | `MonitorLocal`, `dentro_de_limites()`, `revision()`, `enviar_posicion()`, `esperar_posicion()`, `cambiar_torque()`, `interpolar()`, `ejecutar_trayectoria()`, `cinematica_directa()`, `cinematica_inversa()` y rutinas `actividad_4()` a `actividad_15()`. |
| [**`Menu.py`**](src/pincher_control/pincher_control/Menu.py) | Interfaz en Tkinter que importa directamente `Lab_5.py` sin duplicar código. Ordena las actividades de la 4 a la 15 en un solo panel y muestra telemetría articular y cartesiana en vivo. | `MenuActividadesApp`, `PubControlado` (parada inmediata `STOP`), `RedireccionConsola` y el panel completo de la Actividad 13 (Torque OFF, sliders articulares e IK, captura, reordenamiento, bucle y YAML). |
| [**`interfaz_pincher.py`**](src/pincher_control/pincher_control/interfaz_pincher.py) | Ventana orientada al control cartesiano por cinemática inversa a 20 Hz. Incluye doble vista 2D (perfil lateral $r$-$z$ y planta $X$-$Y$) superponiendo el robot real y la solución IK calculada. | `NodoInterfazPincher`, `InterfazPincherApp`, `puntos_cadena_planar()`, selector de rama (`auto`, `arriba`, `abajo`) y sincronización con `/joint_states`. |
| [**`poses_pincher.yaml`**](src/pincher_control/pincher_control/poses_pincher.yaml) | Registro persistente de las 8 poses enseñadas en la Actividad 13 (`pose_1` a `pose_8`) con tiempo de transición de `2.0 s`. | Editable y reproducible desde `Menu.py` e `interfaz_pincher.py`. |
| [**`actividad_14.yaml`**](src/pincher_control/pincher_control/actividad_14.yaml) | Parámetros del plano de dibujo (`z_dibujo=0.105 m`, `z_seguro=0.145 m`, `theta=-44°`, `gripper=-10°`) y coordenadas de `cuadrado`, `triangulo` y `circulo`. | Leído por `Lab_5.actividad_14()`, que resuelve cada segmento por IK y publica el rastro en `/pincher/trazo_figura`. |
| [**`actividad_15.yaml`**](src/pincher_control/pincher_control/actividad_15.yaml) | Secuencia de 25 poses con duraciones e interpolación `quintica` para la coreografía de 50 s (*Pedro, Pedro, Pe-*). | Recorrido de forma autónoma por `Lab_5.actividad_15()` iniciando y cerrando en `HOME`. |

---

## 3. Arquitectura y flujo de datos en ROS 2

![Diagrama de flujo y arquitectura ROS 2](src/pincher_control/pincher_control/docs/diagramas/diagrama_flujo_arquitectura.svg)

```mermaid
flowchart TD
    A[Menu.py / Lab_5.py / interfaz_pincher.py] --> B[MonitorLocal suscrito a /joint_states]
    B --> C{Actividad seleccionada 4-15}
    C -->|Act. 4, 5, 7, 8| D[Comandos articulares individuales / simultáneos / secuenciales]
    C -->|Act. 9, 10| E[Generador temporal: Lineal, Cúbica, Quíntica, Sinusoidal]
    C -->|Act. 11, 12| F[Cinemática Directa DH / Inversa 4 ramas]
    C -->|Act. 13, 14, 15| G[Lectura y reproducción de poses desde YAML]
    D --> H{¿dentro_de_limites y sin STOP?}
    E --> H
    F --> H
    G --> H
    H -->|No| I[BLOQUEADO: no se publica comando]
    H -->|Sí| J[Aplicar corrección de cero err y convertir a rad]
    J --> K[Publicar JointState en /pincher/command]
    K --> L[control_servo.py: AX-12A físico o simulación]
    L --> M[/joint_states + RViz2 + Marker /pincher/trazo_figura]
    M -->|Retroalimentación continua| B
```

---

## 4. Estación de trabajo, motores y geometría del robot

### Plano de planta y espacio útil

![Plano de planta PhantomX Pincher X100](src/pincher_control/pincher_control/docs/diagramas/plano_de_planta.svg)

### Actividades 1 y 2: Alistamiento e identificación de actuadores

Armamos la estación omitiendo la Raspberry Pi y el módulo de visión de máquina, ya que no participan en esta práctica y restaban espacio de giro alrededor del brazo. Comprobamos la comunicación serial de los cinco DYNAMIXEL AX-12A (Protocolo 1.0 a `1 000 000 bps` en [`ax12a.yaml`](src/pincher_control/config/ax12a.yaml)) con Dynamixel Wizard y [`scan_dynamixel.py`](src/pincher_control/pincher_control/scan_dynamixel.py), y validamos las lecturas en RViz2 y en `/joint_states`.

Tomando `512 ticks` como referencia cero (`0°`) y mirando el brazo con la base orientada hacia $+X_0$, la asignación de ejes quedó así:

| Articulación | ID DYNAMIXEL | Referencia (`0°`) | Signo (`joint_signs`) | Sentido positivo (`+`) | Función |
| :--- | :---: | :---: | :---: | :--- | :--- |
| Base (`waist`) | `1` | `512 ticks` | `+1.0` | Antihorario visto desde arriba (eje $+Z_0$) | Giro azimutal de todo el plano del brazo |
| Hombro (`shoulder`) | `2` | `512 ticks` | `-1.0` | Inclinación hacia $+X_0$ | Elevación y alcance principal |
| Codo (`elbow`) | `3` | `512 ticks` | `-1.0` | Flexión planar hacia $+X_0$ | Ajuste radial y altura del antebrazo |
| Muñeca (`wrist`) | `4` | `512 ticks` | `-1.0` | Inclinación del efector hacia $+X_0$ | Orientación $\theta$ del TCP |
| Pinza (`gripper`) | `5` | `512 ticks` | `+1.0` | Apertura de mordazas (`-55°` cerrada a `+40°` abierta) | Sujeción de piezas y del marcador |

### Actividad 3: Dimensiones medidas y marcos Denavit-Hartenberg

![Diagrama geométrico y sistemas DH](src/pincher_control/pincher_control/docs/diagramas/diagrama_geometrico_dh.svg)

Al medir directamente sobre el robot físico encontramos una diferencia frente al URDF base de LabSIR, sobre todo por la altura del pedestal acrílico donde se aloja la placa ArbotiX. En [`robot.xacro`](src/pincher_description/urdf/robot.xacro) fijamos además `Lm = 0.0` para corresponder con el montaje recto del Pincher AX-12A.

| Dimensión | Robot físico (AX-12A con pedestal) | Modelo URDF (`robot.xacro`) | Observación |
| :--- | :---: | :---: | :--- |
| Altura base hasta eje $J_2$ ($L_1$) | `137.0 mm` (`0.137 m`) | `89.45 mm` (`0.08945 m`) | Diferencia de `47.55 mm` aportada por el pedestal acrílico |
| Eslabón brazo $J_2 \to J_3$ ($L_2$) | `105.0 mm` (`0.105 m`) | `101.0 mm` (`0.101 m`) | Distancia eje a eje entre hombro y codo |
| Eslabón antebrazo $J_3 \to J_4$ ($L_3$) | `105.0 mm` (`0.105 m`) | `101.0 mm` (`0.101 m`) | Distancia eje a eje entre codo y muñeca |
| Muñeca a TCP ($L_4$) | `108.0 mm` (`0.108 m`) | `119.0 mm` (`0.119 m`) | Desde eje $J_4$ hasta la punta útil de los dedos |
| Pinza | Barra `75 × 20 × 18 mm`; dedos `70 × 15 mm`; apertura máx. `~32 mm` | Mallas `px100_5..8.stl` | En `gripper = -10°` sujeta firme el marcador de la Act. 14 |

---

## 5. Desarrollo y resultados por actividad (4 a 15)

### Actividad 4: Movimiento individual de articulaciones

Implementamos el control eje por eje en `Lab_5.actividad_4()` (con submenú manual, secuencia automática y retorno a `HOME`) y en el panel dedicado de `Menu.py`. El script publica en `/pincher/command` y verifica la llegada con `MonitorLocal` (tolerancia de `3.0°`). En la prueba automática, cada junta recorre tres ángulos seguros y vuelve a `[0, 0, 0, 0, 0]` antes de pasar a la siguiente:

| Articulación | Ángulos de prueba automática (°) |
| :--- | :--- |
| `waist` | `-45.0`, `30.0`, `60.0` |
| `shoulder` | `-40.0`, `-15.0`, `20.0` |
| `elbow` | `-50.0`, `25.0`, `60.0` |
| `wrist` | `-45.0`, `20.0`, `45.0` |
| `gripper` | `-35.0`, `15.0`, `30.0` |

### Actividad 5: Calibración de cero y error articular

Corrimos `correccion_errores()` sobre cinco posturas repartidas dentro del rango seguro (iniciando y cerrando en `HOME`) para registrar $e_q = q_{\text{deseado}} - q_{\text{medido}}$ a partir de `/joint_states`:

1. `[8.0, -30.0, 16.0, -18.0, 4.0]`
2. `[-28.0, 19.0, -36.0, 24.0, -10.0]`
3. `[50.0, -34.0, 28.0, -42.0, 8.0]`
4. `[35.0, 30.0, 19.5, 10.0, 0.0]`
5. `[-11.0, -21.0, -8.0, -14.0, -4.0]`

| Articulación | Pos. 1 (°) | Pos. 2 (°) | Pos. 3 (°) | Pos. 4 (°) | Pos. 5 (°) | Error máx. abs. (°) | Offset promedio `err` (°) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| Base (`waist`) | `-0.2346` | `+0.1525` | `+0.1466` | `+0.3959` | `+0.1437` | `0.3959` | **`+0.12`** |
| Hombro (`shoulder`) | `+1.0850` | `-0.3548` | `+1.4839` | `-2.5073` | `+0.9941` | `2.5073` | **`+0.14`** |
| Codo (`elbow`) | `+0.4575` | `+0.6569` | `+0.7273` | `-1.3211` | `+0.5044` | `1.3211` | **`+0.20`** |
| Muñeca (`wrist`) | `-0.1114` | `-0.3402` | `-0.0645` | `-1.1437` | `+0.0762` | `1.1437` | **`-0.32`** |
| Pinza (`gripper`) | `-0.1056` | `+0.5572` | `-0.2111` | `+0.5865` | `+0.3988` | `0.5865` | **`+0.25`** |

La diferencia entre ejes refleja la física del montaje: la base gira en plano horizontal y nunca pasa de `0.40°`, mientras que el hombro (`-2.51°` en la posición 4) y el codo (`-1.32°`) cargan el momento gravitacional del resto del brazo, sumado a la holgura de engranajes y la resolución de `0.293°` por paso del AX-12A. El vector de offsets promedio `err = [+0.12, +0.14, +0.20, -0.32, +0.25]` se aplica automáticamente en `enviar_posicion()`.

| Junta 1 (`waist`) | Junta 2 (`shoulder`) | Junta 3 (`elbow`) |
| :---: | :---: | :---: |
| ![Calibración waist](src/pincher_control/pincher_control/docs/graficas/calibracion/calibracion_junta_1.png) | ![Calibración shoulder](src/pincher_control/pincher_control/docs/graficas/calibracion/calibracion_junta_2.png) | ![Calibración elbow](src/pincher_control/pincher_control/docs/graficas/calibracion/calibracion_junta_3.png) |

| Junta 4 (`wrist`) | Junta 5 (`gripper`) |
| :---: | :---: |
| ![Calibración wrist](src/pincher_control/pincher_control/docs/graficas/calibracion/calibracion_junta_4.png) | ![Calibración gripper](src/pincher_control/pincher_control/docs/graficas/calibracion/calibracion_junta_5.png) |

### Actividad 6: Límites seguros y protección por software

Con el robot conectado (`use_hardware:=true`) y el torque desactivado (`Torque OFF` en `/pincher/torque_enable`), dejamos las juntas no evaluadas cerca de `0°` y llevamos cada articulación a mano hasta justo antes de sentir resistencia mecánica o tensión en los cables, anotando el ángulo desde `/joint_states`. A cada tope físico le restamos un margen $m$:

$$
q_{\min,\text{seguro}} = q_{\min,\text{físico}} + m \qquad \text{y} \qquad q_{\max,\text{seguro}} = q_{\max,\text{físico}} - m
$$

Después reactivamos el torque a baja velocidad para comprobar en físico que cada límite era alcanzable sin disparar sobrecargas.

| Articulación | Límite inferior medido | Límite superior medido | Margen $m$ | Rango en `DISTANCIA_SEGURA` |
| :--- | :---: | :---: | :---: | :---: |
| Base (`waist`) | `-124.31°` | `+108.18°` | `10.0°` | `[-125.0°, +110.0°]` |
| Hombro (`shoulder`) | `-70.94°` | `+31.94°` | `10.0°` | `[-70.0°, +32.0°]` |
| Codo (`elbow`) | `-109.65°` | `+115.51°` | `10.0°` | `[-110.0°, +115.0°]` |
| Muñeca (`wrist`) | `-79.10°` | `+82.32°` | `8.0°` | `[-80.0°, +82.0°]` |
| Pinza (`gripper`) | `-55.70°` | `+39.57°` | `5.0°` | `[-55.0°, +40.0°]` |

El colchón de `10.0°` en base, hombro y codo cubre tensión de cables y caídas por gravedad (más de `2°` en hombro); los `8.0°` en la muñeca impiden que la pinza toque el antebrazo, y los `5.0°` de la pinza dejan aprovechar su recorrido útil sin bloquear el servo contra los dedos. En `Lab_5.py`, `dentro_de_limites()` y `revision(..., bloquear=True)` cancelan cualquier publicación fuera de rango, y `Menu.py` incluye un panel para probar ese bloqueo sin mover el brazo.

### Actividades 7 y 8: Movimiento simultáneo frente a secuencial

En `actividad_7()` enviamos las cinco poses de la guía de forma simultánea: `[0, 0, 0, 0, 0]`, `[25, 25, 20, -20, 0]`, `[-35, 30, -30, 30, 0]` (hombro bajado de `35°` a `30°` para respetar el límite de `+32°`), `[85, -20, 55, 25, 0]` y `[80, -35, 55, -45, 0]`.

En `actividad_8()` partimos de la pose 3 (`[-35, 30, -30, 30, 0]`) hacia la pose 4 (`[85, -20, 55, 25, 0]`) moviendo un eje a la vez en el orden **Base → Hombro → Codo → Muñeca → Pinza** y cronometrando con `time.perf_counter()`.

| Aspecto comparado | Simultáneo (Act. 7) | Secuencial (Act. 8) |
| :--- | :--- | :--- |
| **Tiempo de ejecución** | Más corto (~2 a 3 s por cambio; manda el eje con mayor recorrido) | Más largo (~10 a 14 s; acumula el tiempo de asentamiento de cada junta) |
| **Trayectoria del TCP** | Curva espacial continua en 3D | Cinco arcos separados (primero gira la base, luego cada articulación vertical) |
| **Comportamiento mecánico** | Fluido al interpolar, con mayor pico de corriente instantánea | Se detiene entre ejes; útil para inspeccionar colisiones o holguras por separado |

### Actividad 9: Interpolación de trayectorias (Lineal vs. Quíntica)

En `interpolar()` y `ejecutar_trayectoria()` muestreamos a `20 Hz` ($\Delta t = 0.05\text{ s}$, $T = 4.0\text{ s}$) entre $q_0 = [35, 30, 19.5, 10, 0]^\circ$ y $q_f = [-11, -21, -8, -14, -4]^\circ$, comparando el perfil lineal ($s(\tau)=\tau$) frente al polinomio quíntico ($s(\tau)=10\tau^3-15\tau^4+6\tau^5$).

En las curvas simuladas se observa un matiz interesante: el RMSE global de la trayectoria quíntica resulta ligeramente superior al de la lineal en los ejes rápidos (`1.56°` vs. `1.23°` en `waist`; `1.84°` vs. `1.54°` en `shoulder`) porque su velocidad máxima en la zona intermedia es $1.875$ veces mayor. Sin embargo, al arrancar y frenar con velocidad y aceleración nulas, elimina el tirón inicial y evita oscilaciones de la base al llegar al destino.

**Captura experimental registrada en el robot físico (`SHOULDER`, comparativa lineal y quíntica):**

![Act 9 shoulder hardware real](src/pincher_control/pincher_control/docs/graficas/interpolacion/act9_shoulder_real.png)

**Comparativa completa Lineal vs. Quíntica en las 5 juntas (modelo discreto del AX-12A con paso de `0.293°` y retardo de primer orden):**

| `waist` | `shoulder` |
| :---: | :---: |
| ![Act 9 waist](src/pincher_control/pincher_control/docs/graficas/interpolacion/act9_waist.png) | ![Act 9 shoulder](src/pincher_control/pincher_control/docs/graficas/interpolacion/act9_shoulder.png) |

| `elbow` | `wrist` |
| :---: | :---: |
| ![Act 9 elbow](src/pincher_control/pincher_control/docs/graficas/interpolacion/act9_elbow.png) | ![Act 9 wrist](src/pincher_control/pincher_control/docs/graficas/interpolacion/act9_wrist.png) |

<div align="center">
  <img src="src/pincher_control/pincher_control/docs/graficas/interpolacion/act9_gripper.png" alt="Act 9 gripper" width="75%" />
</div>

### Actividad 10: Trayectoria sinusoidal en una articulación

Evaluamos $q(t) = q_0 + A\sin(2\pi f t)$ en la base (`waist`, $q_0 = 0^\circ$) cruzando dos amplitudes y dos frecuencias dentro del rango seguro ($\Delta t = 0.05\text{ s}$, al menos dos ciclos completos por ensayo):

| Prueba | Amplitud $A$ | Frecuencia $f$ | Error máximo | RMSE | Respuesta observada |
| :---: | :---: | :---: | :---: | :---: | :--- |
| 1 | `20.0°` | `0.20 Hz` | `3.01°` | `1.91°` | Seguimiento cercano con desfase mínimo |
| 2 | `20.0°` | `0.50 Hz` | `6.47°` | `4.35°` | Crece el retraso de fase al exigir mayor frecuencia |
| 3 | `40.0°` | `0.20 Hz` | `5.60°` | `3.76°` | Velocidad pico de `50.3°/s`, error aún acotado |
| 4 | `40.0°` | `0.50 Hz` | `12.95°` | `8.74°` | Mayor error dinámico por velocidad pico (`125.7°/s`) y cuantización de `0.293°` |

![Actividad 10 sinusoidal](src/pincher_control/pincher_control/docs/graficas/sinusoidal/act10_sinusoidal_waist.png)

### Actividades 11 y 12: Cinemática directa (DH) e inversa analítica (4 ramas)

El desarrollo matemático completo —tabla DH, matrices homogéneas, ángulos Roll-Pitch-Yaw, derivación de las cuatro soluciones analíticas (`frente`/`atrás` × `codo arriba`/`codo abajo`) y cinemática diferencial con Jacobiano— está documentado en [**`docs/cinematica.md`**](src/pincher_control/pincher_control/docs/cinematica.md).

Resumen de verificación numérica de **cinemática directa** (Actividad 11, evaluada en las 5 poses de la Actividad 7):

| Config | $[q_1, q_2, q_3, q_4]\ (^\circ)$ | $(x, y, z)$ físico (m) | Roll / Pitch / Yaw (°) | $(x, y, z)$ URDF en RViz2 (m) |
| :---: | :--- | :--- | :--- | :--- |
| 1 | `[0, 0, 0, 0]` | `(+0.0000, +0.0000, +0.4550)` | `+0.00 / -90.00 / -90.00` | `(+0.0000, +0.0000, +0.4104)` |
| 2 | `[25, 25, 20, -20]` | `(+0.1489, +0.0694, +0.4043)` | `-90.00 / -65.00 / +25.00` | `(+0.1490, +0.0695, +0.3603)` |
| 3 | `[-35, 30, -30, 30]` | `(+0.0872, -0.0611, +0.4265)` | `-90.00 / -60.00 / -35.00` | `(+0.0901, -0.0631, +0.3810)` |
| 4 | `[85, -20, 55, 25]` | `(+0.0103, +0.1174, +0.3757)` | `-90.00 / -30.00 / +85.00` | `(+0.0110, +0.1260, +0.3266)` |
| 5 | `[80, -35, 55, -45]` | `(-0.0121, -0.0689, +0.4196)` | `+90.00 / -65.00 / -100.00` | `(-0.0128, -0.0726, +0.3749)` |

En **cinemática inversa** (`actividad_12()`), las cinco metas alcanzables arrojan un error de cierre **FK↔IK de `0.0000 mm`** eligiendo la rama válida de menor distancia angular $L_1$, mientras que el sexto punto de prueba `(0.55, 0.00, 0.40, 0°)` queda fuera del alcance geométrico y es descartado limpiamente en consola.

### Actividad 13: Enseñanza y repetición de poses (`poses_pincher.yaml`)

El panel de la Actividad 13 en `Menu.py` (y la pestaña correspondiente en `interfaz_pincher.py`) permite liberar el torque para posicionar el brazo a mano o moverlo con sliders articulares e IK, guardar cada postura con nombre, reordenar la secuencia, regular el tiempo entre poses, detener en cualquier instante con `STOP` y persistir todo en [`poses_pincher.yaml`](src/pincher_control/pincher_control/poses_pincher.yaml). Las 8 poses registradas con `tiempo_transicion: 2.0 s` son:

| Pose | `waist` (°) | `shoulder` (°) | `elbow` (°) | `wrist` (°) | `gripper` (°) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `pose_1` | `33.72` | `-16.42` | `38.42` | `29.33` | `-7.33` |
| `pose_2` | `-59.24` | `4.99` | `29.91` | `18.18` | `-7.33` |
| `pose_3` | `-58.94` | `-27.27` | `85.04` | `33.43` | `-7.33` |
| `pose_4` | `-17.30` | `4.99` | `55.43` | `-2.64` | `-7.33` |
| `pose_5` | `-71.26` | `-54.25` | `24.63` | `-27.57` | `-7.33` |
| `pose_6` | `13.49` | `-12.32` | `106.16` | `-29.62` | `-7.33` |
| `pose_7` | `38.12` | `-12.90` | `-80.65` | `29.91` | `-7.33` |
| `pose_8` | `108.50` | `9.97` | `95.01` | `-29.03` | `-7.33` |

### Actividad 14: Trazado de figuras geométricas (`actividad_14.yaml`)

Como el tope superior del hombro (`+32°`) restringe el trabajo en el frente $+X$, ubicamos la hoja de dibujo en el semiplano trasero $-X$ ($Z_{\text{dibujo}} = 0.105\text{ m}$, $Z_{\text{seguro}} = 0.145\text{ m}$, $\theta = -44^\circ$, pinza fija en `-10.0°`). `Lab_5.actividad_14()` lee [`actividad_14.yaml`](src/pincher_control/pincher_control/actividad_14.yaml), resuelve cada segmento en modo `arriba` con **100 % de puntos válidos** (`40/40` en el cuadrado de `40 × 40 mm`, `30/30` en el triángulo y `32/32` en el círculo de `20 mm` de radio) y publica el trazo en tiempo real en `/pincher/trazo_figura` (`Marker` `LINE_STRIP` en el frame `world`).

### Actividad 15: Reto final — Coreografía robótica (`actividad_15.yaml`)

Elegimos **"Pedro, Pedro, Pe-"** (Opción 2). `Lab_5.actividad_15()` ejecuta de corrido las **25 poses** definidas en [`actividad_15.yaml`](src/pincher_control/pincher_control/actividad_15.yaml) con interpolación quíntica durante **`50.0 s`** (superando el mínimo de `45 s`), moviendo las cinco articulaciones dentro de `DISTANCIA_SEGURA` y abriendo y cerrando en `HOME` `[0, 0, 0, 0, 0]`:

| Bloque | Poses | Movimientos principales |
| :--- | :---: | :--- |
| Intro | 1 – 4 | Saludo vertical, cierre de pinza y miradas laterales (`±45°`) |
| Verso | 5 – 9 | Pulsos alternados de base/hombro/codo y postura previa al coro |
| Coro 1 | 10 – 15 | Giros amplios de base (`±90°`), rebotes al centro y olas de muñeca (`±55°`) |
| Puente | 16 – 19 | Diagonales alta izquierda / baja derecha y chasquidos con la pinza |
| Coro 2 | 20 – 23 | Giros rápidos (`±95°`) y picos alto/bajo |
| Cierre | 24 – 25 | Reverencia final y retorno a `HOME` |

---

## 6. Ejecución en ROS 2 Lyrical y grabación en RViz2

Con los paquetes `src/pincher_control` y `src/pincher_description` compilados en el workspace (`colcon build --symlink-install && source install/setup.bash`), el sistema se lanza en dos terminales:

```bash
# Terminal 1: Controlador (simulación con use_hardware:=false o físico con use_hardware:=true) + RViz2
ros2 launch pincher_control pincher_system.launch.py motor_model:=ax12a use_hardware:=false use_meshes:=true start_gui:=false start_rviz:=false &
rviz2 -d src/pincher_control/pincher_control/docs/pincher_lab5.rviz
```

```bash
# Terminal 2: Menú gráfico de actividades (4 a 15)
python3 src/pincher_control/pincher_control/Menu.py

# Alternativas: consola o interfaz IK con visor 2D
python3 src/pincher_control/pincher_control/Lab_5.py
python3 src/pincher_control/pincher_control/interfaz_pincher.py
```

El flujo completo para capturar simulaciones en WSL2/Windows (OBS Studio, Recortes o [`scripts/grabar_rviz2.sh`](src/pincher_control/pincher_control/scripts/grabar_rviz2.sh)), generar gráficas desde ROS 2 ([`scripts/capturar_graficas_ros2.py`](src/pincher_control/pincher_control/scripts/capturar_graficas_ros2.py)) y pegar la introducción oficial del laboratorio está en [**`docs/guia_grabacion_rviz2.md`**](src/pincher_control/pincher_control/docs/guia_grabacion_rviz2.md).

---

## 7. Evidencia en video (YouTube)

> Ambos videos abren con la [introducción oficial del laboratorio LabSIR](https://drive.google.com/file/d/1wSxw7m7n5hX0tkc8COHOLLAxTx3BqQSe/view?usp=sharing).

| Entregable | Actividades cubiertas | Enlace |
| :--- | :--- | :--- |
| **Video 1: Actividades del laboratorio** | Act. 4 (individual), Act. 7 (simultáneo), Act. 8 (secuencial), Act. 13 (enseñanza y repetición YAML) y Act. 14 (trazado de figuras) | `[INSERTAR_ENLACE_YOUTUBE_ACTIVIDADES]` |
| **Video 2: Coreografía robótica** | Act. 15 (*Pedro, Pedro, Pe-*, 50 s continuos sin intervención manual) | `[INSERTAR_ENLACE_YOUTUBE_COREOGRAFIA]` |

---

## 8. Conclusiones individuales

### Samuel David Osorio Gutiérrez
1. Separar nuestra lógica dentro de `pincher_control/pincher_control/` sobre el driver `control_servo.py` y el URDF de LabSIR nos dejó validar primero cada rutina en RViz2 antes de energizar los AX-12A reales.
2. En el montaje físico se nota enseguida cuánto restringen el hombro (`[-70°, +32°]`) y la zona muerta de la base (`[-125°, +110°]`) en el frente $+X$. Incluir las cuatro ramas posibles en `cinematica_inversa()` (brazo de frente y hacia atrás con codo arriba y abajo) destrabó el problema y nos dejó trazar las figuras en $-X$ con margen cómodo.
3. Estandarizar las actividades 13, 14 y 15 con archivos YAML e interpolación quíntica quitó vibraciones fuertes en la base y nos permitió ajustar poses o duraciones sin volver a tocar el código Python.

### Santiago Gómez Camargo
1. Medir primero los errores de calibración (Actividad 5) y bloquear en software cualquier ángulo fuera de `DISTANCIA_SEGURA` evitó golpes contra los topes mecánicos y protegió los engranajes de los AX-12A durante sesiones largas de prueba.
2. Contrastar movimientos simultáneos con secuenciales y la rampa lineal frente a la quíntica mostró de forma tangible el compromiso entre velocidad, error de seguimiento (RMSE) y suavidad en el frenado.
3. Unificar todo en `Menu.py` e `interfaz_pincher.py` —con parada de emergencia `STOP`, telemetría FK y control de torque a la vista— agilizó mucho la prueba de cinemática inversa, la captura de las 8 poses en YAML y la ejecución ordenada del laboratorio.

---

## 9. Licencia MIT

Este material se publica bajo la **Licencia MIT** (disponible también en [`./LICENSE`](./LICENSE) y en la raíz del repositorio [`../LICENSE`](../LICENSE)), conservando los créditos correspondientes a **[LabSIR UN](https://github.com/labsir-un)** por los paquetes base (`pincher_description` y driver de `pincher_control`) y a los integrantes del **Grupo 7B** por las implementaciones propias del Laboratorio No. 05.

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
