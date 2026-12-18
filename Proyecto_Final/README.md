## Introduccion.

El culmen de los conocimientos recibidos en esta clase implica tomar los robots disponibles para esta clase y desarrollar soluciones para problemas prácticos que requieran trabajo coordinado entre varias maquinas, o al menos la suposición del mismo, en este caso dicha tarea es el ensamblaje de componentes para crear un conjunto mas grande y de mayor utilidad practica Dentro de esta operación, el PhantomX Pincher X100 cumple la función de tomar y presentar codos de PVC para tuberias de 1/2 pugada, para ensamblarlos con un segmento de dichas tuberias.

La participación del Phantom  busca proporcionar una sujeción estable y una referencia de posicionamiento para facilitar el acoplamiento de los componentes. Su operación debe coordinarse con el Motoman MH6, respetando las condiciones de seguridad y las autorizaciones de movimiento de la estación.

## 2. Objetivo y alcance del PhantomX Pincher X100

El PhantomX Pincher X100 funciona como un manipulador auxiliar de sujeción y posicionamiento dentro de la estación de ensamblaje. Sus responsabilidades principales son:

1. Recibir los componentes preparados y orientados en la etapa anterior.
2. Sujetar la conexión de PVC mediante su pinza.
3. Trasladar y presentar la pieza en el útil mecánico de ensamblaje.
4. Mantener el componente en la posición de referencia establecida.
5. Acercarce y corresponder la fuerza de insercion hasta que el tubo y union esten ensamblados.
6. Retirarse de la zona de inserción o garantizar una separación segura antes de habilitar el movimiento del Motoman MH6.

**Restricción mecánica fundamental:** el Pincher no debe soportar directamente la fuerza principal de inserción. Esta carga debe ser absorbida por el encaje o algo mas que disipe la fuerza para evitar daños al manipulador por exceso de torque o esfuerzos para actuadores y/o estructura.

## 3. Arquitectura del sistema

Dentro del entorno creado por WSL este workspace actua como un overlay sobre `~/ros2_lyrical/phantom_ws` (underlay base que provee `pincher_control` con `control_servo.py`, `dynamixel_profiles.py`, `ax12a.yaml` y `pincher_system.launch.py`, además de `pincher_description` con `robot.xacro`, mallas STL y `pincher.rviz`), permitiendo el uso de piezas de software que ya han demostrado su presicion y utilidad previamente, la organizacion resultante se puede ver en este diagrama de flujo:

```mermaid
flowchart LR
    CAM["Cámara Live\n(V4L2 / WinBridge / RTSP / Sim)"] --> VIS["pvc_vision_node\n(OpenCV/YOLO + CLAHE + RL Sostenido + Kalman 2D)"]
    VIS -->|"/vision/codo_pvc, union_pvc, tee_pvc, tubo_pvc\n/vision/pvc_detections (JSON + white_base_world + rl_stats)"| ASM["pvc_assembly_node\n(IK 4-DOF TOP_DOWN + Piso Z -20/-70 mm + FSM + Track)"]
    VIS -->|"/vision/imagen_procesada\n/vision/pvc_detections\n/vision/events"| HMI["hmi_gui (PyQt6)\n(HMI Común E1–E4 + Barra RL)"]
    HMI -->|"/vision/command (HSV, RL_REWARD, RL_CORRECT)"| VIS
    HMI -->|"/pvc_assembly/command"| ASM
    ASM -->|"/vision/command\n(RECIPE, KALMAN_RESET, SNAPSHOT, RL_REWARD)"| VIS
    ASM -->|"/line/station_states\n/pvc_assembly/state, status"| HMI
    ASM -->|"/pincher/command\n/pincher/profile_velocity\nServicios: torque, stop, home"| CTRL["pincher_controller\n(control_servo.py — AX-12A / Sim)"]
    CTRL -->|"/joint_states\n/pincher/status"| ASM
    CTRL -->|"/joint_states"| HMI
    ASM -->|"/visualization_marker_array"| RVIZ["RViz2 3D"]
    CTRL -->|"/joint_states"| RVIZ
```

---

## 2. Estructura del workspace

Este workspace reúne los archivos de configuración, lanzamiento, pruebas automatizadas y evidencias experimentales, permitiendo mantener una organización modular, facilitar la integración de los subsistemas y documentar los resultados de la estación em tiempo real, enviando los datos al computador para su visualización directa.

```text
ros2_lyrical/
├── phantom_ws/                                # Underlay base (hardware AX-12A y descripción URDF/RViz2)
│   └── src/
│       ├── pincher_control/                   # control_servo.py, dynamixel_profiles.py, ax12a.yaml, pincher_system.launch.py
│       └── pincher_description/               # urdf/robot.xacro (filoberta), rviz/pincher.rviz, mallas STL
│
└── phantom_pvc_ws/                            # Overlay principal de Estación 3 (Visión + Ensamble + HMI + MoveIt 2)
    ├── README.md
    ├── evidencias/                            # Snapshots (cruda/anotada/meta JSON) y métricas Cuadro 3 (CSV/JSON)
    └── src/
        ├── pincher_vision/                    # Visión artificial PVC 1/2", homografía, agarre paralelo y Kalman 2D
        │   ├── config/pvc_vision.yaml         # Calibración cámara, homografía, HSV, base blanca y parámetros Kalman
        │   ├── launch/pvc_vision.launch.py    # Launch independiente del nodo de visión
        │   ├── pincher_vision/
        │   │   ├── pvc_detector.py            # HomographyMapper, OpenCV 4 clases, CLAHE, memoria base blanca y agarre paralelo
        │   │   ├── online_rl_learner.py       # Refuerzo sostenido (12D features, REINFORCE + Replay + Bandit HSV UCB1)
        │   │   ├── kalman_tracker.py          # KalmanPoint2D (forma Joseph) y PvcKalmanTracker multi-pieza
        │   │   ├── windows_camera_bridge.py   # Puente binario JPEG Windows -> WSL2 sin firewall (cabecera FJPG)
        │   │   ├── pvc_vision_node.py         # Nodo ROS 2 de visión, white_base_world, RL en línea y /vision/command
        │   │   └── pxp_yolo_node.py           # Alias compatible para arrancar PvcVisionNode en modo YOLO
        │   └── test/
        │       ├── test_pvc_detector.py       # 18 pruebas: homografía, 4 clases, base blanca ocluida, ajuste en L real y tubo
        │       ├── test_online_rl_learner.py  # 3 pruebas: rechazo de falsos positivos por castigo, corrección/JSON y Bandit UCB1
        │       └── test_kalman_tracker.py     # 4 pruebas: jitter, rechazo de outliers, coasting y yaw ±180°
        │
        ├── pincher_pvc_assembly/              # Cinemática 4-DOF TOP_DOWN, piso Z -20/-70 mm, HOVER_PICK/LIFT, FSM E3 y tracking
        │   ├── config/pvc_assembly.yaml       # Geometría, límites, offsets Lab 5 y XYZ, piso Z 2-zonas, alturas y recetas
        │   ├── launch/pvc_assembly_system.launch.py # Launch maestro (control + visión + ensamble + HMI + RViz2)
        │   ├── pincher_pvc_assembly/
        │   │   ├── pvc_kinematics.py          # FK/IK 4-DOF vertical por arriba, ZFloorZoneMap (-20/-70 mm) y validación
        │   │   ├── pvc_assembly_node.py       # FSM E3, HOVER_PICK/LIFT, offsets XYZ persistentes, tracking, handshake E4 y CSV
        │   │   └── pvc_test_publisher.py      # Utilidad CLI para inyectar poses sintéticas PVC en /vision/*
        │   └── test/
        │       └── test_pvc_kinematics.py     # 10 pruebas: IK/FK, anti-overload, TOP_DOWN, HOVER_PICK y piso Z -20/-70 mm
        │
        ├── pincher_hmi/                       # Interfaz HMI industrial en PyQt6
        │   ├── launch/hmi.launch.py           # Lanzamiento solo HMI o modo completo (standalone:=true)
        │   └── pincher_hmi/
        │       └── hmi_gui.py                 # PincherHmiNode, Ros2SpinWorker y ventana PincherPvcHmiWindow
        │
        └── pincher_moveit_config/             # Configuración opcional MoveIt 2 alineada con robot.xacro (filoberta)
            ├── config/
            │   ├── phantomx_pincher.srdf      # Grupos arm/gripper, estados nombrados y colisiones adyacentes
            │   ├── joint_limits.yaml          # Límites articulares en radianes, velocidad y aceleración
            │   ├── kinematics.yaml            # KDLKinematicsPlugin para el grupo arm
            │   ├── moveit_controllers.yaml    # FollowJointTrajectory (arm_controller y gripper_controller)
            │   └── ompl_planning.yaml         # Planificadores RRTConnect, BKPIECE, EST y PRM
            └── launch/moveit.launch.py        # Lanzador MoveGroup + RViz2 (con aviso si MoveIt 2 no está instalado)
```

---

## 3. Documentación por paquete

A continuacion se describen los paquetes que conforman el software utilizado para esta parte de la etapa 3, explicando sus principales funcionalidades, componentes y responsabilidades dentro del sistema. Se presenta el funcionamiento de los módulos de visión artificial, cinemática y coordinación del ensamble, interfaz HMI y configuración opcional de MoveIt 2, destacando cómo se integran para realizar la detección y clasificación de piezas PVC, controlar los movimientos del PhantomX Pincher, ejecutar las secuencias de ensamble y supervisar el proceso mediante herramientas de visualización, seguridad y registro de evidencias.

### 3.1 `pincher_vision`

Ejecutables registrados en `setup.py`: `pvc_vision_node`, `pxp_yolo_node`.

#### Adquisición de video (`pvc_vision_node.py` y `windows_camera_bridge.py`)
El nodo intenta abrir fuentes de video siguiendo esta cadena de prioridad automática:
1. **Stream de red** si `camera_device` inicia con `http://`, `https://` o `rtsp://`.
2. **Dispositivo Linux V4L2 (`/dev/video*`)** nativo o vía `usbipd-win`: configura `BUFFERSIZE=2`, prueba `MJPG @ 15 FPS` y `YUYV @ 10 FPS`, y monitoriza frames corruptos/truncados (`_is_frame_truncated`). Si detecta 10 frames truncados consecutivos por congestión USB/IP, reabre automáticamente alternando el códec `MJPG ↔ YUYV`.
3. **Puente automático Windows → WSL2 (`WindowsCameraBridge`)** si `use_windows_bridge:=true`: localiza un `python.exe` de Windows con OpenCV instalado (`find_windows_python_with_cv2`) y recibe un flujo JPEG por `stdout` binario enmarcado con `b'FJPG' + uint32_be(len) + jpeg_bytes`, sin abrir puertos ni reglas de firewall.
4. **Cámara sintética (`SIM-CAM`)** como respaldo (`generate_synthetic_pvc_frame`), capaz de renderizar simultáneamente codo, unión, tee y tubo dentro del ROI.

#### Pipeline de detección, punto de agarre y clasificación (`pvc_detector.py`)
- **Clases soportadas:** `codo_pvc`, `union_pvc`, `tee_pvc`, `tubo_pvc` y `incierta`. Cada `PvcDetection` incluye además los campos geométricos `approach_align_err_deg`, `tcp_base_angle_deg` y `pipe_world_dir`.
- **Modos de detección:** `auto` (usa YOLOv8 si `ultralytics` está disponible y `model_path` apunta a un `.pt` válido; de lo contrario usa OpenCV), `yolo` u `opencv`.
- **Homografía planar (`HomographyMapper`):** construye la matriz proyectiva $H$ con 4 puntos cardinales en torno a `(px_center_u, px_center_v)` y aplica filtrado circular por ROI (`roi_radius_px`).
- **Exclusión de base blanca y detección sobre disco blanco:**
  - `_fit_white_base_circle()` ajusta el disco blanco de fondo combinando `HoughCircles`, refinamiento por mínimos cuadrados de Kåsa y puntaje por área blanca neta, soportando incluso bases parcialmente ocluidas por el brazo (`min_fill` adaptable hasta `0.44` cuando la cobertura angular `cov >= 14` y `in_pts >= 150`).
  - Descarta medias lunas residuales del perímetro (*rim slivers*) y objetos grisáceos/dedos de pinza (`_passes_pvc_whiteness`: `min_pvc_mean_v = 190`, `max_pvc_mean_s = 50`).
  - `_recover_known_white_bases()` mantiene la exclusión del disco blanco usando memoria previa cuando el brazo negro del robot ocluye más de la mitad del disco (evita falsos positivos de `codo_pvc`/`tee_pvc` sobre medias lunas descubiertas).
  - `_extract_pieces_on_white_base()` aplica **CLAHE** sobre el canal $L$ (espacio LAB) antes de Canny para mejorar contraste sobre el disco blanco, enmascara intrusiones oscuras (`V < 115`) conectadas al borde del disco (brazo negro/sombras), rechaza invasiones amplias de borde (`rim_hits > 140`) y exige blancura PVC (`S <= 42`, `V >= 135`) junto al borde interno.
  - Modo opcional con **fondo de referencia fijo** (`CAPTURE_BG` / `CLEAR_BG`) mediante diferencia en espacio LAB (`bg_diff_threshold = 24.0`) combinada con la máscara HSV.
  - `pvc_vision_node.py` proyecta el disco detectado (o su memoria corta) al marco del robot y publica **`white_base_world`** (`{x_cm, y_cm, radius_cm}`) en `/vision/pvc_detections` para actualizar dinámicamente el mapa de piso Z de dos zonas.
- **Punto de agarre favorable en codo 90° (`_fit_true_l_elbow_legs`, `_select_favorable_elbow_approach` y `_compute_parallel_leg_grasp`):**
  - `_fit_true_l_elbow_legs()` ajusta un modelo ortogonal real en L ($90^\circ$, paso $2^\circ$) sobre los píxeles interiores ponderados con `cv2.distanceTransform`, evitando el sesgo de $\sim 45^\circ$ hacia la hipotenusa que introduce `cv2.minAreaRect`.
  - Evalúa ambas ramas reales del codo (al `58 %` desde la esquina hacia cada boca libre, sobre el máximo local de la cresta medial) y elige la rama cuyo eje cilíndrico mejor se alinea con el ángulo base→TCP ($\psi_{\text{TCP}} = \operatorname{atan2}(y_{\text{cm}}, x_{\text{cm}})$), penalizando radios extremos (`r > 18 cm`).
  - Cuando coexisten múltiples `codo_pvc`, `_register_detection()` prioriza el mejor alineado con el vector approach (`confidence - 0.004 * approach_align_err_deg`, desempate por `area_px`).
  - `draw_pvc_overlays()` resalta con retícula amarillo/rojo y flecha orientada el punto de agarre paralelo de `codo_pvc` y la boca libre de `tubo_pvc`.
- **Detección de tubos PVC rectos y dirección axial en mundo (`_compute_pipe_world_dir`):**
  - `_detect_edge_pipe()` detecta tubos que entran desde uno o dos bordes adyacentes en cualquier ángulo mediante `cv2.fitLine`, generando un cuadrilátero orientado, ubicando la **boca libre** interior y calculando el vector unitario **`pipe_world_dir = [ux, uy]`** en el marco del robot apuntando hacia afuera por la boca del tubo.
  - `_extend_edge_pipe_over_white_bases()` sigue el perfil de luminosidad/contraste del tubo cuando cruza sobre la base circular blanca sin confundirlo con su sombra proyectada.
  - `_extract_rotated_pipe_geometry()` cubre tubos rectos completamente interiores, devolviendo su rectángulo rotado de 4 vértices, punta libre, `yaw_deg` y `pipe_world_dir`.
- **Clasificación geométrica (`_classify_pvc_contour`):** combina solidez, relación de aspecto, circularidad y número de defectos de convexidad profundos (`_count_significant_defects`, ángulo interior $< 130^\circ$) para distinguir `tee_pvc` (2 escotes), `codo_pvc` (1 escote / concavidad en L), `tubo_pvc` (sección circular o cuerpo largo recto) y `union_pvc` (cople compacto).

#### Aprendizaje por refuerzo sostenido en línea (`online_rl_learner.py`)
- **Vector de 12 características invariantes (`extract_contour_rl_features`):** solidez, relación de aspecto, circularidad, *extent*, defectos de convexidad, log-área, ancho menor, $V$ medio, $S$ medio, contraste local Lab-$L$ respecto al anillo exterior, bandera `on_white_base` y momentos de Hu.
- **`PvcOnlineRLClassifier` (REINFORCE + Corrección Supervisada + *Experience Replay*):**
  - Política softmax sobre 5 acciones (`codo_pvc`, `union_pvc`, `tee_pvc`, `tubo_pvc` y **`fondo_fp`** para descartar falsos positivos aprendidos).
  - Fusión bayesiana *Product of Experts* en espacio log-probabilidad con peso adaptativo $\alpha(N) \in [0, 0.82]$ respecto al prior geométrico OpenCV.
  - Persiste pesos y hasta **500 experiencias** en `evidencias/pvc_rl_model.json` con repaso mini-batch tras cada actualización.
  - Recibe tanto refuerzo manual desde la HMI (`✓ Acierto (+1)`, `✗ Error/FP (-1)`, `Corregir`) como **refuerzo automático en lazo cerrado** tras cada ciclo de `pvc_assembly_node` (`+1.0` en `APROBADO`, `-0.5` en `RECHAZADO`).
- **`ThresholdBandit` (UCB1):** bandit multi-brazo opcional (`RL_BANDIT:1`) sobre 5 perfiles de iluminación HSV (`standard`, `low_light`, `high_glare`, `strict_pvc`, `sensitive_whitebase`).

#### Filtro de Kalman 2D multi-pieza (`kalman_tracker.py`)
- **`KalmanPoint2D`:** modelo de velocidad constante amortiguada con vector de estado $\mathbf{x} = [u, v, \dot{u}, \dot{v}]^T$, amortiguamiento `velocity_damping = 0.85`, piso diagonal de covarianza de proceso (`+0.35`) y actualización en **forma Joseph** para estabilidad numérica de $\mathbf{P}$.
- **`PvcKalmanTracker`:** gestiona pistas independientes por clase:
  - Asociación *greedy* restringida por distancia de Mahalanobis (`gate_mahalanobis = 4.5`) y puerta euclidiana (`max_gate_px = 58.0 px`).
  - Confirmación de pistas tras `min_hits = 3` frames consecutivos (bloquea destellos fugaces de 1–2 frames).
  - *Coasting* predictivo hasta `max_missed_frames = 6` frames ante oclusiones breves, con decaimiento de confianza (`coast_conf_decay = 0.92`).
  - Suavizado circular de `yaw_deg` mediante vector unitario $(\cos\theta, \sin\theta)$ (`yaw_alpha = 0.25`) inmune a saltos en $\pm 180^\circ$.
  - Traslación coherente de `bbox` y `polygon` con la posición filtrada, y verificación de ROI tanto sobre el punto filtrado `(fu, fv)` como sobre el centro del `bbox` (evita descartar codos cuyo agarre paralelo quede cerca del borde del ROI).

---

### 3.2 `pincher_pvc_assembly`

Ejecutables registrados en `setup.py`: `pvc_assembly_node`, `pvc_test_publisher`.

#### Cinemática y protecciones físicas (`pvc_kinematics.py`)
- **Geometría calibrada (`RobotGeometry`, igual a `Lab_5.py` / `UI CI.py`):**
  - `L1 = 0.137 m` (base → hombro), `L2 = 0.105 m` (hombro → codo), `L3 = 0.105 m` (codo → muñeca), `L4 = 0.108 m` (muñeca → TCP).
- **Límites articulares anti-overload (`JointLimits`) y piso rígido anti-colisión en Z por dos zonas (`ZFloorZoneMap`):**
  - `waist`: **`[-125°, +110°]`** | `shoulder`: **`[-70°, +52°]`** *(evita la zona de `Overload error!` `65°–71°` en AX-12A ID 2)* | `elbow`: **`[-110°, +115°]`** | `wrist`: `[-80°, +82°]` | `gripper`: `[-55°, +55°]`.
  - **Offsets de calibración de cero (Actividad 5):** `OFFSETS_CERO_DEFAULT = [0.12, 0.14, 0.20, -0.32, 0.25]` grados (`aplicar_offsets_y_revisar`).
  - **Mapa espacial de piso Z (`ZFloorZoneMap`, `use_two_zone_z_floor: true`, con `Z = 0` en la base del robot):**
    - **Fondos de colores / zona externa (`cajas_colores`):** límite seguro mínimo estricto **`-20 mm` (`-2.0 cm`)** respecto a la base (también valor por defecto de `z_min_safe_cm` en `pvc_kinematics.py`).
    - **Fondo blanco circular (`base_blanca`):** límite seguro mínimo estricto **`-70 mm` (`-7.0 cm`)** respecto a la base dentro del disco centrado en `white_base_center_cm = [12.7, -0.2] cm` (actualizado dinámicamente desde `white_base_world`), con radio `5.1 cm` y margen interior `0.8 cm` (`r_ef = 4.3 cm`).
  - **Protección 3D multi-eslabón (`forward_kinematics_links_3d` y `verificar_altura_z_segura`):** calcula las coordenadas 3D `(x, y, z)` de **codo, muñeca y TCP** y valida cada eslabón contra el piso Z de su zona.
- **Cinemática inversa analítica 4-DOF orientada a aproximación vertical por arriba (`cinematica_inversa`, `_evaluar_comodidad_ik`, `solve_ik_adaptive`):**
  - Prioriza **`ik_elbow_mode = 'arriba'`**, orientación `frente` y ataque vertical limpio por arriba (`preferred_pitch_deg = -85.0°`, peso vertical `1.80`, barrido `[-90°, -40°]` paso `5°`).
  - `_evaluar_comodidad_ik()` aplica desempate suave por esfuerzo de hombro (`0.35 * max(0, shoulder - 25°)`) sin sacrificar la verticalidad del ataque.
- **Interpolación y validación de trayectorias:**
  - `interpolar()` soporta perfiles `quintica`, `cubica` y `lineal`.
  - `validar_trayectoria_segura()` muestrea puntos intermedios (`24` muestras por segmento al planificar un ciclo, `16` antes de cada ejecución) verificando límites, offsets y piso Z por zonas en codo, muñeca y TCP.
  - `limitar_paso_articular()` recorta el delta máximo articular por ciclo (`track_max_step_deg = 4.0°`) durante seguimiento visual continuo.

#### Nodo coordinador de Estación 3 (`pvc_assembly_node.py`)
- **Modos y recetas (`RECIPE_SPEC`):**
  - `C0` (Modo `C`): clasificación y transferencia de cualquier accesorio (`codo_pvc`, `union_pvc`, `tee_pvc`) hacia `transfer_out_cm` sin inserción.
  - `E1` (Modo `E`): ensamble lineal **Unión + Tubo**.
  - `E2` (Modo `E`, por defecto): ensamble en L **Codo 90° + Tubo**.
  - `E3` (Modo `E`): ensamble en T **Tee + Tubo**.
- **Control en lazo cerrado real (`/joint_states`):**
  - `enviar_posicion()` valida límites, aplica offsets de cero y exige `verificar_altura_z_segura(..., z_zones=...)` (solo permite salida ascendente si el brazo inició bajo el piso de su zona).
  - `ejecutar_trayectoria()` parte de la lectura real de `/joint_states` (tolerando hasta `4.0°` de deriva mecánica inicial para permitir recuperación segura a `HOME`/`SCAN`), valida la trayectoria contra `z_zones`, ejecuta paso determinista `dt = 0.05 s` con `time.perf_counter()` y llama a `esperar_posicion()`.
  - `esperar_posicion()` comprueba la convergencia dentro de `position_tolerance_deg = 3.0°` (compensando `OFFSETS_CERO`). Si vence `position_timeout_sec = 6.0 s` con error residual `> max(tol * 2.5, 8.0°)`, levanta la alarma `PERDIDA_REFERENCIA` y detiene el ciclo en estado `FAULT/MOTION_ERROR`.
- **Aproximación vertical no invasiva por arriba (`TOP_DOWN`) con `HOVER_PICK` / `HOVER_LIFT` y calibración en vivo (`_plan_cycle_waypoints`):**
  - Estrategia por defecto **`approach_strategy: "top_down"`** (`z_codo_approach_cm = 13.5 cm`, `z_codo_pick_cm = 5.5 cm`, `z_lift_cm = 14.0 cm`, `z_tubo_approach_cm = 14.5 cm`, `z_tubo_insert_cm = 7.5 cm`, `z_retract_cm = 14.5 cm`) y velocidad suave (`profile_velocity = 75`, `motion_duration_sec = 2.0 s`).
  - **Descenso y despegue vertical recto (`HOVER_PICK` / `HOVER_LIFT`):** añade waypoints intermedios `+3.5 cm` (o `+2.5 cm`) sobre `pick` manteniendo exactamente el mismo `pitch` para eliminar el barrido lateral en los últimos centímetros del agarre (deriva lateral $< 0.8\text{ cm}$).
  - **Elevación adaptativa acotada (`adaptive_z_lift_max_cm = 1.5 cm`):** si una pieza en el borde no alcanza la altura nominal con `shoulder ≤ 52°`, eleva `Z` suavemente hasta `+1.5 cm`.
  - **Calibración persistente de offsets `(X, Y, Z)`:** lee y guarda `evidencias/calibracion_offsets.json` y admite ajuste en caliente vía `OFFSET_NUDGE`, `OFFSET_SET`, `OFFSET_SAVE` y `OFFSET_RESET`.
  - **Sin bloqueo `FAULT` por alcance:** si una pieza queda fuera del alcance físico, pasa a **`WAIT / OUT_OF_REACH`** (alarma `FUERA_DE_ALCANCE`) en vez de trabar el sistema; en seguimiento visual (`Seguir Codo`/`Tubo`) acota suavemente el radio a `r ∈ [9.0, 24.0] cm`.
  - Mantiene opcionalmente el modo `approach_strategy: "axial"` (`AXIAL_TUBO` / `AXIAL_CORTO`) y `use_zone_pick_heights: true`, siempre restringidos por el piso rígido de dos zonas (`-20 mm` fondos de colores / `-70 mm` fondo blanco).
- **Secuencia de ciclo completo (`_run_single_cycle`):**
  1. Retiro a `SCAN` (`[0, -55, 100, 45, 50]°`), limpieza de caché y `KALMAN_RESET` + pausa de estabilización (`0.55 s`).
  2. Exclusión mutua con **Motoman MH6** (`_run_motoman_assumed_step`): zona `MOTOMAN_MH6`, espera automática (`0.8 s`) o confirmación manual (`MOTOMAN_CONFIRM`), más espera breve (`tubo_detect_wait_sec = 1.0 s`) para confirmar tubo en vivo y su eje axial (`VISION_EN_VIVO_AXIAL` / `VISION_EN_VIVO`) antes de recurrir a `fixture_tubo_cm` (`MOTOMAN_MH6_FIXTURE_ASUMIDO`).
  3. Confirmación del accesorio requerido y planificación completa validando toda la cadena de segmentos (`SCAN → pre_pick → [hover_pick →] pick → grip → [hover_lift →] lift → pre_place → [align_insert →] insert → release → retract → SCAN`) contra `z_zones`.
  4. Ejecución de movimientos con pinza calibrada (`50°` abierta / `38°` agarre).
  5. Retiro a `SCAN`, `KALMAN_RESET`, espera de convergencia de visión ($\ge 4$ mensajes) y verificación post-ensamble respecto al destino real `dest_xy` (`evaluar_verificacion_destino`, tolerancia `5.0 cm` → `APROBADO`, `REPROCESO` o `RECHAZADO`).
  6. Exportación de métricas CSV/JSON, disparo de `SNAPSHOT` y protocolo de transferencia E3 → E4 (`SOLICITUD_ENTREGA → TRANSFERENCIA → LIBERACION_ZONA` o espera de `TRANSFER_ACK`).
- **Prevención de ciclos fantasma:** `_cb_vision_json()` limpia inmediatamente `latest_parts_cm[label]` cuando visión/Kalman reporta `null` (`detection_timeout_sec = 1.2 s`). En modo `START AUTO`, `_auto_timer_callback()` detiene automáticamente al completar `batch_target` (`10` ciclos) y entra en `WAIT / WAIT_MATERIAL` si no hay pieza confirmada.
- **Seguimiento visual seguro (`_track_target_worker`):** mueve primero a `SCAN` y luego persigue el objetivo filtrado por Kalman (`codo_pvc`, `tubo_pvc`, `union_pvc` o `tee_pvc`) a altura segura `z_track_cm = 14.0 cm`, con zona muerta `0.6 cm`, tasa `12.5 Hz` y paso máximo `4.0°/ciclo`.
- **Estados comunes obligatorios:** `IDLE`, `READY`, `RUN`, `WAIT`, `FAULT`, `DONE`.
- **Alarmas gestionadas:** `PARADA_SEGURIDAD`, `PERDIDA_REFERENCIA`, `CLASIFICACION_INCIERTA`, `MATERIAL_FALTANTE`, `PICK_FALLIDO`, `BLOQUEO_TRANSFERENCIA`.
- **Marcadores 3D RViz2:** publica fixture, tubo y accesorios en `/visualization_marker_array`, emitiendo `Marker.DELETE` cuando una pieza desaparece de la escena.

---

### 3.3 `pincher_hmi`

Ejecutable registrado en `setup.py`: `hmi_gui`.

La interfaz (`hmi_gui.py`, PyQt6, tema oscuro `1340×800`) utiliza un hilo dedicado `Ros2SpinWorker(QThread)` que desacopla `rclpy.spin_once()` del bucle gráfico mediante señales Qt. Sus paneles principales son:
- **Cabecera global:** indicador de conexión a `pincher_controller`, reloj en tiempo real y etiqueta de estado FSM (`ESTADO: <COMMON> (<SUB>)`).
- **Tarjetas de línea común (`E1`–`E4`):** estado, propietario de zona, tiempo de ciclo y responsable de cada estación (destacando `E3` activa).
- **Visión artificial en directo y refuerzo RL:** visor escalado de `/vision/imagen_procesada`, selector de cámara (`Cam 0/1/2`, `Simulada`), selector de vista (`RGB Anotado`, `Máscara HSV`, `Split RGB+HSV`), botones `Fijar Fondo`, `Limpiar Fondo`, checkbox `Kalman 2D` (`KF:ON(n)`), `Reset Kalman`, `Capturar Evidencia`, sliders en vivo `HSV V_min` / `HSV S_max`, **barra RL** (`RL Activo`, `✓ Acierto (+1)`, `✗ Error/FP (-1)`, selector de clase + `Corregir`, telemetría `RL: N exp | R | w`) y resumen de detecciones + verificación.
- **Contadores y avance de lote:** tarjetas en tiempo real para codos/uniones/tees/tubos, totales de proceso, barra de progreso (`Estructuras terminadas: n / 10`) y tiempos `t_E3` / `t_Global`.
- **Modo, recetas y coordinación E3:** selectores de Modo (`E`/`C`) y Receta (`E2`, `E1`, `E3`, `C0`), semáforo de zona compartida, estado del Motoman MH6, checkboxes `Motoman MH6 Auto-OK` y `Acuse E4 Automático`, botones `Confirmar Tubo Motoman OK`, `Acuse Transferencia E4` y `Exportar CSV`.
- **Telemetría AX-12A, pinza, seguimiento y calibración en vivo:** barras de progreso de las 5 juntas (`/joint_states`, alineadas con límites anti-overload: `waist [-125°, 110°]`, `shoulder [-70°, 52°]`, `elbow [-110°, 115°]`), botones `Abrir (50°)` / `Agarrar (38°)` + slider manual `0°–50°`, lectura FK del TCP `(x, y, z, θ)`, checkbox `Offsets cero (Lab 5)`, `Torque ON` / `Torque OFF` (con confirmación de seguridad), fila de seguimiento visual (`Seguir Codo`, `Seguir Tubo`, `Detener Seg.`) y **barra de ajuste fino de offsets `(X, Y, Z)`** (`-X/+X/-Y/+Y/-Z/+Z` de `±0.5 cm` y `Guardar`).
- **Alarmas y eventos:** banner de alarmas activas, botón `Limpiar Alarmas` y tabla de registro de hasta 250 eventos con código de colores (`INFO`, `WARN`, `ALARM`, `ERROR`).
- **Barra inferior de operación:** `HOME`, `START AUTO`, `STOP`, `RESET / REARME`, `NEXT STEP (1 CICLO)`, `SCAN`, `RViz2 3D` (lanza `rviz2 -d pincher.rviz` sin duplicar `robot_state_publisher`) y `E-STOP`.

---

### 3.4 `pincher_moveit_config`

Configuración opcional de **MoveIt 2** alineada con `pincher_description/urdf/robot.xacro` (`robot name="filoberta"`):
- `phantomx_pincher.srdf`: define los grupos `arm` (cadena `link0 → gripper_bar`) y `gripper`, estados nombrados (`home`, `scan`, `recovery`, `open = 50°`, `grip_codo = 38°`) y matriz de colisiones deshabilitadas.
- `joint_limits.yaml`: límites en radianes equivalentes a `pvc_assembly.yaml` (`waist [-2.1817, 1.9199]`, `shoulder [-1.2217, 0.9076]`, `elbow [-1.9199, 2.0071]`, `wrist [-1.3963, 1.4312]`, `gripper ±0.9599`).
- `kinematics.yaml`: `KDLKinematicsPlugin` (`search_resolution: 0.005`, `timeout: 0.05`).
- `ompl_planning.yaml`: `RRTConnect` por defecto, más `BKPIECE`, `EST` y `PRM`.
- `moveit_controllers.yaml`: controladores `FollowJointTrajectory` (`arm_controller`, `gripper_controller`).
- `launch/moveit.launch.py`: lanza `move_group` y `rviz2_moveit`; si `moveit_configs_builder` no está instalado, emite un aviso limpio con el comando de instalación (`ros-lyrical-moveit`).

---

## 4. Interfaz ROS 2 (tópicos, servicios y comandos)

### Tópicos principales

| Tópico | Tipo | Publicador | Suscriptores | Descripción |
|---|---|---|---|---|
| `/vision/imagen_procesada` | `sensor_msgs/Image` | `pvc_vision_node` | `pincher_hmi` | Frame `bgr8` anotado (`rgb`, `mask` o `split`) con ROI, retícula, fixture y detecciones |
| `/vision/pvc_detections` | `std_msgs/String` (JSON) | `pvc_vision_node` | `pvc_assembly_node`, `pincher_hmi` | Telemetría de cámara, FPS, `white_base_world`, pistas Kalman, mejores detecciones (`pipe_world_dir`, `approach_align_err_deg`, `tcp_base_angle_deg`), `all_detections` y verificación |
| `/vision/codo_pvc`, `/vision/union_pvc`, `/vision/tee_pvc`, `/vision/tubo_pvc` | `geometry_msgs/PoseStamped` | `pvc_vision_node` | `pvc_assembly_node` | Pose 3D en metros (`frame_id: world`) de la mejor detección confirmada por clase |
| `/vision/*_pvc_cm` | `geometry_msgs/Point` | `pvc_vision_node` | Diagnóstico | Coordenadas `(x_cm, y_cm, z_cm)` por clase |
| `/vision/events` | `std_msgs/String` | `pvc_vision_node` | `pincher_hmi` | Eventos de cámara, cambio de modo, HSV, fondo, Kalman y snapshots |
| `/vision/command` | `std_msgs/String` | `pincher_hmi`, `pvc_assembly_node` | `pvc_vision_node` | Comandos en tiempo real al nodo de visión |
| `/pvc_assembly/command` | `std_msgs/String` | `pincher_hmi` / CLI | `pvc_assembly_node` | Comandos de operación, seguridad, seguimiento y coordinación |
| `/pvc_assembly/state` | `std_msgs/String` | `pvc_assembly_node` | `pincher_hmi` | Estado FSM en formato `<COMMON>:<SUB_STATE>` |
| `/pvc_assembly/status` | `std_msgs/String` | `pvc_assembly_node` | `pincher_hmi` | Mensajes de estado y alarmas legibles |
| `/line/station_states` | `std_msgs/String` (JSON) | `pvc_assembly_node` | `pincher_hmi` | Estado consolidado de las 4 estaciones, TCP FK, zona, contadores, seguimiento y alarmas |
| `/visualization_marker_array` | `visualization_msgs/MarkerArray` | `pvc_assembly_node` | `rviz2` | Marcadores 3D del fixture y piezas detectadas |
| `/pincher/command` | `sensor_msgs/JointState` | `pvc_assembly_node` | `pincher_controller` | Referencias articulares en radianes (`waist..gripper`) |
| `/pincher/profile_velocity` | `std_msgs/UInt32` | `pvc_assembly_node` | `pincher_controller` | Velocidad de perfil AX-12A (`moving_speed = 75`) |
| `/joint_states` | `sensor_msgs/JointState` | `pincher_controller` | `pvc_assembly_node`, `pincher_hmi`, `rviz2` | Posiciones articulares reales medidas en lazo cerrado |
| `/pincher/status` | `std_msgs/String` | `pincher_controller` | `pvc_assembly_node` | Estado reportado por `control_servo` |

### Servicios consumidos por `pvc_assembly_node`
- `/pincher/torque_enable` (`std_srvs/SetBool`): activa o desactiva torque en los servos AX-12A.
- `/pincher/software_stop` (`std_srvs/Trigger`): invocado al recibir `ESTOP`.
- `/pincher/home` (`std_srvs/Trigger`): cliente disponible hacia `pincher_controller`.

### Comandos aceptados en `/pvc_assembly/command`

| Categoría | Comandos |
|---|---|
| **Seguridad y torque** | `ESTOP`, `STOP`, `RESET`, `TORQUE_ON`, `TORQUE_OFF`, `CLEAR_ALARMS` |
| **Operación y poses** | `START` (ciclo automático), `STEP` / `NEXT_STEP` (1 ciclo), `HOME`, `SCAN` |
| **Pinza** | `GRIPPER_OPEN` (`50°`), `GRIPPER_GRIP` (`38°`), `GRIPPER_SET:<grados>` |
| **Seguimiento visual** | `TRACK_CODO`, `TRACK_TUBO`, `TRACK_START:<codo_pvc\|union_pvc\|tee_pvc\|tubo_pvc>`, `TRACK_STOP` |
| **Modo y recetas** | `MODE:E`, `MODE:C`, `RECIPE:C0`, `RECIPE:E1`, `RECIPE:E2`, `RECIPE:E3` |
| **Coordinación E3/E4** | `MOTOMAN_AUTO:1\|0`, `MOTOMAN_CONFIRM`, `TRANSFER_AUTO:1\|0`, `TRANSFER_ACK` |
| **Calibración de offsets** | `OFFSET_NUDGE:dx,dy,dz`, `OFFSET_SET:dx,dy,dz`, `OFFSET_SAVE`, `OFFSET_RESET` |
| **Control y métricas** | `USE_OFFSET:1\|0`, `INTERP:quintica\|cubica\|lineal`, `EXPORT_METRICS` |

### Comandos aceptados en `/vision/command`

| Comando | Efecto |
|---|---|
| `VIEW:RGB` / `VIEW:MASK` / `VIEW:SPLIT` | Cambia la composición publicada en `/vision/imagen_procesada` |
| `CAM:0` / `CAM:1` / `CAM:/dev/video0` / `CAM:SIM` | Cambia la fuente de cámara en caliente y reinicia Kalman |
| `HSV:hmin,smin,vmin,hmax,smax,vmax` | Actualiza umbrales HSV en vivo (6 enteros) |
| `CAPTURE_BG` / `CLEAR_BG` | Fija o limpia la imagen de fondo vacío para resta LAB |
| `KALMAN:1` / `KALMAN:0` / `KALMAN_RESET` | Activa, desactiva o reinicia las pistas del Filtro de Kalman 2D |
| `RECIPE:<C0\|E1\|E2\|E3>` | Sincroniza la receta activa usada por `verify_assembly_scene` |
| `SHOW_WINDOW:1\|0` | Abre o cierra la ventana local OpenCV (`Vision_PVC_En_Directo`) |
| `RL:1` / `RL:0` / `RL_BANDIT:1\|0` | Activa o desactiva el clasificador RL en línea o el Bandit HSV UCB1 |
| `RL_REWARD:<valor>[:<clase>]` | Aplica refuerzo escalar (`+1.0` acierto / `-1.0` falso positivo) con *replay* y guardado JSON |
| `RL_CORRECT:[<origen>:]<clase_real>` | Corrección supervisada directa hacia `codo_pvc`, `union_pvc`, `tee_pvc`, `tubo_pvc` o `fondo_fp` |
| `RL_RESET` | Reinicia pesos, estadísticas y buffer de experiencia del modelo RL |
| `SNAPSHOT` / `SNAPSHOT:<etiqueta>` | Guarda `*_cruda.jpg`, `*_anotada.jpg` y `*_meta.json` en `evidence_dir` |

---

## 5. Parámetros y calibración física

### Convención de ejes y homografía (`src/pincher_vision/config/pvc_vision.yaml`)
Con la base del PhantomX Pincher ubicada en la parte superior de la imagen apuntando hacia abajo:
- **`px_center_u: 280.0`**, **`px_center_v: 205.0`**, **`auto_center_roi: false`**: origen fijo centrado sobre la zona de trabajo para evitar deriva al entrar el brazo.
- **`homography_r_px: 130.0`**, **`homography_r_cm: 6.5`**: escala nominal de `0.05 cm/px` (`20 px/cm`) centrada en **`world_center_x_cm: 14.5`**, **`world_center_y_cm: 0.0`**.
- **Signos de ejes calibrados (`scale_x_gain: 1.0`, `scale_y_gain: 1.0`):**
  - `+v` (hacia abajo en imagen) $\rightarrow$ **`+X`** (alejarse de la base).
  - `+u` (hacia la derecha / caja roja) $\rightarrow$ **`+Y`** (`waist > 0°`).
  - `-u` (hacia la izquierda / caja amarilla) $\rightarrow$ **`-Y`** (`waist < 0°`).

### Parámetros clave de ensamble y seguridad (`src/pincher_pvc_assembly/config/pvc_assembly.yaml`)

| Parámetro | Valor actual | Descripción |
|---|---|---|
| `L1_m`, `L2_m`, `L3_m`, `L4_m` | `0.137, 0.105, 0.105, 0.108` | Longitudes cinemáticas medidas del AX-12A (en metros) |
| `limits_*_deg` | `[-125,110]`, `[-70,52]`, `[-110,115]`, `[-80,82]`, `[-55,55]` | Límites articulares seguros anti-overload (`shoulder ≤ 52°`) |
| `offsets_cero_deg` | `[0.12, 0.14, 0.20, -0.32, 0.25]` | Corrección de cero calibrada (Lab 5) |
| `approach_strategy` / `ik_elbow_mode` / `preferred_pitch_deg` | `"top_down"` / `"arriba"` / `-85.0°` | Aproximación vertical limpia por arriba (rango pitch `[-90°, -40°]`) |
| `profile_velocity` / `motion_duration_sec` | `75` / `2.0 s` | Movimiento suave sin picos de corriente en AX-12A ID 2 |
| `adaptive_z_lift_max_cm` / `safe_radius_*_cm` | `1.5 cm` / `[9.0, 24.0] cm` | Elevación adaptativa acotada en borde y radio seguro |
| `gripper_open_deg` / `gripper_grip_deg` | `50.0°` / `38.0°` | Apertura y agarre confirmados para PVC 1/2" |
| `pose_home_deg` / `pose_scan_deg` / `pose_recovery_deg` | `[0,0,0,0,50]`, `[0,-55,100,45,50]`, `[0,-30,75,40,50]` | Poses articulares seguras |
| `z_codo_approach_cm` / `z_codo_pick_cm` / `z_lift_cm` | `13.5` / `5.5` / `14.0 cm` | Alturas operativas de recogida por arriba (`Z = 0` en base) |
| `z_tubo_approach_cm` / `z_tubo_insert_cm` / `z_retract_cm` | `14.5` / `7.5` / `14.5 cm` | Alturas operativas de traslado, inserción y retirada |
| `use_zone_pick_heights` / `use_two_zone_z_floor` | `false` / `true` | Alturas por arriba activas; piso rígido Z de 2 zonas siempre activo |
| `z_min_colored_boxes_cm` / `z_min_white_base_cm` | `-2.0 cm (-20 mm)` / `-7.0 cm (-70 mm)` | Límite rígido mínimo Z respecto a la base (fondos de colores vs fondo blanco) |
| `white_base_center_cm` / `white_base_radius_cm` / `white_base_safety_margin_cm` | `[12.7, -0.2]` / `5.1 cm` / `0.8 cm` | Geometría inicial del fondo blanco (actualizada en vivo por visión) |
| `z_track_cm` / `track_deadband_cm` / `track_max_step_deg` / `track_rate_hz` | `14.0 cm` / `0.6 cm` / `4.0°` / `12.5 Hz` | Parámetros del seguimiento visual continuo |
| `fixture_tubo_cm` / `transfer_out_cm` | `[14.5, 5.5]` / `[14.5, 5.5]` | Coordenadas de fixture MH6 y salida Modo C |
| `offset_x_cm` / `offset_y_cm` / `offset_z_cm` | `1.5` / `1.5` / `0.0 cm` | Offsets en vivo (persistidos en `evidencias/calibracion_offsets.json`) |
| `detection_timeout_sec` / `batch_target` | `1.2 s` / `10` | Caducidad de detecciones y meta de lote |

---

## 6. Requisitos y compilación para funcionamiento del sistema

Con la informacion dada en secciones anteriores ya se tiene una base para el paso a la activacion del robot.

### Dependencias
- **ROS 2 Lyrical Luth** (`/opt/ros/lyrical/setup.bash`) en Ubuntu 26.04 en WSL 2.
- Underlay compilado en `~/ros2_lyrical/phantom_ws` (`pincher_control` y `pincher_description`).
- Paquetes Python/ROS: `rclpy`, `cv_bridge`, `opencv-python`, `numpy`, `PyQt6`, `pytest` (opcionales: `ultralytics` para YOLOv8 y `ros-lyrical-moveit` para MoveIt 2).

### Compilación en WSL2 / Ubuntu 26.04

```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
cd ~/ros2_lyrical/phantom_pvc_ws
colcon build --symlink-install
source install/local_setup.bash
```

---

## 7. Implementacion fisica

> **Importante — Por qué el launch sin argumentos corre solo en simulación:** `pvc_assembly_system.launch.py` tiene `use_hardware:=false` por defecto. Si lo lanzas sin argumentos, `control_servo` no abre el puerto serial ni envía `Torque Enable = 1` a los AX-12A físicos. Para operar el robot real debes pasar explícitamente **`use_hardware:=true`** y usar `local_setup.bash` en los dos workspaces para respetar el orden del overlay.

> **Advertencia de seguridad (hardware físico):** energiza la fuente de **12 V** del PhantomX Pincher antes de lanzar el sistema, despeja el área de trabajo y ten a mano el botón **E-STOP** (o el interruptor de 12 V). Al cerrar `control_servo` (`Ctrl+C` o `pkill`), `disable_torque_on_shutdown: true` desactiva el torque: **sostén el brazo** (o llévalo primero a `HOME`) para evitar que caiga sobre la mesa.

### 7.1 Verificación previa de dispositivos y limpieza de procesos
Antes de arrancar en vivo, comprueba que WSL2/Linux vea el adaptador Dynamixel, la cámara y que no haya procesos duplicados:
```bash
# 1. Verificar puertos seriales, cámara y permisos (grupos dialout y video)
ls -la /dev/ttyDXL /dev/ttyUSB* /dev/ttyACM* /dev/video* 2>/dev/null || true
id

# 2. Verificar que no existan instancias previas corriendo
pgrep -af "control_servo|pvc_vision_node|pvc_assembly_node|hmi_gui" || true

# 3. Detener procesos anteriores (sujeta el brazo físico antes si estaba con torque ON)
pkill -f "control_servo|pvc_vision_node|pvc_assembly_node|hmi_gui" || true
```

### 7.2 Opción 1 — Prueba EN VIVO: Robot físico AX-12A + Cámara Linux V4L2 (`/dev/video0`) + HMI + RViz2
```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
source ~/ros2_lyrical/phantom_pvc_ws/install/local_setup.bash
ros2 launch pincher_pvc_assembly pvc_assembly_system.launch.py \
  use_hardware:=true \
  motor_model:=ax12a \
  port:=/dev/ttyDXL \
  camera_device:=/dev/video0 \
  use_windows_bridge:=false \
  detector_mode:=opencv \
  start_rviz:=true \
  start_hmi:=true
```
- Si tu adaptador U2D2 no tiene enlace udev `/dev/ttyDXL`, cambia `port:=/dev/ttyDXL` por **`port:=/dev/ttyUSB0`**.
- Si quieres usar el robot físico con la cámara directa de Windows (sin `usbipd` para video), usa **`camera_device:=0 use_windows_bridge:=true`**.
- Si prefieres no abrir RViz2 (menor carga gráfica), cambia **`start_rviz:=false`**.

#### Protocolo recomendado de verificación en vivo
1. **Confirmar conexión y torque en terminal:** debe imprimirse `Comunicación DYNAMIXEL inicializada correctamente.` (activa `Torque Enable = 1` en los IDs `[1, 2, 3, 4, 5]`). Si aparece error de inicialización, revisa alimentación de 12 V, cableado de los 5 servos y enlace USB.
2. **Confirmar en la HMI:** el indicador superior debe aparecer en verde (**`CONTROLADOR: CONECTADO`**), la cámara debe mostrar **`KF:ON(...)`** y las barras de `/joint_states` deben reflejar las lecturas reales de los AX-12A.
3. **Secuencia segura de prueba:**
   1. Pulsa **`SCAN`** para llevar el brazo a la pose elevada segura (`[0, -55, 100, 45, 50]°`).
   2. Coloca un codo PVC en escena y pulsa **`Seguir Codo`** (mantiene altura segura `Z = 14.0 cm`). Verifica que el brazo gira hacia la caja roja (`+Y`) y la amarilla (`-Y`) correctamente, y pulsa **`Detener Seg.`**.
   3. Ejecuta **`NEXT STEP (1 CICLO)`** para validar un ciclo completo antes de activar **`START AUTO`**.

### 7.3 Opción 2 — Simulación de robot + Cámara real (V4L2 o puente Windows → WSL2) + HMI
Con cámara en `/dev/video0` (Linux/`usbipd`):
```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
source ~/ros2_lyrical/phantom_pvc_ws/install/local_setup.bash
ros2 launch pincher_pvc_assembly pvc_assembly_system.launch.py \
  use_hardware:=false \
  camera_device:=/dev/video0 \
  use_windows_bridge:=false \
  detector_mode:=opencv \
  start_rviz:=true \
  start_hmi:=true
```
Con webcam directa de Windows vía `WindowsCameraBridge` (sin `usbipd` ni firewall):
```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
source ~/ros2_lyrical/phantom_pvc_ws/install/local_setup.bash
ros2 launch pincher_pvc_assembly pvc_assembly_system.launch.py \
  use_hardware:=false \
  camera_device:=0 \
  use_windows_bridge:=true \
  detector_mode:=opencv \
  start_rviz:=true \
  start_hmi:=true
```

### 7.4 Opción 3 — Modo 100 % simulado (sin robot ni cámara física)
```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
source ~/ros2_lyrical/phantom_pvc_ws/install/local_setup.bash
ros2 launch pincher_pvc_assembly pvc_assembly_system.launch.py \
  use_hardware:=false \
  use_simulated_camera:=true \
  detector_mode:=opencv \
  start_rviz:=true \
  start_hmi:=true
```

### 7.5 Comandos rápidos de operación y diagnóstico por terminal
Con el sistema en ejecución, puedes enviar comandos desde una segunda terminal (tras cargar los `source`):
```bash
# Seleccionar receta (C0, E1 Unión, E2 Codo 90°, E3 Tee)
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'RECIPE:E2'}" --once

# Poses seguras, 1 ciclo (STEP), ciclo automático (START) y parada (STOP)
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'SCAN'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'HOME'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'STEP'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'START'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'STOP'}" --once

# Seguimiento visual seguro (Z = 14 cm) con Filtro de Kalman
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'TRACK_CODO'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'TRACK_TUBO'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'TRACK_STOP'}" --once

# Parada de emergencia, rearme y control directo de torque
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'ESTOP'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'RESET'}" --once
ros2 service call /pincher/torque_enable std_srvs/srv/SetBool "{data: true}"

# Control de visión en vivo (vista, cámara, Kalman y captura de evidencia)
ros2 topic pub /vision/command std_msgs/msg/String "{data: 'VIEW:SPLIT'}" --once
ros2 topic pub /vision/command std_msgs/msg/String "{data: 'CAM:0'}" --once
ros2 topic pub /vision/command std_msgs/msg/String "{data: 'KALMAN:1'}" --once
ros2 topic pub /vision/command std_msgs/msg/String "{data: 'KALMAN_RESET'}" --once
ros2 topic pub /vision/command std_msgs/msg/String "{data: 'SNAPSHOT:prueba_live'}" --once

# Inspección rápida de telemetría en vivo
ros2 topic echo /joint_states --once
ros2 topic echo /pincher/status --once
ros2 topic echo /pvc_assembly/state --once
```

### 7.6 Lanzamientos auxiliares y utilidades CLI
- **Conectar a un `pincher_controller` ya abierto aparte:** añade `start_controller:=false`.
- **Solo nodo de visión:** `ros2 launch pincher_vision pvc_vision.launch.py camera_device:=/dev/video0 use_windows_bridge:=false`
- **Solo HMI:** `ros2 launch pincher_hmi hmi.launch.py` (o con todo el sistema usando `standalone:=true`).
- **MoveIt 2 opcional:** `ros2 launch pincher_moveit_config moveit.launch.py`
- **Inyectar poses de prueba manualmente:**
  ```bash
  ros2 run pincher_pvc_assembly pvc_test_publisher --codo-x 13.5 --codo-y -5.0 --tubo-x 14.5 --tubo-y 5.5 --count 10
  ```

### 7.7 Argumentos de `pvc_assembly_system.launch.py`

| Argumento | Valor por defecto | Descripción |
|---|---|---|
| `start_controller` | `true` | Lanza `pincher_control/pincher_system.launch.py` |
| `use_hardware` | `false` | `true` para AX-12A reales; `false` para simulación |
| `motor_model` | `ax12a` | Perfil de motor (`ax12a` / `xl430`) |
| `port` / `baudrate` | `/dev/ttyDXL` / `1000000` | Puerto serial y velocidad Dynamixel |
| `use_meshes` / `start_rviz` / `start_hmi` | `true` / `true` / `true` | Mallas STL, RViz2 y ventana PyQt6 |
| `camera_device` | `/dev/video0` | Ruta `/dev/video*`, índice Windows o URL RTSP/HTTP |
| `detector_mode` / `model_path` | `auto` / `""` | `auto`, `opencv` o `yolo` + ruta `.pt` |
| `use_simulated_camera` / `use_windows_bridge` | `false` / `false` | Cámara sintética o puente Windows → WSL2 |
| `show_vision_window` | `false` | Ventana OpenCV adicional fuera de la HMI |
| `assembly_params_file` | `config/pvc_assembly.yaml` | Archivo de parámetros de `pvc_assembly_node` |
| `auto_cycle` / `default_mode` / `default_recipe` | `false` / `E` / `E2` | Arranque automático, modo y receta inicial |

---

## 8. Pruebas automatizadas (`pytest`)

El workspace incluye **35 pruebas unitarias** (`35 passed`) que cubren visión, ajuste ortogonal en L del codo, memoria de base blanca bajo oclusión, aprendizaje por refuerzo sostenido (RL + Bandit UCB1), Filtro de Kalman 2D, cinemática `TOP_DOWN` con `HOVER_PICK`, límites anti-overload y piso rígido en Z (`-20 mm` fondos de colores / `-70 mm` fondo blanco):

```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
source ~/ros2_lyrical/phantom_pvc_ws/install/local_setup.bash
cd ~/ros2_lyrical/phantom_pvc_ws
pytest -v src/pincher_vision/test src/pincher_pvc_assembly/test
```

Cobertura actual:
- `src/pincher_vision/test/test_kalman_tracker.py` (**4 pruebas**): reducción de jitter >45 %, rechazo de falsos positivos fugaces + *coasting* + expiración, continuidad de `yaw_deg` en $\pm 180^\circ$ y seguimiento de blanco móvil.
- `src/pincher_vision/test/test_pvc_detector.py` (**18 pruebas**): homografía ida/vuelta, 4 clases PVC, exclusión de base blanca/pinza, codo sobre base blanca y tocando borde, resta de fondo LAB, tubos rectos/diagonales, extensión sobre base blanca sin falsos codos, aliases YOLO, `use_separate_hsv`, base blanca ocluida con memoria previa (`_recover_known_white_bases`), sentido favorable del codo ($\le 45^\circ$), agarre paralelo + vector `pipe_world_dir` y ajuste ortogonal real en L (`_fit_true_l_elbow_legs`) sobre codos rotados.
- `src/pincher_vision/test/test_online_rl_learner.py` (**3 pruebas**): rechazo de falsos positivos repetidos mediante recompensa negativa (`fondo_fp`), corrección supervisada + persistencia JSON entre sesiones y convergencia del Bandit UCB1 sobre perfiles HSV.
- `src/pincher_pvc_assembly/test/test_pvc_kinematics.py` (**10 pruebas**): precisión FK/IK ($< 1.5\text{ mm}$), clasificación de codo y `OFFSETS_CERO`, límites anti-overload (`shoulder ≤ 52°`), poses nombradas, interpoladores, validación de trayectorias + `limitar_paso_articular`, `evaluar_verificacion_destino`, cobertura `TOP_DOWN` de todos los puntos reales sin overload, piso rígido de dos zonas (`-20 mm` fondos de colores vs `-70 mm` fondo blanco) y prioridad vertical + deriva lateral `< 0.8 cm` en `hover_pick → pick`.

---

## 9. Evidencias y métricas generadas

Al ejecutar ciclos o pulsar **`Capturar Evidencia`** / **`Exportar CSV`**, se guardan automáticamente en `evidencias/`:
- **Evidencias visuales:** `vision_<YYYYMMDD_HHMMSS>_<tag>_cruda.jpg`, `*_anotada.jpg` y `*_meta.json`.
- **Histórico de ciclos (`metricas_estacion3.csv`):** `ciclo`, `timestamp`, `modo`, `receta`, `pieza_objetivo`, `origen_tubo`, `part_x_cm`, `part_y_cm`, `dest_x_cm`, `dest_y_cm`, `pick_ok`, `montaje_ok`, `verificacion`, `desviacion_cm`, `tiempo_ciclo_e3_s`, `tiempo_ciclo_global_s`, `observacion`.
- **Resumen del Cuadro 3 (`resumen_estacion3.json`):** `exactitud_clasificacion_pct`, `exito_recogida_colocacion_pct`, `exito_transferencia_pct`, `exito_montaje_aceptacion_pct`, `tiempo_ciclo_promedio_e3_s`, `tiempo_ciclo_promedio_global_s`, `consistencia_geometrica_desv_cm`, `paradas_registradas`, `causas_parada`, `intervenciones_manuales`, `tiempo_espera_total_s` y contadores detallados.

---

## 10. Solución de problemas frecuentes

- **Al lanzar `pvc_assembly_system.launch.py` solo corre la simulación y los servos reales quedan con torque OFF:** por defecto `use_hardware:=false`. Relanza pasando `use_hardware:=true motor_model:=ax12a port:=/dev/ttyDXL` (o `/dev/ttyUSB0`), asegúrate de cargar `local_setup.bash` en ambos workspaces y verifica en terminal el mensaje `Comunicación DYNAMIXEL inicializada correctamente.` (si falla, revisa la alimentación de 12 V, los cables de los 5 AX-12A y que el puerto exista con `ls -la /dev/ttyDXL /dev/ttyUSB*`).
- **Movimientos erráticos o duplicidad de lectura en `/joint_states`:** comprueba con `pgrep -af "control_servo|pvc_vision_node|pvc_assembly_node|hmi_gui"` que solo exista **una** instancia de `control_servo`. Si lanzas el controlador en otra terminal, usa `start_controller:=false`.
- **El robot no gira hacia el lado esperado de la cámara:** valida primero con **`Seguir Codo`** a `Z = 14 cm`. Confirma en `pvc_vision.yaml` que `auto_center_roi: false`, `scale_y_gain: 1.0` (`+u → +Y` hacia la derecha/caja roja) y `scale_x_gain: 1.0` (`+v → +X` hacia abajo). Para ajustes finos de `1–2 cm`, calibra `offset_x_cm` y `offset_y_cm` en `pvc_assembly.yaml`.
- **Frames partidos/en negro sobre `/dev/video0` en WSL2 (`usbipd`):** el nodo detecta frames truncados y alterna `MJPG ↔ YUYV` automáticamente; si la congestión USB/IP persiste, cambia a `use_windows_bridge:=true camera_device:=0`.
- **Alarma `PERDIDA_REFERENCIA` al mover:** revisa que el torque esté en **`ON`**, que no haya obstrucción mecánica y que la lectura inicial de las juntas esté dentro de los límites seguros (si excede $> 4^\circ$, usa `Torque OFF`, recoloca el brazo manualmente y pulsa `RESET`).
- **Desfase fijo entre la cámara y la punta física de la pinza (error sistemático respecto al objetivo):**
  - La homografía actual usa parámetros nominales (`px_center_u = 280`, `20 px/cm`) que pueden diferir de la proyección real de la cámara (en pruebas reales el eje del brazo en `SCAN` se ha medido en `u ≈ 292–304 px`, y la diferencia de `50 mm` entre fondos de colores en `-20 mm` y el fondo blanco en `-70 mm` introduce paralaje radial).
  - Para calibrar con precisión física real: mide 4 puntos de correspondencia `(u, v) ↔ (X_cm, Y_cm)` con el TCP del robot (usando `Torque OFF` y la lectura `TCP (Lab 5)` en la HMI) y verifica la altura real de agarre `z_codo_pick_cm` (respetando siempre el límite de seguridad `-20 mm` en fondos de colores y `-70 mm` en fondo blanco).

## 11. Demostracion

Siguiendo los pasos y entrenamiento demostrados en las secciones anteriores se logro llevar al manipulador a un punto de funcionalidad cercano al ideal para el encaje, llevando el tubo y el manipulador a posiciones cercanas e incluso conectando ambas partes a pesar de la dificultad creada accidentalmente por no tener el tubo de PVC en una posición constante, dichos resultados aparecen en el siguiente video.

Link: https:Aca esta la version final: # Proyecto Final Robotica 2026-2: Ensamblaje

## Introduccion.

El culmen de los conocimientos recibidos en esta clase implica tomar los robots disponibles para esta clase y desarrollar soluciones para problemas prácticos que requieran trabajo coordinado entre varias maquinas, o al menos la suposición del mismo, en este caso dicha tarea es el ensamblaje de componentes para crear un conjunto mas grande y de mayor utilidad practica Dentro de esta operación, el PhantomX Pincher X100 cumple la función de tomar y presentar codos de PVC para tuberias de 1/2 pugada, para ensamblarlos con un segmento de dichas tuberias.

La participación del Phantom  busca proporcionar una sujeción estable y una referencia de posicionamiento para facilitar el acoplamiento de los componentes. Su operación debe coordinarse con el Motoman MH6, respetando las condiciones de seguridad y las autorizaciones de movimiento de la estación.

## 2. Objetivo y alcance del PhantomX Pincher X100

El PhantomX Pincher X100 funciona como un manipulador auxiliar de sujeción y posicionamiento dentro de la estación de ensamblaje. Sus responsabilidades principales son:

1. Recibir los componentes preparados y orientados en la etapa anterior.
2. Sujetar la conexión de PVC mediante su pinza.
3. Trasladar y presentar la pieza en el útil mecánico de ensamblaje.
4. Mantener el componente en la posición de referencia establecida.
5. Acercarce y corresponder la fuerza de insercion hasta que el tubo y union esten ensamblados.
6. Retirarse de la zona de inserción o garantizar una separación segura antes de habilitar el movimiento del Motoman MH6.

**Restricción mecánica fundamental:** el Pincher no debe soportar directamente la fuerza principal de inserción. Esta carga debe ser absorbida por el encaje o algo mas que disipe la fuerza para evitar daños al manipulador por exceso de torque o esfuerzos para actuadores y/o estructura.

## 3. Arquitectura del sistema

Dentro del entorno creado por WSL este workspace actua como un overlay sobre `~/ros2_lyrical/phantom_ws` (underlay base que provee `pincher_control` con `control_servo.py`, `dynamixel_profiles.py`, `ax12a.yaml` y `pincher_system.launch.py`, además de `pincher_description` con `robot.xacro`, mallas STL y `pincher.rviz`), permitiendo el uso de piezas de software que ya han demostrado su presicion y utilidad previamente, la organizacion resultante se puede ver en este diagrama de flujo:

```mermaid
flowchart LR
    CAM["Cámara Live\n(V4L2 / WinBridge / RTSP / Sim)"] --> VIS["pvc_vision_node\n(OpenCV/YOLO + CLAHE + RL Sostenido + Kalman 2D)"]
    VIS -->|"/vision/codo_pvc, union_pvc, tee_pvc, tubo_pvc\n/vision/pvc_detections (JSON + white_base_world + rl_stats)"| ASM["pvc_assembly_node\n(IK 4-DOF TOP_DOWN + Piso Z -20/-70 mm + FSM + Track)"]
    VIS -->|"/vision/imagen_procesada\n/vision/pvc_detections\n/vision/events"| HMI["hmi_gui (PyQt6)\n(HMI Común E1–E4 + Barra RL)"]
    HMI -->|"/vision/command (HSV, RL_REWARD, RL_CORRECT)"| VIS
    HMI -->|"/pvc_assembly/command"| ASM
    ASM -->|"/vision/command\n(RECIPE, KALMAN_RESET, SNAPSHOT, RL_REWARD)"| VIS
    ASM -->|"/line/station_states\n/pvc_assembly/state, status"| HMI
    ASM -->|"/pincher/command\n/pincher/profile_velocity\nServicios: torque, stop, home"| CTRL["pincher_controller\n(control_servo.py — AX-12A / Sim)"]
    CTRL -->|"/joint_states\n/pincher/status"| ASM
    CTRL -->|"/joint_states"| HMI
    ASM -->|"/visualization_marker_array"| RVIZ["RViz2 3D"]
    CTRL -->|"/joint_states"| RVIZ
```

---

## 2. Estructura del workspace

Este workspace reúne los archivos de configuración, lanzamiento, pruebas automatizadas y evidencias experimentales, permitiendo mantener una organización modular, facilitar la integración de los subsistemas y documentar los resultados de la estación em tiempo real, enviando los datos al computador para su visualización directa.

```text
ros2_lyrical/
├── phantom_ws/                                # Underlay base (hardware AX-12A y descripción URDF/RViz2)
│   └── src/
│       ├── pincher_control/                   # control_servo.py, dynamixel_profiles.py, ax12a.yaml, pincher_system.launch.py
│       └── pincher_description/               # urdf/robot.xacro (filoberta), rviz/pincher.rviz, mallas STL
│
└── phantom_pvc_ws/                            # Overlay principal de Estación 3 (Visión + Ensamble + HMI + MoveIt 2)
    ├── README.md
    ├── evidencias/                            # Snapshots (cruda/anotada/meta JSON) y métricas Cuadro 3 (CSV/JSON)
    └── src/
        ├── pincher_vision/                    # Visión artificial PVC 1/2", homografía, agarre paralelo y Kalman 2D
        │   ├── config/pvc_vision.yaml         # Calibración cámara, homografía, HSV, base blanca y parámetros Kalman
        │   ├── launch/pvc_vision.launch.py    # Launch independiente del nodo de visión
        │   ├── pincher_vision/
        │   │   ├── pvc_detector.py            # HomographyMapper, OpenCV 4 clases, CLAHE, memoria base blanca y agarre paralelo
        │   │   ├── online_rl_learner.py       # Refuerzo sostenido (12D features, REINFORCE + Replay + Bandit HSV UCB1)
        │   │   ├── kalman_tracker.py          # KalmanPoint2D (forma Joseph) y PvcKalmanTracker multi-pieza
        │   │   ├── windows_camera_bridge.py   # Puente binario JPEG Windows -> WSL2 sin firewall (cabecera FJPG)
        │   │   ├── pvc_vision_node.py         # Nodo ROS 2 de visión, white_base_world, RL en línea y /vision/command
        │   │   └── pxp_yolo_node.py           # Alias compatible para arrancar PvcVisionNode en modo YOLO
        │   └── test/
        │       ├── test_pvc_detector.py       # 18 pruebas: homografía, 4 clases, base blanca ocluida, ajuste en L real y tubo
        │       ├── test_online_rl_learner.py  # 3 pruebas: rechazo de falsos positivos por castigo, corrección/JSON y Bandit UCB1
        │       └── test_kalman_tracker.py     # 4 pruebas: jitter, rechazo de outliers, coasting y yaw ±180°
        │
        ├── pincher_pvc_assembly/              # Cinemática 4-DOF TOP_DOWN, piso Z -20/-70 mm, HOVER_PICK/LIFT, FSM E3 y tracking
        │   ├── config/pvc_assembly.yaml       # Geometría, límites, offsets Lab 5 y XYZ, piso Z 2-zonas, alturas y recetas
        │   ├── launch/pvc_assembly_system.launch.py # Launch maestro (control + visión + ensamble + HMI + RViz2)
        │   ├── pincher_pvc_assembly/
        │   │   ├── pvc_kinematics.py          # FK/IK 4-DOF vertical por arriba, ZFloorZoneMap (-20/-70 mm) y validación
        │   │   ├── pvc_assembly_node.py       # FSM E3, HOVER_PICK/LIFT, offsets XYZ persistentes, tracking, handshake E4 y CSV
        │   │   └── pvc_test_publisher.py      # Utilidad CLI para inyectar poses sintéticas PVC en /vision/*
        │   └── test/
        │       └── test_pvc_kinematics.py     # 10 pruebas: IK/FK, anti-overload, TOP_DOWN, HOVER_PICK y piso Z -20/-70 mm
        │
        ├── pincher_hmi/                       # Interfaz HMI industrial en PyQt6
        │   ├── launch/hmi.launch.py           # Lanzamiento solo HMI o modo completo (standalone:=true)
        │   └── pincher_hmi/
        │       └── hmi_gui.py                 # PincherHmiNode, Ros2SpinWorker y ventana PincherPvcHmiWindow
        │
        └── pincher_moveit_config/             # Configuración opcional MoveIt 2 alineada con robot.xacro (filoberta)
            ├── config/
            │   ├── phantomx_pincher.srdf      # Grupos arm/gripper, estados nombrados y colisiones adyacentes
            │   ├── joint_limits.yaml          # Límites articulares en radianes, velocidad y aceleración
            │   ├── kinematics.yaml            # KDLKinematicsPlugin para el grupo arm
            │   ├── moveit_controllers.yaml    # FollowJointTrajectory (arm_controller y gripper_controller)
            │   └── ompl_planning.yaml         # Planificadores RRTConnect, BKPIECE, EST y PRM
            └── launch/moveit.launch.py        # Lanzador MoveGroup + RViz2 (con aviso si MoveIt 2 no está instalado)
```

---

## 3. Documentación por paquete

A continuacion se describen los paquetes que conforman el software utilizado para esta parte de la etapa 3, explicando sus principales funcionalidades, componentes y responsabilidades dentro del sistema. Se presenta el funcionamiento de los módulos de visión artificial, cinemática y coordinación del ensamble, interfaz HMI y configuración opcional de MoveIt 2, destacando cómo se integran para realizar la detección y clasificación de piezas PVC, controlar los movimientos del PhantomX Pincher, ejecutar las secuencias de ensamble y supervisar el proceso mediante herramientas de visualización, seguridad y registro de evidencias.

### 3.1 `pincher_vision`

Ejecutables registrados en `setup.py`: `pvc_vision_node`, `pxp_yolo_node`.

#### Adquisición de video (`pvc_vision_node.py` y `windows_camera_bridge.py`)
El nodo intenta abrir fuentes de video siguiendo esta cadena de prioridad automática:
1. **Stream de red** si `camera_device` inicia con `http://`, `https://` o `rtsp://`.
2. **Dispositivo Linux V4L2 (`/dev/video*`)** nativo o vía `usbipd-win`: configura `BUFFERSIZE=2`, prueba `MJPG @ 15 FPS` y `YUYV @ 10 FPS`, y monitoriza frames corruptos/truncados (`_is_frame_truncated`). Si detecta 10 frames truncados consecutivos por congestión USB/IP, reabre automáticamente alternando el códec `MJPG ↔ YUYV`.
3. **Puente automático Windows → WSL2 (`WindowsCameraBridge`)** si `use_windows_bridge:=true`: localiza un `python.exe` de Windows con OpenCV instalado (`find_windows_python_with_cv2`) y recibe un flujo JPEG por `stdout` binario enmarcado con `b'FJPG' + uint32_be(len) + jpeg_bytes`, sin abrir puertos ni reglas de firewall.
4. **Cámara sintética (`SIM-CAM`)** como respaldo (`generate_synthetic_pvc_frame`), capaz de renderizar simultáneamente codo, unión, tee y tubo dentro del ROI.

#### Pipeline de detección, punto de agarre y clasificación (`pvc_detector.py`)
- **Clases soportadas:** `codo_pvc`, `union_pvc`, `tee_pvc`, `tubo_pvc` y `incierta`. Cada `PvcDetection` incluye además los campos geométricos `approach_align_err_deg`, `tcp_base_angle_deg` y `pipe_world_dir`.
- **Modos de detección:** `auto` (usa YOLOv8 si `ultralytics` está disponible y `model_path` apunta a un `.pt` válido; de lo contrario usa OpenCV), `yolo` u `opencv`.
- **Homografía planar (`HomographyMapper`):** construye la matriz proyectiva $H$ con 4 puntos cardinales en torno a `(px_center_u, px_center_v)` y aplica filtrado circular por ROI (`roi_radius_px`).
- **Exclusión de base blanca y detección sobre disco blanco:**
  - `_fit_white_base_circle()` ajusta el disco blanco de fondo combinando `HoughCircles`, refinamiento por mínimos cuadrados de Kåsa y puntaje por área blanca neta, soportando incluso bases parcialmente ocluidas por el brazo (`min_fill` adaptable hasta `0.44` cuando la cobertura angular `cov >= 14` y `in_pts >= 150`).
  - Descarta medias lunas residuales del perímetro (*rim slivers*) y objetos grisáceos/dedos de pinza (`_passes_pvc_whiteness`: `min_pvc_mean_v = 190`, `max_pvc_mean_s = 50`).
  - `_recover_known_white_bases()` mantiene la exclusión del disco blanco usando memoria previa cuando el brazo negro del robot ocluye más de la mitad del disco (evita falsos positivos de `codo_pvc`/`tee_pvc` sobre medias lunas descubiertas).
  - `_extract_pieces_on_white_base()` aplica **CLAHE** sobre el canal $L$ (espacio LAB) antes de Canny para mejorar contraste sobre el disco blanco, enmascara intrusiones oscuras (`V < 115`) conectadas al borde del disco (brazo negro/sombras), rechaza invasiones amplias de borde (`rim_hits > 140`) y exige blancura PVC (`S <= 42`, `V >= 135`) junto al borde interno.
  - Modo opcional con **fondo de referencia fijo** (`CAPTURE_BG` / `CLEAR_BG`) mediante diferencia en espacio LAB (`bg_diff_threshold = 24.0`) combinada con la máscara HSV.
  - `pvc_vision_node.py` proyecta el disco detectado (o su memoria corta) al marco del robot y publica **`white_base_world`** (`{x_cm, y_cm, radius_cm}`) en `/vision/pvc_detections` para actualizar dinámicamente el mapa de piso Z de dos zonas.
- **Punto de agarre favorable en codo 90° (`_fit_true_l_elbow_legs`, `_select_favorable_elbow_approach` y `_compute_parallel_leg_grasp`):**
  - `_fit_true_l_elbow_legs()` ajusta un modelo ortogonal real en L ($90^\circ$, paso $2^\circ$) sobre los píxeles interiores ponderados con `cv2.distanceTransform`, evitando el sesgo de $\sim 45^\circ$ hacia la hipotenusa que introduce `cv2.minAreaRect`.
  - Evalúa ambas ramas reales del codo (al `58 %` desde la esquina hacia cada boca libre, sobre el máximo local de la cresta medial) y elige la rama cuyo eje cilíndrico mejor se alinea con el ángulo base→TCP ($\psi_{\text{TCP}} = \operatorname{atan2}(y_{\text{cm}}, x_{\text{cm}})$), penalizando radios extremos (`r > 18 cm`).
  - Cuando coexisten múltiples `codo_pvc`, `_register_detection()` prioriza el mejor alineado con el vector approach (`confidence - 0.004 * approach_align_err_deg`, desempate por `area_px`).
  - `draw_pvc_overlays()` resalta con retícula amarillo/rojo y flecha orientada el punto de agarre paralelo de `codo_pvc` y la boca libre de `tubo_pvc`.
- **Detección de tubos PVC rectos y dirección axial en mundo (`_compute_pipe_world_dir`):**
  - `_detect_edge_pipe()` detecta tubos que entran desde uno o dos bordes adyacentes en cualquier ángulo mediante `cv2.fitLine`, generando un cuadrilátero orientado, ubicando la **boca libre** interior y calculando el vector unitario **`pipe_world_dir = [ux, uy]`** en el marco del robot apuntando hacia afuera por la boca del tubo.
  - `_extend_edge_pipe_over_white_bases()` sigue el perfil de luminosidad/contraste del tubo cuando cruza sobre la base circular blanca sin confundirlo con su sombra proyectada.
  - `_extract_rotated_pipe_geometry()` cubre tubos rectos completamente interiores, devolviendo su rectángulo rotado de 4 vértices, punta libre, `yaw_deg` y `pipe_world_dir`.
- **Clasificación geométrica (`_classify_pvc_contour`):** combina solidez, relación de aspecto, circularidad y número de defectos de convexidad profundos (`_count_significant_defects`, ángulo interior $< 130^\circ$) para distinguir `tee_pvc` (2 escotes), `codo_pvc` (1 escote / concavidad en L), `tubo_pvc` (sección circular o cuerpo largo recto) y `union_pvc` (cople compacto).

#### Aprendizaje por refuerzo sostenido en línea (`online_rl_learner.py`)
- **Vector de 12 características invariantes (`extract_contour_rl_features`):** solidez, relación de aspecto, circularidad, *extent*, defectos de convexidad, log-área, ancho menor, $V$ medio, $S$ medio, contraste local Lab-$L$ respecto al anillo exterior, bandera `on_white_base` y momentos de Hu.
- **`PvcOnlineRLClassifier` (REINFORCE + Corrección Supervisada + *Experience Replay*):**
  - Política softmax sobre 5 acciones (`codo_pvc`, `union_pvc`, `tee_pvc`, `tubo_pvc` y **`fondo_fp`** para descartar falsos positivos aprendidos).
  - Fusión bayesiana *Product of Experts* en espacio log-probabilidad con peso adaptativo $\alpha(N) \in [0, 0.82]$ respecto al prior geométrico OpenCV.
  - Persiste pesos y hasta **500 experiencias** en `evidencias/pvc_rl_model.json` con repaso mini-batch tras cada actualización.
  - Recibe tanto refuerzo manual desde la HMI (`✓ Acierto (+1)`, `✗ Error/FP (-1)`, `Corregir`) como **refuerzo automático en lazo cerrado** tras cada ciclo de `pvc_assembly_node` (`+1.0` en `APROBADO`, `-0.5` en `RECHAZADO`).
- **`ThresholdBandit` (UCB1):** bandit multi-brazo opcional (`RL_BANDIT:1`) sobre 5 perfiles de iluminación HSV (`standard`, `low_light`, `high_glare`, `strict_pvc`, `sensitive_whitebase`).

#### Filtro de Kalman 2D multi-pieza (`kalman_tracker.py`)
- **`KalmanPoint2D`:** modelo de velocidad constante amortiguada con vector de estado $\mathbf{x} = [u, v, \dot{u}, \dot{v}]^T$, amortiguamiento `velocity_damping = 0.85`, piso diagonal de covarianza de proceso (`+0.35`) y actualización en **forma Joseph** para estabilidad numérica de $\mathbf{P}$.
- **`PvcKalmanTracker`:** gestiona pistas independientes por clase:
  - Asociación *greedy* restringida por distancia de Mahalanobis (`gate_mahalanobis = 4.5`) y puerta euclidiana (`max_gate_px = 58.0 px`).
  - Confirmación de pistas tras `min_hits = 3` frames consecutivos (bloquea destellos fugaces de 1–2 frames).
  - *Coasting* predictivo hasta `max_missed_frames = 6` frames ante oclusiones breves, con decaimiento de confianza (`coast_conf_decay = 0.92`).
  - Suavizado circular de `yaw_deg` mediante vector unitario $(\cos\theta, \sin\theta)$ (`yaw_alpha = 0.25`) inmune a saltos en $\pm 180^\circ$.
  - Traslación coherente de `bbox` y `polygon` con la posición filtrada, y verificación de ROI tanto sobre el punto filtrado `(fu, fv)` como sobre el centro del `bbox` (evita descartar codos cuyo agarre paralelo quede cerca del borde del ROI).

---

### 3.2 `pincher_pvc_assembly`

Ejecutables registrados en `setup.py`: `pvc_assembly_node`, `pvc_test_publisher`.

#### Cinemática y protecciones físicas (`pvc_kinematics.py`)
- **Geometría calibrada (`RobotGeometry`, igual a `Lab_5.py` / `UI CI.py`):**
  - `L1 = 0.137 m` (base → hombro), `L2 = 0.105 m` (hombro → codo), `L3 = 0.105 m` (codo → muñeca), `L4 = 0.108 m` (muñeca → TCP).
- **Límites articulares anti-overload (`JointLimits`) y piso rígido anti-colisión en Z por dos zonas (`ZFloorZoneMap`):**
  - `waist`: **`[-125°, +110°]`** | `shoulder`: **`[-70°, +52°]`** *(evita la zona de `Overload error!` `65°–71°` en AX-12A ID 2)* | `elbow`: **`[-110°, +115°]`** | `wrist`: `[-80°, +82°]` | `gripper`: `[-55°, +55°]`.
  - **Offsets de calibración de cero (Actividad 5):** `OFFSETS_CERO_DEFAULT = [0.12, 0.14, 0.20, -0.32, 0.25]` grados (`aplicar_offsets_y_revisar`).
  - **Mapa espacial de piso Z (`ZFloorZoneMap`, `use_two_zone_z_floor: true`, con `Z = 0` en la base del robot):**
    - **Fondos de colores / zona externa (`cajas_colores`):** límite seguro mínimo estricto **`-20 mm` (`-2.0 cm`)** respecto a la base (también valor por defecto de `z_min_safe_cm` en `pvc_kinematics.py`).
    - **Fondo blanco circular (`base_blanca`):** límite seguro mínimo estricto **`-70 mm` (`-7.0 cm`)** respecto a la base dentro del disco centrado en `white_base_center_cm = [12.7, -0.2] cm` (actualizado dinámicamente desde `white_base_world`), con radio `5.1 cm` y margen interior `0.8 cm` (`r_ef = 4.3 cm`).
  - **Protección 3D multi-eslabón (`forward_kinematics_links_3d` y `verificar_altura_z_segura`):** calcula las coordenadas 3D `(x, y, z)` de **codo, muñeca y TCP** y valida cada eslabón contra el piso Z de su zona.
- **Cinemática inversa analítica 4-DOF orientada a aproximación vertical por arriba (`cinematica_inversa`, `_evaluar_comodidad_ik`, `solve_ik_adaptive`):**
  - Prioriza **`ik_elbow_mode = 'arriba'`**, orientación `frente` y ataque vertical limpio por arriba (`preferred_pitch_deg = -85.0°`, peso vertical `1.80`, barrido `[-90°, -40°]` paso `5°`).
  - `_evaluar_comodidad_ik()` aplica desempate suave por esfuerzo de hombro (`0.35 * max(0, shoulder - 25°)`) sin sacrificar la verticalidad del ataque.
- **Interpolación y validación de trayectorias:**
  - `interpolar()` soporta perfiles `quintica`, `cubica` y `lineal`.
  - `validar_trayectoria_segura()` muestrea puntos intermedios (`24` muestras por segmento al planificar un ciclo, `16` antes de cada ejecución) verificando límites, offsets y piso Z por zonas en codo, muñeca y TCP.
  - `limitar_paso_articular()` recorta el delta máximo articular por ciclo (`track_max_step_deg = 4.0°`) durante seguimiento visual continuo.

#### Nodo coordinador de Estación 3 (`pvc_assembly_node.py`)
- **Modos y recetas (`RECIPE_SPEC`):**
  - `C0` (Modo `C`): clasificación y transferencia de cualquier accesorio (`codo_pvc`, `union_pvc`, `tee_pvc`) hacia `transfer_out_cm` sin inserción.
  - `E1` (Modo `E`): ensamble lineal **Unión + Tubo**.
  - `E2` (Modo `E`, por defecto): ensamble en L **Codo 90° + Tubo**.
  - `E3` (Modo `E`): ensamble en T **Tee + Tubo**.
- **Control en lazo cerrado real (`/joint_states`):**
  - `enviar_posicion()` valida límites, aplica offsets de cero y exige `verificar_altura_z_segura(..., z_zones=...)` (solo permite salida ascendente si el brazo inició bajo el piso de su zona).
  - `ejecutar_trayectoria()` parte de la lectura real de `/joint_states` (tolerando hasta `4.0°` de deriva mecánica inicial para permitir recuperación segura a `HOME`/`SCAN`), valida la trayectoria contra `z_zones`, ejecuta paso determinista `dt = 0.05 s` con `time.perf_counter()` y llama a `esperar_posicion()`.
  - `esperar_posicion()` comprueba la convergencia dentro de `position_tolerance_deg = 3.0°` (compensando `OFFSETS_CERO`). Si vence `position_timeout_sec = 6.0 s` con error residual `> max(tol * 2.5, 8.0°)`, levanta la alarma `PERDIDA_REFERENCIA` y detiene el ciclo en estado `FAULT/MOTION_ERROR`.
- **Aproximación vertical no invasiva por arriba (`TOP_DOWN`) con `HOVER_PICK` / `HOVER_LIFT` y calibración en vivo (`_plan_cycle_waypoints`):**
  - Estrategia por defecto **`approach_strategy: "top_down"`** (`z_codo_approach_cm = 13.5 cm`, `z_codo_pick_cm = 5.5 cm`, `z_lift_cm = 14.0 cm`, `z_tubo_approach_cm = 14.5 cm`, `z_tubo_insert_cm = 7.5 cm`, `z_retract_cm = 14.5 cm`) y velocidad suave (`profile_velocity = 75`, `motion_duration_sec = 2.0 s`).
  - **Descenso y despegue vertical recto (`HOVER_PICK` / `HOVER_LIFT`):** añade waypoints intermedios `+3.5 cm` (o `+2.5 cm`) sobre `pick` manteniendo exactamente el mismo `pitch` para eliminar el barrido lateral en los últimos centímetros del agarre (deriva lateral $< 0.8\text{ cm}$).
  - **Elevación adaptativa acotada (`adaptive_z_lift_max_cm = 1.5 cm`):** si una pieza en el borde no alcanza la altura nominal con `shoulder ≤ 52°`, eleva `Z` suavemente hasta `+1.5 cm`.
  - **Calibración persistente de offsets `(X, Y, Z)`:** lee y guarda `evidencias/calibracion_offsets.json` y admite ajuste en caliente vía `OFFSET_NUDGE`, `OFFSET_SET`, `OFFSET_SAVE` y `OFFSET_RESET`.
  - **Sin bloqueo `FAULT` por alcance:** si una pieza queda fuera del alcance físico, pasa a **`WAIT / OUT_OF_REACH`** (alarma `FUERA_DE_ALCANCE`) en vez de trabar el sistema; en seguimiento visual (`Seguir Codo`/`Tubo`) acota suavemente el radio a `r ∈ [9.0, 24.0] cm`.
  - Mantiene opcionalmente el modo `approach_strategy: "axial"` (`AXIAL_TUBO` / `AXIAL_CORTO`) y `use_zone_pick_heights: true`, siempre restringidos por el piso rígido de dos zonas (`-20 mm` fondos de colores / `-70 mm` fondo blanco).
- **Secuencia de ciclo completo (`_run_single_cycle`):**
  1. Retiro a `SCAN` (`[0, -55, 100, 45, 50]°`), limpieza de caché y `KALMAN_RESET` + pausa de estabilización (`0.55 s`).
  2. Exclusión mutua con **Motoman MH6** (`_run_motoman_assumed_step`): zona `MOTOMAN_MH6`, espera automática (`0.8 s`) o confirmación manual (`MOTOMAN_CONFIRM`), más espera breve (`tubo_detect_wait_sec = 1.0 s`) para confirmar tubo en vivo y su eje axial (`VISION_EN_VIVO_AXIAL` / `VISION_EN_VIVO`) antes de recurrir a `fixture_tubo_cm` (`MOTOMAN_MH6_FIXTURE_ASUMIDO`).
  3. Confirmación del accesorio requerido y planificación completa validando toda la cadena de segmentos (`SCAN → pre_pick → [hover_pick →] pick → grip → [hover_lift →] lift → pre_place → [align_insert →] insert → release → retract → SCAN`) contra `z_zones`.
  4. Ejecución de movimientos con pinza calibrada (`50°` abierta / `38°` agarre).
  5. Retiro a `SCAN`, `KALMAN_RESET`, espera de convergencia de visión ($\ge 4$ mensajes) y verificación post-ensamble respecto al destino real `dest_xy` (`evaluar_verificacion_destino`, tolerancia `5.0 cm` → `APROBADO`, `REPROCESO` o `RECHAZADO`).
  6. Exportación de métricas CSV/JSON, disparo de `SNAPSHOT` y protocolo de transferencia E3 → E4 (`SOLICITUD_ENTREGA → TRANSFERENCIA → LIBERACION_ZONA` o espera de `TRANSFER_ACK`).
- **Prevención de ciclos fantasma:** `_cb_vision_json()` limpia inmediatamente `latest_parts_cm[label]` cuando visión/Kalman reporta `null` (`detection_timeout_sec = 1.2 s`). En modo `START AUTO`, `_auto_timer_callback()` detiene automáticamente al completar `batch_target` (`10` ciclos) y entra en `WAIT / WAIT_MATERIAL` si no hay pieza confirmada.
- **Seguimiento visual seguro (`_track_target_worker`):** mueve primero a `SCAN` y luego persigue el objetivo filtrado por Kalman (`codo_pvc`, `tubo_pvc`, `union_pvc` o `tee_pvc`) a altura segura `z_track_cm = 14.0 cm`, con zona muerta `0.6 cm`, tasa `12.5 Hz` y paso máximo `4.0°/ciclo`.
- **Estados comunes obligatorios:** `IDLE`, `READY`, `RUN`, `WAIT`, `FAULT`, `DONE`.
- **Alarmas gestionadas:** `PARADA_SEGURIDAD`, `PERDIDA_REFERENCIA`, `CLASIFICACION_INCIERTA`, `MATERIAL_FALTANTE`, `PICK_FALLIDO`, `BLOQUEO_TRANSFERENCIA`.
- **Marcadores 3D RViz2:** publica fixture, tubo y accesorios en `/visualization_marker_array`, emitiendo `Marker.DELETE` cuando una pieza desaparece de la escena.

---

### 3.3 `pincher_hmi`

Ejecutable registrado en `setup.py`: `hmi_gui`.

La interfaz (`hmi_gui.py`, PyQt6, tema oscuro `1340×800`) utiliza un hilo dedicado `Ros2SpinWorker(QThread)` que desacopla `rclpy.spin_once()` del bucle gráfico mediante señales Qt. Sus paneles principales son:
- **Cabecera global:** indicador de conexión a `pincher_controller`, reloj en tiempo real y etiqueta de estado FSM (`ESTADO: <COMMON> (<SUB>)`).
- **Tarjetas de línea común (`E1`–`E4`):** estado, propietario de zona, tiempo de ciclo y responsable de cada estación (destacando `E3` activa).
- **Visión artificial en directo y refuerzo RL:** visor escalado de `/vision/imagen_procesada`, selector de cámara (`Cam 0/1/2`, `Simulada`), selector de vista (`RGB Anotado`, `Máscara HSV`, `Split RGB+HSV`), botones `Fijar Fondo`, `Limpiar Fondo`, checkbox `Kalman 2D` (`KF:ON(n)`), `Reset Kalman`, `Capturar Evidencia`, sliders en vivo `HSV V_min` / `HSV S_max`, **barra RL** (`RL Activo`, `✓ Acierto (+1)`, `✗ Error/FP (-1)`, selector de clase + `Corregir`, telemetría `RL: N exp | R | w`) y resumen de detecciones + verificación.
- **Contadores y avance de lote:** tarjetas en tiempo real para codos/uniones/tees/tubos, totales de proceso, barra de progreso (`Estructuras terminadas: n / 10`) y tiempos `t_E3` / `t_Global`.
- **Modo, recetas y coordinación E3:** selectores de Modo (`E`/`C`) y Receta (`E2`, `E1`, `E3`, `C0`), semáforo de zona compartida, estado del Motoman MH6, checkboxes `Motoman MH6 Auto-OK` y `Acuse E4 Automático`, botones `Confirmar Tubo Motoman OK`, `Acuse Transferencia E4` y `Exportar CSV`.
- **Telemetría AX-12A, pinza, seguimiento y calibración en vivo:** barras de progreso de las 5 juntas (`/joint_states`, alineadas con límites anti-overload: `waist [-125°, 110°]`, `shoulder [-70°, 52°]`, `elbow [-110°, 115°]`), botones `Abrir (50°)` / `Agarrar (38°)` + slider manual `0°–50°`, lectura FK del TCP `(x, y, z, θ)`, checkbox `Offsets cero (Lab 5)`, `Torque ON` / `Torque OFF` (con confirmación de seguridad), fila de seguimiento visual (`Seguir Codo`, `Seguir Tubo`, `Detener Seg.`) y **barra de ajuste fino de offsets `(X, Y, Z)`** (`-X/+X/-Y/+Y/-Z/+Z` de `±0.5 cm` y `Guardar`).
- **Alarmas y eventos:** banner de alarmas activas, botón `Limpiar Alarmas` y tabla de registro de hasta 250 eventos con código de colores (`INFO`, `WARN`, `ALARM`, `ERROR`).
- **Barra inferior de operación:** `HOME`, `START AUTO`, `STOP`, `RESET / REARME`, `NEXT STEP (1 CICLO)`, `SCAN`, `RViz2 3D` (lanza `rviz2 -d pincher.rviz` sin duplicar `robot_state_publisher`) y `E-STOP`.

---

### 3.4 `pincher_moveit_config`

Configuración opcional de **MoveIt 2** alineada con `pincher_description/urdf/robot.xacro` (`robot name="filoberta"`):
- `phantomx_pincher.srdf`: define los grupos `arm` (cadena `link0 → gripper_bar`) y `gripper`, estados nombrados (`home`, `scan`, `recovery`, `open = 50°`, `grip_codo = 38°`) y matriz de colisiones deshabilitadas.
- `joint_limits.yaml`: límites en radianes equivalentes a `pvc_assembly.yaml` (`waist [-2.1817, 1.9199]`, `shoulder [-1.2217, 0.9076]`, `elbow [-1.9199, 2.0071]`, `wrist [-1.3963, 1.4312]`, `gripper ±0.9599`).
- `kinematics.yaml`: `KDLKinematicsPlugin` (`search_resolution: 0.005`, `timeout: 0.05`).
- `ompl_planning.yaml`: `RRTConnect` por defecto, más `BKPIECE`, `EST` y `PRM`.
- `moveit_controllers.yaml`: controladores `FollowJointTrajectory` (`arm_controller`, `gripper_controller`).
- `launch/moveit.launch.py`: lanza `move_group` y `rviz2_moveit`; si `moveit_configs_builder` no está instalado, emite un aviso limpio con el comando de instalación (`ros-lyrical-moveit`).

---

## 4. Interfaz ROS 2 (tópicos, servicios y comandos)

### Tópicos principales

| Tópico | Tipo | Publicador | Suscriptores | Descripción |
|---|---|---|---|---|
| `/vision/imagen_procesada` | `sensor_msgs/Image` | `pvc_vision_node` | `pincher_hmi` | Frame `bgr8` anotado (`rgb`, `mask` o `split`) con ROI, retícula, fixture y detecciones |
| `/vision/pvc_detections` | `std_msgs/String` (JSON) | `pvc_vision_node` | `pvc_assembly_node`, `pincher_hmi` | Telemetría de cámara, FPS, `white_base_world`, pistas Kalman, mejores detecciones (`pipe_world_dir`, `approach_align_err_deg`, `tcp_base_angle_deg`), `all_detections` y verificación |
| `/vision/codo_pvc`, `/vision/union_pvc`, `/vision/tee_pvc`, `/vision/tubo_pvc` | `geometry_msgs/PoseStamped` | `pvc_vision_node` | `pvc_assembly_node` | Pose 3D en metros (`frame_id: world`) de la mejor detección confirmada por clase |
| `/vision/*_pvc_cm` | `geometry_msgs/Point` | `pvc_vision_node` | Diagnóstico | Coordenadas `(x_cm, y_cm, z_cm)` por clase |
| `/vision/events` | `std_msgs/String` | `pvc_vision_node` | `pincher_hmi` | Eventos de cámara, cambio de modo, HSV, fondo, Kalman y snapshots |
| `/vision/command` | `std_msgs/String` | `pincher_hmi`, `pvc_assembly_node` | `pvc_vision_node` | Comandos en tiempo real al nodo de visión |
| `/pvc_assembly/command` | `std_msgs/String` | `pincher_hmi` / CLI | `pvc_assembly_node` | Comandos de operación, seguridad, seguimiento y coordinación |
| `/pvc_assembly/state` | `std_msgs/String` | `pvc_assembly_node` | `pincher_hmi` | Estado FSM en formato `<COMMON>:<SUB_STATE>` |
| `/pvc_assembly/status` | `std_msgs/String` | `pvc_assembly_node` | `pincher_hmi` | Mensajes de estado y alarmas legibles |
| `/line/station_states` | `std_msgs/String` (JSON) | `pvc_assembly_node` | `pincher_hmi` | Estado consolidado de las 4 estaciones, TCP FK, zona, contadores, seguimiento y alarmas |
| `/visualization_marker_array` | `visualization_msgs/MarkerArray` | `pvc_assembly_node` | `rviz2` | Marcadores 3D del fixture y piezas detectadas |
| `/pincher/command` | `sensor_msgs/JointState` | `pvc_assembly_node` | `pincher_controller` | Referencias articulares en radianes (`waist..gripper`) |
| `/pincher/profile_velocity` | `std_msgs/UInt32` | `pvc_assembly_node` | `pincher_controller` | Velocidad de perfil AX-12A (`moving_speed = 75`) |
| `/joint_states` | `sensor_msgs/JointState` | `pincher_controller` | `pvc_assembly_node`, `pincher_hmi`, `rviz2` | Posiciones articulares reales medidas en lazo cerrado |
| `/pincher/status` | `std_msgs/String` | `pincher_controller` | `pvc_assembly_node` | Estado reportado por `control_servo` |

### Servicios consumidos por `pvc_assembly_node`
- `/pincher/torque_enable` (`std_srvs/SetBool`): activa o desactiva torque en los servos AX-12A.
- `/pincher/software_stop` (`std_srvs/Trigger`): invocado al recibir `ESTOP`.
- `/pincher/home` (`std_srvs/Trigger`): cliente disponible hacia `pincher_controller`.

### Comandos aceptados en `/pvc_assembly/command`

| Categoría | Comandos |
|---|---|
| **Seguridad y torque** | `ESTOP`, `STOP`, `RESET`, `TORQUE_ON`, `TORQUE_OFF`, `CLEAR_ALARMS` |
| **Operación y poses** | `START` (ciclo automático), `STEP` / `NEXT_STEP` (1 ciclo), `HOME`, `SCAN` |
| **Pinza** | `GRIPPER_OPEN` (`50°`), `GRIPPER_GRIP` (`38°`), `GRIPPER_SET:<grados>` |
| **Seguimiento visual** | `TRACK_CODO`, `TRACK_TUBO`, `TRACK_START:<codo_pvc\|union_pvc\|tee_pvc\|tubo_pvc>`, `TRACK_STOP` |
| **Modo y recetas** | `MODE:E`, `MODE:C`, `RECIPE:C0`, `RECIPE:E1`, `RECIPE:E2`, `RECIPE:E3` |
| **Coordinación E3/E4** | `MOTOMAN_AUTO:1\|0`, `MOTOMAN_CONFIRM`, `TRANSFER_AUTO:1\|0`, `TRANSFER_ACK` |
| **Calibración de offsets** | `OFFSET_NUDGE:dx,dy,dz`, `OFFSET_SET:dx,dy,dz`, `OFFSET_SAVE`, `OFFSET_RESET` |
| **Control y métricas** | `USE_OFFSET:1\|0`, `INTERP:quintica\|cubica\|lineal`, `EXPORT_METRICS` |

### Comandos aceptados en `/vision/command`

| Comando | Efecto |
|---|---|
| `VIEW:RGB` / `VIEW:MASK` / `VIEW:SPLIT` | Cambia la composición publicada en `/vision/imagen_procesada` |
| `CAM:0` / `CAM:1` / `CAM:/dev/video0` / `CAM:SIM` | Cambia la fuente de cámara en caliente y reinicia Kalman |
| `HSV:hmin,smin,vmin,hmax,smax,vmax` | Actualiza umbrales HSV en vivo (6 enteros) |
| `CAPTURE_BG` / `CLEAR_BG` | Fija o limpia la imagen de fondo vacío para resta LAB |
| `KALMAN:1` / `KALMAN:0` / `KALMAN_RESET` | Activa, desactiva o reinicia las pistas del Filtro de Kalman 2D |
| `RECIPE:<C0\|E1\|E2\|E3>` | Sincroniza la receta activa usada por `verify_assembly_scene` |
| `SHOW_WINDOW:1\|0` | Abre o cierra la ventana local OpenCV (`Vision_PVC_En_Directo`) |
| `RL:1` / `RL:0` / `RL_BANDIT:1\|0` | Activa o desactiva el clasificador RL en línea o el Bandit HSV UCB1 |
| `RL_REWARD:<valor>[:<clase>]` | Aplica refuerzo escalar (`+1.0` acierto / `-1.0` falso positivo) con *replay* y guardado JSON |
| `RL_CORRECT:[<origen>:]<clase_real>` | Corrección supervisada directa hacia `codo_pvc`, `union_pvc`, `tee_pvc`, `tubo_pvc` o `fondo_fp` |
| `RL_RESET` | Reinicia pesos, estadísticas y buffer de experiencia del modelo RL |
| `SNAPSHOT` / `SNAPSHOT:<etiqueta>` | Guarda `*_cruda.jpg`, `*_anotada.jpg` y `*_meta.json` en `evidence_dir` |

---

## 5. Parámetros y calibración física

### Convención de ejes y homografía (`src/pincher_vision/config/pvc_vision.yaml`)
Con la base del PhantomX Pincher ubicada en la parte superior de la imagen apuntando hacia abajo:
- **`px_center_u: 280.0`**, **`px_center_v: 205.0`**, **`auto_center_roi: false`**: origen fijo centrado sobre la zona de trabajo para evitar deriva al entrar el brazo.
- **`homography_r_px: 130.0`**, **`homography_r_cm: 6.5`**: escala nominal de `0.05 cm/px` (`20 px/cm`) centrada en **`world_center_x_cm: 14.5`**, **`world_center_y_cm: 0.0`**.
- **Signos de ejes calibrados (`scale_x_gain: 1.0`, `scale_y_gain: 1.0`):**
  - `+v` (hacia abajo en imagen) $\rightarrow$ **`+X`** (alejarse de la base).
  - `+u` (hacia la derecha / caja roja) $\rightarrow$ **`+Y`** (`waist > 0°`).
  - `-u` (hacia la izquierda / caja amarilla) $\rightarrow$ **`-Y`** (`waist < 0°`).

### Parámetros clave de ensamble y seguridad (`src/pincher_pvc_assembly/config/pvc_assembly.yaml`)

| Parámetro | Valor actual | Descripción |
|---|---|---|
| `L1_m`, `L2_m`, `L3_m`, `L4_m` | `0.137, 0.105, 0.105, 0.108` | Longitudes cinemáticas medidas del AX-12A (en metros) |
| `limits_*_deg` | `[-125,110]`, `[-70,52]`, `[-110,115]`, `[-80,82]`, `[-55,55]` | Límites articulares seguros anti-overload (`shoulder ≤ 52°`) |
| `offsets_cero_deg` | `[0.12, 0.14, 0.20, -0.32, 0.25]` | Corrección de cero calibrada (Lab 5) |
| `approach_strategy` / `ik_elbow_mode` / `preferred_pitch_deg` | `"top_down"` / `"arriba"` / `-85.0°` | Aproximación vertical limpia por arriba (rango pitch `[-90°, -40°]`) |
| `profile_velocity` / `motion_duration_sec` | `75` / `2.0 s` | Movimiento suave sin picos de corriente en AX-12A ID 2 |
| `adaptive_z_lift_max_cm` / `safe_radius_*_cm` | `1.5 cm` / `[9.0, 24.0] cm` | Elevación adaptativa acotada en borde y radio seguro |
| `gripper_open_deg` / `gripper_grip_deg` | `50.0°` / `38.0°` | Apertura y agarre confirmados para PVC 1/2" |
| `pose_home_deg` / `pose_scan_deg` / `pose_recovery_deg` | `[0,0,0,0,50]`, `[0,-55,100,45,50]`, `[0,-30,75,40,50]` | Poses articulares seguras |
| `z_codo_approach_cm` / `z_codo_pick_cm` / `z_lift_cm` | `13.5` / `5.5` / `14.0 cm` | Alturas operativas de recogida por arriba (`Z = 0` en base) |
| `z_tubo_approach_cm` / `z_tubo_insert_cm` / `z_retract_cm` | `14.5` / `7.5` / `14.5 cm` | Alturas operativas de traslado, inserción y retirada |
| `use_zone_pick_heights` / `use_two_zone_z_floor` | `false` / `true` | Alturas por arriba activas; piso rígido Z de 2 zonas siempre activo |
| `z_min_colored_boxes_cm` / `z_min_white_base_cm` | `-2.0 cm (-20 mm)` / `-7.0 cm (-70 mm)` | Límite rígido mínimo Z respecto a la base (fondos de colores vs fondo blanco) |
| `white_base_center_cm` / `white_base_radius_cm` / `white_base_safety_margin_cm` | `[12.7, -0.2]` / `5.1 cm` / `0.8 cm` | Geometría inicial del fondo blanco (actualizada en vivo por visión) |
| `z_track_cm` / `track_deadband_cm` / `track_max_step_deg` / `track_rate_hz` | `14.0 cm` / `0.6 cm` / `4.0°` / `12.5 Hz` | Parámetros del seguimiento visual continuo |
| `fixture_tubo_cm` / `transfer_out_cm` | `[14.5, 5.5]` / `[14.5, 5.5]` | Coordenadas de fixture MH6 y salida Modo C |
| `offset_x_cm` / `offset_y_cm` / `offset_z_cm` | `1.5` / `1.5` / `0.0 cm` | Offsets en vivo (persistidos en `evidencias/calibracion_offsets.json`) |
| `detection_timeout_sec` / `batch_target` | `1.2 s` / `10` | Caducidad de detecciones y meta de lote |

---

## 6. Requisitos y compilación para funcionamiento del sistema

Con la informacion dada en secciones anteriores ya se tiene una base para el paso a la activacion del robot.

### Dependencias
- **ROS 2 Lyrical Luth** (`/opt/ros/lyrical/setup.bash`) en Ubuntu 26.04 en WSL 2.
- Underlay compilado en `~/ros2_lyrical/phantom_ws` (`pincher_control` y `pincher_description`).
- Paquetes Python/ROS: `rclpy`, `cv_bridge`, `opencv-python`, `numpy`, `PyQt6`, `pytest` (opcionales: `ultralytics` para YOLOv8 y `ros-lyrical-moveit` para MoveIt 2).

### Compilación en WSL2 / Ubuntu 26.04

```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
cd ~/ros2_lyrical/phantom_pvc_ws
colcon build --symlink-install
source install/local_setup.bash
```

---

## 7. Implementacion fisica

> **Importante — Por qué el launch sin argumentos corre solo en simulación:** `pvc_assembly_system.launch.py` tiene `use_hardware:=false` por defecto. Si lo lanzas sin argumentos, `control_servo` no abre el puerto serial ni envía `Torque Enable = 1` a los AX-12A físicos. Para operar el robot real debes pasar explícitamente **`use_hardware:=true`** y usar `local_setup.bash` en los dos workspaces para respetar el orden del overlay.

> **Advertencia de seguridad (hardware físico):** energiza la fuente de **12 V** del PhantomX Pincher antes de lanzar el sistema, despeja el área de trabajo y ten a mano el botón **E-STOP** (o el interruptor de 12 V). Al cerrar `control_servo` (`Ctrl+C` o `pkill`), `disable_torque_on_shutdown: true` desactiva el torque: **sostén el brazo** (o llévalo primero a `HOME`) para evitar que caiga sobre la mesa.

### 7.1 Verificación previa de dispositivos y limpieza de procesos
Antes de arrancar en vivo, comprueba que WSL2/Linux vea el adaptador Dynamixel, la cámara y que no haya procesos duplicados:
```bash
# 1. Verificar puertos seriales, cámara y permisos (grupos dialout y video)
ls -la /dev/ttyDXL /dev/ttyUSB* /dev/ttyACM* /dev/video* 2>/dev/null || true
id

# 2. Verificar que no existan instancias previas corriendo
pgrep -af "control_servo|pvc_vision_node|pvc_assembly_node|hmi_gui" || true

# 3. Detener procesos anteriores (sujeta el brazo físico antes si estaba con torque ON)
pkill -f "control_servo|pvc_vision_node|pvc_assembly_node|hmi_gui" || true
```

### 7.2 Opción 1 — Prueba EN VIVO: Robot físico AX-12A + Cámara Linux V4L2 (`/dev/video0`) + HMI + RViz2
```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
source ~/ros2_lyrical/phantom_pvc_ws/install/local_setup.bash
ros2 launch pincher_pvc_assembly pvc_assembly_system.launch.py \
  use_hardware:=true \
  motor_model:=ax12a \
  port:=/dev/ttyDXL \
  camera_device:=/dev/video0 \
  use_windows_bridge:=false \
  detector_mode:=opencv \
  start_rviz:=true \
  start_hmi:=true
```
- Si tu adaptador U2D2 no tiene enlace udev `/dev/ttyDXL`, cambia `port:=/dev/ttyDXL` por **`port:=/dev/ttyUSB0`**.
- Si quieres usar el robot físico con la cámara directa de Windows (sin `usbipd` para video), usa **`camera_device:=0 use_windows_bridge:=true`**.
- Si prefieres no abrir RViz2 (menor carga gráfica), cambia **`start_rviz:=false`**.

#### Protocolo recomendado de verificación en vivo
1. **Confirmar conexión y torque en terminal:** debe imprimirse `Comunicación DYNAMIXEL inicializada correctamente.` (activa `Torque Enable = 1` en los IDs `[1, 2, 3, 4, 5]`). Si aparece error de inicialización, revisa alimentación de 12 V, cableado de los 5 servos y enlace USB.
2. **Confirmar en la HMI:** el indicador superior debe aparecer en verde (**`CONTROLADOR: CONECTADO`**), la cámara debe mostrar **`KF:ON(...)`** y las barras de `/joint_states` deben reflejar las lecturas reales de los AX-12A.
3. **Secuencia segura de prueba:**
   1. Pulsa **`SCAN`** para llevar el brazo a la pose elevada segura (`[0, -55, 100, 45, 50]°`).
   2. Coloca un codo PVC en escena y pulsa **`Seguir Codo`** (mantiene altura segura `Z = 14.0 cm`). Verifica que el brazo gira hacia la caja roja (`+Y`) y la amarilla (`-Y`) correctamente, y pulsa **`Detener Seg.`**.
   3. Ejecuta **`NEXT STEP (1 CICLO)`** para validar un ciclo completo antes de activar **`START AUTO`**.

### 7.3 Opción 2 — Simulación de robot + Cámara real (V4L2 o puente Windows → WSL2) + HMI
Con cámara en `/dev/video0` (Linux/`usbipd`):
```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
source ~/ros2_lyrical/phantom_pvc_ws/install/local_setup.bash
ros2 launch pincher_pvc_assembly pvc_assembly_system.launch.py \
  use_hardware:=false \
  camera_device:=/dev/video0 \
  use_windows_bridge:=false \
  detector_mode:=opencv \
  start_rviz:=true \
  start_hmi:=true
```
Con webcam directa de Windows vía `WindowsCameraBridge` (sin `usbipd` ni firewall):
```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
source ~/ros2_lyrical/phantom_pvc_ws/install/local_setup.bash
ros2 launch pincher_pvc_assembly pvc_assembly_system.launch.py \
  use_hardware:=false \
  camera_device:=0 \
  use_windows_bridge:=true \
  detector_mode:=opencv \
  start_rviz:=true \
  start_hmi:=true
```

### 7.4 Opción 3 — Modo 100 % simulado (sin robot ni cámara física)
```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
source ~/ros2_lyrical/phantom_pvc_ws/install/local_setup.bash
ros2 launch pincher_pvc_assembly pvc_assembly_system.launch.py \
  use_hardware:=false \
  use_simulated_camera:=true \
  detector_mode:=opencv \
  start_rviz:=true \
  start_hmi:=true
```

### 7.5 Comandos rápidos de operación y diagnóstico por terminal
Con el sistema en ejecución, puedes enviar comandos desde una segunda terminal (tras cargar los `source`):
```bash
# Seleccionar receta (C0, E1 Unión, E2 Codo 90°, E3 Tee)
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'RECIPE:E2'}" --once

# Poses seguras, 1 ciclo (STEP), ciclo automático (START) y parada (STOP)
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'SCAN'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'HOME'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'STEP'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'START'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'STOP'}" --once

# Seguimiento visual seguro (Z = 14 cm) con Filtro de Kalman
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'TRACK_CODO'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'TRACK_TUBO'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'TRACK_STOP'}" --once

# Parada de emergencia, rearme y control directo de torque
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'ESTOP'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'RESET'}" --once
ros2 service call /pincher/torque_enable std_srvs/srv/SetBool "{data: true}"

# Control de visión en vivo (vista, cámara, Kalman y captura de evidencia)
ros2 topic pub /vision/command std_msgs/msg/String "{data: 'VIEW:SPLIT'}" --once
ros2 topic pub /vision/command std_msgs/msg/String "{data: 'CAM:0'}" --once
ros2 topic pub /vision/command std_msgs/msg/String "{data: 'KALMAN:1'}" --once
ros2 topic pub /vision/command std_msgs/msg/String "{data: 'KALMAN_RESET'}" --once
ros2 topic pub /vision/command std_msgs/msg/String "{data: 'SNAPSHOT:prueba_live'}" --once

# Inspección rápida de telemetría en vivo
ros2 topic echo /joint_states --once
ros2 topic echo /pincher/status --once
ros2 topic echo /pvc_assembly/state --once
```

### 7.6 Lanzamientos auxiliares y utilidades CLI
- **Conectar a un `pincher_controller` ya abierto aparte:** añade `start_controller:=false`.
- **Solo nodo de visión:** `ros2 launch pincher_vision pvc_vision.launch.py camera_device:=/dev/video0 use_windows_bridge:=false`
- **Solo HMI:** `ros2 launch pincher_hmi hmi.launch.py` (o con todo el sistema usando `standalone:=true`).
- **MoveIt 2 opcional:** `ros2 launch pincher_moveit_config moveit.launch.py`
- **Inyectar poses de prueba manualmente:**
  ```bash
  ros2 run pincher_pvc_assembly pvc_test_publisher --codo-x 13.5 --codo-y -5.0 --tubo-x 14.5 --tubo-y 5.5 --count 10
  ```

### 7.7 Argumentos de `pvc_assembly_system.launch.py`

| Argumento | Valor por defecto | Descripción |
|---|---|---|
| `start_controller` | `true` | Lanza `pincher_control/pincher_system.launch.py` |
| `use_hardware` | `false` | `true` para AX-12A reales; `false` para simulación |
| `motor_model` | `ax12a` | Perfil de motor (`ax12a` / `xl430`) |
| `port` / `baudrate` | `/dev/ttyDXL` / `1000000` | Puerto serial y velocidad Dynamixel |
| `use_meshes` / `start_rviz` / `start_hmi` | `true` / `true` / `true` | Mallas STL, RViz2 y ventana PyQt6 |
| `camera_device` | `/dev/video0` | Ruta `/dev/video*`, índice Windows o URL RTSP/HTTP |
| `detector_mode` / `model_path` | `auto` / `""` | `auto`, `opencv` o `yolo` + ruta `.pt` |
| `use_simulated_camera` / `use_windows_bridge` | `false` / `false` | Cámara sintética o puente Windows → WSL2 |
| `show_vision_window` | `false` | Ventana OpenCV adicional fuera de la HMI |
| `assembly_params_file` | `config/pvc_assembly.yaml` | Archivo de parámetros de `pvc_assembly_node` |
| `auto_cycle` / `default_mode` / `default_recipe` | `false` / `E` / `E2` | Arranque automático, modo y receta inicial |

---

## 8. Pruebas automatizadas (`pytest`)

El workspace incluye **35 pruebas unitarias** (`35 passed`) que cubren visión, ajuste ortogonal en L del codo, memoria de base blanca bajo oclusión, aprendizaje por refuerzo sostenido (RL + Bandit UCB1), Filtro de Kalman 2D, cinemática `TOP_DOWN` con `HOVER_PICK`, límites anti-overload y piso rígido en Z (`-20 mm` fondos de colores / `-70 mm` fondo blanco):

```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
source ~/ros2_lyrical/phantom_pvc_ws/install/local_setup.bash
cd ~/ros2_lyrical/phantom_pvc_ws
pytest -v src/pincher_vision/test src/pincher_pvc_assembly/test
```

Cobertura actual:
- `src/pincher_vision/test/test_kalman_tracker.py` (**4 pruebas**): reducción de jitter >45 %, rechazo de falsos positivos fugaces + *coasting* + expiración, continuidad de `yaw_deg` en $\pm 180^\circ$ y seguimiento de blanco móvil.
- `src/pincher_vision/test/test_pvc_detector.py` (**18 pruebas**): homografía ida/vuelta, 4 clases PVC, exclusión de base blanca/pinza, codo sobre base blanca y tocando borde, resta de fondo LAB, tubos rectos/diagonales, extensión sobre base blanca sin falsos codos, aliases YOLO, `use_separate_hsv`, base blanca ocluida con memoria previa (`_recover_known_white_bases`), sentido favorable del codo ($\le 45^\circ$), agarre paralelo + vector `pipe_world_dir` y ajuste ortogonal real en L (`_fit_true_l_elbow_legs`) sobre codos rotados.
- `src/pincher_vision/test/test_online_rl_learner.py` (**3 pruebas**): rechazo de falsos positivos repetidos mediante recompensa negativa (`fondo_fp`), corrección supervisada + persistencia JSON entre sesiones y convergencia del Bandit UCB1 sobre perfiles HSV.
- `src/pincher_pvc_assembly/test/test_pvc_kinematics.py` (**10 pruebas**): precisión FK/IK ($< 1.5\text{ mm}$), clasificación de codo y `OFFSETS_CERO`, límites anti-overload (`shoulder ≤ 52°`), poses nombradas, interpoladores, validación de trayectorias + `limitar_paso_articular`, `evaluar_verificacion_destino`, cobertura `TOP_DOWN` de todos los puntos reales sin overload, piso rígido de dos zonas (`-20 mm` fondos de colores vs `-70 mm` fondo blanco) y prioridad vertical + deriva lateral `< 0.8 cm` en `hover_pick → pick`.

---

## 9. Evidencias y métricas generadas

Al ejecutar ciclos o pulsar **`Capturar Evidencia`** / **`Exportar CSV`**, se guardan automáticamente en `evidencias/`:
- **Evidencias visuales:** `vision_<YYYYMMDD_HHMMSS>_<tag>_cruda.jpg`, `*_anotada.jpg` y `*_meta.json`.
- **Histórico de ciclos (`metricas_estacion3.csv`):** `ciclo`, `timestamp`, `modo`, `receta`, `pieza_objetivo`, `origen_tubo`, `part_x_cm`, `part_y_cm`, `dest_x_cm`, `dest_y_cm`, `pick_ok`, `montaje_ok`, `verificacion`, `desviacion_cm`, `tiempo_ciclo_e3_s`, `tiempo_ciclo_global_s`, `observacion`.
- **Resumen del Cuadro 3 (`resumen_estacion3.json`):** `exactitud_clasificacion_pct`, `exito_recogida_colocacion_pct`, `exito_transferencia_pct`, `exito_montaje_aceptacion_pct`, `tiempo_ciclo_promedio_e3_s`, `tiempo_ciclo_promedio_global_s`, `consistencia_geometrica_desv_cm`, `paradas_registradas`, `causas_parada`, `intervenciones_manuales`, `tiempo_espera_total_s` y contadores detallados.

---

## 10. Solución de problemas frecuentes

- **Al lanzar `pvc_assembly_system.launch.py` solo corre la simulación y los servos reales quedan con torque OFF:** por defecto `use_hardware:=false`. Relanza pasando `use_hardware:=true motor_model:=ax12a port:=/dev/ttyDXL` (o `/dev/ttyUSB0`), asegúrate de cargar `local_setup.bash` en ambos workspaces y verifica en terminal el mensaje `Comunicación DYNAMIXEL inicializada correctamente.` (si falla, revisa la alimentación de 12 V, los cables de los 5 AX-12A y que el puerto exista con `ls -la /dev/ttyDXL /dev/ttyUSB*`).
- **Movimientos erráticos o duplicidad de lectura en `/joint_states`:** comprueba con `pgrep -af "control_servo|pvc_vision_node|pvc_assembly_node|hmi_gui"` que solo exista **una** instancia de `control_servo`. Si lanzas el controlador en otra terminal, usa `start_controller:=false`.
- **El robot no gira hacia el lado esperado de la cámara:** valida primero con **`Seguir Codo`** a `Z = 14 cm`. Confirma en `pvc_vision.yaml` que `auto_center_roi: false`, `scale_y_gain: 1.0` (`+u → +Y` hacia la derecha/caja roja) y `scale_x_gain: 1.0` (`+v → +X` hacia abajo). Para ajustes finos de `1–2 cm`, calibra `offset_x_cm` y `offset_y_cm` en `pvc_assembly.yaml`.
- **Frames partidos/en negro sobre `/dev/video0` en WSL2 (`usbipd`):** el nodo detecta frames truncados y alterna `MJPG ↔ YUYV` automáticamente; si la congestión USB/IP persiste, cambia a `use_windows_bridge:=true camera_device:=0`.
- **Alarma `PERDIDA_REFERENCIA` al mover:** revisa que el torque esté en **`ON`**, que no haya obstrucción mecánica y que la lectura inicial de las juntas esté dentro de los límites seguros (si excede $> 4^\circ$, usa `Torque OFF`, recoloca el brazo manualmente y pulsa `RESET`).
- **Desfase fijo entre la cámara y la punta física de la pinza (error sistemático respecto al objetivo):**
  - La homografía actual usa parámetros nominales (`px_center_u = 280`, `20 px/cm`) que pueden diferir de la proyección real de la cámara (en pruebas reales el eje del brazo en `SCAN` se ha medido en `u ≈ 292–304 px`, y la diferencia de `50 mm` entre fondos de colores en `-20 mm` y el fondo blanco en `-70 mm` introduce paralaje radial).
  - Para calibrar con precisión física real: mide 4 puntos de correspondencia `(u, v) ↔ (X_cm, Y_cm)` con el TCP del robot (usando `Torque OFF` y la lectura `TCP (Lab 5)` en la HMI) y verifica la altura real de agarre `z_codo_pick_cm` (respetando siempre el límite de seguridad `-20 mm` en fondos de colores y `-70 mm` en fondo blanco).

## 11. Demostracion

Siguiendo los pasos y entrenamiento demostrados en las secciones anteriores se logro llevar al manipulador a un punto de funcionalidad cercano al ideal para el encaje, llevando el tubo y el manipulador a posiciones cercanas e incluso conectando ambas partes a pesar de la dificultad creada accidentalmente por no tener el tubo de PVC en una posición constante, dichos resultados aparecen en el siguiente video.

Link: Aca esta la version final: # Proyecto Final Robotica 2026-2: Ensamblaje

## Introduccion.

El culmen de los conocimientos recibidos en esta clase implica tomar los robots disponibles para esta clase y desarrollar soluciones para problemas prácticos que requieran trabajo coordinado entre varias maquinas, o al menos la suposición del mismo, en este caso dicha tarea es el ensamblaje de componentes para crear un conjunto mas grande y de mayor utilidad practica Dentro de esta operación, el PhantomX Pincher X100 cumple la función de tomar y presentar codos de PVC para tuberias de 1/2 pugada, para ensamblarlos con un segmento de dichas tuberias.

La participación del Phantom  busca proporcionar una sujeción estable y una referencia de posicionamiento para facilitar el acoplamiento de los componentes. Su operación debe coordinarse con el Motoman MH6, respetando las condiciones de seguridad y las autorizaciones de movimiento de la estación.

## 2. Objetivo y alcance del PhantomX Pincher X100

El PhantomX Pincher X100 funciona como un manipulador auxiliar de sujeción y posicionamiento dentro de la estación de ensamblaje. Sus responsabilidades principales son:

1. Recibir los componentes preparados y orientados en la etapa anterior.
2. Sujetar la conexión de PVC mediante su pinza.
3. Trasladar y presentar la pieza en el útil mecánico de ensamblaje.
4. Mantener el componente en la posición de referencia establecida.
5. Acercarce y corresponder la fuerza de insercion hasta que el tubo y union esten ensamblados.
6. Retirarse de la zona de inserción o garantizar una separación segura antes de habilitar el movimiento del Motoman MH6.

**Restricción mecánica fundamental:** el Pincher no debe soportar directamente la fuerza principal de inserción. Esta carga debe ser absorbida por el encaje o algo mas que disipe la fuerza para evitar daños al manipulador por exceso de torque o esfuerzos para actuadores y/o estructura.

## 3. Arquitectura del sistema

Dentro del entorno creado por WSL este workspace actua como un overlay sobre `~/ros2_lyrical/phantom_ws` (underlay base que provee `pincher_control` con `control_servo.py`, `dynamixel_profiles.py`, `ax12a.yaml` y `pincher_system.launch.py`, además de `pincher_description` con `robot.xacro`, mallas STL y `pincher.rviz`), permitiendo el uso de piezas de software que ya han demostrado su presicion y utilidad previamente, la organizacion resultante se puede ver en este diagrama de flujo:

```mermaid
flowchart LR
    CAM["Cámara Live\n(V4L2 / WinBridge / RTSP / Sim)"] --> VIS["pvc_vision_node\n(OpenCV/YOLO + CLAHE + RL Sostenido + Kalman 2D)"]
    VIS -->|"/vision/codo_pvc, union_pvc, tee_pvc, tubo_pvc\n/vision/pvc_detections (JSON + white_base_world + rl_stats)"| ASM["pvc_assembly_node\n(IK 4-DOF TOP_DOWN + Piso Z -20/-70 mm + FSM + Track)"]
    VIS -->|"/vision/imagen_procesada\n/vision/pvc_detections\n/vision/events"| HMI["hmi_gui (PyQt6)\n(HMI Común E1–E4 + Barra RL)"]
    HMI -->|"/vision/command (HSV, RL_REWARD, RL_CORRECT)"| VIS
    HMI -->|"/pvc_assembly/command"| ASM
    ASM -->|"/vision/command\n(RECIPE, KALMAN_RESET, SNAPSHOT, RL_REWARD)"| VIS
    ASM -->|"/line/station_states\n/pvc_assembly/state, status"| HMI
    ASM -->|"/pincher/command\n/pincher/profile_velocity\nServicios: torque, stop, home"| CTRL["pincher_controller\n(control_servo.py — AX-12A / Sim)"]
    CTRL -->|"/joint_states\n/pincher/status"| ASM
    CTRL -->|"/joint_states"| HMI
    ASM -->|"/visualization_marker_array"| RVIZ["RViz2 3D"]
    CTRL -->|"/joint_states"| RVIZ
```

---

## 2. Estructura del workspace

Este workspace reúne los archivos de configuración, lanzamiento, pruebas automatizadas y evidencias experimentales, permitiendo mantener una organización modular, facilitar la integración de los subsistemas y documentar los resultados de la estación em tiempo real, enviando los datos al computador para su visualización directa.

```text
ros2_lyrical/
├── phantom_ws/                                # Underlay base (hardware AX-12A y descripción URDF/RViz2)
│   └── src/
│       ├── pincher_control/                   # control_servo.py, dynamixel_profiles.py, ax12a.yaml, pincher_system.launch.py
│       └── pincher_description/               # urdf/robot.xacro (filoberta), rviz/pincher.rviz, mallas STL
│
└── phantom_pvc_ws/                            # Overlay principal de Estación 3 (Visión + Ensamble + HMI + MoveIt 2)
    ├── README.md
    ├── evidencias/                            # Snapshots (cruda/anotada/meta JSON) y métricas Cuadro 3 (CSV/JSON)
    └── src/
        ├── pincher_vision/                    # Visión artificial PVC 1/2", homografía, agarre paralelo y Kalman 2D
        │   ├── config/pvc_vision.yaml         # Calibración cámara, homografía, HSV, base blanca y parámetros Kalman
        │   ├── launch/pvc_vision.launch.py    # Launch independiente del nodo de visión
        │   ├── pincher_vision/
        │   │   ├── pvc_detector.py            # HomographyMapper, OpenCV 4 clases, CLAHE, memoria base blanca y agarre paralelo
        │   │   ├── online_rl_learner.py       # Refuerzo sostenido (12D features, REINFORCE + Replay + Bandit HSV UCB1)
        │   │   ├── kalman_tracker.py          # KalmanPoint2D (forma Joseph) y PvcKalmanTracker multi-pieza
        │   │   ├── windows_camera_bridge.py   # Puente binario JPEG Windows -> WSL2 sin firewall (cabecera FJPG)
        │   │   ├── pvc_vision_node.py         # Nodo ROS 2 de visión, white_base_world, RL en línea y /vision/command
        │   │   └── pxp_yolo_node.py           # Alias compatible para arrancar PvcVisionNode en modo YOLO
        │   └── test/
        │       ├── test_pvc_detector.py       # 18 pruebas: homografía, 4 clases, base blanca ocluida, ajuste en L real y tubo
        │       ├── test_online_rl_learner.py  # 3 pruebas: rechazo de falsos positivos por castigo, corrección/JSON y Bandit UCB1
        │       └── test_kalman_tracker.py     # 4 pruebas: jitter, rechazo de outliers, coasting y yaw ±180°
        │
        ├── pincher_pvc_assembly/              # Cinemática 4-DOF TOP_DOWN, piso Z -20/-70 mm, HOVER_PICK/LIFT, FSM E3 y tracking
        │   ├── config/pvc_assembly.yaml       # Geometría, límites, offsets Lab 5 y XYZ, piso Z 2-zonas, alturas y recetas
        │   ├── launch/pvc_assembly_system.launch.py # Launch maestro (control + visión + ensamble + HMI + RViz2)
        │   ├── pincher_pvc_assembly/
        │   │   ├── pvc_kinematics.py          # FK/IK 4-DOF vertical por arriba, ZFloorZoneMap (-20/-70 mm) y validación
        │   │   ├── pvc_assembly_node.py       # FSM E3, HOVER_PICK/LIFT, offsets XYZ persistentes, tracking, handshake E4 y CSV
        │   │   └── pvc_test_publisher.py      # Utilidad CLI para inyectar poses sintéticas PVC en /vision/*
        │   └── test/
        │       └── test_pvc_kinematics.py     # 10 pruebas: IK/FK, anti-overload, TOP_DOWN, HOVER_PICK y piso Z -20/-70 mm
        │
        ├── pincher_hmi/                       # Interfaz HMI industrial en PyQt6
        │   ├── launch/hmi.launch.py           # Lanzamiento solo HMI o modo completo (standalone:=true)
        │   └── pincher_hmi/
        │       └── hmi_gui.py                 # PincherHmiNode, Ros2SpinWorker y ventana PincherPvcHmiWindow
        │
        └── pincher_moveit_config/             # Configuración opcional MoveIt 2 alineada con robot.xacro (filoberta)
            ├── config/
            │   ├── phantomx_pincher.srdf      # Grupos arm/gripper, estados nombrados y colisiones adyacentes
            │   ├── joint_limits.yaml          # Límites articulares en radianes, velocidad y aceleración
            │   ├── kinematics.yaml            # KDLKinematicsPlugin para el grupo arm
            │   ├── moveit_controllers.yaml    # FollowJointTrajectory (arm_controller y gripper_controller)
            │   └── ompl_planning.yaml         # Planificadores RRTConnect, BKPIECE, EST y PRM
            └── launch/moveit.launch.py        # Lanzador MoveGroup + RViz2 (con aviso si MoveIt 2 no está instalado)
```

---

## 3. Documentación por paquete

A continuacion se describen los paquetes que conforman el software utilizado para esta parte de la etapa 3, explicando sus principales funcionalidades, componentes y responsabilidades dentro del sistema. Se presenta el funcionamiento de los módulos de visión artificial, cinemática y coordinación del ensamble, interfaz HMI y configuración opcional de MoveIt 2, destacando cómo se integran para realizar la detección y clasificación de piezas PVC, controlar los movimientos del PhantomX Pincher, ejecutar las secuencias de ensamble y supervisar el proceso mediante herramientas de visualización, seguridad y registro de evidencias.

### 3.1 `pincher_vision`

Ejecutables registrados en `setup.py`: `pvc_vision_node`, `pxp_yolo_node`.

#### Adquisición de video (`pvc_vision_node.py` y `windows_camera_bridge.py`)
El nodo intenta abrir fuentes de video siguiendo esta cadena de prioridad automática:
1. **Stream de red** si `camera_device` inicia con `http://`, `https://` o `rtsp://`.
2. **Dispositivo Linux V4L2 (`/dev/video*`)** nativo o vía `usbipd-win`: configura `BUFFERSIZE=2`, prueba `MJPG @ 15 FPS` y `YUYV @ 10 FPS`, y monitoriza frames corruptos/truncados (`_is_frame_truncated`). Si detecta 10 frames truncados consecutivos por congestión USB/IP, reabre automáticamente alternando el códec `MJPG ↔ YUYV`.
3. **Puente automático Windows → WSL2 (`WindowsCameraBridge`)** si `use_windows_bridge:=true`: localiza un `python.exe` de Windows con OpenCV instalado (`find_windows_python_with_cv2`) y recibe un flujo JPEG por `stdout` binario enmarcado con `b'FJPG' + uint32_be(len) + jpeg_bytes`, sin abrir puertos ni reglas de firewall.
4. **Cámara sintética (`SIM-CAM`)** como respaldo (`generate_synthetic_pvc_frame`), capaz de renderizar simultáneamente codo, unión, tee y tubo dentro del ROI.

#### Pipeline de detección, punto de agarre y clasificación (`pvc_detector.py`)
- **Clases soportadas:** `codo_pvc`, `union_pvc`, `tee_pvc`, `tubo_pvc` y `incierta`. Cada `PvcDetection` incluye además los campos geométricos `approach_align_err_deg`, `tcp_base_angle_deg` y `pipe_world_dir`.
- **Modos de detección:** `auto` (usa YOLOv8 si `ultralytics` está disponible y `model_path` apunta a un `.pt` válido; de lo contrario usa OpenCV), `yolo` u `opencv`.
- **Homografía planar (`HomographyMapper`):** construye la matriz proyectiva $H$ con 4 puntos cardinales en torno a `(px_center_u, px_center_v)` y aplica filtrado circular por ROI (`roi_radius_px`).
- **Exclusión de base blanca y detección sobre disco blanco:**
  - `_fit_white_base_circle()` ajusta el disco blanco de fondo combinando `HoughCircles`, refinamiento por mínimos cuadrados de Kåsa y puntaje por área blanca neta, soportando incluso bases parcialmente ocluidas por el brazo (`min_fill` adaptable hasta `0.44` cuando la cobertura angular `cov >= 14` y `in_pts >= 150`).
  - Descarta medias lunas residuales del perímetro (*rim slivers*) y objetos grisáceos/dedos de pinza (`_passes_pvc_whiteness`: `min_pvc_mean_v = 190`, `max_pvc_mean_s = 50`).
  - `_recover_known_white_bases()` mantiene la exclusión del disco blanco usando memoria previa cuando el brazo negro del robot ocluye más de la mitad del disco (evita falsos positivos de `codo_pvc`/`tee_pvc` sobre medias lunas descubiertas).
  - `_extract_pieces_on_white_base()` aplica **CLAHE** sobre el canal $L$ (espacio LAB) antes de Canny para mejorar contraste sobre el disco blanco, enmascara intrusiones oscuras (`V < 115`) conectadas al borde del disco (brazo negro/sombras), rechaza invasiones amplias de borde (`rim_hits > 140`) y exige blancura PVC (`S <= 42`, `V >= 135`) junto al borde interno.
  - Modo opcional con **fondo de referencia fijo** (`CAPTURE_BG` / `CLEAR_BG`) mediante diferencia en espacio LAB (`bg_diff_threshold = 24.0`) combinada con la máscara HSV.
  - `pvc_vision_node.py` proyecta el disco detectado (o su memoria corta) al marco del robot y publica **`white_base_world`** (`{x_cm, y_cm, radius_cm}`) en `/vision/pvc_detections` para actualizar dinámicamente el mapa de piso Z de dos zonas.
- **Punto de agarre favorable en codo 90° (`_fit_true_l_elbow_legs`, `_select_favorable_elbow_approach` y `_compute_parallel_leg_grasp`):**
  - `_fit_true_l_elbow_legs()` ajusta un modelo ortogonal real en L ($90^\circ$, paso $2^\circ$) sobre los píxeles interiores ponderados con `cv2.distanceTransform`, evitando el sesgo de $\sim 45^\circ$ hacia la hipotenusa que introduce `cv2.minAreaRect`.
  - Evalúa ambas ramas reales del codo (al `58 %` desde la esquina hacia cada boca libre, sobre el máximo local de la cresta medial) y elige la rama cuyo eje cilíndrico mejor se alinea con el ángulo base→TCP ($\psi_{\text{TCP}} = \operatorname{atan2}(y_{\text{cm}}, x_{\text{cm}})$), penalizando radios extremos (`r > 18 cm`).
  - Cuando coexisten múltiples `codo_pvc`, `_register_detection()` prioriza el mejor alineado con el vector approach (`confidence - 0.004 * approach_align_err_deg`, desempate por `area_px`).
  - `draw_pvc_overlays()` resalta con retícula amarillo/rojo y flecha orientada el punto de agarre paralelo de `codo_pvc` y la boca libre de `tubo_pvc`.
- **Detección de tubos PVC rectos y dirección axial en mundo (`_compute_pipe_world_dir`):**
  - `_detect_edge_pipe()` detecta tubos que entran desde uno o dos bordes adyacentes en cualquier ángulo mediante `cv2.fitLine`, generando un cuadrilátero orientado, ubicando la **boca libre** interior y calculando el vector unitario **`pipe_world_dir = [ux, uy]`** en el marco del robot apuntando hacia afuera por la boca del tubo.
  - `_extend_edge_pipe_over_white_bases()` sigue el perfil de luminosidad/contraste del tubo cuando cruza sobre la base circular blanca sin confundirlo con su sombra proyectada.
  - `_extract_rotated_pipe_geometry()` cubre tubos rectos completamente interiores, devolviendo su rectángulo rotado de 4 vértices, punta libre, `yaw_deg` y `pipe_world_dir`.
- **Clasificación geométrica (`_classify_pvc_contour`):** combina solidez, relación de aspecto, circularidad y número de defectos de convexidad profundos (`_count_significant_defects`, ángulo interior $< 130^\circ$) para distinguir `tee_pvc` (2 escotes), `codo_pvc` (1 escote / concavidad en L), `tubo_pvc` (sección circular o cuerpo largo recto) y `union_pvc` (cople compacto).

#### Aprendizaje por refuerzo sostenido en línea (`online_rl_learner.py`)
- **Vector de 12 características invariantes (`extract_contour_rl_features`):** solidez, relación de aspecto, circularidad, *extent*, defectos de convexidad, log-área, ancho menor, $V$ medio, $S$ medio, contraste local Lab-$L$ respecto al anillo exterior, bandera `on_white_base` y momentos de Hu.
- **`PvcOnlineRLClassifier` (REINFORCE + Corrección Supervisada + *Experience Replay*):**
  - Política softmax sobre 5 acciones (`codo_pvc`, `union_pvc`, `tee_pvc`, `tubo_pvc` y **`fondo_fp`** para descartar falsos positivos aprendidos).
  - Fusión bayesiana *Product of Experts* en espacio log-probabilidad con peso adaptativo $\alpha(N) \in [0, 0.82]$ respecto al prior geométrico OpenCV.
  - Persiste pesos y hasta **500 experiencias** en `evidencias/pvc_rl_model.json` con repaso mini-batch tras cada actualización.
  - Recibe tanto refuerzo manual desde la HMI (`✓ Acierto (+1)`, `✗ Error/FP (-1)`, `Corregir`) como **refuerzo automático en lazo cerrado** tras cada ciclo de `pvc_assembly_node` (`+1.0` en `APROBADO`, `-0.5` en `RECHAZADO`).
- **`ThresholdBandit` (UCB1):** bandit multi-brazo opcional (`RL_BANDIT:1`) sobre 5 perfiles de iluminación HSV (`standard`, `low_light`, `high_glare`, `strict_pvc`, `sensitive_whitebase`).

#### Filtro de Kalman 2D multi-pieza (`kalman_tracker.py`)
- **`KalmanPoint2D`:** modelo de velocidad constante amortiguada con vector de estado $\mathbf{x} = [u, v, \dot{u}, \dot{v}]^T$, amortiguamiento `velocity_damping = 0.85`, piso diagonal de covarianza de proceso (`+0.35`) y actualización en **forma Joseph** para estabilidad numérica de $\mathbf{P}$.
- **`PvcKalmanTracker`:** gestiona pistas independientes por clase:
  - Asociación *greedy* restringida por distancia de Mahalanobis (`gate_mahalanobis = 4.5`) y puerta euclidiana (`max_gate_px = 58.0 px`).
  - Confirmación de pistas tras `min_hits = 3` frames consecutivos (bloquea destellos fugaces de 1–2 frames).
  - *Coasting* predictivo hasta `max_missed_frames = 6` frames ante oclusiones breves, con decaimiento de confianza (`coast_conf_decay = 0.92`).
  - Suavizado circular de `yaw_deg` mediante vector unitario $(\cos\theta, \sin\theta)$ (`yaw_alpha = 0.25`) inmune a saltos en $\pm 180^\circ$.
  - Traslación coherente de `bbox` y `polygon` con la posición filtrada, y verificación de ROI tanto sobre el punto filtrado `(fu, fv)` como sobre el centro del `bbox` (evita descartar codos cuyo agarre paralelo quede cerca del borde del ROI).

---

### 3.2 `pincher_pvc_assembly`

Ejecutables registrados en `setup.py`: `pvc_assembly_node`, `pvc_test_publisher`.

#### Cinemática y protecciones físicas (`pvc_kinematics.py`)
- **Geometría calibrada (`RobotGeometry`, igual a `Lab_5.py` / `UI CI.py`):**
  - `L1 = 0.137 m` (base → hombro), `L2 = 0.105 m` (hombro → codo), `L3 = 0.105 m` (codo → muñeca), `L4 = 0.108 m` (muñeca → TCP).
- **Límites articulares anti-overload (`JointLimits`) y piso rígido anti-colisión en Z por dos zonas (`ZFloorZoneMap`):**
  - `waist`: **`[-125°, +110°]`** | `shoulder`: **`[-70°, +52°]`** *(evita la zona de `Overload error!` `65°–71°` en AX-12A ID 2)* | `elbow`: **`[-110°, +115°]`** | `wrist`: `[-80°, +82°]` | `gripper`: `[-55°, +55°]`.
  - **Offsets de calibración de cero (Actividad 5):** `OFFSETS_CERO_DEFAULT = [0.12, 0.14, 0.20, -0.32, 0.25]` grados (`aplicar_offsets_y_revisar`).
  - **Mapa espacial de piso Z (`ZFloorZoneMap`, `use_two_zone_z_floor: true`, con `Z = 0` en la base del robot):**
    - **Fondos de colores / zona externa (`cajas_colores`):** límite seguro mínimo estricto **`-20 mm` (`-2.0 cm`)** respecto a la base (también valor por defecto de `z_min_safe_cm` en `pvc_kinematics.py`).
    - **Fondo blanco circular (`base_blanca`):** límite seguro mínimo estricto **`-70 mm` (`-7.0 cm`)** respecto a la base dentro del disco centrado en `white_base_center_cm = [12.7, -0.2] cm` (actualizado dinámicamente desde `white_base_world`), con radio `5.1 cm` y margen interior `0.8 cm` (`r_ef = 4.3 cm`).
  - **Protección 3D multi-eslabón (`forward_kinematics_links_3d` y `verificar_altura_z_segura`):** calcula las coordenadas 3D `(x, y, z)` de **codo, muñeca y TCP** y valida cada eslabón contra el piso Z de su zona.
- **Cinemática inversa analítica 4-DOF orientada a aproximación vertical por arriba (`cinematica_inversa`, `_evaluar_comodidad_ik`, `solve_ik_adaptive`):**
  - Prioriza **`ik_elbow_mode = 'arriba'`**, orientación `frente` y ataque vertical limpio por arriba (`preferred_pitch_deg = -85.0°`, peso vertical `1.80`, barrido `[-90°, -40°]` paso `5°`).
  - `_evaluar_comodidad_ik()` aplica desempate suave por esfuerzo de hombro (`0.35 * max(0, shoulder - 25°)`) sin sacrificar la verticalidad del ataque.
- **Interpolación y validación de trayectorias:**
  - `interpolar()` soporta perfiles `quintica`, `cubica` y `lineal`.
  - `validar_trayectoria_segura()` muestrea puntos intermedios (`24` muestras por segmento al planificar un ciclo, `16` antes de cada ejecución) verificando límites, offsets y piso Z por zonas en codo, muñeca y TCP.
  - `limitar_paso_articular()` recorta el delta máximo articular por ciclo (`track_max_step_deg = 4.0°`) durante seguimiento visual continuo.

#### Nodo coordinador de Estación 3 (`pvc_assembly_node.py`)
- **Modos y recetas (`RECIPE_SPEC`):**
  - `C0` (Modo `C`): clasificación y transferencia de cualquier accesorio (`codo_pvc`, `union_pvc`, `tee_pvc`) hacia `transfer_out_cm` sin inserción.
  - `E1` (Modo `E`): ensamble lineal **Unión + Tubo**.
  - `E2` (Modo `E`, por defecto): ensamble en L **Codo 90° + Tubo**.
  - `E3` (Modo `E`): ensamble en T **Tee + Tubo**.
- **Control en lazo cerrado real (`/joint_states`):**
  - `enviar_posicion()` valida límites, aplica offsets de cero y exige `verificar_altura_z_segura(..., z_zones=...)` (solo permite salida ascendente si el brazo inició bajo el piso de su zona).
  - `ejecutar_trayectoria()` parte de la lectura real de `/joint_states` (tolerando hasta `4.0°` de deriva mecánica inicial para permitir recuperación segura a `HOME`/`SCAN`), valida la trayectoria contra `z_zones`, ejecuta paso determinista `dt = 0.05 s` con `time.perf_counter()` y llama a `esperar_posicion()`.
  - `esperar_posicion()` comprueba la convergencia dentro de `position_tolerance_deg = 3.0°` (compensando `OFFSETS_CERO`). Si vence `position_timeout_sec = 6.0 s` con error residual `> max(tol * 2.5, 8.0°)`, levanta la alarma `PERDIDA_REFERENCIA` y detiene el ciclo en estado `FAULT/MOTION_ERROR`.
- **Aproximación vertical no invasiva por arriba (`TOP_DOWN`) con `HOVER_PICK` / `HOVER_LIFT` y calibración en vivo (`_plan_cycle_waypoints`):**
  - Estrategia por defecto **`approach_strategy: "top_down"`** (`z_codo_approach_cm = 13.5 cm`, `z_codo_pick_cm = 5.5 cm`, `z_lift_cm = 14.0 cm`, `z_tubo_approach_cm = 14.5 cm`, `z_tubo_insert_cm = 7.5 cm`, `z_retract_cm = 14.5 cm`) y velocidad suave (`profile_velocity = 75`, `motion_duration_sec = 2.0 s`).
  - **Descenso y despegue vertical recto (`HOVER_PICK` / `HOVER_LIFT`):** añade waypoints intermedios `+3.5 cm` (o `+2.5 cm`) sobre `pick` manteniendo exactamente el mismo `pitch` para eliminar el barrido lateral en los últimos centímetros del agarre (deriva lateral $< 0.8\text{ cm}$).
  - **Elevación adaptativa acotada (`adaptive_z_lift_max_cm = 1.5 cm`):** si una pieza en el borde no alcanza la altura nominal con `shoulder ≤ 52°`, eleva `Z` suavemente hasta `+1.5 cm`.
  - **Calibración persistente de offsets `(X, Y, Z)`:** lee y guarda `evidencias/calibracion_offsets.json` y admite ajuste en caliente vía `OFFSET_NUDGE`, `OFFSET_SET`, `OFFSET_SAVE` y `OFFSET_RESET`.
  - **Sin bloqueo `FAULT` por alcance:** si una pieza queda fuera del alcance físico, pasa a **`WAIT / OUT_OF_REACH`** (alarma `FUERA_DE_ALCANCE`) en vez de trabar el sistema; en seguimiento visual (`Seguir Codo`/`Tubo`) acota suavemente el radio a `r ∈ [9.0, 24.0] cm`.
  - Mantiene opcionalmente el modo `approach_strategy: "axial"` (`AXIAL_TUBO` / `AXIAL_CORTO`) y `use_zone_pick_heights: true`, siempre restringidos por el piso rígido de dos zonas (`-20 mm` fondos de colores / `-70 mm` fondo blanco).
- **Secuencia de ciclo completo (`_run_single_cycle`):**
  1. Retiro a `SCAN` (`[0, -55, 100, 45, 50]°`), limpieza de caché y `KALMAN_RESET` + pausa de estabilización (`0.55 s`).
  2. Exclusión mutua con **Motoman MH6** (`_run_motoman_assumed_step`): zona `MOTOMAN_MH6`, espera automática (`0.8 s`) o confirmación manual (`MOTOMAN_CONFIRM`), más espera breve (`tubo_detect_wait_sec = 1.0 s`) para confirmar tubo en vivo y su eje axial (`VISION_EN_VIVO_AXIAL` / `VISION_EN_VIVO`) antes de recurrir a `fixture_tubo_cm` (`MOTOMAN_MH6_FIXTURE_ASUMIDO`).
  3. Confirmación del accesorio requerido y planificación completa validando toda la cadena de segmentos (`SCAN → pre_pick → [hover_pick →] pick → grip → [hover_lift →] lift → pre_place → [align_insert →] insert → release → retract → SCAN`) contra `z_zones`.
  4. Ejecución de movimientos con pinza calibrada (`50°` abierta / `38°` agarre).
  5. Retiro a `SCAN`, `KALMAN_RESET`, espera de convergencia de visión ($\ge 4$ mensajes) y verificación post-ensamble respecto al destino real `dest_xy` (`evaluar_verificacion_destino`, tolerancia `5.0 cm` → `APROBADO`, `REPROCESO` o `RECHAZADO`).
  6. Exportación de métricas CSV/JSON, disparo de `SNAPSHOT` y protocolo de transferencia E3 → E4 (`SOLICITUD_ENTREGA → TRANSFERENCIA → LIBERACION_ZONA` o espera de `TRANSFER_ACK`).
- **Prevención de ciclos fantasma:** `_cb_vision_json()` limpia inmediatamente `latest_parts_cm[label]` cuando visión/Kalman reporta `null` (`detection_timeout_sec = 1.2 s`). En modo `START AUTO`, `_auto_timer_callback()` detiene automáticamente al completar `batch_target` (`10` ciclos) y entra en `WAIT / WAIT_MATERIAL` si no hay pieza confirmada.
- **Seguimiento visual seguro (`_track_target_worker`):** mueve primero a `SCAN` y luego persigue el objetivo filtrado por Kalman (`codo_pvc`, `tubo_pvc`, `union_pvc` o `tee_pvc`) a altura segura `z_track_cm = 14.0 cm`, con zona muerta `0.6 cm`, tasa `12.5 Hz` y paso máximo `4.0°/ciclo`.
- **Estados comunes obligatorios:** `IDLE`, `READY`, `RUN`, `WAIT`, `FAULT`, `DONE`.
- **Alarmas gestionadas:** `PARADA_SEGURIDAD`, `PERDIDA_REFERENCIA`, `CLASIFICACION_INCIERTA`, `MATERIAL_FALTANTE`, `PICK_FALLIDO`, `BLOQUEO_TRANSFERENCIA`.
- **Marcadores 3D RViz2:** publica fixture, tubo y accesorios en `/visualization_marker_array`, emitiendo `Marker.DELETE` cuando una pieza desaparece de la escena.

---

### 3.3 `pincher_hmi`

Ejecutable registrado en `setup.py`: `hmi_gui`.

La interfaz (`hmi_gui.py`, PyQt6, tema oscuro `1340×800`) utiliza un hilo dedicado `Ros2SpinWorker(QThread)` que desacopla `rclpy.spin_once()` del bucle gráfico mediante señales Qt. Sus paneles principales son:
- **Cabecera global:** indicador de conexión a `pincher_controller`, reloj en tiempo real y etiqueta de estado FSM (`ESTADO: <COMMON> (<SUB>)`).
- **Tarjetas de línea común (`E1`–`E4`):** estado, propietario de zona, tiempo de ciclo y responsable de cada estación (destacando `E3` activa).
- **Visión artificial en directo y refuerzo RL:** visor escalado de `/vision/imagen_procesada`, selector de cámara (`Cam 0/1/2`, `Simulada`), selector de vista (`RGB Anotado`, `Máscara HSV`, `Split RGB+HSV`), botones `Fijar Fondo`, `Limpiar Fondo`, checkbox `Kalman 2D` (`KF:ON(n)`), `Reset Kalman`, `Capturar Evidencia`, sliders en vivo `HSV V_min` / `HSV S_max`, **barra RL** (`RL Activo`, `✓ Acierto (+1)`, `✗ Error/FP (-1)`, selector de clase + `Corregir`, telemetría `RL: N exp | R | w`) y resumen de detecciones + verificación.
- **Contadores y avance de lote:** tarjetas en tiempo real para codos/uniones/tees/tubos, totales de proceso, barra de progreso (`Estructuras terminadas: n / 10`) y tiempos `t_E3` / `t_Global`.
- **Modo, recetas y coordinación E3:** selectores de Modo (`E`/`C`) y Receta (`E2`, `E1`, `E3`, `C0`), semáforo de zona compartida, estado del Motoman MH6, checkboxes `Motoman MH6 Auto-OK` y `Acuse E4 Automático`, botones `Confirmar Tubo Motoman OK`, `Acuse Transferencia E4` y `Exportar CSV`.
- **Telemetría AX-12A, pinza, seguimiento y calibración en vivo:** barras de progreso de las 5 juntas (`/joint_states`, alineadas con límites anti-overload: `waist [-125°, 110°]`, `shoulder [-70°, 52°]`, `elbow [-110°, 115°]`), botones `Abrir (50°)` / `Agarrar (38°)` + slider manual `0°–50°`, lectura FK del TCP `(x, y, z, θ)`, checkbox `Offsets cero (Lab 5)`, `Torque ON` / `Torque OFF` (con confirmación de seguridad), fila de seguimiento visual (`Seguir Codo`, `Seguir Tubo`, `Detener Seg.`) y **barra de ajuste fino de offsets `(X, Y, Z)`** (`-X/+X/-Y/+Y/-Z/+Z` de `±0.5 cm` y `Guardar`).
- **Alarmas y eventos:** banner de alarmas activas, botón `Limpiar Alarmas` y tabla de registro de hasta 250 eventos con código de colores (`INFO`, `WARN`, `ALARM`, `ERROR`).
- **Barra inferior de operación:** `HOME`, `START AUTO`, `STOP`, `RESET / REARME`, `NEXT STEP (1 CICLO)`, `SCAN`, `RViz2 3D` (lanza `rviz2 -d pincher.rviz` sin duplicar `robot_state_publisher`) y `E-STOP`.

---

### 3.4 `pincher_moveit_config`

Configuración opcional de **MoveIt 2** alineada con `pincher_description/urdf/robot.xacro` (`robot name="filoberta"`):
- `phantomx_pincher.srdf`: define los grupos `arm` (cadena `link0 → gripper_bar`) y `gripper`, estados nombrados (`home`, `scan`, `recovery`, `open = 50°`, `grip_codo = 38°`) y matriz de colisiones deshabilitadas.
- `joint_limits.yaml`: límites en radianes equivalentes a `pvc_assembly.yaml` (`waist [-2.1817, 1.9199]`, `shoulder [-1.2217, 0.9076]`, `elbow [-1.9199, 2.0071]`, `wrist [-1.3963, 1.4312]`, `gripper ±0.9599`).
- `kinematics.yaml`: `KDLKinematicsPlugin` (`search_resolution: 0.005`, `timeout: 0.05`).
- `ompl_planning.yaml`: `RRTConnect` por defecto, más `BKPIECE`, `EST` y `PRM`.
- `moveit_controllers.yaml`: controladores `FollowJointTrajectory` (`arm_controller`, `gripper_controller`).
- `launch/moveit.launch.py`: lanza `move_group` y `rviz2_moveit`; si `moveit_configs_builder` no está instalado, emite un aviso limpio con el comando de instalación (`ros-lyrical-moveit`).

---

## 4. Interfaz ROS 2 (tópicos, servicios y comandos)

### Tópicos principales

| Tópico | Tipo | Publicador | Suscriptores | Descripción |
|---|---|---|---|---|
| `/vision/imagen_procesada` | `sensor_msgs/Image` | `pvc_vision_node` | `pincher_hmi` | Frame `bgr8` anotado (`rgb`, `mask` o `split`) con ROI, retícula, fixture y detecciones |
| `/vision/pvc_detections` | `std_msgs/String` (JSON) | `pvc_vision_node` | `pvc_assembly_node`, `pincher_hmi` | Telemetría de cámara, FPS, `white_base_world`, pistas Kalman, mejores detecciones (`pipe_world_dir`, `approach_align_err_deg`, `tcp_base_angle_deg`), `all_detections` y verificación |
| `/vision/codo_pvc`, `/vision/union_pvc`, `/vision/tee_pvc`, `/vision/tubo_pvc` | `geometry_msgs/PoseStamped` | `pvc_vision_node` | `pvc_assembly_node` | Pose 3D en metros (`frame_id: world`) de la mejor detección confirmada por clase |
| `/vision/*_pvc_cm` | `geometry_msgs/Point` | `pvc_vision_node` | Diagnóstico | Coordenadas `(x_cm, y_cm, z_cm)` por clase |
| `/vision/events` | `std_msgs/String` | `pvc_vision_node` | `pincher_hmi` | Eventos de cámara, cambio de modo, HSV, fondo, Kalman y snapshots |
| `/vision/command` | `std_msgs/String` | `pincher_hmi`, `pvc_assembly_node` | `pvc_vision_node` | Comandos en tiempo real al nodo de visión |
| `/pvc_assembly/command` | `std_msgs/String` | `pincher_hmi` / CLI | `pvc_assembly_node` | Comandos de operación, seguridad, seguimiento y coordinación |
| `/pvc_assembly/state` | `std_msgs/String` | `pvc_assembly_node` | `pincher_hmi` | Estado FSM en formato `<COMMON>:<SUB_STATE>` |
| `/pvc_assembly/status` | `std_msgs/String` | `pvc_assembly_node` | `pincher_hmi` | Mensajes de estado y alarmas legibles |
| `/line/station_states` | `std_msgs/String` (JSON) | `pvc_assembly_node` | `pincher_hmi` | Estado consolidado de las 4 estaciones, TCP FK, zona, contadores, seguimiento y alarmas |
| `/visualization_marker_array` | `visualization_msgs/MarkerArray` | `pvc_assembly_node` | `rviz2` | Marcadores 3D del fixture y piezas detectadas |
| `/pincher/command` | `sensor_msgs/JointState` | `pvc_assembly_node` | `pincher_controller` | Referencias articulares en radianes (`waist..gripper`) |
| `/pincher/profile_velocity` | `std_msgs/UInt32` | `pvc_assembly_node` | `pincher_controller` | Velocidad de perfil AX-12A (`moving_speed = 75`) |
| `/joint_states` | `sensor_msgs/JointState` | `pincher_controller` | `pvc_assembly_node`, `pincher_hmi`, `rviz2` | Posiciones articulares reales medidas en lazo cerrado |
| `/pincher/status` | `std_msgs/String` | `pincher_controller` | `pvc_assembly_node` | Estado reportado por `control_servo` |

### Servicios consumidos por `pvc_assembly_node`
- `/pincher/torque_enable` (`std_srvs/SetBool`): activa o desactiva torque en los servos AX-12A.
- `/pincher/software_stop` (`std_srvs/Trigger`): invocado al recibir `ESTOP`.
- `/pincher/home` (`std_srvs/Trigger`): cliente disponible hacia `pincher_controller`.

### Comandos aceptados en `/pvc_assembly/command`

| Categoría | Comandos |
|---|---|
| **Seguridad y torque** | `ESTOP`, `STOP`, `RESET`, `TORQUE_ON`, `TORQUE_OFF`, `CLEAR_ALARMS` |
| **Operación y poses** | `START` (ciclo automático), `STEP` / `NEXT_STEP` (1 ciclo), `HOME`, `SCAN` |
| **Pinza** | `GRIPPER_OPEN` (`50°`), `GRIPPER_GRIP` (`38°`), `GRIPPER_SET:<grados>` |
| **Seguimiento visual** | `TRACK_CODO`, `TRACK_TUBO`, `TRACK_START:<codo_pvc\|union_pvc\|tee_pvc\|tubo_pvc>`, `TRACK_STOP` |
| **Modo y recetas** | `MODE:E`, `MODE:C`, `RECIPE:C0`, `RECIPE:E1`, `RECIPE:E2`, `RECIPE:E3` |
| **Coordinación E3/E4** | `MOTOMAN_AUTO:1\|0`, `MOTOMAN_CONFIRM`, `TRANSFER_AUTO:1\|0`, `TRANSFER_ACK` |
| **Calibración de offsets** | `OFFSET_NUDGE:dx,dy,dz`, `OFFSET_SET:dx,dy,dz`, `OFFSET_SAVE`, `OFFSET_RESET` |
| **Control y métricas** | `USE_OFFSET:1\|0`, `INTERP:quintica\|cubica\|lineal`, `EXPORT_METRICS` |

### Comandos aceptados en `/vision/command`

| Comando | Efecto |
|---|---|
| `VIEW:RGB` / `VIEW:MASK` / `VIEW:SPLIT` | Cambia la composición publicada en `/vision/imagen_procesada` |
| `CAM:0` / `CAM:1` / `CAM:/dev/video0` / `CAM:SIM` | Cambia la fuente de cámara en caliente y reinicia Kalman |
| `HSV:hmin,smin,vmin,hmax,smax,vmax` | Actualiza umbrales HSV en vivo (6 enteros) |
| `CAPTURE_BG` / `CLEAR_BG` | Fija o limpia la imagen de fondo vacío para resta LAB |
| `KALMAN:1` / `KALMAN:0` / `KALMAN_RESET` | Activa, desactiva o reinicia las pistas del Filtro de Kalman 2D |
| `RECIPE:<C0\|E1\|E2\|E3>` | Sincroniza la receta activa usada por `verify_assembly_scene` |
| `SHOW_WINDOW:1\|0` | Abre o cierra la ventana local OpenCV (`Vision_PVC_En_Directo`) |
| `RL:1` / `RL:0` / `RL_BANDIT:1\|0` | Activa o desactiva el clasificador RL en línea o el Bandit HSV UCB1 |
| `RL_REWARD:<valor>[:<clase>]` | Aplica refuerzo escalar (`+1.0` acierto / `-1.0` falso positivo) con *replay* y guardado JSON |
| `RL_CORRECT:[<origen>:]<clase_real>` | Corrección supervisada directa hacia `codo_pvc`, `union_pvc`, `tee_pvc`, `tubo_pvc` o `fondo_fp` |
| `RL_RESET` | Reinicia pesos, estadísticas y buffer de experiencia del modelo RL |
| `SNAPSHOT` / `SNAPSHOT:<etiqueta>` | Guarda `*_cruda.jpg`, `*_anotada.jpg` y `*_meta.json` en `evidence_dir` |

---

## 5. Parámetros y calibración física

### Convención de ejes y homografía (`src/pincher_vision/config/pvc_vision.yaml`)
Con la base del PhantomX Pincher ubicada en la parte superior de la imagen apuntando hacia abajo:
- **`px_center_u: 280.0`**, **`px_center_v: 205.0`**, **`auto_center_roi: false`**: origen fijo centrado sobre la zona de trabajo para evitar deriva al entrar el brazo.
- **`homography_r_px: 130.0`**, **`homography_r_cm: 6.5`**: escala nominal de `0.05 cm/px` (`20 px/cm`) centrada en **`world_center_x_cm: 14.5`**, **`world_center_y_cm: 0.0`**.
- **Signos de ejes calibrados (`scale_x_gain: 1.0`, `scale_y_gain: 1.0`):**
  - `+v` (hacia abajo en imagen) $\rightarrow$ **`+X`** (alejarse de la base).
  - `+u` (hacia la derecha / caja roja) $\rightarrow$ **`+Y`** (`waist > 0°`).
  - `-u` (hacia la izquierda / caja amarilla) $\rightarrow$ **`-Y`** (`waist < 0°`).

### Parámetros clave de ensamble y seguridad (`src/pincher_pvc_assembly/config/pvc_assembly.yaml`)

| Parámetro | Valor actual | Descripción |
|---|---|---|
| `L1_m`, `L2_m`, `L3_m`, `L4_m` | `0.137, 0.105, 0.105, 0.108` | Longitudes cinemáticas medidas del AX-12A (en metros) |
| `limits_*_deg` | `[-125,110]`, `[-70,52]`, `[-110,115]`, `[-80,82]`, `[-55,55]` | Límites articulares seguros anti-overload (`shoulder ≤ 52°`) |
| `offsets_cero_deg` | `[0.12, 0.14, 0.20, -0.32, 0.25]` | Corrección de cero calibrada (Lab 5) |
| `approach_strategy` / `ik_elbow_mode` / `preferred_pitch_deg` | `"top_down"` / `"arriba"` / `-85.0°` | Aproximación vertical limpia por arriba (rango pitch `[-90°, -40°]`) |
| `profile_velocity` / `motion_duration_sec` | `75` / `2.0 s` | Movimiento suave sin picos de corriente en AX-12A ID 2 |
| `adaptive_z_lift_max_cm` / `safe_radius_*_cm` | `1.5 cm` / `[9.0, 24.0] cm` | Elevación adaptativa acotada en borde y radio seguro |
| `gripper_open_deg` / `gripper_grip_deg` | `50.0°` / `38.0°` | Apertura y agarre confirmados para PVC 1/2" |
| `pose_home_deg` / `pose_scan_deg` / `pose_recovery_deg` | `[0,0,0,0,50]`, `[0,-55,100,45,50]`, `[0,-30,75,40,50]` | Poses articulares seguras |
| `z_codo_approach_cm` / `z_codo_pick_cm` / `z_lift_cm` | `13.5` / `5.5` / `14.0 cm` | Alturas operativas de recogida por arriba (`Z = 0` en base) |
| `z_tubo_approach_cm` / `z_tubo_insert_cm` / `z_retract_cm` | `14.5` / `7.5` / `14.5 cm` | Alturas operativas de traslado, inserción y retirada |
| `use_zone_pick_heights` / `use_two_zone_z_floor` | `false` / `true` | Alturas por arriba activas; piso rígido Z de 2 zonas siempre activo |
| `z_min_colored_boxes_cm` / `z_min_white_base_cm` | `-2.0 cm (-20 mm)` / `-7.0 cm (-70 mm)` | Límite rígido mínimo Z respecto a la base (fondos de colores vs fondo blanco) |
| `white_base_center_cm` / `white_base_radius_cm` / `white_base_safety_margin_cm` | `[12.7, -0.2]` / `5.1 cm` / `0.8 cm` | Geometría inicial del fondo blanco (actualizada en vivo por visión) |
| `z_track_cm` / `track_deadband_cm` / `track_max_step_deg` / `track_rate_hz` | `14.0 cm` / `0.6 cm` / `4.0°` / `12.5 Hz` | Parámetros del seguimiento visual continuo |
| `fixture_tubo_cm` / `transfer_out_cm` | `[14.5, 5.5]` / `[14.5, 5.5]` | Coordenadas de fixture MH6 y salida Modo C |
| `offset_x_cm` / `offset_y_cm` / `offset_z_cm` | `1.5` / `1.5` / `0.0 cm` | Offsets en vivo (persistidos en `evidencias/calibracion_offsets.json`) |
| `detection_timeout_sec` / `batch_target` | `1.2 s` / `10` | Caducidad de detecciones y meta de lote |

---

## 6. Requisitos y compilación para funcionamiento del sistema

Con la informacion dada en secciones anteriores ya se tiene una base para el paso a la activacion del robot.

### Dependencias
- **ROS 2 Lyrical Luth** (`/opt/ros/lyrical/setup.bash`) en Ubuntu 26.04 en WSL 2.
- Underlay compilado en `~/ros2_lyrical/phantom_ws` (`pincher_control` y `pincher_description`).
- Paquetes Python/ROS: `rclpy`, `cv_bridge`, `opencv-python`, `numpy`, `PyQt6`, `pytest` (opcionales: `ultralytics` para YOLOv8 y `ros-lyrical-moveit` para MoveIt 2).

### Compilación en WSL2 / Ubuntu 26.04

```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
cd ~/ros2_lyrical/phantom_pvc_ws
colcon build --symlink-install
source install/local_setup.bash
```

---

## 7. Implementacion fisica

> **Importante — Por qué el launch sin argumentos corre solo en simulación:** `pvc_assembly_system.launch.py` tiene `use_hardware:=false` por defecto. Si lo lanzas sin argumentos, `control_servo` no abre el puerto serial ni envía `Torque Enable = 1` a los AX-12A físicos. Para operar el robot real debes pasar explícitamente **`use_hardware:=true`** y usar `local_setup.bash` en los dos workspaces para respetar el orden del overlay.

> **Advertencia de seguridad (hardware físico):** energiza la fuente de **12 V** del PhantomX Pincher antes de lanzar el sistema, despeja el área de trabajo y ten a mano el botón **E-STOP** (o el interruptor de 12 V). Al cerrar `control_servo` (`Ctrl+C` o `pkill`), `disable_torque_on_shutdown: true` desactiva el torque: **sostén el brazo** (o llévalo primero a `HOME`) para evitar que caiga sobre la mesa.

### 7.1 Verificación previa de dispositivos y limpieza de procesos
Antes de arrancar en vivo, comprueba que WSL2/Linux vea el adaptador Dynamixel, la cámara y que no haya procesos duplicados:
```bash
# 1. Verificar puertos seriales, cámara y permisos (grupos dialout y video)
ls -la /dev/ttyDXL /dev/ttyUSB* /dev/ttyACM* /dev/video* 2>/dev/null || true
id

# 2. Verificar que no existan instancias previas corriendo
pgrep -af "control_servo|pvc_vision_node|pvc_assembly_node|hmi_gui" || true

# 3. Detener procesos anteriores (sujeta el brazo físico antes si estaba con torque ON)
pkill -f "control_servo|pvc_vision_node|pvc_assembly_node|hmi_gui" || true
```

### 7.2 Opción 1 — Prueba EN VIVO: Robot físico AX-12A + Cámara Linux V4L2 (`/dev/video0`) + HMI + RViz2
```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
source ~/ros2_lyrical/phantom_pvc_ws/install/local_setup.bash
ros2 launch pincher_pvc_assembly pvc_assembly_system.launch.py \
  use_hardware:=true \
  motor_model:=ax12a \
  port:=/dev/ttyDXL \
  camera_device:=/dev/video0 \
  use_windows_bridge:=false \
  detector_mode:=opencv \
  start_rviz:=true \
  start_hmi:=true
```
- Si tu adaptador U2D2 no tiene enlace udev `/dev/ttyDXL`, cambia `port:=/dev/ttyDXL` por **`port:=/dev/ttyUSB0`**.
- Si quieres usar el robot físico con la cámara directa de Windows (sin `usbipd` para video), usa **`camera_device:=0 use_windows_bridge:=true`**.
- Si prefieres no abrir RViz2 (menor carga gráfica), cambia **`start_rviz:=false`**.

#### Protocolo recomendado de verificación en vivo
1. **Confirmar conexión y torque en terminal:** debe imprimirse `Comunicación DYNAMIXEL inicializada correctamente.` (activa `Torque Enable = 1` en los IDs `[1, 2, 3, 4, 5]`). Si aparece error de inicialización, revisa alimentación de 12 V, cableado de los 5 servos y enlace USB.
2. **Confirmar en la HMI:** el indicador superior debe aparecer en verde (**`CONTROLADOR: CONECTADO`**), la cámara debe mostrar **`KF:ON(...)`** y las barras de `/joint_states` deben reflejar las lecturas reales de los AX-12A.
3. **Secuencia segura de prueba:**
   1. Pulsa **`SCAN`** para llevar el brazo a la pose elevada segura (`[0, -55, 100, 45, 50]°`).
   2. Coloca un codo PVC en escena y pulsa **`Seguir Codo`** (mantiene altura segura `Z = 14.0 cm`). Verifica que el brazo gira hacia la caja roja (`+Y`) y la amarilla (`-Y`) correctamente, y pulsa **`Detener Seg.`**.
   3. Ejecuta **`NEXT STEP (1 CICLO)`** para validar un ciclo completo antes de activar **`START AUTO`**.

### 7.3 Opción 2 — Simulación de robot + Cámara real (V4L2 o puente Windows → WSL2) + HMI
Con cámara en `/dev/video0` (Linux/`usbipd`):
```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
source ~/ros2_lyrical/phantom_pvc_ws/install/local_setup.bash
ros2 launch pincher_pvc_assembly pvc_assembly_system.launch.py \
  use_hardware:=false \
  camera_device:=/dev/video0 \
  use_windows_bridge:=false \
  detector_mode:=opencv \
  start_rviz:=true \
  start_hmi:=true
```
Con webcam directa de Windows vía `WindowsCameraBridge` (sin `usbipd` ni firewall):
```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
source ~/ros2_lyrical/phantom_pvc_ws/install/local_setup.bash
ros2 launch pincher_pvc_assembly pvc_assembly_system.launch.py \
  use_hardware:=false \
  camera_device:=0 \
  use_windows_bridge:=true \
  detector_mode:=opencv \
  start_rviz:=true \
  start_hmi:=true
```

### 7.4 Opción 3 — Modo 100 % simulado (sin robot ni cámara física)
```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
source ~/ros2_lyrical/phantom_pvc_ws/install/local_setup.bash
ros2 launch pincher_pvc_assembly pvc_assembly_system.launch.py \
  use_hardware:=false \
  use_simulated_camera:=true \
  detector_mode:=opencv \
  start_rviz:=true \
  start_hmi:=true
```

### 7.5 Comandos rápidos de operación y diagnóstico por terminal
Con el sistema en ejecución, puedes enviar comandos desde una segunda terminal (tras cargar los `source`):
```bash
# Seleccionar receta (C0, E1 Unión, E2 Codo 90°, E3 Tee)
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'RECIPE:E2'}" --once

# Poses seguras, 1 ciclo (STEP), ciclo automático (START) y parada (STOP)
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'SCAN'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'HOME'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'STEP'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'START'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'STOP'}" --once

# Seguimiento visual seguro (Z = 14 cm) con Filtro de Kalman
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'TRACK_CODO'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'TRACK_TUBO'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'TRACK_STOP'}" --once

# Parada de emergencia, rearme y control directo de torque
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'ESTOP'}" --once
ros2 topic pub /pvc_assembly/command std_msgs/msg/String "{data: 'RESET'}" --once
ros2 service call /pincher/torque_enable std_srvs/srv/SetBool "{data: true}"

# Control de visión en vivo (vista, cámara, Kalman y captura de evidencia)
ros2 topic pub /vision/command std_msgs/msg/String "{data: 'VIEW:SPLIT'}" --once
ros2 topic pub /vision/command std_msgs/msg/String "{data: 'CAM:0'}" --once
ros2 topic pub /vision/command std_msgs/msg/String "{data: 'KALMAN:1'}" --once
ros2 topic pub /vision/command std_msgs/msg/String "{data: 'KALMAN_RESET'}" --once
ros2 topic pub /vision/command std_msgs/msg/String "{data: 'SNAPSHOT:prueba_live'}" --once

# Inspección rápida de telemetría en vivo
ros2 topic echo /joint_states --once
ros2 topic echo /pincher/status --once
ros2 topic echo /pvc_assembly/state --once
```

### 7.6 Lanzamientos auxiliares y utilidades CLI
- **Conectar a un `pincher_controller` ya abierto aparte:** añade `start_controller:=false`.
- **Solo nodo de visión:** `ros2 launch pincher_vision pvc_vision.launch.py camera_device:=/dev/video0 use_windows_bridge:=false`
- **Solo HMI:** `ros2 launch pincher_hmi hmi.launch.py` (o con todo el sistema usando `standalone:=true`).
- **MoveIt 2 opcional:** `ros2 launch pincher_moveit_config moveit.launch.py`
- **Inyectar poses de prueba manualmente:**
  ```bash
  ros2 run pincher_pvc_assembly pvc_test_publisher --codo-x 13.5 --codo-y -5.0 --tubo-x 14.5 --tubo-y 5.5 --count 10
  ```

### 7.7 Argumentos de `pvc_assembly_system.launch.py`

| Argumento | Valor por defecto | Descripción |
|---|---|---|
| `start_controller` | `true` | Lanza `pincher_control/pincher_system.launch.py` |
| `use_hardware` | `false` | `true` para AX-12A reales; `false` para simulación |
| `motor_model` | `ax12a` | Perfil de motor (`ax12a` / `xl430`) |
| `port` / `baudrate` | `/dev/ttyDXL` / `1000000` | Puerto serial y velocidad Dynamixel |
| `use_meshes` / `start_rviz` / `start_hmi` | `true` / `true` / `true` | Mallas STL, RViz2 y ventana PyQt6 |
| `camera_device` | `/dev/video0` | Ruta `/dev/video*`, índice Windows o URL RTSP/HTTP |
| `detector_mode` / `model_path` | `auto` / `""` | `auto`, `opencv` o `yolo` + ruta `.pt` |
| `use_simulated_camera` / `use_windows_bridge` | `false` / `false` | Cámara sintética o puente Windows → WSL2 |
| `show_vision_window` | `false` | Ventana OpenCV adicional fuera de la HMI |
| `assembly_params_file` | `config/pvc_assembly.yaml` | Archivo de parámetros de `pvc_assembly_node` |
| `auto_cycle` / `default_mode` / `default_recipe` | `false` / `E` / `E2` | Arranque automático, modo y receta inicial |

---

## 8. Pruebas automatizadas (`pytest`)

El workspace incluye **35 pruebas unitarias** (`35 passed`) que cubren visión, ajuste ortogonal en L del codo, memoria de base blanca bajo oclusión, aprendizaje por refuerzo sostenido (RL + Bandit UCB1), Filtro de Kalman 2D, cinemática `TOP_DOWN` con `HOVER_PICK`, límites anti-overload y piso rígido en Z (`-20 mm` fondos de colores / `-70 mm` fondo blanco):

```bash
source /opt/ros/lyrical/setup.bash
source ~/ros2_lyrical/phantom_ws/install/local_setup.bash
source ~/ros2_lyrical/phantom_pvc_ws/install/local_setup.bash
cd ~/ros2_lyrical/phantom_pvc_ws
pytest -v src/pincher_vision/test src/pincher_pvc_assembly/test
```

Cobertura actual:
- `src/pincher_vision/test/test_kalman_tracker.py` (**4 pruebas**): reducción de jitter >45 %, rechazo de falsos positivos fugaces + *coasting* + expiración, continuidad de `yaw_deg` en $\pm 180^\circ$ y seguimiento de blanco móvil.
- `src/pincher_vision/test/test_pvc_detector.py` (**18 pruebas**): homografía ida/vuelta, 4 clases PVC, exclusión de base blanca/pinza, codo sobre base blanca y tocando borde, resta de fondo LAB, tubos rectos/diagonales, extensión sobre base blanca sin falsos codos, aliases YOLO, `use_separate_hsv`, base blanca ocluida con memoria previa (`_recover_known_white_bases`), sentido favorable del codo ($\le 45^\circ$), agarre paralelo + vector `pipe_world_dir` y ajuste ortogonal real en L (`_fit_true_l_elbow_legs`) sobre codos rotados.
- `src/pincher_vision/test/test_online_rl_learner.py` (**3 pruebas**): rechazo de falsos positivos repetidos mediante recompensa negativa (`fondo_fp`), corrección supervisada + persistencia JSON entre sesiones y convergencia del Bandit UCB1 sobre perfiles HSV.
- `src/pincher_pvc_assembly/test/test_pvc_kinematics.py` (**10 pruebas**): precisión FK/IK ($< 1.5\text{ mm}$), clasificación de codo y `OFFSETS_CERO`, límites anti-overload (`shoulder ≤ 52°`), poses nombradas, interpoladores, validación de trayectorias + `limitar_paso_articular`, `evaluar_verificacion_destino`, cobertura `TOP_DOWN` de todos los puntos reales sin overload, piso rígido de dos zonas (`-20 mm` fondos de colores vs `-70 mm` fondo blanco) y prioridad vertical + deriva lateral `< 0.8 cm` en `hover_pick → pick`.

---

## 9. Evidencias y métricas generadas

Al ejecutar ciclos o pulsar **`Capturar Evidencia`** / **`Exportar CSV`**, se guardan automáticamente en `evidencias/`:
- **Evidencias visuales:** `vision_<YYYYMMDD_HHMMSS>_<tag>_cruda.jpg`, `*_anotada.jpg` y `*_meta.json`.
- **Histórico de ciclos (`metricas_estacion3.csv`):** `ciclo`, `timestamp`, `modo`, `receta`, `pieza_objetivo`, `origen_tubo`, `part_x_cm`, `part_y_cm`, `dest_x_cm`, `dest_y_cm`, `pick_ok`, `montaje_ok`, `verificacion`, `desviacion_cm`, `tiempo_ciclo_e3_s`, `tiempo_ciclo_global_s`, `observacion`.
- **Resumen del Cuadro 3 (`resumen_estacion3.json`):** `exactitud_clasificacion_pct`, `exito_recogida_colocacion_pct`, `exito_transferencia_pct`, `exito_montaje_aceptacion_pct`, `tiempo_ciclo_promedio_e3_s`, `tiempo_ciclo_promedio_global_s`, `consistencia_geometrica_desv_cm`, `paradas_registradas`, `causas_parada`, `intervenciones_manuales`, `tiempo_espera_total_s` y contadores detallados.

---

## 10. Solución de problemas frecuentes

- **Al lanzar `pvc_assembly_system.launch.py` solo corre la simulación y los servos reales quedan con torque OFF:** por defecto `use_hardware:=false`. Relanza pasando `use_hardware:=true motor_model:=ax12a port:=/dev/ttyDXL` (o `/dev/ttyUSB0`), asegúrate de cargar `local_setup.bash` en ambos workspaces y verifica en terminal el mensaje `Comunicación DYNAMIXEL inicializada correctamente.` (si falla, revisa la alimentación de 12 V, los cables de los 5 AX-12A y que el puerto exista con `ls -la /dev/ttyDXL /dev/ttyUSB*`).
- **Movimientos erráticos o duplicidad de lectura en `/joint_states`:** comprueba con `pgrep -af "control_servo|pvc_vision_node|pvc_assembly_node|hmi_gui"` que solo exista **una** instancia de `control_servo`. Si lanzas el controlador en otra terminal, usa `start_controller:=false`.
- **El robot no gira hacia el lado esperado de la cámara:** valida primero con **`Seguir Codo`** a `Z = 14 cm`. Confirma en `pvc_vision.yaml` que `auto_center_roi: false`, `scale_y_gain: 1.0` (`+u → +Y` hacia la derecha/caja roja) y `scale_x_gain: 1.0` (`+v → +X` hacia abajo). Para ajustes finos de `1–2 cm`, calibra `offset_x_cm` y `offset_y_cm` en `pvc_assembly.yaml`.
- **Frames partidos/en negro sobre `/dev/video0` en WSL2 (`usbipd`):** el nodo detecta frames truncados y alterna `MJPG ↔ YUYV` automáticamente; si la congestión USB/IP persiste, cambia a `use_windows_bridge:=true camera_device:=0`.
- **Alarma `PERDIDA_REFERENCIA` al mover:** revisa que el torque esté en **`ON`**, que no haya obstrucción mecánica y que la lectura inicial de las juntas esté dentro de los límites seguros (si excede $> 4^\circ$, usa `Torque OFF`, recoloca el brazo manualmente y pulsa `RESET`).
- **Desfase fijo entre la cámara y la punta física de la pinza (error sistemático respecto al objetivo):**
  - La homografía actual usa parámetros nominales (`px_center_u = 280`, `20 px/cm`) que pueden diferir de la proyección real de la cámara (en pruebas reales el eje del brazo en `SCAN` se ha medido en `u ≈ 292–304 px`, y la diferencia de `50 mm` entre fondos de colores en `-20 mm` y el fondo blanco en `-70 mm` introduce paralaje radial).
  - Para calibrar con precisión física real: mide 4 puntos de correspondencia `(u, v) ↔ (X_cm, Y_cm)` con el TCP del robot (usando `Torque OFF` y la lectura `TCP (Lab 5)` en la HMI) y verifica la altura real de agarre `z_codo_pick_cm` (respetando siempre el límite de seguridad `-20 mm` en fondos de colores y `-70 mm` en fondo blanco).

## 11. Demostracion

Siguiendo los pasos y entrenamiento demostrados en las secciones anteriores se logro llevar al manipulador a un punto de funcionalidad cercano al ideal para el encaje, llevando el tubo y el manipulador a posiciones cercanas e incluso conectando ambas partes a pesar de la dificultad creada accidentalmente por no tener el tubo de PVC en una posición constante, dichos resultados aparecen en el siguiente video.

Link: https://drive.google.com/drive/folders/1Swx4lGU7WxLesfmbYWZDYOTk0FZAn1lp?usp=drive_link

Nota: Actualizar con link de youtube cuando este listo, el video pertinente para este repositorio es Proyecto Final etapa 3_2.mp4

Nota: Actualizar con link de youtube cuando este listo, el video pertinente para este repositorio es Proyecto Final etapa 3_2.mp4
Nota: Actualizar con link de youtube cuando este listo, el video pertinente para este repositorio es Proyecto Final etapa 3_2.mp4
