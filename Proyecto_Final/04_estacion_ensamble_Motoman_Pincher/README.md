# 04 - Estación 3: subsistema PhantomX Pincher X100 (P3)

Esta carpeta documenta el software propio de la Estación 3 para el manipulador auxiliar **PhantomX Pincher X100 (P3)**, montado como overlay sobre la base que trabajamos en el **Laboratorio No. 05**.

## Paquetes propios del proyecto final (en `../src/`)

- **Cinemática 4-DOF `TOP_DOWN`, piso Z `-20/-70 mm` y FSM E3:** [`../src/pincher_pvc_assembly/`](../src/pincher_pvc_assembly/)
- **Reglas udev y verificación de puerto serial:** [`../hardware/`](../hardware/)

## Configuración base ROS 2, `pincher_control` y cinemática (Laboratorio No. 05)

La configuración inicial de **ROS 2 Lyrical Luth**, la comunicación con los servos **Dynamixel AX-12A** (`pincher_control`: `control_servo.py`, `dynamixel_profiles.py`, `Lab_5.py`), el modelo URDF/Xacro (`pincher_description`), los offsets de cero y el desarrollo matemático de FK, IK y Jacobiano ya están documentados y versionados en el [Laboratorio No. 05](https://github.com/labsir-un/Robotica_2026-II_Grupo_7B_Gomez_Osorio), sobre la base oficial de LabSIR ([`Robotica_2026-II_PhantomX_Pincher_X100_ROS2_Lyrical`](https://github.com/labsir-un/Robotica_2026-II_PhantomX_Pincher_X100_ROS2_Lyrical)).

## Alcance frente al Yaskawa Motoman MH6

La programación y simulación en RoboDK del Motoman MH6 quedó a cargo del subgrupo de ese robot industrial y no se integró físicamente por disponibilidad de tiempo en el laboratorio. Para mantener compatibilidad directa con la línea, `pvc_assembly_node.py` y `hmi_gui.py` implementan todo el contrato de exclusión mutua (`SCAN` -> zona `LIBRE` -> confirmación `MOTOMAN_OK` -> `PINCHER_P3` -> `HANDSHAKE_E4`).
