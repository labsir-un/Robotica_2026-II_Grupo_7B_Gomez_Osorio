# Responsables del equipo y bitácora - Estación 3 (PhantomX Pincher X100 P3)

**Universidad Nacional de Colombia, Sede Bogotá | LabSIR**  
**Curso:** Robótica Industrial 2026-II  
**Subsistema:** Estación 3 - manipulador auxiliar PhantomX Pincher X100 (P3), visión artificial, HMI PyQt6 e integración en ROS 2.  
**Base ROS 2, comunicación Dynamixel y cinemática del Pincher:** [Repositorio del curso - Laboratorio No. 05](https://github.com/labsir-un/Robotica_2026-II_Grupo_7B_Gomez_Osorio).

---

## 1. Matriz de responsabilidades (Cuadro 4)

| Integrante | Rol principal | Evidencia en el repositorio |
|---|---|---|
| **Samuel David Osorio Gutiérrez** | Arquitectura ROS 2, visión/Kalman/RL, cinemática `TOP_DOWN`, piso Z, HMI PyQt6 e integración (continuidad del Lab 5) | `src/pincher_vision/`, `src/pincher_pvc_assembly/`, `src/pincher_hmi/`, `hardware/`, pruebas `pytest` (`37/37`) |
| **Santiago Gómez Camargo** | Programación, ensayos en laboratorio, calibración experimental y validación de ciclos (coautor Lab 5) | `src/pincher_pvc_assembly/`, `09_pruebas_resultados/`, validación física y video |
| **Alejandro Ramírez** | Diseño, pruebas de integración, documentación técnica y diapositivas | `01_arquitectura_global/`, `anexos/`, `09_pruebas_resultados/` |
| **Nirvana Cerón** | Alistamiento de accesorios y fixtures, pruebas experimentales y soporte documental | `08_simulaciones_cad/`, `09_pruebas_resultados/` |
| **Ronan** | Apoyo en pruebas de estación, validación y registro de evidencias | `09_pruebas_resultados/`, `10_videos_evidencias/` |

---

## 2. Alcance de integración con Yaskawa Motoman MH6

Por tiempos de laboratorio no logramos acoplar físicamente el manipulador industrial Yaskawa Motoman MH6, que quedó a cargo de su subgrupo responsable. Aun así, el subsistema del **Pincher P3** deja lista toda la interfaz de exclusión mutua: el brazo sube a `SCAN`, libera la zona (`LIBRE`), espera la confirmación `MOTOMAN_OK` (por visión en vivo o desde el botón manual en la HMI), toma la zona como `PINCHER_P3` y cierra el ciclo con el protocolo `HANDSHAKE_E4`. Cualquier confirmación manual queda contabilizada en las métricas.

---

## 3. Bitácora técnica y aprendizajes

| Fecha | Hito técnico | Resultado / aprendizaje |
|---|---|---|
| Lab 5 (previo) | Configuración de ROS 2 Lyrical, `pincher_control`, `pincher_description`, comunicación AX-12A (`/dev/ttyDXL`), offsets de cero y cinemática FK/IK/Jacobiano. | Base reutilizada como underlay `phantom_ws` (ver [Laboratorio No. 05](https://github.com/labsir-un/Robotica_2026-II_Grupo_7B_Gomez_Osorio)). |
| 2026-12-15 | Creación del overlay `phantom_pvc_ws`: `pincher_vision`, `pincher_pvc_assembly`, `pincher_hmi` y `pincher_moveit_config`. | Pipeline completo de OpenCV, homografía, FSM E3 y HMI PyQt6 funcionando. |
| 2026-12-16 | Filtro de Kalman 2D (forma Joseph) y aprendizaje por refuerzo en línea (`online_rl_learner.py`), junto con pruebas iniciales de detección y reproceso. | Reducción de jitter superior al 45 % y descarte aprendido de falsos positivos (`fondo_fp`). |
| 2026-12-17 | Corrida sostenida en receta `E2` (14/14 ciclos `E2_APROBADO` seguidos), ajuste en L sobre cresta medial, *snap* de Kalman, ataque vertical `TOP_DOWN`, límite `shoulder <= 52°` y piso rígido Z (`-20/-70 mm`). | **14/14 ciclos aprobados** (`22.26 ± 1.63 s`) y **37/37 pruebas unitarias aprobadas** en `pytest`. |
