# 07 - Interfaz humano-máquina (HMI industrial en PyQt6)

El código de la interfaz se encuentra en [`../src/pincher_hmi/`](../src/pincher_hmi/).

## Funciones implementadas en `hmi_gui.py`

- **Panel de línea E1-E4:** estado de las cuatro estaciones, semáforo de la zona compartida (`LIBRE`, `PINCHER_P3`, `MOTOMAN_MH6`) y progreso del lote.
- **Operación y recetas:** selección de modos `C` y `E`, recetas `C0`, `E1`, `E2` y `E3`, y botones `HOME`, `SCAN`, `START AUTO`, `STOP`, `NEXT STEP`, `RESET / REARME` y `E-STOP`.
- **Visión en vivo y refuerzo RL:** vista de `/vision/imagen_procesada`, ajuste HSV en directo, control y reinicio del Filtro de Kalman, captura manual de evidencias y botones de refuerzo (`+1`, `-1` y corrección supervisada).
- **Telemetría y registro:** barras de las 5 juntas (`/joint_states`), lectura del TCP por cinemática directa, ajuste fino persistente de offsets XYZ (`±0.5 cm`), tabla de alarmas/eventos y exportación de métricas CSV/JSON.
