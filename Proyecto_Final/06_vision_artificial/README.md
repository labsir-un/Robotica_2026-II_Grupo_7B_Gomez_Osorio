# 06 - Visión artificial, Kalman 2D y aprendizaje por refuerzo

Todo el código del módulo de percepción está en [`../src/pincher_vision/`](../src/pincher_vision/):

- **`pvc_detector.py`:** segmentación HSV con ecualización CLAHE en espacio LAB, exclusión estable del disco blanco central (con memoria ante oclusión en `_recover_known_white_bases`), clasificación de 4 geometrías (`codo_pvc`, `union_pvc`, `tee_pvc`, `tubo_pvc` más `incierta`), estimación del vector lateral sobre la cresta medial en L (`_fit_true_l_elbow_legs`) y homografía planar (`HomographyMapper`).
- **`kalman_tracker.py`:** Filtro de Kalman 2D escrito en NumPy (`KalmanPoint2D` en forma Joseph con amortiguamiento `0.85` y piso diagonal `+0.35`, junto con `PvcKalmanTracker`: compuerta de Mahalanobis `4.5`, `3` hits mínimos, *coasting* de `6` frames, suavizado circular de `yaw_deg` y *snap* limpio cuando cambia la rama del codo).
- **`online_rl_learner.py`:** módulo de aprendizaje por refuerzo en línea con 12 características invariantes, política softmax entrenada con REINFORCE y *baseline*, clase `fondo_fp` para falsos positivos, buffer de *Experience Replay* (500 muestras), fusión *Product of Experts* y Bandit HSV UCB1.
- **`pvc_vision_node.py` y `windows_camera_bridge.py`:** captura multi-fuente (V4L2 en Linux con recuperación `MJPG/YUYV`, puente binario Windows -> WSL2 sin firewall, stream RTSP/HTTP y cámara sintética) más soporte opcional para YOLOv8 (`ultralytics`).
- **Pruebas unitarias (`27/27 passed`):** [`../src/pincher_vision/test/`](../src/pincher_vision/test/).
