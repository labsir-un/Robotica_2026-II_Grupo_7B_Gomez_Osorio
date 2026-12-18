# Guía Práctica: Grabación de Simulaciones en RViz2 (WSL2 + Windows 11)

Esta guía explica cómo abrir la escena de simulación de **RViz2** usando el archivo preconfigurado [`pincher_lab5.rviz`](pincher_lab5.rviz), grabar los movimientos del **PhantomX Pincher X100** (incluyendo el trazado virtual de figuras con `Marker` de la Actividad 14) y unir la introducción oficial de **LabSIR**.

---

## 1. Lanzar la simulación en RViz2 y el Menú Interactivo

Con el entorno de ROS 2 Lyrical ya configurado según los repositorios base de LabSIR:

```bash
# Terminal 1 (Ubuntu 26.04 WSL2) — Controlador simulado + RViz2 del Lab 05
ros2 launch pincher_control pincher_system.launch.py \
    motor_model:=ax12a \
    use_hardware:=false \
    use_meshes:=true \
    start_gui:=false \
    start_rviz:=false &

rviz2 -d ~/ros2_lyrical/phantom_ws/src/pincher_control/pincher_control/docs/pincher_lab5.rviz
```

```bash
# Terminal 2 (Ubuntu 26.04 WSL2) — Menú de Actividades (4 a 15)
python3 ~/ros2_lyrical/phantom_ws/src/pincher_control/pincher_control/Menu.py
```

> **Encuadre recomendado:** Coloca **RViz2** a la izquierda (65 % de la pantalla) y **`Menu.py`** a la derecha (35 %) para que en el video se observe tanto la animación 3D (y la línea roja del `Marker` `/pincher/trazo_figura`) como la actividad activa y la telemetría en vivo.

---

## 2. Métodos de grabación

### Opción A — OBS Studio en Windows 11 (Recomendada: 1080p 60 fps por NVENC)
Como WSLg muestra RViz2 y Tkinter como ventanas nativas de Windows 11, OBS Studio las graba sin afectar el rendimiento de la simulación:

1. Abre **OBS Studio** y agrega en **Fuentes (`+`)** una **Captura de pantalla** (para RViz2 + `Menu.py` juntos) o una **Captura de ventana** seleccionando `[rviz2]` (método *Windows 10 1903 y superior*).
2. En **Ajustes → Salida**, selecciona formato **`mp4`**, codificador **NVIDIA NVENC H.264**, `1920x1080`, `30` o `60 fps`.
3. Inicia la grabación, ejecuta las actividades desde `Menu.py` y detén la grabación.

### Opción B — Grabación nativa de Windows 11 (sin programas externos)
- **Recortes (Snipping Tool):** Pulsa `Win + Shift + R`, selecciona el área de RViz2 + `Menu.py` y pulsa **Iniciar**. Guarda directamente en `.mp4`.
- **Xbox Game Bar:** Haz clic en la ventana de RViz2 y pulsa `Win + Alt + R` para iniciar/detener la captura.

### Opción C — Grabación directa por consola WSL2 con `ffmpeg`
Usa el script incluido en [`../scripts/grabar_rviz2.sh`](../scripts/grabar_rviz2.sh):

```bash
chmod +x ~/ros2_lyrical/phantom_ws/src/pincher_control/pincher_control/scripts/grabar_rviz2.sh

# Graba la pantalla WSLg a 30 fps (detén con Ctrl+C)
~/ros2_lyrical/phantom_ws/src/pincher_control/pincher_control/scripts/grabar_rviz2.sh ~/Videos/lab5_act14.mp4
```

Para capturar solo el rectángulo exacto de la ventana de RViz2:

```bash
# Haz clic sobre RViz2 para leer su posición y tamaño
xwininfo | grep -E "Absolute upper-left|Width:|Height:"

# Pasa WxH y X,Y al script
~/ros2_lyrical/phantom_ws/src/pincher_control/pincher_control/scripts/grabar_rviz2.sh ~/Videos/rviz_solo.mp4 1280x800 60,60
```

---

## 3. Pegar la introducción oficial de LabSIR al inicio

Descarga la introducción oficial del laboratorio desde el enlace de la guía:  
`https://drive.google.com/file/d/1wSxw7m7n5hX0tkc8COHOLLAxTx3BqQSe/view?usp=sharing`

Para concatenar `intro_labsir.mp4` + tu grabación con `ffmpeg` (homologando resolución a `1920x1080 @ 30 fps`):

```bash
ffmpeg -i intro_labsir.mp4 -i video_actividades.mp4 \
  -filter_complex "\
    [0:v]scale=1920:1080:force_original_aspect_ratio=decrease,pad=1920:1080:(ow-iw)/2:(oh-ih)/2,fps=30,format=yuv420p[v0]; \
    [1:v]scale=1920:1080:force_original_aspect_ratio=decrease,pad=1920:1080:(ow-iw)/2:(oh-ih)/2,fps=30,format=yuv420p[v1]; \
    [v0][v1]concat=n=2:v=1:a=0[vout]" \
  -map "[vout]" -c:v libx264 -crf 20 -preset medium entrega_actividades_final.mp4
```

*(Para la coreografía de la Actividad 15, añade la pista de audio en DaVinci Resolve o con `-map` de audio en `ffmpeg` para sincronizar el arranque exacto con "Pedro, Pedro, Pe-".)*

---

## 4. Checklist de videos requeridos en la entrega

- [ ] Introducción oficial de **LabSIR** al principio de cada video.
- [ ] **Actividad 4:** Movimiento individual de las 5 juntas (3 posiciones + regreso a referencia).
- [ ] **Actividad 7:** Movimiento simultáneo de las 5 configuraciones.
- [ ] **Actividad 8:** Movimiento secuencial (Base → Hombro → Codo → Muñeca → Pinza).
- [ ] **Actividad 13:** Carga/reproducción de las 8 poses en `poses_pincher.yaml`, ajuste de tiempo y detención con **STOP**.
- [ ] **Actividad 14:** Trazado de figura leyendo `actividad_14.yaml` (trazo visible en RViz2 o marcador físico).
- [ ] **Actividad 15 (video completo aparte):** Coreografía *"Pedro, Pedro, Pe-"* (50 s continuos desde `actividad_15.yaml`).
