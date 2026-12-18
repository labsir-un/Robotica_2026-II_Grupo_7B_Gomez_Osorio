#!/usr/bin/env bash
# Script de grabación de simulaciones RViz2 en Ubuntu WSL2 (ROS 2 Lyrical)
# Uso: ./grabar_rviz2.sh [ruta_salida.mp4] [WxH] [X,Y]
# Ejemplo: ./grabar_rviz2.sh ~/Videos/lab5_act14.mp4 1280x800 60,60

set -e

SALIDA="${1:-$HOME/Videos/rviz2_lab5_$(date +%Y%m%d_%H%M%S).mp4}"
RESOLUCION="${2:-1920x1080}"
OFFSET="${3:-0,0}"
DISPLAY_ACTUAL="${DISPLAY:-:0}"

mkdir -p "$(dirname "$SALIDA")"

if ! command -v ffmpeg >/dev/null 2>&1; then
    echo "[ERROR] ffmpeg no está instalado. Ejecuta: sudo apt install -y ffmpeg"
    exit 1
fi

echo "============================================================"
echo " Grabando pantalla WSLg ($DISPLAY_ACTUAL)"
echo " Resolución: $RESOLUCION | Offset: +$OFFSET"
echo " Archivo:    $SALIDA"
echo " Pulsa Ctrl+C para detener y cerrar el MP4 limpiamente."
echo "============================================================"

ffmpeg -y \
    -video_size "$RESOLUCION" \
    -framerate 30 \
    -f x11grab \
    -i "${DISPLAY_ACTUAL}+${OFFSET}" \
    -c:v libx264 \
    -preset fast \
    -crf 20 \
    -pix_fmt yuv420p \
    "$SALIDA"

echo "[OK] Video guardado en: $SALIDA"
