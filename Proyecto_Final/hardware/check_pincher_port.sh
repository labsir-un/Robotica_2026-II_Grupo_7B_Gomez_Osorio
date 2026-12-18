#!/usr/bin/env bash
set -u

echo "=== 1) Grupos del usuario ==="
GROUPS_OUT="$(id -nG)"
echo "Grupos: $GROUPS_OUT"
if echo "$GROUPS_OUT" | grep -qw dialout; then
  echo "[OK] Usuario pertenece a dialout"
else
  echo "[WARN] Usuario NO pertenece a dialout (ejecuta: sudo usermod -aG dialout \$USER)"
fi

echo
echo "=== 2) Módulos USB-serial cargados en WSL2 ==="
lsmod | grep -E '^(vhci_hcd|usbserial|ftdi_sio|cp210x|ch341|cdc_acm)\b' || echo "[WARN] Ningún módulo USB-serial cargado"

echo
echo "=== 3) Dispositivos USB visibles en WSL2 (lsusb) ==="
lsusb

echo
echo "=== 4) Puertos seriales detectados ==="
shopt -s nullglob
PORTS=()
for cand in /dev/ttyDXL /dev/ttyOpenCR /dev/ttyUSB* /dev/ttyACM*; do
  if [ -e "$cand" ]; then
    PORTS+=("$cand")
  fi
done

if [ ${#PORTS[@]} -eq 0 ]; then
  echo "No hay puertos seriales conectados todavía en WSL2."
  echo "Desde Windows PowerShell ejecuta: usbipd list  y luego  usbipd attach --wsl --busid <BUSID>"
else
  for p in "${PORTS[@]}"; do
    ls -l "$p"
    if [ -r "$p" ] && [ -w "$p" ]; then
      echo "  [OK] Permisos de lectura y escritura en $p"
    else
      echo "  [ERROR] Sin permisos rw en $p"
    fi
    real_dev="$(basename "$(readlink -f "$p")")"
    lat_file="/sys/bus/usb-serial/devices/${real_dev}/latency_timer"
    if [ -f "$lat_file" ]; then
      echo "  [INFO] latency_timer ($real_dev) = $(cat "$lat_file") ms (ideal para Dynamixel: 1 ms)"
    fi
  done
fi

echo
echo "=== 5) Enlaces persistentes (/dev/serial/by-id) ==="
if [ -d /dev/serial/by-id ]; then
  ls -l /dev/serial/by-id/
else
  echo "(sin enlaces /dev/serial/by-id actualmente)"
fi
