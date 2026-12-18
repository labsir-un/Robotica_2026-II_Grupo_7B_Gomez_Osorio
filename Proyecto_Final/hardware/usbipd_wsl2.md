# Configuración de hardware USB en Windows y WSL2 (Ubuntu 26.04)

## 1. Instalación de la regla udev en Ubuntu / WSL2

```bash
sudo cp hardware/99-dynamixel-pincher.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
sudo usermod -aG dialout,video "$USER"
```

Esta regla crea el enlace persistente `/dev/ttyDXL`, fija `latency_timer=1 ms` en adaptadores FTDI para trabajar a 1 Mbps sin pérdida de paquetes y bloquea interferencias de `ModemManager`.

## 2. Adjuntar el adaptador Dynamixel y la cámara desde Windows

Abrir PowerShell como Administrador:

```powershell
usbipd list
usbipd attach --wsl Ubuntu-26.04 --busid <BUSID_SERIAL_FTDI>
usbipd attach --wsl Ubuntu-26.04 --busid <BUSID_WEBCAM>
```

Si se prefiere dejar la cámara en Windows sin pasarla por `usbipd`, basta con adjuntar el adaptador Dynamixel y lanzar el sistema con `camera_device:=0 use_windows_bridge:=true` para usar el puente binario de imágenes (`windows_camera_bridge.py`).

## 3. Verificación de permisos y latencia en WSL2

```bash
bash hardware/check_pincher_port.sh
ls -la /dev/ttyDXL /dev/video*
```
