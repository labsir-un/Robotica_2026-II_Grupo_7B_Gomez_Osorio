#!/usr/bin/env python3
"""
Captura y guarda automáticamente las gráficas en alta resolución (PNG)
para las Actividades 5, 9 y 10 conectándose al controlador ROS 2 activo
(hardware real o simulación use_hardware:=false).

Uso:
    source ~/ros2_lyrical/phantom_ws/install/setup.bash
    python3 scripts/capturar_graficas_ros2.py --actividades 5 9 10
"""

import argparse
import math
import os
import sys
import time
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

MODULE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if MODULE_DIR not in sys.path:
    sys.path.insert(0, MODULE_DIR)

import Lab_5 as lab

GRAF_DIR = os.path.join(MODULE_DIR, 'docs', 'graficas')


def capturar_act5(nodo, monitor, pub):
    out_dir = os.path.join(GRAF_DIR, 'calibracion')
    os.makedirs(out_dir, exist_ok=True)
    posiciones = [
        [  0.0,   0.0,   0.0,   0.0,   0.0],
        [  8.0, -30.0,  16.0, -18.0,   4.0],
        [-28.0,  19.0, -36.0,  24.0, -10.0],
        [ 50.0, -34.0,  28.0, -42.0,   8.0],
        [ 35.0,  30.0,  19.5,  10.0,   0.0],
        [-11.0, -21.0,  -8.0, -14.0,  -4.0],
        [  0.0,   0.0,   0.0,   0.0,   0.0],
    ]
    errores = {j: [] for j in lab.NOMBRES_JUNTAS}
    for pos in posiciones:
        msg = lab.enviar_posicion(nodo, pub, pos, err=None)
        if msg is None:
            continue
        lab.esperar_posicion(monitor, msg.name, pos)
        lectura = monitor.leer_junta()
        for i, j in enumerate(msg.name):
            errores[j].append(round(pos[i] - float(lectura[j]), 6))

    nuevos_err = []
    for idx, art in enumerate(lab.NOMBRES_JUNTAS, start=1):
        serie = errores[art][1:-1] if len(errores[art]) > 2 else errores[art]
        prom = round(sum(serie) / len(serie), 4)
        emax = round(max(abs(e) for e in serie), 4)
        nuevos_err.append(prom)
        print(f"[Act 5] {art.upper():8s} | Máx: {emax:.4f}° | Promedio: {prom:+.4f}°")

        fig, ax = plt.subplots()
        bar = ax.bar([f'Posición {i+1}' for i in range(len(serie))], serie)
        ax.bar_label(bar, padding=3)
        margen = (max(serie) - min(serie)) * 0.25 or 0.5
        ax.set_ylim(min(min(serie), 0) - margen, max(max(serie), 0) + margen)
        ax.axhline(y=prom, color='crimson', linestyle='--', linewidth=1.5, label=f'Promedio: {prom:.2f}°')
        ax.axhline(0, color='black', linewidth=1)
        ax.set_title(art.upper())
        ax.set_xlabel('Posiciones')
        ax.set_ylabel('Error (°)')
        ax.legend()
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, f'calibracion_junta_{idx}.png'), dpi=180)
        plt.close(fig)
    return nuevos_err


def capturar_act9(nodo, monitor, pub, err):
    out_dir = os.path.join(GRAF_DIR, 'interpolacion')
    os.makedirs(out_dir, exist_ok=True)
    q0 = [ 35.0,  30.0,  19.5,  10.0,  0.0]
    qf = [-11.0, -21.0,  -8.0, -14.0, -4.0]

    t_lin, des_lin, med_lin = lab.ejecutar_trayectoria(nodo, monitor, pub, err, q0, qf, T=4.0, metodo='lineal')
    t_qui, des_qui, med_qui = lab.ejecutar_trayectoria(nodo, monitor, pub, err, q0, qf, T=4.0, metodo='quintica')

    for art in lab.NOMBRES_JUNTAS:
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.3), sharey=True)
        datos = med_lin[art] + des_lin[art] + med_qui[art] + des_qui[art]
        margen = (max(datos) - min(datos)) * 0.15 or 5.0
        ylim = (min(datos) - margen, max(datos) + margen)

        ax1.plot(t_lin, med_lin[art], linewidth=1.8, label='Medida')
        ax1.plot(t_lin, des_lin[art], color='tab:orange', linestyle='--', linewidth=1.8, label='Deseada')
        ax1.axhline(0, color='black', linewidth=1)
        ax1.set_ylim(ylim)
        ax1.set_xlim(0, t_lin[-1])
        ax1.set_title('Interpolación Lineal')
        ax1.set_xlabel('Tiempo (s)')
        ax1.set_ylabel('Posición (°)')
        ax1.grid(True, alpha=0.25)
        ax1.legend()

        ax2.plot(t_qui, med_qui[art], color='crimson', linewidth=1.8, label='Medida')
        ax2.plot(t_qui, des_qui[art], color='tab:green', linestyle='--', linewidth=1.8, label='Deseada')
        ax2.axhline(0, color='black', linewidth=1)
        ax2.set_ylim(ylim)
        ax2.set_xlim(0, t_qui[-1])
        ax2.set_title('Interpolación Quíntica')
        ax2.set_xlabel('Tiempo (s)')
        ax2.grid(True, alpha=0.25)
        ax2.legend()

        fig.suptitle(f'Actividad 9 — {art.upper()}')
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, f'act9_{art}.png'), dpi=180)
        plt.close(fig)
    print(f'[OK] Gráficas Actividad 9 guardadas en {out_dir}')


def capturar_act10(nodo, monitor, pub, err, articulacion='waist'):
    out_dir = os.path.join(GRAF_DIR, 'sinusoidal')
    os.makedirs(out_dir, exist_ok=True)
    idx = lab.NOMBRES_JUNTAS.index(articulacion)
    pruebas = [(20.0, 0.2), (20.0, 0.5), (40.0, 0.2), (40.0, 0.5)]
    dt = 0.05

    fig, axes = plt.subplots(2, 2, figsize=(11, 7.5))
    for k, (A, f) in enumerate(pruebas):
        base = [0.0, 0.0, 0.0, 0.0, 0.0]
        lab.enviar_posicion(nodo, pub, base, err)
        lab.esperar_posicion(monitor, lab.NOMBRES_JUNTAS, base)

        T = max(6.0, 2.0 / f)
        pasos = int(T / dt)
        tiempos, q_des, q_med = [], [], []
        t_ini = time.perf_counter()

        for paso in range(pasos + 1):
            t_obj = paso * dt
            ang = A * math.sin(2.0 * math.pi * f * t_obj)
            pos = base.copy()
            pos[idx] = ang
            if lab.enviar_posicion(nodo, pub, pos, err) is None:
                break
            while (time.perf_counter() - t_ini) < t_obj + dt:
                rclpy.spin_once(monitor, timeout_sec=0.01)
            tiempos.append(time.perf_counter() - t_ini)
            q_des.append(ang)
            q_med.append(monitor.angulos_deg.get(articulacion, float('nan')))

        errores = [d - m for d, m in zip(q_des, q_med)]
        emax = max(abs(e) for e in errores)
        rmse = math.sqrt(sum(e**2 for e in errores) / len(errores))
        print(f'[Act 10] Prueba {k+1} | A={A}°, f={f} Hz | Máx={emax:.2f}° | RMSE={rmse:.2f}°')

        ax = axes[k // 2][k % 2]
        ax.plot(tiempos, q_med, color='tab:blue', linewidth=1.8, label='Medida')
        ax.plot(tiempos, q_des, color='crimson', linestyle='--', linewidth=1.5, label='Deseada')
        ax.axhline(0, color='black', linewidth=0.8)
        ax.set_title(f'A = {A}°, f = {f} Hz | Máx: {emax:.2f}° | RMSE: {rmse:.2f}°')
        ax.set_xlabel('Tiempo (s)')
        ax.set_ylabel('Posición (°)')
        ax.grid(True, alpha=0.25)
        ax.legend()

    fig.suptitle(f'Actividad 10 — Trayectoria Sinusoidal en {articulacion.upper()}')
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, f'act10_sinusoidal_{articulacion}.png'), dpi=180)
    plt.close(fig)
    print(f'[OK] Gráfica Actividad 10 guardada en {out_dir}')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--actividades', nargs='+', type=int, default=[9, 10], choices=[5, 9, 10])
    args = parser.parse_args()

    err = [0.12, 0.14, 0.20, -0.32, 0.25]
    rclpy.init()
    nodo = Node('capturador_graficas_lab5')
    pub = nodo.create_publisher(JointState, '/pincher/command', 10)
    monitor = lab.MonitorLocal()

    print('Esperando conexión con control_servo (/pincher/command)...')
    while pub.get_subscription_count() == 0 and rclpy.ok():
        time.sleep(0.1)

    try:
        if 5 in args.actividades:
            err = capturar_act5(nodo, monitor, pub)
        if 9 in args.actividades:
            capturar_act9(nodo, monitor, pub, err)
        if 10 in args.actividades:
            capturar_act10(nodo, monitor, pub, err)
    finally:
        monitor.destroy_node()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
