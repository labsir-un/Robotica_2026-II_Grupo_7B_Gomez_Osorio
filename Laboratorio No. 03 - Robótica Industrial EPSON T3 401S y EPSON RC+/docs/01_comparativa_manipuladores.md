# Comparativa del EPSON T3-401S frente al Motoman MH6 y ABB IRB 140

El **EPSON T3-401S** es un manipulador **SCARA** (*Selective Compliance Assembly Robot Arm*) de 4 grados de libertad (`RRP-R`) con controlador integrado en la base (*All-in-One*).

A diferencia de los brazos antropomórficos `6R` usados en las prácticas anteriores (el **Yaskawa Motoman MH6** y el **ABB IRB 140**), que orientan la herramienta en cualquier ángulo tridimensional, el T3-401S prioriza rigidez sobre el eje vertical `Z`, flexibilidad lateral en el plano `XY` y tiempos de ciclo cortos en operaciones planares.

---

## Especificaciones técnicas comparadas

| Parámetro técnico | EPSON T3-401S | Yaskawa Motoman MH6 | ABB IRB 140 (6/0.8) |
| :--- | :--- | :--- | :--- |
| **Arquitectura cinemática** | SCARA (`RRP-R`) | Antropomórfico articulado (`6R`) | Antropomórfico articulado (`6R`) |
| **Grados de libertad (GDL)** | 4 (`J1, J2, J3, J4`) | 6 (`S, L, U, R, B, T`) | 6 (`A1–A6`) |
| **Alcance máximo** | 400 mm (Brazo 1: 225 mm + Brazo 2: 175 mm) | 1422 mm (horizontal) | 810 mm |
| **Carrera vertical (`Z`)** | 150 mm (`J3` prismático) | Definida por envolvente esférica 3D | Definida por envolvente esférica 3D |
| **Carga útil** | 1 kg nominal / 3 kg máx. | 6 kg | 6 kg |
| **Velocidad máxima** | `J1+J2`: 3700 mm/s (PTP; 2000 mm/s CP horizontal), `J3 (Z)`: 1000 mm/s, `J4 (U)`: 2600 °/s | `S`: 220 °/s, `L`: 200 °/s, `U`: 220 °/s, `R`: 410 °/s, `B`: 410 °/s, `T`: 610 °/s | `A1`: 200 °/s, `A2`: 200 °/s, `A3`: 260 °/s, `A4`: 360 °/s, `A5`: 360 °/s, `A6`: 450 °/s (TCP máx. 2500 mm/s) |
| **Repetibilidad** | ±0.02 mm (`XY` / `Z`), ±0.02° (`U`) | ±0.08 mm | ±0.03 mm (ISO 9283) |
| **Rango articular principal** | `J1`: ±132°, `J2`: ±141°, `J3`: 150 mm, `J4`: ±360° | `S`: ±170°, `L`: +155°/-90°, `U`: +250°/-175°, `R`: ±180°, `B`: +225°/-45°, `T`: ±360° | `A1`: ±180°, `A2`: +110°/-90°, `A3`: +50°/-230°, `A4`: ±200°, `A5`: ±115°, `A6`: ±400° |
| **Peso del manipulador** | 16 kg (sin cables, controlador integrado) | 130 kg (sin armario controlador) | 98 kg (sin armario controlador) |
| **Controlador y montaje** | Integrado (*All-in-One*), montaje de mesa | Externo (`DX100`), montaje en suelo, pared o techo | Externo (`IRC5`), montaje en cualquier ángulo (`IP67`) |
| **E/S digitales estándar** | 18 entradas / 12 salidas estándar + 6 entradas / 4 salidas `Hand I/O` en brazo | Expansibles en armario controlador y buses de campo | Tarjetas de E/S y buses de campo en `IRC5` |
| **Entorno y lenguaje nativo** | EPSON RC+ 7.0 (`SPEL+`) | MotoSim / RoboDK (`INFORM`) | ABB RobotStudio (`RAPID`) |
| **Aplicaciones típicas** | *Pick & place* rápido, paletizado ligero, ensamblaje vertical | Soldadura, manipulación de gran alcance, *machine tending* | Ensamblaje 3D, dosificación, corte, *pick & place* multiángulo |

---

## Diferencias cinemáticas y de espacio de trabajo

```mermaid
flowchart LR
    subgraph SCARA["EPSON T3-401S (4 GDL - RRP-R)"]
        direction LR
        S1["J1: Rotación Z<br/>(±132°)"] --> S2["J2: Rotación Z<br/>(±141°)"] --> S3["J3: Traslación Z<br/>(150 mm)"] --> S4["J4: Rotación U<br/>(±360°)"]
    end

    subgraph ART["Motoman MH6 / ABB IRB 140 (6 GDL - 6R)"]
        direction LR
        A1["Ejes 1-3: Posicionamiento 3D<br/>(cintura, hombro, codo)"] --> A2["Ejes 4-6: Muñeca esférica<br/>(roll, pitch, yaw)"]
    end
```

* **Volumen de trabajo:** el T3-401S barre un cilindro hueco con radio externo de `400 mm`, una zona muerta alrededor de la base (limitada por `J2` en `±141°`) y una carrera vertical fija de `150 mm`. En contraste, el MH6 (`1422 mm`) y el IRB 140 (`810 mm`) forman envolventes esféricas amplias que permiten aproximarse a la pieza desde múltiples ángulos.
* **Orientación de la herramienta:** en el SCARA solo se gira el eje vertical `U` (`J4`), por lo que la ventosa permanece perpendicular a la mesa en todo el recorrido. Para tomar huevos de una cubeta esa restricción simplifica la cinemática y evita inclinaciones no deseadas. En cambio, tareas como soldadura en ángulo o inserciones oblicuas requieren los 6 ejes del IRB 140 o del MH6.
* **Espacio en planta y repetibilidad:** al integrar el controlador dentro de la base (`16 kg` en total), el T3-401S prescinde de armario externo y cableado pesado de potencia. Además, su repetibilidad de `±0.02 mm` supera la del MH6 (`±0.08 mm`) y la del IRB 140 (`±0.03 mm`), una ventaja directa en celdas de mesa compactas como las del LabSIR.

---

[Inicio](../README.md) | [Configuración Home →](./02_configuracion_home.md)
