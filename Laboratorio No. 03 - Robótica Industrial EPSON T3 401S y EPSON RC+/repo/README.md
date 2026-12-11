# Laboratorio No. 03: Manipulador SCARA EPSON T3-401S

**Asignatura:** Robótica (2026-II)  
**Institución:** Universidad Nacional de Colombia, Sede Bogotá (LabSIR)  
**Estudiantes:** Samuel David Osorio Gutiérrez, Santiago Gómez Camargo  
**Equipo y entorno:** EPSON SCARA T3-401S (`Junior`) · EPSON RC+ 7.0 (v7.5.2) · SPEL+

---

## Descripción general

Documentación técnica del análisis, puesta en marcha y operación del manipulador SCARA **EPSON T3-401S** en el LabSIR. El proyecto cubre la comparación técnica frente a brazos antropomórficos de 6 ejes, la configuración y el manejo manual en EPSON RC+ 7.0, el montaje de un gripper neumático por vacío controlado con `DO_09` y `DI_09`, y la ejecución del recorrido del caballo de ajedrez (30/30) con dos huevos frescos sobre una cubeta de `6×5` sin colisiones.

El repositorio incluye la documentación por tema, los planos de ingeniería trazados en AutoCAD 2027 (`.dwg`, `.pdf` y `.svg`), el modelo 3D del gripper (`.stp` y `.stl`), las capturas de EPSON RC+ 7.0, las fotografías del montaje físico y el programa final en **SPEL+** (`code/Main.prg`).

---

## Contenido

| Tema | Documento |
| :--- | :--- |
| Comparativa del EPSON T3-401S frente a Yaskawa Motoman MH6 y ABB IRB 140 | [`docs/01_comparativa_manipuladores.md`](./docs/01_comparativa_manipuladores.md) |
| Configuración y posición `Home` (`J1 = 204800` pulsos, `J2–J4` en `0` y orden `Hordr`) | [`docs/02_configuracion_home.md`](./docs/02_configuracion_home.md) |
| Movimiento manual (*jogging*) articular y cartesiano | [`docs/03_jogging_articular_cartesiano.md`](./docs/03_jogging_articular_cartesiano.md) |
| Niveles de velocidad manual y estados de potencia del robot | [`docs/04_velocidades_y_potencia.md`](./docs/04_velocidades_y_potencia.md) |
| Arquitectura, comunicación y procesos de EPSON RC+ 7.0 (v7.5.2) | [`docs/05_arquitectura_epson_rc.md`](./docs/05_arquitectura_epson_rc.md) |
| Generación de trayectorias en SPEL+ frente a RoboDK y ABB RobotStudio | [`docs/06_trayectorias_spel_vs_plataformas.md`](./docs/06_trayectorias_spel_vs_plataformas.md) |
| Análisis comparativo de plataformas: EPSON RC+ 7.0, RoboDK y ABB RobotStudio | [`docs/07_comparativa_plataformas.md`](./docs/07_comparativa_plataformas.md) |
| Diseño, circuito neumático, E/S (`DI_09`/`DO_09`) y CAD del gripper por vacío | [`docs/08_gripper_neumatico_vacio.md`](./docs/08_gripper_neumatico_vacio.md) |
| Rutina del caballo de ajedrez (30/30) para dos huevos, plano y matrices `6×5` | [`docs/09_rutina_caballo_30_30.md`](./docs/09_rutina_caballo_30_30.md) |
| Código fuente SPEL+ (`Main.prg`) y video de demostración | [`docs/10_anexo_codigo_y_video.md`](./docs/10_anexo_codigo_y_video.md) |

---

## Estructura del repositorio

```text
repo/
├── README.md                                       # Portada e índice del repositorio
├── .gitignore                                      # Reglas de exclusión para Git y archivos temporales
├── docs/
│   ├── 01_comparativa_manipuladores.md             # Comparativa técnica T3-401S, MH6 e IRB 140
│   ├── 02_configuracion_home.md                    # Posición Home (HomeSet) y orden Hordr
│   ├── 03_jogging_articular_cartesiano.md          # Operación manual articular y cartesiana
│   ├── 04_velocidades_y_potencia.md                # Niveles de velocidad manual y potencia
│   ├── 05_arquitectura_epson_rc.md                 # Arquitectura, comunicación y flujo en RC+ 7.0
│   ├── 06_trayectorias_spel_vs_plataformas.md      # Trayectorias en SPEL+, RAPID y RoboDK
│   ├── 07_comparativa_plataformas.md               # Comparativa entre RC+ 7.0, RoboDK y RobotStudio
│   ├── 08_gripper_neumatico_vacio.md               # Gripper neumático por vacío y E/S digitales
│   ├── 09_rutina_caballo_30_30.md                  # Rutina del caballo 30/30, plano y diagrama de flujo
│   └── 10_anexo_codigo_y_video.md                  # Código fuente SPEL+ y video de demostración
├── code/
│   └── Main.prg                                    # Código fuente SPEL+ (rutina caballo 30/30)
├── cad/
│   ├── GripperEA_RC7.stp                           # Modelo CAD 3D editable del gripper por vacío
│   ├── GripperEA_RC7.stl                           # Malla 3D STL del gripper
│   ├── circuito_neumatico_gripper.dwg              # Plano ISO A3 electro-neumático (AutoCAD 2027)
│   └── plano_cubeta_caballo_6x5.dwg                # Plano ISO A3 cubeta 6x5 y caballo (AutoCAD 2027)
└── assets/
    ├── images/                                     # Capturas de EPSON RC+, matrices y fotos del LabSIR
    └── diagrams/                                   # Planos exportados en SVG y PDF
        ├── circuito_neumatico_gripper.{svg,pdf}
        └── plano_cubeta_caballo_6x5.{svg,pdf}
```
