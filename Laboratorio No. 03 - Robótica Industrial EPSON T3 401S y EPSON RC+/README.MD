
# Laboratorio No. 03 — Robótica Industrial: EPSON T3-401S y EPSON RC+ 7.0

&lt;p&gt;
  &lt;img alt=&quot;EPSON T3-401S&quot; src=&quot;https://img.shields.io/badge/EPSON-T3--401S%20SCARA-00B0B9?logo=epson&amp;logoColor=white&quot;&gt;
  &lt;img alt=&quot;EPSON RC+ 7.0&quot; src=&quot;https://img.shields.io/badge/EPSON%20RC%2B-7.0%20(v7.5.2)-003399&quot;&gt;
  &lt;img alt=&quot;SPEL+&quot; src=&quot;https://img.shields.io/badge/Lenguaje-SPEL%2B-2E7D32&quot;&gt;
  &lt;img alt=&quot;Grados de libertad&quot; src=&quot;https://img.shields.io/badge/Cinem%C3%A1tica-4%20GDL%20(RRP--R)-546E7A&quot;&gt;
&lt;/p&gt;

**Asignatura:** Robótica (2026-II) — Grupo 7B  
**Institución:** Universidad Nacional de Colombia, Sede Bogotá (LabSIR)  
**Estudiantes:** [Samuel David Osorio Gutiérrez](https://www.google.com/search?q=https%3A%2F%2Fgithub.com%2FSamuelOsorio2023) · [Santiago Gómez Camargo](https://www.google.com/search?q=https%3A%2F%2Fgithub.com%2FSantiagoBlitzkrieg)  
**Profesores:** Pedro Fabián Cárdenas Herrera · Manuel Felipe Carranza Montenegro  
**Equipo y entorno:** EPSON SCARA T3-401S (`Junior`) · EPSON RC+ 7.0 (v7.5.2) · SPEL+

## Descripción general

Documentación técnica del análisis, puesta en marcha y operación del manipulador SCARA **EPSON T3-401S** (4 GDL) en el LabSIR. El trabajo abarca la comparación técnica frente a brazos antropomórficos de 6 ejes, la configuración segura de `Home`, la operación manual en **EPSON RC+ 7.0**, la integración de un **gripper neumático por vacío** gobernado por `DO_09` y `DI_09`, y la validación experimental en [code/Main.prg](https://www.google.com/search?q=.%2Fcode%2FMain.prg) del **reto del caballo de ajedrez (30/30)** con dos huevos frescos sobre una cubeta `6×5` sin colisiones.

El directorio reúne los diez documentos técnicos en [docs/](https://www.google.com/search?q=.%2Fdocs%2F), el programa final en [code/](https://www.google.com/search?q=.%2Fcode%2F), los modelos 3D y planos de AutoCAD 2027 en [cad/](https://www.google.com/search?q=.%2Fcad%2F), los diagramas exportados en [assets/diagrams/](https://www.google.com/search?q=.%2Fassets%2Fdiagrams%2F) y las capturas de EPSON RC+ 7.0 junto con fotografías del montaje físico en [assets/images/](https://www.google.com/search?q=.%2Fassets%2Fimages%2F).

## Índice de documentación

| N.º | Tema | Documento | Recursos vinculados |
| :---: | :--- | :--- | :--- |
| **01** | Comparativa del EPSON T3-401S frente a Motoman MH6 y ABB IRB 140 | [docs/01\_comparativa\_manipuladores.md](https://www.google.com/search?q=.%2Fdocs%2F01_comparativa_manipuladores.md) | — |
| **02** | Configuración `Home` (`HomeSet` en pulsos y secuencia `Hordr`) | [docs/02\_configuracion\_home.md](https://www.google.com/search?q=.%2Fdocs%2F02_configuracion_home.md) | [Home.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FHome.png) |
| **03** | Movimiento manual (*jogging*) articular y cartesiano | [docs/03\_jogging\_articular\_cartesiano.md](https://www.google.com/search?q=.%2Fdocs%2F03_jogging_articular_cartesiano.md) | [Posiciones.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FPosiciones.png) |
| **04** | Niveles de velocidad manual y estados de potencia | [docs/04\_velocidades\_y\_potencia.md](https://www.google.com/search?q=.%2Fdocs%2F04_velocidades_y_potencia.md) | [code/Main.prg](https://www.google.com/search?q=.%2Fcode%2FMain.prg) |
| **05** | Arquitectura, comunicación y procesos de EPSON RC+ 7.0 | [docs/05\_arquitectura\_epson\_rc.md](https://www.google.com/search?q=.%2Fdocs%2F05_arquitectura_epson_rc.md) | [Home.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FHome.png) · [Posiciones.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FPosiciones.png) |
| **06** | Trayectorias en SPEL+ frente a RoboDK y ABB RobotStudio | [docs/06\_trayectorias\_spel\_vs\_plataformas.md](https://www.google.com/search?q=.%2Fdocs%2F06_trayectorias_spel_vs_plataformas.md) | [code/Main.prg](https://www.google.com/search?q=.%2Fcode%2FMain.prg) |
| **07** | Comparativa de plataformas: RC+ 7.0, RoboDK y RobotStudio | [docs/07\_comparativa\_plataformas.md](https://www.google.com/search?q=.%2Fdocs%2F07_comparativa_plataformas.md) | — |
| **08** | Diseño del gripper neumático por vacío y circuito E/S | [docs/08\_gripper\_neumatico\_vacio.md](https://www.google.com/search?q=.%2Fdocs%2F08_gripper_neumatico_vacio.md) | [circuito\_neumatico\_gripper.svg](https://www.google.com/search?q=.%2Fassets%2Fdiagrams%2Fcircuito_neumatico_gripper.svg) · [GripperEA\_RC7.stp](https://www.google.com/search?q=.%2Fcad%2FGripperEA_RC7.stp) · [GripperEA\_RC7.stl](https://www.google.com/search?q=.%2Fcad%2FGripperEA_RC7.stl) |
| **09** | Rutina del caballo (30/30), plano `6×5` y matrices anticolisión | [docs/09\_rutina\_caballo\_30\_30.md](https://www.google.com/search?q=.%2Fdocs%2F09_rutina_caballo_30_30.md) | [plano\_cubeta\_caballo\_6x5.svg](https://www.google.com/search?q=.%2Fassets%2Fdiagrams%2Fplano_cubeta_caballo_6x5.svg) · [Organizacion.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FOrganizacion.png) |
| **10** | Código fuente SPEL+ completo y video de demostración | [docs/10\_anexo\_codigo\_y\_video.md](https://www.google.com/search?q=.%2Fdocs%2F10_anexo_codigo_y_video.md) | [code/Main.prg](https://www.google.com/search?q=.%2Fcode%2FMain.prg) |

## 1. Manipulador EPSON T3-401S y comparativa técnica

El **EPSON T3-401S** es un manipulador **SCARA** (`RRP-R`) de 4 GDL con controlador integrado en la base (*All-in-One*). A diferencia de los brazos `6R` utilizados en prácticas previas, restringe la rotación de la herramienta al eje vertical `U` (`J4`), manteniendo la ventosa perpendicular a la cubeta con mayor repetibilidad y ciclos más cortos en plano.

| Parámetro | EPSON T3-401S | Yaskawa Motoman MH6 | ABB IRB 140 (6/0.8) |
| :--- | :--- | :--- | :--- |
| **Arquitectura / GDL** | SCARA `RRP-R` (4 GDL: `J1–J4`) | Articulado `6R` (6 GDL: `S, L, U, R, B, T`) | Articulado `6R` (6 GDL: `A1–A6`) |
| **Alcance máximo** | `400 mm` (`225 + 175 mm`) | `1422 mm` (horizontal) | `810 mm` |
| **Carrera vertical (`Z`)** | `150 mm` (`J3` prismático) | Envolvente esférica 3D | Envolvente esférica 3D |
| **Carga útil** | `1 kg` nominal / `3 kg` máx. | `6 kg` | `6 kg` |
| **Repetibilidad** | `±0.02 mm` (`XY`/`Z`), `±0.02°` (`U`) | `±0.08 mm` | `±0.03 mm` (ISO 9283) |
| **Velocidad máxima** | `J1+J2`: `3700 mm/s` PTP (`2000 mm/s` CP), `J3`: `1000 mm/s`, `J4`: `2600 °/s` | `S/U`: `220 °/s`, `L`: `200 °/s`, `R/B`: `410 °/s`, `T`: `610 °/s` | `A1/A2`: `200 °/s`, `A3`: `260 °/s`, `A4/A5`: `360 °/s`, `A6`: `450 °/s` |
| **Peso y controlador** | `16 kg` (controlador integrado en base) | `130 kg` + armario externo `DX100` | `98 kg` + armario externo `IRC5` |
| **Entorno / Lenguaje** | EPSON RC+ 7.0 (`SPEL+`) | MotoSim / RoboDK (`INFORM`) | ABB RobotStudio (`RAPID`) |

Desarrollo completo de rangos articulares, E/S y análisis de espacio de trabajo en [docs/01\_comparativa\_manipuladores.md](https://www.google.com/search?q=.%2Fdocs%2F01_comparativa_manipuladores.md).

## 2. Puesta en marcha: `Home`, *jogging* manual y potencia

### 2.1. Posición `Home` (`HomeSet`) y secuencia segura (`Hordr`)

Para el manipulador del laboratorio (`1, Junior, T3-401S`) se fijó `HomeSet` en pulsos de codificador con el brazo extendido al frente sobre `+Y` y el husillo `J3` retraído en el tope superior (`0 mm`):

| Articulación | `HomeSet` (pulsos) | Equivalente físico | Rango máximo del T3-401S | Orden `Hordr` |
| :---: | :---: | :---: | :---: | :---: |
| **`J1`** | `204800` | `+90°` respecto a `+X` | `-95574` a `505174` (`±132°`) | Paso 2 (`bit 0 = 1`) |
| **`J2`** | `0` | `0°` | `±320854` (`±141°`) | Paso 2 (`bit 1 = 2`) |
| **`J3`** | `0` | `0 mm` (tope superior) | `-187734` a `0` (`-150` a `0 mm`) | Paso 1 (`bit 2 = 4`) |
| **`J4`** | `0` | `0°` | `±71760` (`±360°`) | Paso 2 (`bit 3 = 8`) |

```vb
HomeSet 204800, 0, 0, 0
Hordr 4, 11, 0, 0   ' Paso 1: sube J3 (&B0100); Paso 2: retornan J1+J2+J4 (&B1011)
```

### 2.2. *Jogging* manual, niveles de velocidad y estados de potencia

El movimiento manual se gestiona en `Tools → Robot Manager` (`F6`) → `Mover y enseñar` (`Jog & Teach`) tras habilitar `Reset` + `Motor On` en `Panel de control`. Todo *jogging* opera en **`Low Power`** por seguridad; **`High Power`** solo se habilita en ejecución automática (`AUTO`/`PROGRAM`).

* **Modos:** `Joint` acciona cada eje (`J1–J4`) de forma independiente para despejar topes o salir de la singularidad `J2 ≈ 0°`; `World`, `Local`, `Tool` y `ECP` resuelven cinemática inversa sobre `(X, Y, Z, U)` (sin rotaciones `V` ni `W` al ser SCARA 4 GDL).
* **Controles y velocidad:** los botones `-`/`+` se accionan solo con clic izquierdo del mouse (cambian de amarillo a cian durante el desplazamiento). `Speed` alterna entre `Low` (`10 mm/s`, `2 °/s`) y `High` (`50 mm/s`, `10 °/s`) en modo continuo, combinado con `Jog Distance` (`Short` `0.1`, `Medium` `1.0`, `Long` `10.0`, `Continuous`).

| Configuración `Home` y orden `Hordr` ([Home.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FHome.png)) | Puntos registrados en `robot1.pts` ([Posiciones.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FPosiciones.png)) |
| :---: | :---: |
|  |  |

Procedimientos y tablas completas en [docs/02\_configuracion\_home.md](https://www.google.com/search?q=.%2Fdocs%2F02_configuracion_home.md), [docs/03\_jogging\_articular\_cartesiano.md](https://www.google.com/search?q=.%2Fdocs%2F03_jogging_articular_cartesiano.md) y [docs/04\_velocidades\_y\_potencia.md](https://www.google.com/search?q=.%2Fdocs%2F04_velocidades_y_potencia.md).

## 3. Arquitectura de EPSON RC+ 7.0 y comparación de plataformas

La estación Windows del LabSIR se comunica con el controlador integrado del T3-401S mediante **USB 2.0** (conexión fija n.º 1 en `PC to Controller Communications`), complementada con el **controlador virtual 3D** para depurar fuera de línea las cotas `LimZ` y las 58 transferencias. El equipo también dispone de **Ethernet TCP/IPv4** (`192.168.0.1` / `255.255.255.0` de fábrica).

```mermaid
flowchart TB
    subgraph PC["Estación de ingeniería (Windows + EPSON RC+ 7.5.2)"]
        IDE["Editor SPEL+ (.prg)<br/>y compilador"]
        PTS["Editor de puntos (.pts)<br/>y Pallet 6x5"]
        RM["Administrador de robot<br/>(Panel de control, Jog, Home, límites)"]
        IOM["Monitor de E/S y<br/>Editor de etiquetas de E/S"]
        SIM["Simulador 3D<br/>(controlador virtual)"]
        RUN["Ventana de ejecución y<br/>Administrador de tareas"]
    end

    subgraph CTRL["Controlador integrado EPSON T3-401S"]
        EXEC["Motor de ejecución SPEL+<br/>(multitarea con Xqt)"]
        KIN["Planificador de trayectorias<br/>y cinemática inversa"]
        SAFE["Circuito de seguridad Cat. 3<br/>(E-Stop, Safeguard, Low/High Power)"]
        IOHW["Módulo de E/S estándar<br/>(18 IN / 12 OUT)"]
    end

    subgraph HW["Hardware de celda (LabSIR)"]
        SERVOS["Servomotores AC y encoders<br/>(J1, J2, J3, J4)"]
        GRIP["Gripper neumático por vacío<br/>(DO_09 activa en bajo | DI_09 vacuostato)"]
    end

    IDE & PTS & RM & IOM & RUN <-->|"USB 2.0 / Ethernet IPv4"| EXEC
    SIM -.->|"Validación fuera de línea"| IDE
    EXEC --> KIN --> SERVOS
    EXEC <--> IOHW <--> GRIP
    SAFE -->|"Interlock y habilitación"| SERVOS
```

Frente a **ABB RobotStudio (`RAPID`)** y **RoboDK (GUI / API Python)**, EPSON RC+ 7.0 agiliza los ciclos *pick & place* mediante instrucciones nativas en una sola línea (`Jump ... LimZ` y `Pallet`), la separación entre `robot1.pts` y [code/Main.prg](https://www.google.com/search?q=.%2Fcode%2FMain.prg), y la supervisión en vivo de `DO_09` y `DI_09`. Ver análisis completo en [docs/05\_arquitectura\_epson\_rc.md](https://www.google.com/search?q=.%2Fdocs%2F05_arquitectura_epson_rc.md), [docs/06\_trayectorias\_spel\_vs\_plataformas.md](https://www.google.com/search?q=.%2Fdocs%2F06_trayectorias_spel_vs_plataformas.md) y [docs/07\_comparativa\_plataformas.md](https://www.google.com/search?q=.%2Fdocs%2F07_comparativa_plataformas.md).

## 4. Gripper neumático por vacío y circuito electro-neumático

Para sujetar huevos frescos sin apretar la cáscara se montó un efector final por vacío con **ventosa de fuelle en silicona (`1A1`)** sobre soporte en L en el eje terminal (`J3/J4`). La red neumática regulada por la unidad **FRL (`0Z2`, `~4.5 bar` / `0.45 MPa`)** alimenta una **electroválvula 5/2 monoestable (`1V1`, 24 V DC)**, un **eyector Venturi en línea (`1V2`, `-60` a `-80 kPa`)** y un **vacuostato (`1B1`)**, enrutando la manguera `PU Ø6 × Ø4 mm` por el pasamuros interno del T3-401S (certificado hasta `0.59 MPa`).



* **Planos y archivos CAD:** [assets/diagrams/circuito\_neumatico\_gripper.svg](https://www.google.com/search?q=.%2Fassets%2Fdiagrams%2Fcircuito_neumatico_gripper.svg) · [assets/diagrams/circuito\_neumatico\_gripper.pdf](https://www.google.com/search?q=.%2Fassets%2Fdiagrams%2Fcircuito_neumatico_gripper.pdf) · [cad/circuito\_neumatico\_gripper.dwg](https://www.google.com/search?q=.%2Fcad%2Fcircuito_neumatico_gripper.dwg) · [cad/GripperEA\_RC7.stp](https://www.google.com/search?q=.%2Fcad%2FGripperEA_RC7.stp) · [cad/GripperEA\_RC7.stl](https://www.google.com/search?q=.%2Fcad%2FGripperEA_RC7.stl)

### Lógica de E/S digitales (`DO_09` y `DI_09`) y margen de sujeción

Las señales se cablearon en los conectores traseros de **E/S estándar** (bit 9) para dejar libres los bits `0–8` asignados a E/S remotas. La electroválvula trabaja con **lógica activa en bajo** respecto al vacío:

| Señal | Conector y pin físico | Instrucción SPEL+ | Comportamiento físico |
| :--- | :--- | :--- | :--- |
| **`DO_09`** | Salida estándar, bit 9 (Pin 15, común Pin 14) | `Off DO_09` | **Activa vacío:** el muelle abre la vía `1→2` hacia el Venturi y succiona el huevo |
| **`DO_09`** | Salida estándar, bit 9 (Pin 15, común Pin 14) | `On DO_09` | **Libera huevo:** energiza la bobina `1M1`, corta el Venturi y purga la línea |
| **`DI_09`** | Entrada estándar, bit 9 (Pin 20, común Pin 19) | `Wait Sw(DI_09) = On, 1.0` | Confirma vacío efectivo (límite `1.0 s`) antes de elevar el husillo |
| **`DI_09`** | Entrada estándar, bit 9 (Pin 20, común Pin 19) | `Wait Sw(DI_09) = Off, 1.0` | Confirma caída de vacío al liberar; seguido de `Wait 0.3` |

Con un huevo de masa $m \approx 60\text{ g}$, aceleración vertical $a_z = 0.20\text{ m/s}^2$, diámetro efectivo de sello $d \approx 25\text{ mm}$ ($A \approx 4.91 \times 10^{-4}\text{ m}^2$) y depresión $\Delta P \approx 60\text{ kPa}$, se obtiene $F_{\text{teórica}} \approx 29.45\text{ N}$ frente a $F_{\text{requerida}} \approx 0.60\text{ N}$. Con factor de seguridad $S = 4$, la fuerza útil ($F_{\text{útil}} \approx 7.36\text{ N}$) supera en más de **12 veces** la carga mínima necesaria.

| Etiqueta `DO_09` en RC+ 7.0 ([DO\_9.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FDO_9.png)) | Etiqueta `DI_09` en RC+ 7.0 ([DI\_9.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FDI_9.png)) |
| :---: | :---: |
|  |  |

| Efector final ([20261204\_111925.jpg](https://www.google.com/search?q=.%2Fassets%2Fimages%2F20261204_111925.jpg)) | Ruteo de manguera ([20261204\_111928.jpg](https://www.google.com/search?q=.%2Fassets%2Fimages%2F20261204_111928.jpg)) | Conexiones en base ([20261204\_111932.jpg](https://www.google.com/search?q=.%2Fassets%2Fimages%2F20261204_111932.jpg)) |
| :---: | :---: | :---: |
|  |  |  |

Detalle completo en [docs/08\_gripper\_neumatico\_vacio.md](https://www.google.com/search?q=.%2Fdocs%2F08_gripper_neumatico_vacio.md).

## 5. Rutina del caballo de ajedrez (30/30) para dos huevos

### 5.1. Rejilla `Pallet 1` (`6×5`) y garantía matemática anticolisión

Las 30 cavidades se parametrizan mediante `Pallet 1, Origen, PuntoX, PuntoY, 6, 5` a partir de tres esquinas guardadas en `robot1.pts` (`Local = 0`, `Hand = Lefty`, [Posiciones.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FPosiciones.png)):

| Punto | Rol en `Pallet 1` | `X` (mm) | `Y` (mm) | `Z` (mm) | `U` (°) |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **`Origen`** | Esquina `P1` `(F1, C1)` — inicio **Huevo A** | `-100.000` | `200.000` | `-100.000` | `50.000` |
| **`PuntoX`** | Extremo 6 columnas `P6` `(F1, C6)` | `100.000` | `200.000` | `-100.000` | `50.000` |
| **`PuntoY`** | Extremo 5 filas `P25` `(F5, C1)` | `-100.000` | `300.000` | `-100.000` | `50.000` |



* **Planos y matrices:** [assets/diagrams/plano\_cubeta\_caballo\_6x5.svg](https://www.google.com/search?q=.%2Fassets%2Fdiagrams%2Fplano_cubeta_caballo_6x5.svg) · [assets/diagrams/plano\_cubeta\_caballo\_6x5.pdf](https://www.google.com/search?q=.%2Fassets%2Fdiagrams%2Fplano_cubeta_caballo_6x5.pdf) · [cad/plano\_cubeta\_caballo\_6x5.dwg](https://www.google.com/search?q=.%2Fcad%2Fplano_cubeta_caballo_6x5.dwg) · [assets/images/Organizacion.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FOrganizacion.png)

Cada transición cumple $(|f_2 - f_1|,\; |c_2 - c_1|) \in \{(1, 2),\; (2, 1)\}$ sobre un **ciclo hamiltoniano cerrado de 30 vértices**:

* **Huevo A (`P1 → P9`):** `1 → 14 → 25 → 21 → 29 → 18 → 5 → 16 → 27 → 19 → 8 → 4 → 12 → 23 → 10 → 6 → 17 → 30 → 22 → 26 → 13 → 2 → 15 → 7 → 3 → 11 → 24 → 28 → 20 → 9`
* **Huevo B (`P30 → P17`, desfase `+17`):** `30 → 22 → 26 → 13 → 2 → 15 → 7 → 3 → 11 → 24 → 28 → 20 → 9 → 1 → 14 → 25 → 21 → 29 → 18 → 5 → 16 → 27 → 19 → 8 → 4 → 12 → 23 → 10 → 6 → 17`

Al intercalar turnos en `For puesto = 0 To 57` (**58 transferencias**, 29 saltos por huevo), el desfase dirigido `(idxB - idxA) mod 30` alterna estrictamente entre **`17`** y **`16` pasos** (separación cíclica mínima de **`13` pasos**), garantizando **0 colisiones**.



### 5.2. Diagrama de flujo de [code/Main.prg](https://www.google.com/search?q=.%2Fcode%2FMain.prg)

```mermaid
flowchart TD
    A["Inicio: main()"] --> B["Motor On · Power High<br/>Speed 100 · Accel 100,100<br/>SpeedS 50 · AccelS 200,200"]
    B --> C["On DO_09 (vacío OFF)<br/>Home"]
    C --> D["Call CargarRutas()<br/>ParseStr rutaA(0..29) y rutaB(0..29)"]
    D --> E["Pallet 1, Origen, PuntoX, PuntoY, 6, 5<br/>primerSalto = True"]
    E --> F{"Bucle: puesto = 0 To 57"}
    F -- "puesto ≤ 57" --> G{"(puesto Mod 2) = 0 ?"}
    G -- "Sí (turno Huevo A)" --> H["idx = puesto / 2<br/>Call MoverHuevo(rutaA(idx), rutaA(idx+1))"]
    G -- "No (turno Huevo B)" --> I["idx = (puesto - 1) / 2<br/>Call MoverHuevo(rutaB(idx), rutaB(idx+1))"]
    H --> J["Siguiente puesto"]
    I --> J
    J --> F
    F -- "Fin (58 transferencias)" --> K["On DO_09 (vacío OFF)<br/>Home"]
    K --> L["Fin: Fend"]

    subgraph MH["Subrutina MoverHuevo(origenIdx, destinoIdx)"]
        M1{"primerSalto = True ?"} -- "Sí" --> M2["Jump Pallet(1, origenIdx) +Z(20) LimZ 0<br/>primerSalto = False"]
        M1 -- "No" --> M3["Jump Pallet(1, origenIdx) +Z(20) LimZ -20"]
        M2 --> M4["Move Pallet(1, origenIdx)<br/>Off DO_09 (vacío ON)<br/>Wait Sw(DI_09) = On, 1.0"]
        M3 --> M4
        M4 --> M5["Move Pallet(1, origenIdx) +Z(20)<br/>Jump Pallet(1, destinoIdx) +Z(20) LimZ -20"]
        M5 --> M6["Move Pallet(1, destinoIdx)<br/>On DO_09 (vacío OFF)<br/>Wait Sw(DI_09) = Off, 1.0 · Wait 0.3"]
        M6 --> M7["Move Pallet(1, destinoIdx) +Z(20)"]
    end
```

### 5.3. Parámetros dinámicos y perfil vertical de seguridad

| Parámetro / Instrucción | Valor aplicado | Propósito en el manejo del huevo |
| :--- | :--- | :--- |
| **`Power High` / `Speed 100` / `Accel 100, 100`** | `100 %` PTP | Traslados rápidos en arco (`Jump`) entre cavidades |
| **`SpeedS 50` / `AccelS 200, 200`** | `50 mm/s` · `200 mm/s²` CP | Suaviza el descenso y ascenso lineal (`Move`) para evitar golpes o desprendimientos |
| **`LimZ 0`** *(primer salto)* | Tope superior de `J3` | Evita el `Error 4005` al salir desde `Home` (`Z = 0`) hacia `P1` |
| **`LimZ -20`** *(resto del ciclo)* | Techo intermedio | Recorta recorrido vertical muerto despejando los separadores de la cubeta |
| **`+Z(20)`** | `20 mm` sobre `Z_pick` | Entrada y salida estrictamente verticales sobre cada cavidad |
| **`Wait Sw(DI_09)` + `Wait 0.3`** | `1.0 s` límite + `0.3 s` | Valida succión antes de subir y asegura venteo al soltar |

Detalle de matrices, código completo y desglose por función en [docs/09\_rutina\_caballo\_30\_30.md](https://www.google.com/search?q=.%2Fdocs%2F09_rutina_caballo_30_30.md), [docs/10\_anexo\_codigo\_y\_video.md](https://www.google.com/search?q=.%2Fdocs%2F10_anexo_codigo_y_video.md) y [code/Main.prg](https://www.google.com/search?q=.%2Fcode%2FMain.prg).

## 6. Video de demostración

* **Título:** `Reto del Caballo (30/30) con huevos y cubeta – EPSON T3-401S`
* **Enlace en YouTube:** [Enlace de YouTube pendiente] *(ver [docs/10\_anexo\_codigo\_y\_video.md](https://www.google.com/search?q=.%2Fdocs%2F10_anexo_codigo_y_video.md))*

| Marca de tiempo | Sección |
| :---: | :--- |
| `00:00` | Introducción oficial LabSIR y planteamiento del recorrido |
| `00:16` | Matrices de trayectoria `6×5` (Huevo A y Huevo B) |
| `00:26` | Configuración en EPSON RC+ 7.0 (`Home`, E/S `DO_09`/`DI_09` y `Pallet`) |
| `01:07` | Simulación completa en EPSON RC+ 7.0 y explicación del código SPEL+ (`x1.55`) |
| `05:00` | Implementación física en EPSON T3-401S y operación del gripper neumático (`x1.5`) |
| `11:37` | Cierre y conclusiones |

## 7. Estructura navegable del directorio

Todas las carpetas y archivos de esta práctica están enlazados directamente:

* [README.md](https://www.google.com/search?q=.%2FREADME.md) — Portada, resumen técnico, diagramas Mermaid e índice de la práctica
* [docs/](https://www.google.com/search?q=.%2Fdocs%2F) — Documentación modular por tema
  * [01\_comparativa\_manipuladores.md](https://www.google.com/search?q=.%2Fdocs%2F01_comparativa_manipuladores.md) — Comparativa técnica T3-401S, Motoman MH6 y ABB IRB 140
  * [02\_configuracion\_home.md](https://www.google.com/search?q=.%2Fdocs%2F02_configuracion_home.md) — Posición `Home` (`HomeSet`) y orden seguro `Hordr`
  * [03\_jogging\_articular\_cartesiano.md](https://www.google.com/search?q=.%2Fdocs%2F03_jogging_articular_cartesiano.md) — Operación manual articular y cartesiana
  * [04\_velocidades\_y\_potencia.md](https://www.google.com/search?q=.%2Fdocs%2F04_velocidades_y_potencia.md) — Niveles de velocidad manual, `Jog Distance` y estados de potencia
  * [05\_arquitectura\_epson\_rc.md](https://www.google.com/search?q=.%2Fdocs%2F05_arquitectura_epson_rc.md) — Arquitectura, comunicación USB/Ethernet y procesos de RC+ 7.0
  * [06\_trayectorias\_spel\_vs\_plataformas.md](https://www.google.com/search?q=.%2Fdocs%2F06_trayectorias_spel_vs_plataformas.md) — Trayectorias en SPEL+ frente a RAPID y RoboDK
  * [07\_comparativa\_plataformas.md](https://www.google.com/search?q=.%2Fdocs%2F07_comparativa_plataformas.md) — Matriz comparativa entre EPSON RC+ 7.0, RoboDK y RobotStudio
  * [08\_gripper\_neumatico\_vacio.md](https://www.google.com/search?q=.%2Fdocs%2F08_gripper_neumatico_vacio.md) — Gripper neumático por vacío, E/S (`DO_09`/`DI_09`) y cálculo de sujeción
  * [09\_rutina\_caballo\_30\_30.md](https://www.google.com/search?q=.%2Fdocs%2F09_rutina_caballo_30_30.md) — Rutina del caballo 30/30, plano `6×5` y diagrama de flujo
  * [10\_anexo\_codigo\_y\_video.md](https://www.google.com/search?q=.%2Fdocs%2F10_anexo_codigo_y_video.md) — Código fuente SPEL+ completo y marcas de tiempo del video
* [code/](https://www.google.com/search?q=.%2Fcode%2F) — Código fuente ejecutable
  * [Main.prg](https://www.google.com/search?q=.%2Fcode%2FMain.prg) — Programa SPEL+ del reto del caballo 30/30 con dos huevos
* [cad/](https://www.google.com/search?q=.%2Fcad%2F) — Modelos 3D y planos editables (AutoCAD 2027)
  * [GripperEA\_RC7.stp](https://www.google.com/search?q=.%2Fcad%2FGripperEA_RC7.stp) — Modelo CAD 3D editable del gripper por vacío (STEP)
  * [GripperEA\_RC7.stl](https://www.google.com/search?q=.%2Fcad%2FGripperEA_RC7.stl) — Malla 3D STL del gripper (previsualizable en GitHub)
  * [circuito\_neumatico\_gripper.dwg](https://www.google.com/search?q=.%2Fcad%2Fcircuito_neumatico_gripper.dwg) — Plano ISO A3 del circuito electro-neumático (`LAB03-NEU-01`)
  * [plano\_cubeta\_caballo\_6x5.dwg](https://www.google.com/search?q=.%2Fcad%2Fplano_cubeta_caballo_6x5.dwg) — Plano ISO A3 de la cubeta `6×5`, perfil vertical y matrices (`LAB03-PLT-02`)
* [assets/](https://www.google.com/search?q=.%2Fassets%2F) — Recursos gráficos y evidencia visual
  * [diagrams/](https://www.google.com/search?q=.%2Fassets%2Fdiagrams%2F) — Planos exportados en SVG y PDF
    * [circuito\_neumatico\_gripper.svg](https://www.google.com/search?q=.%2Fassets%2Fdiagrams%2Fcircuito_neumatico_gripper.svg) — Esquema electro-neumático vectorial
    * [circuito\_neumatico\_gripper.pdf](https://www.google.com/search?q=.%2Fassets%2Fdiagrams%2Fcircuito_neumatico_gripper.pdf) — Esquema electro-neumático para impresión
    * [plano\_cubeta\_caballo\_6x5.svg](https://www.google.com/search?q=.%2Fassets%2Fdiagrams%2Fplano_cubeta_caballo_6x5.svg) — Plano de planta y recorrido vectorial
    * [plano\_cubeta\_caballo\_6x5.pdf](https://www.google.com/search?q=.%2Fassets%2Fdiagrams%2Fplano_cubeta_caballo_6x5.pdf) — Plano de planta y recorrido para impresión
  * [images/](https://www.google.com/search?q=.%2Fassets%2Fimages%2F) — Capturas de EPSON RC+ 7.0, matrices y fotografías del montaje
    * [Home.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FHome.png) — Configuración de `HomeSet` y `Hordr` en RC+ 7.0
    * [Posiciones.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FPosiciones.png) — Tabla `Puntos` (`robot1.pts`) con `Origen`, `PuntoX` y `PuntoY`
    * [DO\_9.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FDO_9.png) — Asignación de etiqueta de salida digital `DO_09`
    * [DI\_9.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FDI_9.png) — Asignación de etiqueta de entrada digital `DI_09`
    * [Organizacion.png](https://www.google.com/search?q=.%2Fassets%2Fimages%2FOrganizacion.png) — Hoja de cálculo con matrices de visita del Huevo A y Huevo B
    * [20261204\_111925.jpg](https://www.google.com/search?q=.%2Fassets%2Fimages%2F20261204_111925.jpg) — Detalle del efector final (soporte en L y ventosa de silicona)
    * [20261204\_111928.jpg](https://www.google.com/search?q=.%2Fassets%2Fimages%2F20261204_111928.jpg) — Ruteo de la manguera neumática desde el pasamuros del brazo
    * [20261204\_111932.jpg](https://www.google.com/search?q=.%2Fassets%2Fimages%2F20261204_111932.jpg) — Conexiones traseras (`EMERGENCY`, E/S estándar y pasamuros) en la base

---

[← Volver al repositorio principal](https://www.google.com/search?q=..%2FREADME.md) · [Licencia](https://www.google.com/search?q=..%2FLICENSE)
