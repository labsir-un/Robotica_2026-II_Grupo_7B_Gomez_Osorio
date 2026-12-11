# Rutina del caballo de ajedrez (30/30) para dos huevos, plano y matrices `6×5`

La rutina desplaza **dos huevos frescos** por las **30 cavidades** de una cubeta `6×5`, partiendo desde esquinas opuestas, alternando un movimiento de cada huevo y restringiendo cada salto al patrón en L del caballo de ajedrez sin colisiones.

La solución en SPEL+ combina la rejilla paramétrica `Pallet`, los arcos `Jump` con control de altura `LimZ` y la confirmación de succión en `DI_09`.

---

## Definición geométrica del `Pallet 1` (`6×5`) y ubicación de la cubeta

En **SPEL+**, la cubeta completa se parametriza enseñando tres esquinas en modo `World`:

```vb
Pallet 1, Origen, PuntoX, PuntoY, 6, 5
```

* **`Origen` (`P1`):** cavidad superior izquierda `(Fila 1, Columna 1)`, posición inicial del **Huevo A**.
* **`PuntoX` (`P6`):** extremo de las **6 columnas** sobre `+X` `(Fila 1, Columna 6)`.
* **`PuntoY` (`P25`):** extremo de las **5 filas** sobre `+Y` `(Fila 5, Columna 1)`.
* **Indexación (`1..30`):** el controlador numera por filas a lo largo de `Origen → PuntoX`, de modo que cada par `(f, c)` con `f ∈ {1..5}` y `c ∈ {1..6}` corresponde al índice `P = 6·(f - 1) + c` (así el **Huevo B** arranca en la esquina opuesta `P30`, en `(Fila 5, Columna 6)`).

La tabla recoge las coordenadas almacenadas en `robot1.pts` ([`Posiciones.png`](../assets/images/Posiciones.png)), ubicando la cubeta al frente de la base del T3-401S dentro del radio de `400 mm`:

| Punto | Rol en `Pallet 1` | `X` (mm) | `Y` (mm) | `Z` (mm) | `U` (°) | `Local` | `Hand` |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`Origen`** | Esquina `P1` `(F1, C1)` | `-100.000` | `200.000` | `-100.000` | `50.000` | `0` | `Lefty` |
| **`PuntoX`** | Extremo 6 columnas `P6` `(F1, C6)` | `100.000` | `200.000` | `-100.000` | `50.000` | `0` | `Lefty` |
| **`PuntoY`** | Extremo 5 filas `P25` `(F5, C1)` | `-100.000` | `300.000` | `-100.000` | `50.000` | `0` | `Lefty` |

Cada salto consecutivo `(f₁, c₁) → (f₂, c₂)` cumple la regla del caballo:

$$(|f_2 - f_1|,\; |c_2 - c_1|) \in \{(1, 2),\; (2, 1)\}$$

La secuencia diseñada conforma además un **ciclo hamiltoniano cerrado de 30 vértices**: la última casilla del Huevo A (`P9`, en `(F2, C3)`) vuelve a conectar mediante un salto legal (`ΔF = 1, ΔC = 2`) con `P1` (`(F1, C1)`).

---

## Plano de planta, perfil vertical y matrices (`LAB03-PLT-02`)

![Plano de planta cubeta 6x5, perfil vertical MoverHuevo y matrices de visita](../assets/diagrams/plano_cubeta_caballo_6x5.svg)

* **Archivos CAD y plano (AutoCAD 2027):** [`cad/plano_cubeta_caballo_6x5.dwg`](../cad/plano_cubeta_caballo_6x5.dwg) · [`assets/diagrams/plano_cubeta_caballo_6x5.pdf`](../assets/diagrams/plano_cubeta_caballo_6x5.pdf)

---

## Matrices `6×5` y verificación anticolisión

### Mapa de índices de `Pallet 1` (`1..30`)

| Fila \ Col | C1 | C2 | C3 | C4 | C5 | C6 |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **F1** | **1** *(Origen / A1)* | 2 | 3 | 4 | 5 | **6** *(PuntoX)* |
| **F2** | 7 | 8 | **9** *(A30)* | 10 | 11 | 12 |
| **F3** | 13 | 14 | 15 | 16 | **17** *(B30)* | 18 |
| **F4** | 19 | 20 | 21 | 22 | 23 | 24 |
| **F5** | **25** *(PuntoY)* | 26 | 27 | 28 | 29 | **30** *(B1)* |

### Orden de visita del Huevo A (`P1 → P9`, pasos `1..30`)

* **Secuencia `rutaA`:** `1 → 14 → 25 → 21 → 29 → 18 → 5 → 16 → 27 → 19 → 8 → 4 → 12 → 23 → 10 → 6 → 17 → 30 → 22 → 26 → 13 → 2 → 15 → 7 → 3 → 11 → 24 → 28 → 20 → 9`

| Fila \ Col | C1 | C2 | C3 | C4 | C5 | C6 |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **F1** | **1 (INI)** | 22 | 25 | 12 | 7 | 16 |
| **F2** | 24 | 11 | **30 (FIN)** | 15 | 26 | 13 |
| **F3** | 21 | 2 | 23 | 8 | 17 | 6 |
| **F4** | 10 | 29 | 4 | 19 | 14 | 27 |
| **F5** | 3 | 20 | 9 | 28 | 5 | 18 |

### Orden de visita del Huevo B (`P30 → P17`, desfase `+17` pasos)

* **Secuencia `rutaB`:** `30 → 22 → 26 → 13 → 2 → 15 → 7 → 3 → 11 → 24 → 28 → 20 → 9 → 1 → 14 → 25 → 21 → 29 → 18 → 5 → 16 → 27 → 19 → 8 → 4 → 12 → 23 → 10 → 6 → 17`

| Fila \ Col | C1 | C2 | C3 | C4 | C5 | C6 |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **F1** | 14 | 5 | 8 | 25 | 20 | 29 |
| **F2** | 7 | 24 | 13 | 28 | 9 | 26 |
| **F3** | 4 | 15 | 6 | 21 | **30 (FIN)** | 19 |
| **F4** | 23 | 12 | 17 | 2 | 27 | 10 |
| **F5** | 16 | 3 | 22 | 11 | 18 | **1 (INI)** |

![Matrices de orden de visita del Huevo A y Huevo B en hoja de cálculo](../assets/images/Organizacion.png)

### Verificación matemática anticolisión

Ambos huevos recorren el mismo ciclo hamiltoniano cerrado de 30 casillas con un desfase fijo, lo que impide cualquier superposición:

1. **Desfase inicial de 17 pasos:** el Huevo A parte en `P1` (índice `0` del ciclo) y el Huevo B parte en `P30` (índice `17` dentro de `rutaA`).
2. **Turnos intercalados en `Main.prg`:** el ciclo `For puesto = 0 To 57` ejecuta **58 transferencias** (`29` saltos del Huevo A en índices pares y `29` del Huevo B en índices impares). Contando la casilla inicial, cada huevo ocupa las 30 posiciones distintas de la cubeta.
3. **Separación comprobada:** al avanzar de forma alternada, el desfase dirigido `(idxB - idxA) mod 30` alterna estrictamente entre **`17` pasos** (al inicio y tras cada turno del Huevo B) y **`16` pasos** (tras cada turno del Huevo A). En consecuencia, la separación cíclica más corta sobre el ciclo de 30 casillas se mantiene siempre en **`13` o `14` pasos** (mínimo `13`, nunca `0`), confirmando **0 colisiones** a lo largo de las 58 transferencias.

---

## Diagrama de flujo de `code/Main.prg`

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

---

## Parámetros dinámicos y perfil vertical (`MoverHuevo`)

| Parámetro o instrucción | Valor usado | Función en el manejo del huevo |
| :--- | :--- | :--- |
| **`Power High`** | Potencia nominal | Habilita la velocidad completa en los saltos horizontales (`Jump`). |
| **`Speed 100` / `Accel 100, 100`** | `100 %` PTP | Mantiene rápidos los traslados en arco entre casillas. |
| **`SpeedS 50` / `AccelS 200, 200`** | `50 mm/s` · `200 mm/s²` CP | Suaviza el descenso y ascenso vertical (`Move`) para no golpear ni soltar el huevo por inercia. |
| **`LimZ 0` *(primer salto)*** | Cota superior máxima | Da despeje total al salir desde `Home` (`Z = 0`) hacia `P1`, evitando el `Error 4005`. |
| **`LimZ -20` *(resto del ciclo)*** | Techo intermedio de arco | Recorta recorrido vertical muerto en los 58 saltos sin rozar los separadores de la cubeta. |
| **`+Z(20)`** | `20 mm` sobre `Z_pick` | Fija la entrada y salida estrictamente vertical justo encima de cada cavidad. |
| **`Wait Sw(DI_09) = On/Off, 1.0` + `Wait 0.3`** | Tiempo límite `1.0 s` + pausa `0.3 s` | Verifica succión antes de levantar y da margen de venteo al liberar el huevo. |

---

[← Gripper neumático](./08_gripper_neumatico_vacio.md) | [Inicio](../README.md) | [Código SPEL+ y video →](./10_anexo_codigo_y_video.md)
