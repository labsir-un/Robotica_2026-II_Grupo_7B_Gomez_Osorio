# Generación de trayectorias en SPEL+ frente a RoboDK y ABB RobotStudio

Cada entorno de programación responde al tipo de celda para el que fue concebido. **SPEL+** prioriza ciclos SCARA rápidos con instrucciones compactas; **RAPID** (ABB RobotStudio) ofrece control granular de zonas, datos de herramienta y eventos en celdas complejas; y **RoboDK** abstrae trayectorias genéricas para varios fabricantes a través de post-procesadores.

---

## Tipos de trayectorias disponibles en EPSON RC+ 7.0 (`SPEL+`)

En EPSON RC+ 7.0 las trayectorias se agrupan en cuatro familias principales según cómo el controlador interpola el camino del efector final y gestiona la velocidad:

1. **Trayectorias punto a punto (PTP — `Go`):** mueven las cuatro articulaciones simultáneamente desde la postura actual hasta el punto destino sin imponer una línea recta en el espacio cartesiano. Su rapidez se define en porcentaje (`Speed 1..100`, `Accel 1..120`, recomendado `≤100` en uso continuo) y resulta apropiada para traslados en zona despejada.
2. **Trayectorias en arco para *pick & place* (`Jump`, `Jump3`, `Jump3CP`):**
   * **`Jump P_dest [LimZ valor]`:** movimiento característico de un SCARA en una sola instrucción. Primero levanta `J3` hasta el techo `LimZ` (o el perfil de la tabla `Arch`), luego traslada `J1`, `J2` y `J4` en PTP y finalmente desciende en vertical al objetivo. En `code/Main.prg` usamos `LimZ 0` en el primer salto desde `Home` (para evitar el `Error 4005`, que ocurre si la posición actual en `Z` está por encima de `LimZ`) y `LimZ -20` en las 58 transferencias restantes para acortar recorrido muerto.
   * **`Jump3` / `Jump3CP`:** permiten definir puntos independientes de salida, aproximación y destino cuando se requiere un perfil tridimensional libre (en PTP o con trayectoria continua).
3. **Trayectorias continuas interpoladas (CP — `Move`, `Arc`, `Arc3`, `Pass`):**
   * **`Move P_dest`:** desplaza el TCP en línea recta exacta en el espacio cartesiano. Su velocidad se controla en unidades físicas con `SpeedS` (hasta `2000 mm/s` en plano horizontal en el T3-401S) y `AccelS`. En nuestra práctica la usamos en toda entrada y salida vertical sobre cada cavidad (`Move Pallet(1, idx)` y `+Z(20)` a `50 mm/s` y `200 mm/s²`).
   * **`Arc` y `Arc3`:** trazan arcos circulares pasando por un punto intermedio y un punto final en el plano o en 3D.
   * **Modificador `CP` e instrucción `Pass`:** encadenan varios segmentos sin frenar por completo en los puntos intermedios cuando prima la continuidad del movimiento.
4. **Rejillas paramétricas y sincronización de E/S (`Pallet`, `On`/`Off`, `Wait Sw`):**
   * **`Pallet 1, Origen, PuntoX, PuntoY, 6, 5`:** genera automáticamente las 30 posiciones de la cubeta a partir de tres esquinas calibradas.
   * **`Off DO_09` / `On DO_09` y `Wait Sw(DI_09) = On, 1.0`:** sincronizan la succión y liberación del vacío con el avance de la trayectoria, fijando un tiempo límite de espera de `1.0 s`.

---

## Comparativa de instrucciones entre SPEL+, RAPID y RoboDK

| Operación o concepto | EPSON RC+ 7.0 (`SPEL+`) | ABB RobotStudio (`RAPID`) | RoboDK (GUI / API Python) |
| :--- | :--- | :--- | :--- |
| **Movimiento PTP (articular)** | `Go P1` | `MoveJ p1, v500, z10, tool0;` | `robot.MoveJ(target1)` |
| **Movimiento lineal (TCP)** | `Move P1` | `MoveL p1, v200, fine, tool0;` | `robot.MoveL(target1)` |
| **Movimiento en arco *pick & place*** | `Jump P1 +Z(20) LimZ -20` *(nativo en 1 línea)* | Secuencia de 3 comandos: `MoveL Offs(...)` → `MoveJ Offs(...)` → `MoveL p1` | Secuencia de 3 objetivos (`MoveL` → `MoveJ` → `MoveL`) o subprograma |
| **Desplazamiento relativo en `Z`** | `Move Pallet(1, idx) +Z(20)` | `MoveL Offs(p1, 0, 0, 20), ...` | `target1 * transl(0, 0, 20)` |
| **Paletizado en rejilla** | `Pallet 1, Origen, PuntoX, PuntoY, 6, 5` *(nativo)* | Bucles `FOR` con `Offs(pBase, dx*i, dy*j, 0)` | Complemento *Palletizing* o script Python con traslaciones |
| **Interpolación circular** | `Arc P_mid, P_end` | `MoveC pMid, pEnd, v200, z10, tool0;` | `robot.MoveC(targetMid, targetEnd)` |
| **Velocidad y aceleración** | `Speed 100` / `Accel 100, 100` (PTP)<br>`SpeedS 50` / `AccelS 200, 200` (CP) | Dato `speeddata` (`v100`, `v500`, etc.) en cada instrucción | `robot.setSpeed(linear, joint)` y `setAcceleration(...)` |
| **Suavizado de esquinas** | Modificador `CP` / instrucción `Pass` | Dato `zonedata` (`fine`, `z10`, `z50`) | `robot.setRounding(radius_mm)` |
| **Control y lectura de E/S digitales** | `Off DO_09` / `On DO_09`<br>`Wait Sw(DI_09) = On, 1.0` | `SetDO DO_01, 1;` / `Reset DO_01;`<br>`WaitDI DI_01, 1;` | `robot.setDO(io_var, 1)`<br>`robot.waitDI(io_var, 1)` |

---

[← Arquitectura EPSON RC+](./05_arquitectura_epson_rc.md) | [Inicio](../README.md) | [Comparativa de plataformas →](./07_comparativa_plataformas.md)
