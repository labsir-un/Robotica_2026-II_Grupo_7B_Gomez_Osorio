# Movimiento manual (*jogging*) articular y cartesiano

Antes de ejecutar cualquier rutina automática se mueve el manipulador de forma manual para verificar despejes, comprobar límites y registrar los puntos de la cubeta (`Teach`). En el LabSIR el EPSON T3-401S se opera desde una computadora conectada por USB con **EPSON RC+ 7.0** (`Tools → Robot Manager → Mover y enseñar`), aunque el controlador también dispone de un puerto `TP` para conectar un *Teach Pendant* físico opcional (`TP2` o `TP3`).

---

## Procedimiento paso a paso para movimiento manual en EPSON RC+ 7.0

1. **Abrir el administrador del robot:** desde el menú `Tools → Robot Manager` o presionando la tecla rápida **`F6`**.
2. **Habilitar los servos:** en la pestaña `Panel de control` (`Control Panel`), comprobar que `Emergency Stop` y `Safeguard` estén en condición segura, pulsar `Reset` si existía alguna alarma previa y hacer clic en `Motor On`. El *jogging* manual queda siempre restringido al modo de potencia baja (`Low Power`).
3. **Abrir la pestaña de movimiento manual:** seleccionar `Mover y enseñar` (`Jog & Teach`) y verificar en la parte superior que esté seleccionado el robot `1, Junior, T3-401S`.
4. **Elegir el modo de operación:** en el grupo `Jogging`, abrir la lista desplegable **`Mode`**:
   * Seleccionar **`Joint`** para mover el robot por articulaciones (`J1–J4`).
   * Cambiar a **`World`**, **`Local`**, **`Tool`** o **`ECP`** para trabajar en coordenadas cartesianas (`X, Y, Z, U`).
5. **Ajustar velocidad y avance:** elegir **`Speed`** (`Low` o `High`) y **`Jog Distance`** (`Continuous`, `Long`, `Medium` o `Short`).
6. **Ejecutar el desplazamiento:** hacer clic izquierdo con el mouse sobre los botones de desplazamiento (`-` / `+`). Según el manual de EPSON RC+ 7.0, **los botones de *jog* solo se accionan con el mouse** (no con el teclado de la PC). Mientras el robot se mueve, el botón cambia de **amarillo a cian**. En modo `Step`, hacer clic sobre cualquier botón de *jog* detiene el movimiento en curso.

En manipuladores SCARA, el desplazamiento por pasos (`Step`) ejecuta trayectoria punto a punto (PTP), mientras que el desplazamiento continuo (`Continuous`) en modos cartesianos aplica interpolación lineal (CP). Si durante el *jogging* continuo el brazo alcanza un límite articular o cartesiano, el controlador apaga los motores y reporta error; para reanudar se ejecuta `Reset` y `Motor On` desde `Panel de control`.

---

## Teclas y controles para movimiento articular, traslaciones y rotaciones

### Aclaración sobre traslaciones y rotaciones en los ejes `X`, `Y`, `Z`

El EPSON T3-401S es un SCARA de 4 grados de libertad (`X, Y, Z, U`), por lo que en modo cartesiano:

* **Traslaciones:** disponibles sobre los tres ejes ortogonales **`X`**, **`Y`** y **`Z`** (`-X/+X`, `-Y/+Y`, `-Z/+Z`).
* **Rotaciones:** únicamente dispone de rotación alrededor del eje **`Z`** mediante los controles **`-U/+U`** (*roll*, accionado por `J4`). El T3-401S **no tiene rotación alrededor del eje `Y` (`V` / *pitch*) ni alrededor del eje `X` (`W` / *yaw*)**; esos ejes solo se habilitan en robots verticales EPSON de 6 GDL (series C y N).

### Resumen de teclas y botones (EPSON RC+ 7.0 y *Teach Pendant* opcional)

| Operación | En EPSON RC+ 7.0 (PC por USB, LabSIR) | En *Teach Pendant* opcional (`TP2` / `TP3`) |
| :--- | :--- | :--- |
| **Abrir ventana de *jogging*** | Tecla **`F6`** (o menú `Tools → Robot Manager → Mover y enseñar`) | Selector de modo en `TEACH` y pestaña `Jog & Teach` |
| **Habilitar movimiento seguro** | `Reset` + `Motor On` en `Panel de control` (siempre en `Low Power`) | Mantener presionado el interruptor trasero de 3 posiciones (*Enable Switch*) en el punto medio |
| **Cambiar entre articular y cartesiano** | Lista desplegable **`Mode`**: `Joint` ↔ `World` / `Tool` / `Local` / `ECP` | Tecla física **`Mode`** (en `TP2` alterna `W / T / L / J / E`; en `TP3`, selector `Mode`) |
| **Movimiento por articulaciones (`Joint`)** | Clic izquierdo en botones **`-J1/+J1`**, **`-J2/+J2`**, **`-J3/+J3`**, **`-J4/+J4`** | Teclas de *jog* **`-` / `+`** asignadas a `J1`, `J2`, `J3`, `J4` |
| **Traslaciones cartesianas (`X, Y, Z`)** | Clic izquierdo en botones **`-X/+X`**, **`-Y/+Y`**, **`-Z/+Z`** | Teclas de *jog* **`-` / `+`** asignadas a `X`, `Y`, `Z` |
| **Rotación en `Z` (`U`)** | Clic izquierdo en botones **`-U/+U`** (`V` y `W` no aplican a SCARA 4 GDL) | Teclas de *jog* **`-` / `+`** asignadas a `U` |
| **Guardar posición actual** | Botón **`Teach`** (registra coordenadas en `robot1.pts`) | Tecla **`Teach`** y luego **`Save`** |

---

## Modos de operación manual y uso en la práctica

* **Modo articular (`Joint`):** mueve cada motor por separado (`J1` hombro, `J2` codo, `J3` eje vertical `Z`, `J4` giro `U`) sin resolver cinemática inversa. Es la vía directa para alejarse de topes mecánicos y salir de la singularidad de brazo extendido (`J2 ≈ 0°`). El TCP describe arcos, no rectas.
* **Modo cartesiano (`World`, `Local`, `Tool`, `ECP`):** el controlador resuelve la cinemática inversa en tiempo real para desplazar el TCP en líneas rectas.
  * **`World`:** referencia fija en la base del manipulador. Lo empleamos para centrar la ventosa sobre `Origen`, `PuntoX` y `PuntoY` y ajustar la altura de succión en `Z`.
  * **`Local`:** utiliza un sistema de coordenadas definido por el usuario (`Local 1..15`) alineado con una bandeja girada.
  * **`Tool`:** toma como referencia el efector final; resulta útil cuando la ventosa tiene un desfase excéntrico respecto al eje `J4`.
  * **`ECP`:** desplaza la herramienta respecto a un punto de control externo (si la opción ECP está habilitada).
  * **Bandera de orientación (`Righty / Lefty`):** para una misma posición `(X, Y)` el eslabonamiento `RR` admite dos configuraciones de codo. Verificar la columna `Hand` (`Lefty` en nuestra tabla) evita inversiones bruscas al pasar cerca de `J2 = 0°`.

| Modo de *jogging* | Ejes controlados | Tipo de avance | Uso en el laboratorio |
| :--- | :--- | :--- | :--- |
| **`Joint`** | `J1, J2, J3, J4` | Continuo o `Step` (`Short / Medium / Long`) | Alejar el brazo de topes articulares y salir de `J2 = 0°` |
| **`World`** | `X, Y, Z, U` (base) | Continuo o paso milimétrico fino | Centrar la ventosa en `Origen`, `PuntoX` y `PuntoY` y afinar la cota `Z` |
| **`Local`** | `X, Y, Z, U` (marco local) | Continuo o paso milimétrico fino | Enseñar puntos sobre cubetas o palets rotados respecto a la base |
| **`Tool`** | `X, Y, Z, U` (TCP) | Continuo o paso milimétrico fino | Aproximación axial cuando el gripper tiene excentricidad en la brida |

---

## Evidencia de puntos registrados tras el *jogging*

La captura muestra la pestaña `Puntos` (`robot1.pts`) con las tres esquinas de referencia de la cubeta: `Origen` (`X = -100.000`, `Y = 200.000`, `Z = -100.000`, `U = 50.000`), `PuntoX` (`X = 100.000`, `Y = 200.000`, `Z = -100.000`, `U = 50.000`) y `PuntoY` (`X = -100.000`, `Y = 300.000`, `Z = -100.000`, `U = 50.000`), todas en `Local = 0` y configuración `Hand = Lefty`.

![Registro de posiciones en la pestaña Puntos de EPSON RC+ 7.0](../assets/images/Posiciones.png)

---

[← Configuración Home](./02_configuracion_home.md) | [Inicio](../README.md) | [Velocidades y potencia →](./04_velocidades_y_potencia.md)
