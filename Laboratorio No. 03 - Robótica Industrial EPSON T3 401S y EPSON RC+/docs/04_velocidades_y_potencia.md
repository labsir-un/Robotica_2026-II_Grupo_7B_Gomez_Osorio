# Velocidades manuales y estados de potencia del robot

En **EPSON RC+ 7.0**, la rapidez real de desplazamiento depende de dos capas independientes: el **estado de potencia** del controlador (que fija un techo de seguridad) y el **selector de velocidad** configurado en `Mover y enseñar` (`Jog & Teach`) o por programa en SPEL+.

---

## Estados de potencia (*Robot Power*)

El controlador del T3-401S gestiona tres estados de potencia:

1. **Estado de prohibición de funcionamiento (*Operation-Prohibited*):** los servos quedan sin energía y los frenos bloqueados. Se activa al pulsar el paro de emergencia (`E-Stop`) o al abrir la guarda de seguridad (`Safeguard`) fuera de modo `TEACH`/`TEST`.
2. **Estado restringido o baja potencia (`Low Power`):** el controlador limita de forma fija la velocidad y el par máximos de los servomotores para reducir riesgos al operador. **Todo movimiento manual (*jogging*) se ejecuta obligatoriamente en `Low Power`**, incluso cuando se elige el nivel `High` en `Jog & Teach`.
3. **Estado no restringido o alta potencia (`High Power`):** habilita el 100 % de las velocidades y aceleraciones programadas (`Power High` en SPEL+). Solo se permite en operación automática (`AUTO`/`PROGRAM`) con el circuito de protección cerrado.

---

## Niveles de velocidad para movimiento manual y distancias de paso

En la pestaña `Mover y enseñar` (`Jog & Teach`), EPSON RC+ 7.0 ofrece **dos niveles de velocidad manual** (`Low`, activo por defecto al iniciar RC+, y `High`). De acuerdo con la *Guía del usuario de EPSON RC+ 7.0 (v7.5)* para robots SCARA, las velocidades y aceleraciones asociadas son:

| Nivel (`Speed`) | Método de *jogging* | Velocidad | Aceleración | Desaceleración |
| :---: | :--- | :--- | :--- | :--- |
| **`Low`** *(predeterminado)* | Continuo `World / Tool / ECP` (`X, Y, Z`) | `10 mm/s` | `100 mm/s²` | `200 mm/s²` |
| **`Low`** | Continuo `World / Tool / ECP` (`U`) | `2 °/s` | `20 °/s²` | `40 °/s²` |
| **`Low`** | Continuo `Joint` | Según modelo | `10 °/s²` | `20 °/s²` |
| **`Low`** | Por pasos (`Step`) | `1/5` de la velocidad PTP predeterminada | Acel. PTP predeterminada | Desacel. PTP predeterminada |
| **`High`** | Continuo `World / Tool / ECP` (`X, Y, Z`) | `50 mm/s` | `100 mm/s²` | `200 mm/s²` |
| **`High`** | Continuo `World / Tool / ECP` (`U`) | `10 °/s` | `20 °/s²` | `40 °/s²` |
| **`High`** | Continuo `Joint` | Según modelo | `10 °/s²` | `20 °/s²` |
| **`High`** | Por pasos (`Step`) | Velocidad PTP predeterminada | Acel. PTP predeterminada | Desacel. PTP predeterminada |

El selector de velocidad se combina con el grupo **`Jog Distance`**, que determina si el desplazamiento es sostenido o discreto (las unidades cambian automáticamente entre `mm` y `°` según el modo):

| Opción (`Jog Distance`) | Valor por defecto | Rango configurable | Uso en la práctica |
| :--- | :---: | :---: | :--- |
| **`Short`** | `0.1` | `0` a `10` | Ajuste fino de la cota `Z` sobre la cáscara del huevo |
| **`Medium`** | `1.0` | `0` a `30` | Centrado de la ventosa sobre cada cavidad de la cubeta |
| **`Long`** | `10.0` | `>0` a `180` | Aproximaciones rápidas entre esquinas sin soltar el control |
| **`Continuous`** | N/A | N/A | Traslado manual sostenido mientras se mantiene presionado el botón |

*(Si se configura una distancia mayor que el valor por defecto, el controlador la restablece al valor de fábrica al reiniciarse.)*

---

## Cómo cambiar entre niveles de velocidad y cómo identificarlos en pantalla

### Cambio entre niveles

* **En EPSON RC+ 7.0 (PC por USB):** abrir `Tools → Robot Manager` (`F6`), entrar en `Mover y enseñar` (`Jog & Teach`) y cambiar el desplegable **`Speed`** entre `Low` y `High`. Para el tamaño de paso, marcar el botón de opción correspondiente en **`Jog Distance`** (`Continuous`, `Long`, `Medium` o `Short`) y, si se requiere, escribir el incremento deseado en el cuadro de texto.
* **En *Teach Pendant* opcional:** en el **`TP2`** se alterna con la tecla física **`Speed`** (y la distancia con **`Dist`**); en el **`TP3`**, desde los selectores táctiles `Speed` y `Jog Distance` del panel `Jog & Teach`.
* **En ejecución automática (`SPEL+`):** se controla la potencia mediante `Power Low` / `Power High` y las velocidades por programa con `Speed` / `Accel` (porcentaje para PTP), `SpeedS` / `AccelS` (`mm/s` y `mm/s²` para CP) y `SpeedFactor` (factor global).

### Identificación del nivel establecido en pantalla

* **En EPSON RC+ 7.0:** el nivel activo (`Low` o `High`) se visualiza directamente en la lista desplegable **`Speed`** y en el botón de opción seleccionado en **`Jog Distance`** dentro de `Mover y enseñar`. El estado de potencia general (`Low` o `High`) se verifica en los indicadores de `Panel de control` (`Control Panel`), complementados por los LEDs físicos del manipulador (`TEACH`, `AUTO`, `PROGRAM`, `TestMode`, `Error`, `E-STOP`).
* **En *Teach Pendant* `TP2`:** la línea superior del LCD muestra un código de tres letras junto al robot y punto actual (por ejemplo, `LWM` o `HJS`), donde la primera letra indica la velocidad (**`L`** = `Low`, **`H`** = `High`), la segunda el modo (`W/T/L/J/E`) y la tercera la distancia (`C/L/M/S/U`).
* **En *Teach Pendant* `TP3`:** la barra de estado superior indica `Power: LOW / HIGH`, mientras que el panel `Jog & Teach` muestra en pantalla los valores activos de `Speed` y `Jog Distance`.

---

## Límites nominales del T3-401S y ajuste aplicado en `Main.prg`

Según la hoja de especificaciones oficial del T3-401S (*T series Manual Rev.2*, Apéndice A):

* **Velocidades máximas nominales:** `3700 mm/s` combinando `J1 + J2` en modo PTP (`2000 mm/s` como máximo en modo CP horizontal), `1000 mm/s` en el eje vertical `J3` (`Z`) y `2600 °/s` en el eje `J4` (`U`).
* **Ajuste empleado en nuestra rutina (`code/Main.prg`):** fijamos `Power High`, `Speed 100` y `Accel 100, 100` para los traslados en arco `Jump` entre cavidades, y limitamos las aproximaciones verticales lineales `Move` a `SpeedS 50` (`50 mm/s`) y `AccelS 200, 200` (`200 mm/s²`). Esa reducción en la bajada y subida evitó golpes sobre la cáscara y desprendimientos por inercia al iniciar el ascenso.

---

[← Movimiento manual](./03_jogging_articular_cartesiano.md) | [Inicio](../README.md) | [Arquitectura EPSON RC+ →](./05_arquitectura_epson_rc.md)
