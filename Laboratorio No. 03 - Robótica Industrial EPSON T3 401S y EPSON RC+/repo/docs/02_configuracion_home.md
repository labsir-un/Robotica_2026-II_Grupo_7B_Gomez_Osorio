# Configuración de la posición `Home` (`HomeSet` y `Hordr`)

En **EPSON RC+ 7.0**, la posición **`Home`** es una postura de reposo definida por el usuario mediante `HomeSet`, independiente del cero de codificador de fábrica `(0, 0, 0, 0)`. Al ejecutar el comando `Home` desde un programa en SPEL+ o desde el panel de control, el manipulador regresa a esa posición en modo punto a punto (PTP) a baja velocidad y activa la salida de sistema `Home` al completarla. Si se intenta invocar `Home` sin haber definido `HomeSet`, el controlador detiene la operación con el `Error 2228`.

---

## Posición `Home` por articulación (`HomeSet`)

En el EPSON T3-401S, los valores de `HomeSet` se ingresan en **pulsos de codificador** (`j1Pulses, j2Pulses, j3Pulses, j4Pulses`). Conviene distinguirlo del cero de fábrica del codificador: en `J1`, `0` pulsos apunta a lo largo del eje `+X` (costado derecho), mientras que el recorrido total de `J1` va de `-95574` a `505174` pulsos (`±132°` centrados sobre el eje `+Y`).

Para el robot del laboratorio (`1, Junior, T3-401S`), configuramos los cuatro ejes según la tabla siguiente:

| Articulación | Valor `HomeSet` (pulsos) | Equivalente físico | Rango máximo del T3-401S | Postura resultante |
| :---: | :---: | :---: | :---: | :--- |
| **`J1`** | `204800` | `+90°` respecto a `+X` (`0.000439 °/pulso`) | `-95574` a `505174` pulsos (`±132°`) | Brazo #1 extendido al frente, centrado sobre `+Y` |
| **`J2`** | `0` | `0°` (`0.000439 °/pulso`) | `±320854` pulsos (`±141°`) | Brazo #2 alineado con Brazo #1 |
| **`J3`** | `0` | `0 mm` (`0.000799 mm/pulso`) | `-187734` a `0` pulsos (`-150` a `0 mm`) | Husillo vertical retraído en el tope superior |
| **`J4`** | `0` | `0°` (`0.005017 °/pulso`) | `±71760` pulsos (`±360°`) | Plano de referencia alineado con el extremo del Brazo #2 |

Esta posición se puede definir de dos formas equivalentes:

1. **Desde EPSON RC+ 7.0 (`Tools → Robot Manager → Configuración HOME`):** escribir los valores de pulsos directamente en `J1–J4` (o mover el robot a mano en `Mover y enseñar` y pulsar `Leer posición actual`) y guardar con `Aplicar`.
2. **Desde la ventana de comandos o en SPEL+:**
   ```vb
   HomeSet 204800, 0, 0, 0
   ```

*(Nota del fabricante: `HomeSet` y `Hordr` escriben en la memoria flash del controlador, por lo que deben configurarse durante la puesta en marcha y no ejecutarse repetidamente dentro de un bucle de producción.)*

---

## Orden de retorno seguro (`Hordr`)

Si `J1` y `J2` se desplazaran al mismo tiempo que `J3` cuando la ventosa está dentro de la cubeta, el efector barrería los huevos y chocaría con los separadores. Para prevenir esa interferencia se configura el orden de retorno mediante la instrucción **`Hordr`**.

En SPEL+, la sintaxis es `Hordr step1, step2, step3, step4`, donde **cada parámetro corresponde a un paso de la secuencia y recibe una máscara de bits** que indica qué articulaciones regresan en ese paso:

| Articulación | Bit asignado | Valor binario | Valor decimal |
| :---: | :---: | :---: | :---: |
| `J1` | bit 0 | `&B0001` | `1` |
| `J2` | bit 1 | `&B0010` | `2` |
| `J3` | bit 2 | `&B0100` | `4` |
| `J4` | bit 3 | `&B1000` | `8` |

En la interfaz gráfica (`Configuración HOME`) seleccionamos **`Paso 1` para `J3`** y **`Paso 2` para `J1`, `J2` y `J4`**, que coincide con la secuencia segura recomendada por EPSON para manipuladores SCARA: el husillo vertical sube primero hasta `0 mm` para despejar la cubeta y, una vez arriba, los tres ejes rotativos regresan simultáneamente. En SPEL+ esa configuración equivale a:

```vb
' Paso 1: J3 (&B0100 = 4) sube al tope superior (0 mm)
' Paso 2: J1 + J2 + J4 (&B0001 + &B0010 + &B1000 = &B1011 = 11) vuelven a Home
Hordr 4, 11, 0, 0
```

También puede escribirse en notación binaria como `Hordr &B0100, &B1011, 0, 0`.

---

## Evidencia en EPSON RC+ 7.0

![Configuración de posición Home y orden de retorno en EPSON RC+ 7.0](../assets/images/Home.png)

---

[← Comparativa de manipuladores](./01_comparativa_manipuladores.md) | [Inicio](../README.md) | [Movimiento manual →](./03_jogging_articular_cartesiano.md)
