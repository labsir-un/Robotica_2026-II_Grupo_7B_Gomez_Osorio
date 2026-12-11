# Código fuente SPEL+ y video de demostración

Este documento reúne el programa completo en **SPEL+** ejecutado en el **EPSON T3-401S** (`EPSON RC+ 7.0`) y el registro en video de la simulación y las pruebas físicas en el LabSIR.

---

## Código fuente SPEL+ (`code/Main.prg`)

* **Archivo fuente en el repositorio:** [`code/Main.prg`](../code/Main.prg)
* *(La lógica ejecutable coincide exactamente con el programa corrido en simulación y en la celda física del LabSIR; únicamente se depuraron algunos comentarios de cabecera para esta documentación.)*

```vb
'SPEL+
'Jump Z_0 mover desplazando a z en 0 como un "brinco de a a b"
'Go -> moveJ
'Move -> moveL
'Velocidades maximas T3-401S: J1+J2 3700 mm/s; J3 (Z) 1000 mm/s; J4 (U) 2600 deg/s
'Accel %
Global Integer rutaA(30), rutaB(30)
Global Integer puesto, idx, i
Global Boolean primerSalto

Function main
    Motor On
    Power High
    Accel 100, 100
    Speed 100
    AccelS 200, 200   'aceleracion baja para no golpear el huevo
    SpeedS 50         'velocidad lineal en mm/s al bajar y subir
    On DO_09         'arrancamos con la ventosa apagada
    Home

    Call CargarRutas
    Pallet 1, Origen, PuntoX, PuntoY, 6, 5
    primerSalto = True

    '58 transferencias (29 saltos por huevo) intercalando huevo A (par) y B (impar)
    For puesto = 0 To 57
        If (puesto Mod 2) = 0 Then
            idx = puesto / 2
            Call MoverHuevo(rutaA(idx), rutaA(idx + 1))
        Else
            idx = (puesto - 1) / 2
            Call MoverHuevo(rutaB(idx), rutaB(idx + 1))
        EndIf
    Next

    On DO_09
    Home
Fend

Function CargarRutas
    String tokA$(35), tokB$(35)

    'rutas cerradas de 30 casillas (desfasadas 17 pasos para no colisionar)
    ParseStr "1,14,25,21,29,18,5,16,27,19,8,4,12,23,10,6,17,30,22,26,13,2,15,7,3,11,24,28,20,9", tokA$(), ","
    ParseStr "30,22,26,13,2,15,7,3,11,24,28,20,9,1,14,25,21,29,18,5,16,27,19,8,4,12,23,10,6,17", tokB$(), ","

    For i = 0 To 29
        rutaA(i) = Int(Val(tokA$(i)))
        rutaB(i) = Int(Val(tokB$(i)))
    Next
Fend

Function MoverHuevo(origenIdx As Integer, destinoIdx As Integer)
    'se acerca 20 mm arriba del origen
    If primerSalto = True Then
        Jump Pallet(1, origenIdx) +Z(20) LimZ 0
        primerSalto = False
    Else
        Jump Pallet(1, origenIdx) +Z(20) LimZ -20
    EndIf

    'baja, prende vacio y espera confirmacion en DI_09
    Move Pallet(1, origenIdx)
    Off DO_09
    Wait Sw(DI_09) = On, 1.0

    'levanta y salta encima del destino
    Move Pallet(1, origenIdx) +Z(20)
    Jump Pallet(1, destinoIdx) +Z(20) LimZ -20

    'deja el huevo y espera a que suelte el vacio
    Move Pallet(1, destinoIdx)
    On DO_09
    Wait Sw(DI_09) = Off, 1.0
    Wait 0.3

    'sube en vertical antes de ir por el otro
    Move Pallet(1, destinoIdx) +Z(20)
Fend
```

### Estructura del programa

El código se organiza en tres funciones para separar inicialización, carga de rutas y ciclo individual de transferencia:

| Función | Rol | Operación |
| :--- | :--- | :--- |
| **`main`** | Rutina principal | Enciende servos (`Motor On`, `Power High`), fija velocidades PTP (`Speed 100`) y lineales (`SpeedS 50`, `AccelS 200, 200`), garantiza vacío apagado (`On DO_09`), va a `Home`, carga las secuencias, define `Pallet 1` (`6×5`) y coordina los 58 movimientos alternados antes del retorno final. |
| **`CargarRutas`** | Carga de secuencias | Divide con `ParseStr` las dos cadenas de 30 índices y llena `rutaA(0..29)` y `rutaB(0..29)` con el ciclo hamiltoniano desfasado 17 pasos. |
| **`MoverHuevo(origenIdx, destinoIdx)`** | Ciclo de transferencia | Ejecuta el salto `Jump ... +Z(20) LimZ`, desciende con `Move`, activa vacío (`Off DO_09`), espera confirmación en `DI_09` (`Wait Sw(DI_09) = On, 1.0`), eleva y traslada al destino, libera con `On DO_09` más `Wait 0.3` y sube `20 mm` antes del siguiente turno. |

---

## Video de demostración (YouTube)

El video inicia con la introducción oficial del laboratorio **LabSIR** y presenta de forma continua la simulación de la trayectoria en **EPSON RC+ 7.0**, el levantamiento seguro de huevos mediante el gripper neumático por vacío y la ejecución física completa en el manipulador **EPSON T3-401S**.

* **Título:** `Reto del Caballo (30/30) con huevos y cubeta – EPSON T3-401S`
* **Enlace en YouTube:**

* **Autores:** Samuel David Osorio Gutiérrez · Santiago Gómez Camargo
* **Práctica:** Robótica (2026-II), Universidad Nacional de Colombia, Sede Bogotá (LabSIR)

| Marca de tiempo | Sección |
| :---: | :--- |
| `00:00` | Introducción oficial LabSIR y planteamiento del recorrido |
| `00:16` | Matrices de trayectoria `6×5` (Huevo A y Huevo B) |
| `00:26` | Configuración en EPSON RC+ 7.0 (`Home`, E/S `DO_09`/`DI_09` y `Pallet`) |
| `01:07` | Simulación completa en EPSON RC+ 7.0 y explicación del código SPEL+ (`x1.55`) |
| `05:00` | Implementación física en EPSON T3-401S y operación del gripper neumático (`x1.5`) |
| `11:37` | Cierre y conclusiones |

---

[← Rutina del caballo 30/30](./09_rutina_caballo_30_30.md) | [Inicio](../README.md)
