# Laboratorio No 03 Robótica Industrial — Análisis y Operación del Manipulador EPSON T3-401S

| Información general | Detalle de la práctica |
| --- | --- |
| **Asignatura** | Robótica (2026-II) |
| **Institución** | Universidad Nacional de Colombia, Sede Bogotá (LabSIR) |
| **Integrantes** | Samuel David Osorio Gutiérrez y Santiago Gómez Camargo |
| **Manipulador y entorno** | EPSON SCARA T3-401S (`Junior`) con EPSON RC+ 7.0 (`v7.5.2`) y lenguaje `SPEL+` |
| **Programa fuente anexo** | [`code/Main.prg`](./code/Main.prg) |

---

## Introducción y descripción general

En este laboratorio desarrollamos el análisis técnico, la configuración inicial y la operación práctica del manipulador industrial **EPSON T3-401S** en el Laboratorio de Sistemas Inteligentes Robotizados (**LabSIR**), porque comprender su arquitectura **SCARA** frente a los brazos antropomórficos de seis grados de libertad resulta fundamental para seleccionar el robot adecuado según las exigencias geométricas y dinámicas de cada celda automatizada.

Además, abordamos el manejo manual en modos articular y cartesiano, la regulación de velocidades bajo estados de potencia seguros y la integración con el entorno **EPSON RC+ 7.0**, mientras que por otro lado diseñamos e instrumentamos un gripper neumático por vacío gobernado mediante entradas y salidas digitales para manipular dos huevos frescos sobre una cubeta de treinta posiciones siguiendo exclusivamente el salto del caballo de ajedrez sin colisiones.

Aunque toda la fundamentación teórica, los cuadros comparativos, los planos de ingeniería, el diseño del efector neumático y el diagrama de flujo de la rutina se responden de manera integral en este documento principal, el código fuente desarrollado en **SPEL+** se encuentra alojado como archivo independiente dentro de este mismo repositorio en [`code/Main.prg`](./code/Main.prg) junto con los respaldos editables en las carpetas `cad` y `assets`.

---

## Comparación técnica de manipuladores industriales

El **EPSON T3-401S** responde a una arquitectura **SCARA** (*Selective Compliance Assembly Robot Arm*) de cuatro grados de libertad con configuración `RRP-R` y controlador integrado en la propia base (*All-in-One*), por lo que ofrece gran rigidez frente a cargas axiales sobre el eje vertical `Z` combinada con complianza lateral controlada en el plano horizontal `XY`.

Sin embargo, los manipuladores **Yaskawa Motoman MH6** y **ABB IRB 140** empleados en las prácticas previas poseen una cadena cinemática antropomórfica de seis articulaciones rotativas (`6R`), debido a que están concebidos para posicionar y orientar la herramienta en cualquier ángulo tridimensional dentro de una envolvente mucho más amplia.

| Parámetro técnico | EPSON T3-401S | Yaskawa Motoman MH6 | ABB IRB 140 (6/0.8) |
| --- | --- | --- | --- |
| **Arquitectura cinemática** | SCARA (`RRP-R`) | Antropomórfico articulado (`6R`) | Antropomórfico articulado (`6R`) |
| **Grados de libertad** | 4 (`J1, J2, J3, J4`) | 6 (`S, L, U, R, B, T`) | 6 (`A1` a `A6`) |
| **Alcance horizontal máximo** | 400 mm (eslabón 1 de 225 mm más eslabón 2 de 175 mm) | 1422 mm | 810 mm |
| **Carrera vertical útil** | 150 mm mediante el husillo prismático `J3` | Definida por su envolvente esférica tridimensional | Definida por su envolvente esférica tridimensional |
| **Capacidad de carga máxima** | 1 kg nominal y 3 kg máxima | 6 kg | 6 kg |
| **Velocidad máxima** | `J1+J2` a 3700 mm/s en PTP (2000 mm/s en CP), `J3` a 1000 mm/s y `J4` a 2600 °/s | `S` 220 °/s, `L` 200 °/s, `U` 220 °/s, `R` 410 °/s, `B` 410 °/s y `T` 610 °/s | `A1` y `A2` 200 °/s, `A3` 260 °/s, `A4` y `A5` 360 °/s, `A6` 450 °/s (TCP hasta 2500 mm/s) |
| **Repetibilidad posicional** | ±0.02 mm en `XY` y `Z`, además de ±0.02° en `U` | ±0.08 mm | ±0.03 mm bajo norma ISO 9283 |
| **Rango articular principal** | `J1` ±132°, `J2` ±141°, `J3` de -150 a 0 mm y `J4` ±360° | `S` ±170°, `L` +155°/-90°, `U` +250°/-175°, `R` ±180°, `B` +225°/-45° y `T` ±360° | `A1` ±180°, `A2` +110°/-90°, `A3` +50°/-230°, `A4` ±200°, `A5` ±115° y `A6` ±400° |
| **Masa del manipulador** | 16 kg incluyendo el controlador interno | 130 kg sin contar el gabinete externo | 98 kg sin contar el gabinete externo |
| **Controlador y tipo de montaje** | Integrado en la base para montaje directo en mesa | Gabinete externo `DX100` con montaje en piso, pared o techo | Gabinete externo `IRC5` con montaje en cualquier ángulo y protección `IP67` |
| **Entradas y salidas digitales** | 18 entradas y 12 salidas estándar más conector `Hand I/O` (6 entradas y 4 salidas) | Módulos ampliables en gabinete `DX100` y buses de campo industriales | Tarjetas digitales y buses de campo configurables en el armario `IRC5` |
| **Software y lenguaje nativo** | EPSON RC+ 7.0 con lenguaje `SPEL+` | MotoSim o RoboDK con lenguaje `INFORM` | ABB RobotStudio con lenguaje `RAPID` |
| **Aplicaciones industriales típicas** | *Pick and place* de alta cadencia, paletizado ligero y ensamblaje vertical electrónico | Soldadura por arco, manipulación pesada de gran radio y atención de maquinaria | Ensamblaje tridimensional, corte, dosificación de adhesivos y manipulación multiángulo |

```mermaid
flowchart LR
    subgraph SCARA["EPSON T3-401S (4 GDL - RRP-R)"]
        direction LR
        S1["J1 Rotación en Z (±132°)"] --> S2["J2 Rotación en Z (±141°)"] --> S3["J3 Traslación en Z (150 mm)"] --> S4["J4 Rotación en U (±360°)"]
    end

    subgraph ART["Motoman MH6 y ABB IRB 140 (6 GDL - 6R)"]
        direction LR
        A1["Ejes 1 a 3 Posicionamiento 3D (cintura, hombro y codo)"] --> A2["Ejes 4 a 6 Muñeca esférica (alabeo, cabeceo y guiñada)"]
    end
```

Al analizar el espacio de trabajo observamos que el **EPSON T3-401S** barre un volumen cilíndrico hueco con radio exterior de `400 mm`, carrera vertical acotada a `150 mm` y una zona muerta central impuesta por el límite de `±141°` en el codo `J2`, mientras que el **Motoman MH6** (`1422 mm`) y el **ABB IRB 140** (`810 mm`) generan envolventes casi esféricas que permiten rodear obstáculos o atacar piezas laterales.

Por otro lado, la restricción de cuatro grados de libertad del SCARA mantiene el eje del efector final permanentemente perpendicular a la mesa de trabajo porque solo admite rotación alrededor de la vertical mediante `J4` (`U`), lo cual simplifica la cinemática inversa y evita inclinaciones accidentales al extraer huevos de una cubeta, aunque lo descarta para soldadura oblicua o trayectorias con cambio de orientación espacial donde sí resultan indispensables las muñecas esféricas de seis ejes.

Asimismo, el diseño compacto de `16 kg` con electrónica embebida elimina los armarios externos y cables multipolares de potencia que requieren tanto el `DX100` como el `IRC5`, además de alcanzar una repetibilidad de `±0.02 mm` superior a la del **IRB 140** (`±0.03 mm`) y a la del **MH6** (`±0.08 mm`) para tareas rápidas de precisión sobre banco.

---

## Configuraciones iniciales y definición de la posición Home

Dentro de **EPSON RC+ 7.0**, la configuración **`Home`** representa una postura segura de referencia definida por el usuario mediante el parámetro `HomeSet`, la cual se diferencia del origen físico de fábrica de los codificadores `(0, 0, 0, 0)` porque en el cero de fábrica el primer eslabón `J1` queda apuntando hacia el costado derecho sobre el eje `+X`, mientras que la postura `Home` puede ubicarse donde resulte más conveniente para despejar la estación de trabajo.

Cuando se ejecuta la instrucción `Home` desde un programa en **SPEL+** o desde el panel de operación, el controlador desplaza el brazo en modo punto a punto a baja velocidad hasta alcanzar los pulsos guardados y activa la señal lógica de sistema `Home`, aunque si el operador intenta invocar ese comando sin haber registrado previamente `HomeSet`, el sistema bloquea la maniobra y arroja el `Error 2228`.

Para el manipulador del laboratorio (`1, Junior, T3-401S`) establecimos la postura `Home` ingresando los valores directamente en **pulsos de codificador** de manera que el brazo quedara extendido hacia el frente sobre el eje `+Y` con el vástago vertical completamente retraído en su cota superior, tal como se detalla en la tabla siguiente.

| Articulación | Valor configurado en `HomeSet` | Equivalencia física | Rango operativo total del T3-401S | Postura física resultante |
| --- | --- | --- | --- | --- |
| **`J1`** | `204800` pulsos | `+90°` respecto al eje `+X` (`0.000439 °/pulso`) | `-95574` a `505174` pulsos (`±132°`) | Primer eslabón apuntando al frente y centrado sobre `+Y` |
| **`J2`** | `0` pulsos | `0°` (`0.000439 °/pulso`) | `-320854` a `320854` pulsos (`±141°`) | Segundo eslabón colineal con el primero |
| **`J3`** | `0` pulsos | `0 mm` (`0.000799 mm/pulso`) | `-187734` a `0` pulsos (`-150` a `0 mm`) | Husillo vertical elevado hasta el tope superior |
| **`J4`** | `0` pulsos | `0°` (`0.005017 °/pulso`) | `-71760` a `71760` pulsos (`±360°`) | Brida terminal alineada con el eje del segundo brazo |

Esta referencia inicial puede definirse gráficamente abriendo `Tools`, entrando a `Robot Manager` y seleccionando la pestaña `Configuración HOME` para digitar los pulsos o capturar la postura física mediante el botón `Leer posición actual` antes de confirmar con `Aplicar`, así como también puede declararse desde la consola de comandos con la instrucción `` `HomeSet 204800, 0, 0, 0` `` teniendo presente que el controlador graba este ajuste en memoria flash y por ello solo debe ejecutarse durante la puesta a punto.

Sin embargo, fijar únicamente las coordenadas finales no basta para garantizar un retorno libre de choques cuando la ventosa se encuentra sumergida dentro de una cavidad de la cubeta, porque si los motores rotativos `J1` y `J2` giraran al mismo tiempo que sube `J3`, el soporte del gripper arrastraría los huevos vecinos y golpearía los tabiques de cartón.

Por esa razón configuramos el orden secuencial de retorno mediante el parámetro **`Hordr`**, el cual organiza la maniobra en pasos consecutivos empleando máscaras binarias donde `J1` equivale al valor decimal `1` (`&B0001`), `J2` corresponde a `2` (`&B0010`), `J3` toma el peso `4` (`&B0100`) y `J4` representa `8` (`&B1000`), de modo que al asignar `J3` al **`Paso 1`** y agrupar `J1`, `J2` y `J4` en el **`Paso 2`** (equivalente a `` `Hordr 4, 11, 0, 0` `` en **SPEL+**) el eje vertical asciende primero hasta `0 mm` y solo después giran simultáneamente las articulaciones horizontales.

![Configuración de posición Home y orden de retorno en EPSON RC+ 7.0](./assets/images/Home.png)

---

## Procedimiento y controles para movimientos manuales

El movimiento manual o *jogging* permite desplazar el manipulador bajo supervisión directa para verificar alcances, comprobar holguras mecánicas y enseñar las coordenadas de trabajo en el archivo de puntos antes de correr rutinas automáticas, por lo que en el **LabSIR** realizamos toda la operación desde la computadora enlazada por USB mediante **EPSON RC+ 7.0**, aunque el controlador también cuenta con un puerto dedicado para acoplar una consola física opcional `TP2` o `TP3`.

Para iniciar el procedimiento abrimos el administrador del robot desde el menú `Tools` seleccionando `Robot Manager` o pulsando directamente la tecla de función **`F6`**, tras lo cual ingresamos a la sección `Panel de control` con el fin de verificar que tanto el paro de emergencia como la puerta de protección se encuentren cerrados, limpiar cualquier alarma previa mediante `Reset` y energizar los servomotores haciendo clic en `Motor On`, momento en el que el controlador restringe automáticamente el sistema al modo seguro de baja potencia (`Low Power`).

A continuación pasamos a la pestaña `Mover y enseñar` (*Jog & Teach*) verificando que esté activo el manipulador `1, Junior, T3-401S` y desplegamos la casilla **`Mode`** para escoger **`Joint`** cuando deseamos accionar individualmente cada articulación (`J1` a `J4`), mientras que seleccionamos **`World`**, **`Local`**, **`Tool`** o **`ECP`** cuando necesitamos cambiar a coordenadas cartesianas (`X, Y, Z, U`) resueltas mediante cinemática inversa en tiempo real.

Una vez definido el sistema de coordenadas ajustamos la rapidez en **`Speed`** junto con el paso de avance en **`Jog Distance`** y ejecutamos el movimiento manteniendo presionado el clic izquierdo del ratón sobre los botones gráficos `-` o `+`, dado que por seguridad el software **EPSON RC+ 7.0** deshabilita el teclado de la computadora para accionar los ejes y cambia el color del botón activo de amarillo a cian mientras dura el desplazamiento.

Además, conviene tener presente que en desplazamientos discretos por pasos (`Step`) el controlador interpola en modo punto a punto y permite abortar la marcha haciendo clic sobre cualquier botón de *jog*, en tanto que en avance continuo (`Continuous`) dentro de los modos cartesianos traza líneas rectas interpoladas y apaga los motores de inmediato si alcanza una frontera articular o geométrica, exigiendo volver a pulsar `Reset` y `Motor On` para recuperar el mando.

En cuanto a las traslaciones y rotaciones sobre los ejes `X`, `Y` y `Z`, resulta indispensable aclarar que al tratarse de un manipulador SCARA de cuatro grados de libertad es posible ejecutar **traslaciones lineales** completas a lo largo de los tres ejes ortogonales mediante los botones **`-X/+X`**, **`-Y/+Y`** y **`-Z/+Z`**, pero únicamente existe **rotación alrededor del eje vertical `Z`** a través de los controles **`-U/+U`** accionados por `J4`, puesto que el **T3-401S** carece de articulaciones de cabeceo (`V` sobre `Y`) y guiñada (`W` sobre `X`), las cuales solo aparecen habilitadas en robots EPSON verticales de seis ejes.

| Acción operativa | Control en EPSON RC+ 7.0 (PC por USB en LabSIR) | Control en consola *Teach Pendant* opcional (`TP2` o `TP3`) |
| --- | --- | --- |
| **Abrir interfaz de operación manual** | Tecla rápida **`F6`** o ruta `Tools` hacia `Robot Manager` y `Mover y enseñar` | Selector físico en posición `TEACH` e ingreso al menú `Jog & Teach` |
| **Habilitar potencia segura en servos** | Botones `Reset` y `Motor On` en `Panel de control` bajo `Low Power` | Presión sostenida en posición intermedia del pulsador trasero *Enable Switch* |
| **Alternar modo articular y cartesiano** | Lista desplegable **`Mode`** cambiando entre `Joint` y `World`, `Tool`, `Local` o `ECP` | Tecla física **`Mode`** en `TP2` (`W, T, L, J, E`) o selector táctil `Mode` en `TP3` |
| **Mover por articulaciones (`Joint`)** | Clic izquierdo del ratón sobre **`-J1/+J1`**, **`-J2/+J2`**, **`-J3/+J3`** y **`-J4/+J4`** | Teclas físicas **`-`** y **`+`** asociadas a cada eje articular `J1` a `J4` |
| **Trasladar en ejes `X`, `Y`, `Z`** | Clic izquierdo del ratón sobre **`-X/+X`**, **`-Y/+Y`** y **`-Z/+Z`** en modos cartesianos | Teclas físicas **`-`** y **`+`** asignadas a las coordenadas `X`, `Y`, `Z` |
| **Rotar respecto a los ejes** | Clic izquierdo sobre **`-U/+U`** para giro en `Z` (sin giro en `X` ni `Y` por ser SCARA 4 GDL) | Teclas **`-`** y **`+`** del eje `U` para rotación alrededor de `Z` |
| **Registrar coordenada enseñada** | Botón **`Teach`** que almacena el punto dentro del archivo `robot1.pts` | Tecla **`Teach`** seguida de confirmación con **`Save`** |

Durante la calibración experimental aprovechamos el modo **`Joint`** para retirar el brazo con rapidez de zonas cercanas a la singularidad de extensión completa (`J2` próximo a `0°`) donde el extremo describe arcos naturales, mientras que por otro lado empleamos el modo cartesiano **`World`** referido a la base fija del robot para centrar milimétricamente la ventosa sobre las tres esquinas patrón de la cubeta cuidando que la lateralidad del codo permaneciera uniforme en `Lefty`.

Asimismo, el entorno ofrece los marcos cartesianos **`Local`** para trabajar sobre bandejas rotadas respecto a la mesa, **`Tool`** para desplazarse según la orientación propia del efector cuando existe excentricidad en la brida y **`ECP`** para seguir puntos externos de control, gracias a lo cual pudimos enseñar y guardar en `robot1.pts` las referencias `Origen` (`X = -100.000`, `Y = 200.000`, `Z = -100.000`, `U = 50.000`), `PuntoX` (`X = 100.000`, `Y = 200.000`, `Z = -100.000`, `U = 50.000`) y `PuntoY` (`X = -100.000`, `Y = 300.000`, `Z = -100.000`, `U = 50.000`) como evidencia la captura siguiente.

![Registro de posiciones calibradas en la pestaña Puntos de EPSON RC+ 7.0](./assets/images/Posiciones.png)

---

## Niveles de velocidad manual y estados de potencia

La velocidad efectiva con la que se desplaza el **EPSON T3-401S** depende de la combinación entre el estado global de potencia del controlador y el nivel específico elegido por el usuario, porque la arquitectura de seguridad impone primero un techo físico sobre los servomotores antes de aplicar los parámetros de movimiento.

En primer lugar existe el estado de **prohibición de operación** (*Operation-Prohibited*) donde los amplificadores permanecen desenergizados y el freno electromecánico bloquea el husillo vertical cuando actúa el paro de emergencia o se abre la guarda fuera de modo de enseñanza, mientras que al habilitar motores para *jogging* el equipo entra obligatoriamente en **baja potencia** (`Low Power`), limitando la rapidez y el par para proteger al operario incluso si en la interfaz se escoge velocidad manual alta, y reservando el estado de **alta potencia** (`High Power`) exclusivamente para ejecuciones automáticas con la celda cerrada.

Dentro de la ventana `Mover y enseñar`, el software dispone de dos niveles de velocidad manual denominados **`Low`** (activo por defecto al iniciar sesión) y **`High`**, cuyos valores nominales de rapidez, aceleración y frenado definidos por el fabricante para robots SCARA se resumen a continuación.

| Nivel manual (`Speed`) | Modalidad de avance | Velocidad lineal o angular | Aceleración | Desaceleración |
| --- | --- | --- | --- | --- |
| **`Low`** *(valor inicial)* | Continuo cartesiano `World`, `Tool` o `ECP` en `X, Y, Z` | `10 mm/s` | `100 mm/s²` | `200 mm/s²` |
| **`Low`** | Continuo cartesiano `World`, `Tool` o `ECP` en giro `U` | `2 °/s` | `20 °/s²` | `40 °/s²` |
| **`Low`** | Continuo articular `Joint` | Limitada según eje del modelo | `10 °/s²` | `20 °/s²` |
| **`Low`** | Discreto por pasos (`Step`) | Una quinta parte (`1/5`) de la rapidez PTP base | Aceleración PTP base | Desaceleración PTP base |
| **`High`** | Continuo cartesiano `World`, `Tool` o `ECP` en `X, Y, Z` | `50 mm/s` | `100 mm/s²` | `200 mm/s²` |
| **`High`** | Continuo cartesiano `World`, `Tool` o `ECP` en giro `U` | `10 °/s` | `20 °/s²` | `40 °/s²` |
| **`High`** | Continuo articular `Joint` | Limitada según eje del modelo | `10 °/s²` | `20 °/s²` |
| **`High`** | Discreto por pasos (`Step`) | Velocidad PTP predeterminada completa | Aceleración PTP base | Desaceleración PTP base |

De manera complementaria, el selector de rapidez trabaja junto con el bloque **`Jog Distance`** para alternar entre movimiento continuo y pequeños incrementos calibrados en milímetros o grados según el modo activo, donde **`Short`** avanza `0.1` unidades por defecto (ajustable hasta `10`) para acercar suavemente la ventosa a la cáscara del huevo, **`Medium`** desplaza `1.0` unidad (ajustable hasta `30`) para centrar cada alvéolo, **`Long`** recorre `10.0` unidades (configurable hasta `180`) para traslados amplios entre extremos y **`Continuous`** sostiene la marcha mientras se mantenga oprimido el botón con el ratón.

Para realizar el **cambio entre niveles de velocidad** desde la computadora en **EPSON RC+ 7.0** basta presionar `F6` para abrir `Robot Manager`, ubicarse en `Mover y enseñar` y conmutar la lista desplegable **`Speed`** entre `Low` y `High` además de marcar el incremento deseado en **`Jog Distance`**.

Por otro lado, cuando se emplea una consola física `TP2` se oprimen las teclas dedicadas `Speed` y `Dist` (o los selectores táctiles en un `TP3`), mientras que dentro de un programa automático en **SPEL+** el régimen dinámico se gobierna mediante `Power High` o `Power Low` junto con `Speed` y `Accel` en porcentaje para saltos articulares o `SpeedS` y `AccelS` en unidades físicas para desplazamientos lineales.

Asimismo, la **identificación en pantalla del nivel de velocidad establecido** se realiza en **EPSON RC+ 7.0** observando el valor activo en el desplegable **`Speed`** (`Low` o `High`) y el botón radial marcado en **`Jog Distance`** dentro de `Mover y enseñar`, además de corroborar el estado general de potencia en `Panel de control` y en los indicadores luminosos del manipulador (`TEACH`, `AUTO`, `PROGRAM`).

En cambio, si la celda dispone de un *Teach Pendant* `TP2`, la primera línea de su pantalla LCD muestra un código compacto de tres letras como `LWM` o `HJS` cuya inicial indica la velocidad (`L` para baja o `H` para alta) seguida del modo y la distancia, mientras que en el `TP3` la barra superior exhibe permanentemente el estado `Power` junto a los controles activos.

En nuestra implementación física aprovechamos esta diferenciación dinámica dentro de [`code/Main.prg`](./code/Main.prg) porque habilitamos `Power High`, `Speed 100` y `Accel 100, 100` para agilizar los arcos aéreos `Jump` entre cavidades (donde el **T3-401S** alcanza hasta `3700 mm/s` combinando `J1+J2`), pero simultáneamente restringimos los descensos y ascensos verticales `Move` a `SpeedS 50` (`50 mm/s`) y `AccelS 200, 200` (`200 mm/s²`) con el propósito de posar la ventosa sin fracturar la cáscara ni perder vacío por sacudidas inerciales.

---

## Aplicaciones, comunicación y procesos internos de EPSON RC+ 7.0

**EPSON RC+ 7.0** constituye la plataforma integral de ingeniería bajo Windows diseñada para desarrollar proyectos en lenguaje **SPEL+**, gestionar tablas de coordenadas, simular celdas tridimensionales, auditar señales eléctricas en vivo y comandar en tiempo real los manipuladores de la marca.

```mermaid
flowchart TB
    subgraph PC["Estación Windows con EPSON RC+ 7.0 (v7.5.2)"]
        IDE["Editor y compilador SPEL+ (.prg)"]
        PTS["Gestor de puntos (.pts) y Pallet 6x5"]
        RM["Administrador de robot (Panel, Jog, Home y límites)"]
        IOM["Monitor y editor de etiquetas de E/S"]
        SIM["Simulador 3D con controlador virtual"]
        RUN["Ventana de ejecución y gestor multitarea"]
    end

    subgraph CTRL["Controlador integrado en la base del EPSON T3-401S"]
        EXEC["Motor de ejecución SPEL+ multitarea (Xqt)"]
        KIN["Planificador de trayectorias y cinemática inversa"]
        SAFE["Seguridad Categoría 3 (E-Stop, Safeguard y potencia)"]
        IOHW["Interfaz de E/S estándar (18 entradas y 12 salidas)"]
    end

    subgraph HW["Elementos físicos en celda LabSIR"]
        SERVOS["Servomotores AC y codificadores (J1 a J4)"]
        GRIP["Gripper por vacío (válvula en DO_09 y vacuostato en DI_09)"]
    end

    IDE & PTS & RM & IOM & RUN <-->|"Enlace USB 2.0 o Ethernet IPv4"| EXEC
    SIM -.->|"Depuración previa sin hardware"| IDE
    EXEC --> KIN --> SERVOS
    EXEC <--> IOHW <--> GRIP
    SAFE -->|"Habilitación e interbloqueo"| SERVOS
```

Entre sus aplicaciones principales dentro del flujo de automatización destacan el **editor y compilador de programas** (`*.prg`) que depura la sintaxis antes de mover cualquier eje, el **gestor independiente de archivos de puntos** (`*.pts`) que nos permitió recalibrar la posición física de la cubeta sobre la mesa sin alterar una sola línea de lógica en `Main.prg`, y el **administrador del robot** (`F6`) donde se concentran el encendido de motores, la enseñanza de coordenadas, el ajuste de `Home` y la declaración de carga e inercia del efector final.

Además, el entorno incorpora el **editor de etiquetas y monitor de entradas y salidas** (`Ctrl + I`) para bautizar señales como `DO_09` o `DI_09` y conmutarlas manualmente durante pruebas neumáticas, junto con la **ventana de ejecución y administrador de tareas** (`Ctrl + T`) capaz de coordinar rutinas paralelas mediante `Xqt`.

De igual manera, cuenta con un **simulador tridimensional** donde validamos previamente todo el recorrido para corregir errores de techo `LimZ` (`Error 4005`) o exceso de radio (`Error 4011`), gracias a lo cual el sistema puede desempeñarse en planta como estación autónoma desde PC, como esclavo gobernado por un PLC sin computadora conectada o como banco de desarrollo fuera de línea.

En lo referente a **cómo se comunica EPSON RC+ 7.0 con el manipulador**, el enlace entre la computadora y el controlador integrado en la base del **T3-401S** se configura en `Setup` bajo `PC to Controller Communications`, donde el canal predeterminado utilizado en el **LabSIR** es el **puerto directo USB 2.0** (conexión fija número uno), porque permite enlazar el equipo al instante pulsando `Connect` sin ajustes de red, aunque conviene desactivar la suspensión de Windows para evitar cortes de sesión.

Por otro lado, el equipo soporta **comunicación por red Ethernet** (`10/100 Mbps`) bajo protocolo **TCP/IPv4** (con dirección predeterminada `192.168.0.1` y máscara `255.255.255.0` modificables tras una primera sesión USB) cuando se requiere supervisar uno o varios robots a distancia mediante un conmutador de planta, así como también ofrece conexión hacia un **controlador virtual interno** que emula en la memoria del computador tanto la cinemática como los tiempos y señales digitales cuando no se dispone del brazo físico.

Respecto a **qué hace EPSON RC+ 7.0 para mover el manipulador**, cada vez que lanzamos una rutina o pulsamos un control manual el sistema ejecuta una cadena rigurosa de cinco procesos internos que comienza con la **compilación y descarga** (`Build`), etapa en la que traduce el código **SPEL+** junto con la tabla `robot1.pts` y los nombres de entradas y salidas a código objeto ejecutable que transfiere hacia la memoria del controlador integrado.

Inmediatamente después el controlador realiza la **auditoría de seguridad y potencia** comprobando sus lazos redundantes de categoría tres (`E-Stop` y `Safeguard`), el estado `Motor On` y el techo activo (`Low Power` o `High Power`), para luego ejecutar la **resolución geométrica y cinemática inversa** convirtiendo el destino cartesiano solicitado (`Pallet(1, idx)` con desplazamientos `+Z(20)` y configuración `Lefty`) en conteos exactos de pulsos para los cuatro codificadores mientras descarta violaciones de rango articular, envolvente `XYLim` o altura `LimZ`.

Finalmente entra en acción el **planificador temporal de trayectorias** generando las curvas sincronizadas de velocidad y aceleración según se trate de interpolación articular (`Go`, `Jump`) o rectilínea (`Move`, `Arc`), de manera que la etapa de **control servomecánico en lazo cerrado** alimenta los variadores de corriente alterna de `J1` a `J4` corrigiendo el error posicional en tiempo real con la lectura de los encoders a la vez que coordina las órdenes neumáticas sobre `DO_09` y las confirmaciones del sensor en `DI_09`.

---

## Tipos de trayectorias en EPSON RC+ 7.0 y comparación con otras herramientas

El lenguaje **SPEL+** dentro de **EPSON RC+ 7.0** organiza el movimiento del manipulador en familias claramente diferenciadas según la geometría que describe la herramienta y la manera en que se parametriza su dinámica, comenzando por las **trayectorias punto a punto (`Go`)** donde los cuatro motores giran simultáneamente desde la postura inicial hasta la final buscando el menor tiempo articular sin obligar a que la ventosa siga una recta, razón por la cual su rapidez se expresa como porcentaje mediante `Speed` y `Accel` y se emplean en traslados libres de obstáculos cercanos.

En cambio, las **trayectorias en arco tipo pórtico (`Jump`, `Jump3` y `Jump3CP`)** están concebidas específicamente para ciclos rápidos de *pick and place* en robots SCARA, puesto que `Jump` eleva primero el husillo vertical `J3` hasta el techo `LimZ`, traslada horizontalmente `J1`, `J2` y `J4` en modo punto a punto y desciende en vertical sobre el destino, mientras que `Jump3` y `Jump3CP` admiten vectores tridimensionales libres de salida y aproximación.

Sin embargo, al programar `Jump` debe cuidarse que la altura actual no supere el techo declarado, razón por la cual en nuestra rutina empleamos `LimZ 0` durante el primer salto desde `Home` para evitar el `Error 4005` y cambiamos a `LimZ -20` en las cincuenta y ocho transferencias restantes con el fin de recortar desplazamiento vertical muerto sin rozar los separadores de la cubeta.

Por otra parte, cuando la operación exige precisión geométrica constante se recurre a las **trayectorias continuas interpoladas (`Move`, `Arc` y `Arc3`)**, debido a que `Move` guía la herramienta en línea recta exacta gobernada en unidades físicas con `SpeedS` y `AccelS` (esencial para entrar y salir verticalmente a `50 mm/s` sobre cada huevo), mientras que `Arc` y `Arc3` trazan curvas circulares y el modificador `CP` junto con `Pass` enlazan segmentos sucesivos sin frenar en los puntos de paso.

Adicionalmente, **EPSON RC+ 7.0** complementa estas primitivas cinemáticas con **estructuras geométricas de paletizado (`Pallet`)** que calculan de forma automática todas las coordenadas de una matriz regular a partir de tres o cuatro esquinas enseñadas, reduciendo notablemente la extensión del programa frente a lo que exigen entornos generalistas o orientados a robots antropomórficos como **RoboDK** y **ABB RobotStudio**.

| Operación o primitiva de movimiento | EPSON RC+ 7.0 (`SPEL+`) | ABB RobotStudio (`RAPID`) | RoboDK (Interfaz y API Python) |
| --- | --- | --- | --- |
| **Desplazamiento articular punto a punto** | `Go P1` | `MoveJ p1, v500, z10, tool0;` | `robot.MoveJ(target1)` |
| **Interpolación lineal cartesiana** | `Move P1` | `MoveL p1, v200, fine, tool0;` | `robot.MoveL(target1)` |
| **Ciclo completo en arco *pick and place*** | `Jump P1 +Z(20) LimZ -20` en una sola línea nativa | Tres instrucciones encadenadas (`MoveL Offs`, `MoveJ Offs` y `MoveL`) | Secuencia explícita de tres objetivos o subrutina en Python |
| **Desfase vertical relativo sobre un punto** | `Move Pallet(1, idx) +Z(20)` | `MoveL Offs(p1, 0, 0, 20), v50, fine, tool0;` | `robot.MoveL(target1 * transl(0, 0, 20))` |
| **Generación de rejilla de paletizado** | `Pallet 1, Origen, PuntoX, PuntoY, 6, 5` integrada en el lenguaje | Ciclos `FOR` anidados calculando desplazamientos con `Offs` | Complemento visual de paletizado o bucle matricial en script Python |
| **Trayectoria circular interpolada** | `Arc P_intermedio, P_final` | `MoveC pMid, pEnd, v200, z10, tool0;` | `robot.MoveC(targetMid, targetEnd)` |
| **Ajuste de velocidades y aceleraciones** | `Speed` y `Accel` (%) para PTP junto a `SpeedS` y `AccelS` (`mm/s`) para CP | Estructura tipada `speeddata` declarada dentro de cada instrucción | Métodos `robot.setSpeed(lin, joint)` y `setAcceleration()` |
| **Redondeo o paso continuo por esquinas** | Modificador `CP` o instrucción `Pass` | Parámetro `zonedata` (`fine`, `z10`, `z50`) por movimiento | Método `robot.setRounding(radio_mm)` |
| **Sincronización con entradas y salidas** | `Off DO_09`, `On DO_09` y `Wait Sw(DI_09) = On, 1.0` | `SetDO`, `Reset` y `WaitDI` sobre señales configuradas en `EIO` | `robot.setDO(nombre, valor)` y `robot.waitDI(nombre, valor)` |

---

## Análisis comparativo entre EPSON RC+ 7.0, RoboDK y ABB RobotStudio

A lo largo de las prácticas del curso empleamos **ABB RobotStudio** para programar el manipulador **IRB 140**, **RoboDK** para generar trayectorias sobre el **Motoman MH6** y **EPSON RC+ 7.0** para poner en marcha el **SCARA T3-401S**, lo cual nos permitió contrastar de primera mano sus alcances, fortalezas y restricciones reales en ingeniería.

| Criterio de evaluación | EPSON RC+ 7.0 (`v7.5.2`) | RoboDK | ABB RobotStudio |
| --- | --- | --- | --- |
| **Compatibilidad de marcas** | Exclusivo para manipuladores EPSON tanto SCARA como de 6 ejes | Multimarca con extensa biblioteca para Yaskawa, ABB, FANUC, KUKA, UR y EPSON | Exclusivo para robots industriales ABB con controladoras `IRC5` y `OmniCore` |
| **Fidelidad frente al robot real** | Muy alta en cinemática, tiempos, alarmas `LimZ` y compilación nativa `SPEL+` | Alta en geometría espacial aunque la dinámica exacta depende del post-procesador | Gemelo digital exacto porque ejecuta el firmware real mediante *Virtual Controller* |
| **Enfoque de programación** | Lenguaje `SPEL+` tipo BASIC estructurado muy directo para ciclos, puntos y señales | Árbol gráfico combinado con API abierta en Python, C# o C++ y traducción por post-procesador | Lenguaje `RAPID` modular y fuertemente tipado junto con lógica de estación *Smart Components* |
| **Integración CAD y periféricos** | Modelado 3D sencillo en simulador pero excelente monitoreo físico de E/S en vivo por USB | Muy ágil para importar mallas `STEP` o `STL` y extraer rutas CAD/CAM desde curvas | Entorno CAD completo con simulación avanzada de sensores, bandas y señales industriales |
| **Curva de aprendizaje y recursos** | Rápida asimilación y bajo consumo computacional | Intuitivo, liviano en memoria RAM y rápido para prototipar | Exige mayor estudio inicial y alto consumo de procesador al emular la controladora |
| **Usos específicos destacados** | Puesta en marcha directa en máquina, ensamblaje electrónico y *pick and place* SCARA | Celdas heterogéneas multimarca, trayectorias matemáticas desde Python y docencia | Diseño integral, validación de tiempos garantizados y comisionamiento virtual de líneas ABB |

Al evaluar las ventajas y limitaciones particulares de cada entorno comprobamos que **EPSON RC+ 7.0** sobresale por concentrar en una interfaz ligera la programación, la tabla externa de coordenadas, la simulación fiel de errores cinemáticos y el diagnóstico instantáneo de entradas y salidas reales por cable USB con instrucciones nativas como `Jump` y `Pallet` que ahorran decenas de líneas, aunque tiene la limitación evidente de estar cerrado al ecosistema EPSON y ofrecer herramientas geométricas 3D mucho más básicas cuando se desea importar utillaje complejo.

Por otro lado, **RoboDK** ofrece la gran ventaja de independizar al ingeniero de un fabricante único y facilitar la generación algorítmica de trayectorias complejas mediante scripts en Python o importación directa de geometrías CAD, sin embargo, al no correr internamente el sistema operativo propietario de cada armario industrial puede presentar discrepancias en aceleraciones límite, manejo de singularidades o sintaxis fina que obligan a revisar cuidadosamente el archivo arrojado por el post-procesador antes de ejecutarlo en planta.

En contraste, **ABB RobotStudio** brinda el nivel más alto de certidumbre previa al montaje físico porque su controlador virtual reproduce exactamente el comportamiento del `IRC5` junto con la lógica de periféricos mediante *Smart Components*, aunque a cambio demanda una curva de aprendizaje bastante más pronunciada, mayor potencia gráfica en la estación de cómputo y licenciamiento restringido únicamente a celdas equipadas con tecnología ABB.

### Qué significa para nosotros cada una de estas herramientas

Desde nuestra formación práctica en el laboratorio, **RoboDK** significa versatilidad y agilidad creativa para explorar soluciones rápidas cuando necesitamos apoyar la robótica en programación científica con Python o evaluar manipuladores de distintas casas comerciales dentro de un mismo escenario sin quedar atados a un solo proveedor.

Por su parte, **ABB RobotStudio** representa para nosotros la rigurosidad del gemelo digital en la industria pesada, porque nos enseñó el valor de diseñar, cablear virtualmente y depurar a fondo una estación automatizada compleja teniendo la tranquilidad de que el código **RAPID** validado en pantalla responderá sin sorpresas al cargarlo en el controlador real.

Finalmente, **EPSON RC+ 7.0** significa para nosotros la conexión más fluida, pragmática y cercana entre el software y el hardware de precisión en planta, puesto que separar los puntos físicos en `robot1.pts`, vigilar en vivo el vacuostato `DI_09` desde la misma pantalla y contar con arcos `Jump` nativos convirtió el ajuste fino sobre la cubeta real de huevos en un proceso sumamente ágil y transparente.

---

## Diseño técnico del gripper neumático por vacío y configuración de E/S

Con el objetivo de levantar y trasladar huevos frescos de forma estable sin someter su cáscara frágil a esfuerzos puntuales de compresión mecánica, diseñamos e integramos en el extremo del husillo `J3/J4` del **EPSON T3-401S** un efector final neumático por succión de vacío alimentado desde la red de aire comprimido del **LabSIR** y sincronizado en lazo cerrado mediante las entradas y salidas digitales estándar del manipulador.

![Esquema electro-neumático del gripper por vacío](./assets/diagrams/circuito_neumatico_gripper.svg)

Los archivos editables de ingeniería correspondientes al plano esquemático elaborado bajo normas ISO 1219 e IEC 60617 y al modelado tridimensional de la brida porta-ventosa se encuentran disponibles dentro del repositorio en [`cad/circuito_neumatico_gripper.dwg`](./cad/circuito_neumatico_gripper.dwg), [`assets/diagrams/circuito_neumatico_gripper.pdf`](./assets/diagrams/circuito_neumatico_gripper.pdf), [`cad/GripperEA_RC7.stp`](./cad/GripperEA_RC7.stp) y [`cad/GripperEA_RC7.stl`](./cad/GripperEA_RC7.stl).

| Elemento del sistema | Especificación técnica y función cumplida en la celda | Ubicación o respaldo en montaje |
| --- | --- | --- |
| **Fuente de 24 V DC en riel DIN** | Suministra energía continua para la bobina solenoide y el circuito de confirmación del sensor | Tablero eléctrico inferior del puesto SCARA |
| **Unidad de mantenimiento FRL (`0Z2`)** | Filtra partículas o humedad y regula la presión de trabajo alrededor de `0.45 MPa` (`4.5 bar`) | Acometida neumática del banco en LabSIR |
| **Electroválvula 5/2 monoestable (`1V1`)** | Conmuta el paso de aire hacia el generador de vacío mediante bobina `1M1` a `24 V DC` y retorno por resorte | Gobernada por la salida digital `DO_09` |
| **Eyector Venturi en línea (`1V2`)** | Acelera el flujo de aire comprimido para producir una depresión de `-60` a `-80 kPa` en la cámara de succión | Intercalado entre la válvula `1V1` y la línea del brazo |
| **Vacuostato electrónico (`1B1`)** | Cierra su contacto normalmente abierto de `24 V DC` cuando el nivel de vacío confirma sello hermético sobre el huevo | Conectado hacia la entrada digital `DI_09` |
| **Pasamuros neumáticos internos del robot** | Conducen la manguera de poliuretano `Ø6 × Ø4 mm` por dentro del brazo con certificación hasta `0.59 MPa` | Puertos traseros de base a cabezal del T3-401S |
| **Soporte metálico en L y racor de latón** | Brida ligera de aluminio fijada al eje terminal que sostiene rígidamente el racor roscado y el conector rápido | Extremo inferior del vástago `J3/J4` |
| **Ventosa de fuelle en silicona (`1A1`)** | Copa elastomérica de doble pliegue que amortigua el contacto vertical y sella sobre la curvatura variable del huevo | Efector en contacto directo con la pieza |

| Detalle del soporte en L y ventosa de fuelle | Ruteo limpio de manguera desde el cabezal del brazo | Conexiones neumáticas y eléctricas en la base del T3-401S |
| --- | --- | --- |
| ![Detalle físico del gripper sobre la cubeta](./assets/images/20261204_111925.jpg) | ![Ruteo neumático superior en el brazo SCARA](./assets/images/20261204_111928.jpg) | ![Conectores traseros y pasamuros en la base](./assets/images/20261204_111932.jpg) |

Para la **configuración de las entradas y salidas digitales** cableamos la instrumentación sobre los puertos traseros de **E/S estándar** situados en la base del **T3-401S** (dejando libre el conector `Hand I/O` de quince pines del segundo eslabón y respetando el conector gris `EMERGENCY` de veinticinco pines dedicado a seguridades), y elegimos específicamente el **bit 9** tanto en entradas como en salidas con el fin de no interferir con los primeros bits reservados de fábrica para señales remotas del sistema.

De acuerdo con el manual técnico de la serie T, la salida **`DO_09`** corresponde al **Pin 15** del bloque Phoenix Contact de dieciocho terminales (compartiendo común de los bits `8` a `11` en el Pin 14) y opera mediante un relé de estado sólido PhotoMOS no polar apto para `12` a `24 V DC` hasta `100 mA`, mientras que la entrada **`DI_09`** se aloja en el **Pin 20** del conector Phoenix Contact de veintiocho terminales (con común de los bits `8` a `15` en el Pin 19) a través de un optoacoplador bidireccional de `24 V DC`.

Al caracterizar experimentalmente el circuito neumático verificamos que la electroválvula `1V1` quedó conectada con **lógica activa en bajo** respecto a la generación de vacío, porque en estado desenergizado (`Off DO_09`) el muelle interno mantiene comunicada la presión de red hacia la tobera Venturi activando la succión en la ventosa, en tanto que al energizar la bobina (`On DO_09`) se corta el suministro al eyector para liberar suavemente el huevo, razón por la cual inicializamos y finalizamos la rutina con `On DO_09` para mantener el vacío apagado en reposo.

| Etiqueta en SPEL+ | Canal físico en el T3-401S | Instrucción empleada en `Main.prg` | Efecto físico sobre el gripper neumático |
| --- | --- | --- | --- |
| **`DO_09`** | Salida estándar bit 9 (Pin 15) | `Off DO_09` | Desenergiza la bobina `1M1` para que el muelle abra paso al eyector Venturi y succione el huevo |
| **`DO_09`** | Salida estándar bit 9 (Pin 15) | `On DO_09` | Energiza la bobina `1M1` cortando el flujo al Venturi para romper el vacío al depositar la pieza o ir a `Home` |
| **`DI_09`** | Entrada estándar bit 9 (Pin 20) | `Wait Sw(DI_09) = On, 1.0` | Aguarda hasta un segundo la señal del vacuostato confirmando agarre firme antes de elevar el husillo `J3` |
| **`DI_09`** | Entrada estándar bit 9 (Pin 20) | `Wait Sw(DI_09) = Off, 1.0` más `Wait 0.3` | Verifica la caída de presión en la línea y otorga tres décimas de segundo adicionales de venteo antes de retirarse |

| Declaración de la salida `DO_09` en EPSON RC+ 7.0 | Declaración de la entrada `DI_09` en EPSON RC+ 7.0 |
| --- | --- |
| ![Configuración de etiqueta DO_09](./assets/images/DO_9.png) | ![Configuración de etiqueta DI_09](./assets/images/DI_9.png) |

Asimismo, comprobamos analíticamente la estabilidad mecánica del agarre considerando un huevo comercial de masa $m \approx 0.06\text{ kg}$ (`60 g`), la aceleración vertical programada de $a_z = 0.20\text{ m/s}^2$ (`AccelS 200, 200`), un diámetro efectivo de labio en la ventosa de $d \approx 25\text{ mm}$ con área $A = \frac{\pi d^2}{4} \approx 4.91 \times 10^{-4}\text{ m}^2$ y una depresión conservadora en el Venturi de $\Delta P \approx 60\text{ kPa}$, lo que arroja las magnitudes siguientes.

$$F_{\text{teórica}} = \Delta P \cdot A = (60\,000\text{ Pa})(4.91 \times 10^{-4}\text{ m}^2) \approx 29.45\text{ N}$$

$$F_{\text{requerida}} = m(g + a_z) = 0.06\text{ kg} \cdot (9.81 + 0.20)\text{ m/s}^2 \approx 0.60\text{ N}$$

Incluso castigando la capacidad teórica con un factor de seguridad industrial de $S = 4$ para compensar porosidad superficial e irregularidades de curvatura en la cáscara, la fuerza útil disponible alcanza $F_{\text{útil}} = 7.36\text{ N}$, superando en más de doce veces la tracción vertical exigida durante toda la maniobra.

---

## Plano de planta, trayectoria del caballo de ajedrez y diagrama de flujo

El reto práctico consiste en posicionar dos huevos ubicados inicialmente en esquinas opuestas de una cubeta de treinta cavidades (`6×5`) de tal forma que ambos recorran la totalidad de los alvéolos alternando rigurosamente un turno cada uno y desplazándose únicamente con el movimiento en `L` propio del caballo de ajedrez sin chocar ni coincidir jamás en una misma casilla.

Para parametrizar geométricamente la bandeja dentro del espacio de trabajo frontal del **EPSON T3-401S** utilizamos la instrucción `` `Pallet 1, Origen, PuntoX, PuntoY, 6, 5` ``, enseñando en el archivo `robot1.pts` la esquina `Origen` correspondiente a la cavidad `P1` `(Fila 1, Columna 1)` donde inicia el **Huevo A**, el extremo `PuntoX` en la cavidad `P6` `(Fila 1, Columna 6)` que define las seis columnas paralelas al eje `X` y el extremo `PuntoY` en `P25` `(Fila 5, Columna 1)` que orienta las cinco filas hacia `+Y`, quedando el **Huevo B** ubicado inicialmente en el vértice opuesto `P30` `(Fila 5, Columna 6)`.

| Punto enseñado en `robot1.pts` | Ubicación dentro de `Pallet 1` | Coordenada `X` (mm) | Coordenada `Y` (mm) | Coordenada `Z` (mm) | Ángulo `U` (°) | Marco `Local` | Configuración `Hand` |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **`Origen`** | Cavidad `P1` en `(F1, C1)` e inicio del Huevo A | `-100.000` | `200.000` | `-100.000` | `50.000` | `0` | `Lefty` |
| **`PuntoX`** | Cavidad `P6` en `(F1, C6)` al extremo de las 6 columnas | `100.000` | `200.000` | `-100.000` | `50.000` | `0` | `Lefty` |
| **`PuntoY`** | Cavidad `P25` en `(F5, C1)` al extremo de las 5 filas | `-100.000` | `300.000` | `-100.000` | `50.000` | `0` | `Lefty` |

Dado que el controlador indexa la rejilla por filas según la relación $P = 6(f - 1) + c$ con $f \in \{1..5\}$ y $c \in \{1..6\}$, diseñamos una secuencia que constituye un **ciclo hamiltoniano cerrado de treinta vértices** donde toda transición consecutiva entre $(f_1, c_1)$ y $(f_2, c_2)$ satisface estrictamente la restricción matemática del caballo en el ajedrez.

$$(|f_2 - f_1|,\; |c_2 - c_1|) \in \{(1, 2),\; (2, 1)\}$$

![Plano de planta de la cubeta 6x5, perfil vertical de transferencia y matrices de visita](./assets/diagrams/plano_cubeta_caballo_6x5.svg)

El plano de planta acotado con las posiciones iniciales, la superposición de trayectorias y el corte lateral de alturas `LimZ` también se adjunta en formato vectorial y CAD editable dentro del repositorio en [`cad/plano_cubeta_caballo_6x5.dwg`](./cad/plano_cubeta_caballo_6x5.dwg) y [`assets/diagrams/plano_cubeta_caballo_6x5.pdf`](./assets/diagrams/plano_cubeta_caballo_6x5.pdf).

### Distribución de índices de la cubeta y matrices de recorrido

Con el fin de garantizar cero colisiones durante toda la prueba, ambos huevos siguen exactamente el mismo circuito cerrado de treinta casillas pero desfasados diecisiete posiciones entre sí, porque mientras el **Huevo A** arranca en `P1` (posición inicial del ciclo y finaliza su visita treinta en `P9`), el **Huevo B** parte desde `P30` (que ocupa el lugar dieciocho del mismo circuito y culmina su recorrido completo en `P17`).

| Numeración `Pallet 1` | Columna 1 | Columna 2 | Columna 3 | Columna 4 | Columna 5 | Columna 6 |
| --- | --- | --- | --- | --- | --- | --- |
| **Fila 1** | **1** *(Origen e inicio A)* | 2 | 3 | 4 | 5 | **6** *(PuntoX)* |
| **Fila 2** | 7 | 8 | **9** *(Final A)* | 10 | 11 | 12 |
| **Fila 3** | 13 | 14 | 15 | 16 | **17** *(Final B)* | 18 |
| **Fila 4** | 19 | 20 | 21 | 22 | 23 | 24 |
| **Fila 5** | **25** *(PuntoY)* | 26 | 27 | 28 | 29 | **30** *(Inicio B)* |

De esta manera, el vector `rutaA` recorre en orden los índices `1 → 14 → 25 → 21 → 29 → 18 → 5 → 16 → 27 → 19 → 8 → 4 → 12 → 23 → 10 → 6 → 17 → 30 → 22 → 26 → 13 → 2 → 15 → 7 → 3 → 11 → 24 → 28 → 20 → 9`, mientras que por otro lado el vector `rutaB` ejecuta la rotación cíclica `30 → 22 → 26 → 13 → 2 → 15 → 7 → 3 → 11 → 24 → 28 → 20 → 9 → 1 → 14 → 25 → 21 → 29 → 18 → 5 → 16 → 27 → 19 → 8 → 4 → 12 → 23 → 10 → 6 → 17`, generando las matrices de orden de visita (`1` a `30`) verificadas en nuestra hoja de planificación.

| Orden de visita Huevo A | C1 | C2 | C3 | C4 | C5 | C6 |
| --- | --- | --- | --- | --- | --- | --- |
| **F1** | **1 (Inicio)** | 22 | 25 | 12 | 7 | 16 |
| **F2** | 24 | 11 | **30 (Fin)** | 15 | 26 | 13 |
| **F3** | 21 | 2 | 23 | 8 | 17 | 6 |
| **F4** | 10 | 29 | 4 | 19 | 14 | 27 |
| **F5** | 3 | 20 | 9 | 28 | 5 | 18 |

| Orden de visita Huevo B | C1 | C2 | C3 | C4 | C5 | C6 |
| --- | --- | --- | --- | --- | --- | --- |
| **F1** | 14 | 5 | 8 | 25 | 20 | 29 |
| **F2** | 7 | 24 | 13 | 28 | 9 | 26 |
| **F3** | 4 | 15 | 6 | 21 | **30 (Fin)** | 19 |
| **F4** | 23 | 12 | 17 | 2 | 27 | 10 |
| **F5** | 16 | 3 | 22 | 11 | 18 | **1 (Inicio)** |

![Matrices de planificación del recorrido para el Huevo A y el Huevo B](./assets/images/Organizacion.png)

Gracias a que el bucle principal ejecuta **cincuenta y ocho transferencias intercaladas** (`29` saltos en turnos pares para el **Huevo A** y `29` saltos en turnos impares para el **Huevo B**), la distancia dirigida entre ambos huevos a lo largo del ciclo cerrado de treinta nodos oscila invariablemente entre `17` y `16` posiciones, lo que equivale a una separación mínima por el arco más corto de `13` o `14` saltos en todo instante y demuestra matemáticamente que ninguna casilla de destino puede estar ocupada cuando llega el otro huevo.

### Diagrama de flujo de la rutina programada

El funcionamiento lógico del programa [`code/Main.prg`](./code/Main.prg) se estructura en la rutina coordinadora `main`, la subrutina `CargarRutas` encargada de poblar en memoria los arreglos `rutaA` y `rutaB` mediante `ParseStr`, y la función parametrizada `MoverHuevo` que encapsula la aproximación aérea `Jump`, el descenso suave `Move`, la confirmación del vacuostato y la liberación temporizada de cada pieza, cuyo diagrama de flujo completo se presenta a continuación.

```mermaid
flowchart TD
    A["Inicio de la función main"] --> B["Activar Motor On y Power High con Speed 100 y Accel 100, 100"]
    B --> C["Ajustar movimiento lineal suave con SpeedS 50 y AccelS 200, 200"]
    C --> D["Apagar succión con On DO_09 y enviar manipulador a Home"]
    D --> E["Invocar CargarRutas para llenar arreglos rutaA(30) y rutaB(30)"]
    E --> F["Declarar Pallet 1 (6x5) e inicializar bandera primerSalto = True"]
    F --> G{"¿Índice puesto entre 0 y 57?"}
    G -- "Sí, continuar ciclo" --> H{"¿puesto Mod 2 es igual a 0?"}
    H -- "Sí, turno par (Huevo A)" --> I["Calcular idx = puesto / 2 y llamar MoverHuevo(rutaA(idx), rutaA(idx + 1))"]
    H -- "No, turno impar (Huevo B)" --> J["Calcular idx = (puesto - 1) / 2 y llamar MoverHuevo(rutaB(idx), rutaB(idx + 1))"]
    I --> K["Incrementar contador puesto"]
    J --> K
    K --> G
    G -- "No, 58 saltos completados" --> L["Asegurar vacío apagado con On DO_09 y retornar a Home"]
    L --> M["Fin del programa principal"]

    subgraph SUB["Detalle de la subrutina MoverHuevo(origenIdx, destinoIdx)"]
        S1{"¿primerSalto es True?"} -- "Sí" --> S2["Saltar a origenIdx +Z(20) usando techo LimZ 0 y cambiar primerSalto = False"]
        S1 -- "No" --> S3["Saltar a origenIdx +Z(20) usando techo optimizado LimZ -20"]
        S2 --> S4["Descender en recta con Move hasta Pallet(1, origenIdx)"]
        S3 --> S4
        S4 --> S5["Activar vacío con Off DO_09 y esperar confirmación Wait Sw(DI_09) = On, 1.0"]
        S5 --> S6["Ascender en recta +Z(20) y ejecutar Jump hacia destinoIdx +Z(20) con LimZ -20"]
        S6 --> S7["Descender en recta con Move hasta Pallet(1, destinoIdx)"]
        S7 --> S8["Cortar vacío con On DO_09, esperar Wait Sw(DI_09) = Off, 1.0 y pausar Wait 0.3"]
        S8 --> S9["Retirar ventosa en vertical con Move a destinoIdx +Z(20) y retornar"]
    end
```

Tal como se aprecia en el diagrama anterior, la bandera booleana `primerSalto` resulta decisiva al arrancar la rutina porque en `Home` el eje vertical reposa en `Z = 0 mm` y un salto inicial con `LimZ -20` dispararía el `Error 4005` por encontrarse arriba del techo permitido, mientras que una vez posicionado a veinte milímetros sobre la cubeta (`Z = -80 mm`) todas las maniobras posteriores aprovechan `LimZ -20` para acortar el tiempo total del recorrido.

Además, el programa completo desarrollado en **SPEL+** se entrega como documento independiente dentro de este mismo repositorio en [`code/Main.prg`](./code/Main.prg), organizando su arquitectura modular en las tres funciones descritas en la tabla siguiente.

| Función en `code/Main.prg` | Propósito dentro de la rutina | Operaciones principales que ejecuta |
| --- | --- | --- |
| **`main`** | Coordinación general del ciclo | Energiza servos en `Power High`, fija `Speed 100` para saltos y `SpeedS 50` con `AccelS 200, 200` para tramos rectos, apaga el vacío con `On DO_09`, va a `Home`, define `Pallet 1` y alterna los 58 turnos entre ambos huevos |
| **`CargarRutas`** | Inicialización de vectores hamiltonianos | Separa con `ParseStr` las cadenas de treinta posiciones desfasadas diecisiete pasos y carga en memoria los arreglos enteros `rutaA(30)` y `rutaB(30)` |
| **`MoverHuevo(origenIdx, destinoIdx)`** | Transferencia segura de un huevo | Salta a `+Z(20)` sobre el origen, baja con `Move`, activa succión con `Off DO_09` confirmando en `DI_09`, salta sobre el destino, deposita con `On DO_09` más `Wait 0.3` y despeja verticalmente `+Z(20)` |

---

## Evidencia en video y organización de archivos del repositorio

El registro audiovisual de la práctica inicia con la introducción institucional oficial del **LabSIR** y documenta de manera continua tanto la simulación tridimensional completa de las cincuenta y ocho transferencias en **EPSON RC+ 7.0** como las pruebas de sujeción estable del gripper neumático por vacío y la implementación física definitiva sobre el manipulador **EPSON T3-401S** trasladando los dos huevos reales por las treinta posiciones de la cubeta.

| Sección del video demostrativo (`Reto del Caballo 30/30 – EPSON T3-401S`) | Instante de inicio |
| --- | --- |
| Introducción oficial del laboratorio **LabSIR** y planteamiento del reto | `00 min 00 s` |
| Explicación de las matrices de recorrido `6×5` para el Huevo A y el Huevo B | `00 min 16 s` |
| Configuración en **EPSON RC+ 7.0** de `Home`, señales `DO_09` y `DI_09` y `Pallet 1` | `00 min 26 s` |
| Simulación completa de la trayectoria en **EPSON RC+ 7.0** y revisión de `Main.prg` | `01 min 07 s` |
| Demostración física del gripper neumático por vacío y rutina completa en el **T3-401S** | `05 min 00 s` |
| Cierre experimental y conclusiones del equipo | `11 min 37 s` |

En caso de requerir acceso directo a la grabación publicada, el video se encuentra vinculado en el [enlace de demostración en YouTube](PENDIENTE_PEGAR_URL_YOUTUBE) manteniendo las marcas de tiempo descritas en la tabla superior.

Por último, el repositorio queda estructurado de forma limpia para su entrega en **GitHub** dejando todas las respuestas teóricas, análisis comparativos, planos y diagramas integrados en este `README.md`, mientras que el programa ejecutable de **SPEL+** reposa como archivo separado en [`code/Main.prg`](./code/Main.prg) acompañado por los modelos tridimensionales y planos vectoriales de respaldo.

```text
repo/
├── README.md                                       # Desarrollo completo del laboratorio y diagrama de flujo
├── .gitignore                                      # Exclusión de temporales de sistema y archivos pesados
├── code/
│   └── Main.prg                                    # Programa fuente en SPEL+ en documento independiente
├── cad/
│   ├── GripperEA_RC7.stp                           # Modelo CAD 3D editable del soporte y gripper por vacío
│   ├── GripperEA_RC7.stl                           # Malla tridimensional STL para visualización directa en GitHub
│   ├── circuito_neumatico_gripper.dwg              # Plano electro-neumático ISO 1219 / IEC 60617 en AutoCAD
│   └── plano_cubeta_caballo_6x5.dwg                # Plano de planta de la cubeta 6x5 y recorrido del caballo
└── assets/
    ├── images/                                     # Capturas reales de EPSON RC+ 7.0, matrices y fotos del montaje
    │   ├── Home.png
    │   ├── Posiciones.png
    │   ├── DO_9.png
    │   ├── DI_9.png
    │   ├── Organizacion.png
    │   ├── 20261204_111925.jpg
    │   ├── 20261204_111928.jpg
    │   └── 20261204_111932.jpg
    └── diagrams/                                   # Planos de ingeniería exportados en SVG y PDF
        ├── circuito_neumatico_gripper.svg
        ├── circuito_neumatico_gripper.pdf
        ├── plano_cubeta_caballo_6x5.svg
        └── plano_cubeta_caballo_6x5.pdf
```
