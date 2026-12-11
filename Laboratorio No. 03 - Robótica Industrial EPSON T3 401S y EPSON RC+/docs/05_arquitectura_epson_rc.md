# Arquitectura, comunicación y procesos de EPSON RC+ 7.0 (v7.5.2)

**EPSON RC+ 7.0** es el entorno de ingeniería para Windows que integra la programación en **SPEL+**, la gestión de puntos, la simulación 3D, el monitoreo de E/S digitales y el control directo del manipulador **EPSON T3-401S**.

---

## Arquitectura general y módulos principales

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

Durante la puesta en marcha en el LabSIR trabajamos sobre seis módulos del entorno:

* **Explorador de proyectos y editor de programas (`*.prg`):** organizan los archivos fuente y compilan el código SPEL+ antes de enviarlo al controlador, deteniendo errores de sintaxis o de tipos antes de mover el brazo.
* **Editor de puntos (`*.pts`):** almacena las coordenadas enseñadas (`Origen`, `PuntoX`, `PuntoY` con `X, Y, Z, U`, `Local` y `Hand`) de forma independiente al programa. Esa separación permitió recalibrar la cubeta en la mesa física sin modificar `Main.prg`.
* **Administrador de robot (`Tools → Robot Manager`, tecla `F6`):** concentra la configuración y operación manual en pestañas dedicadas:
  * *Panel de control:* `Motor On/Off`, `Power Low/High`, `Reset`, `Home`, `Free All` y `Lock All`.
  * *Mover y enseñar (`Jog & Teach`):* desplazamiento manual articular/cartesiano y grabación de puntos.
  * *Configuración HOME, Límites XYZ, Rango, Peso e Inercia:* ajuste de la posición `Home`, límites virtuales y parámetros dinámicos de la carga (efector + huevo).
* **Editor de etiquetas de E/S y Monitor de E/S (`Ctrl + I`):** permiten nombrar los bits físicos (`DO_09` para la electroválvula y `DI_09` para el vacuostato), forzar salidas durante las pruebas neumáticas y observar cada señal en tiempo real.
* **Ventana de ejecución (`Run Window`) y Administrador de tareas (`Ctrl + T`):** lanzan, pausan y supervisan la ejecución. SPEL+ admite tareas concurrentes mediante `Xqt` para separar movimiento, monitoreo de E/S o comunicaciones.
* **Simulador 3D:** corre un controlador virtual con el modelo cinemático del T3-401S y E/S virtuales. Allí depuramos las cotas `LimZ` (evitando el `Error 4005` por posición inicial sobre `LimZ`), los límites de alcance (`Error 4011`) y el orden completo de las 58 transferencias antes de pasar a la cubeta real.

*(Las capturas reales de las ventanas de EPSON RC+ 7.0 empleadas en la práctica se encuentran en las secciones de [configuración Home](./02_configuracion_home.md), [movimiento manual y puntos](./03_jogging_articular_cartesiano.md) y [gripper neumático y E/S](./08_gripper_neumatico_vacio.md).)*

---

## Comunicación entre EPSON RC+ 7.0 y el manipulador

EPSON RC+ 7.0 enlaza la computadora de desarrollo con el controlador integrado del T3-401S a través de `Setup → PC to Controller Communications` mediante tres modalidades:

1. **Conexión USB (USB 1.1 / 2.0, puerto USB-B de desarrollo):** es el canal predeterminado de EPSON RC+ 7.0 (ocupa la conexión fija n.º 1 y no se puede eliminar ni renombrar) y el que utilizamos en el LabSIR. No requiere configuración de red; basta conectar el cable USB, encender el manipulador y pulsar `Connect`. Conviene desactivar la suspensión de Windows, ya que si la computadora entra en reposo el enlace USB se interrumpe.
2. **Conexión Ethernet (10/100 Mbps sobre TCP/IPv4):** permite comunicar una computadora con uno o varios controladores mediante cable directo o *switch*. El controlador solo admite **IPv4** (no IPv6) y sale de fábrica con la dirección `192.168.0.1` y máscara `255.255.255.0`. Para cambiar esos parámetros se conecta primero por USB y se ajustan en `Setup → System Configuration → Controller → Configuration`.
3. **Controlador virtual (simulación sin hardware):** al seleccionar una instancia virtual en la lista de conexiones, RC+ ejecuta el programa compilado y las E/S virtuales directamente en la computadora para pruebas fuera de línea.

En planta, el conjunto EPSON RC+ 7.0 y controlador puede desplegarse como **sistema independiente** (controlando el robot y periféricos desde la PC), **sistema esclavo** (una vez cargado el código objeto en el controlador, este opera sin computadora comandado por un PLC vía E/S remotas o bus de campo opcional), **entorno de desarrollo fuera de línea** o **entorno de simulación**.

---

## Qué procesos realiza EPSON RC+ 7.0 para mover el manipulador

Cuando se ordena un movimiento manual o se ejecuta `code/Main.prg`, el sistema atraviesa cinco etapas secuenciales:

1. **Compilación y transferencia (`Build`):** EPSON RC+ 7.0 valida la sintaxis de SPEL+, resuelve las referencias a puntos (`.pts`) y etiquetas de E/S, genera el código objeto y lo transfiere al controlador integrado a través del enlace USB o Ethernet.
2. **Verificación de seguridad y habilitación:** el controlador comprueba los circuitos redundantes categoría 3 de parada de emergencia (`E-Stop`) y puerta de seguridad (`Safeguard`), el modo de operación activo (`PROGRAM`, `AUTO`, `TEACH` o `TEST`), el estado `Motor On` y el límite de potencia (`Low Power` o `High Power`).
3. **Resolución geométrica y cinemática inversa:** a partir del punto objetivo (`Pallet(1, idx)`, offsets `+Z(20)`, sistema `Local`, `Tool` y bandera `Hand`), el controlador calcula los ángulos/desplazamientos equivalentes en **pulsos de codificador** para `J1–J4` y verifica que no se violen los límites articulares (`Range`), el área cartesiana (`XYLim`, `Error 4011`) ni la cota de arco (`LimZ`, `Error 4005`).
4. **Planificación de trayectorias:** el planificador genera los perfiles temporales de velocidad y aceleración según el tipo de comando —punto a punto (`Go`, `Jump`) con `Speed`/`Accel` en porcentaje, o trayectoria continua (`Move`, `Arc`) con `SpeedS`/`AccelS` en unidades físicas— coordinando los 4 ejes simultáneamente.
5. **Control en lazo cerrado y sincronización de E/S:** el controlador entrega las consignas a los amplificadores de los servomotores AC (`J1–J4`), cierra el lazo con la realimentación en tiempo real de los encoders y sincroniza el avance del movimiento con la activación y lectura de las señales digitales (`Off DO_09`, `On DO_09`, `Wait Sw(DI_09)`).

---

[← Velocidades y potencia](./04_velocidades_y_potencia.md) | [Inicio](../README.md) | [Trayectorias SPEL+ →](./06_trayectorias_spel_vs_plataformas.md)
