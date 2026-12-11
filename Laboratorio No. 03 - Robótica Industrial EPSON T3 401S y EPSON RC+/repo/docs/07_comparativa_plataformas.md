# Comparativa de plataformas (EPSON RC+ 7.0, RoboDK y ABB RobotStudio)

A lo largo del semestre trabajamos con tres entornos de simulación y puesta en marcha sobre manipuladores distintos: **ABB RobotStudio** con el IRB 140, **RoboDK** con el Motoman MH6 y **EPSON RC+ 7.0** con el SCARA T3-401S. Aunque los tres resuelven la programación fuera de línea, difieren en compatibilidad, fidelidad del controlador y velocidad de despliegue en laboratorio.

---

## Matriz comparativa

| Criterio | EPSON RC+ 7.0 (v7.5.2) | RoboDK | ABB RobotStudio |
| :--- | :--- | :--- | :--- |
| **Ecosistema y compatibilidad** | Propietario: exclusivo para robots EPSON (SCARA y 6 ejes). | Multimarca: biblioteca con modelos de Yaskawa, ABB, KUKA, FANUC, EPSON y UR. | Propietario: exclusivo para robots ABB y controladores `IRC5` / `OmniCore`. |
| **Fidelidad de simulación** | Muy alta en cinemática, tiempos de ciclo, límites `LimZ` y ejecución nativa de SPEL+. | Media-alta a nivel geométrico; la dinámica fina y las alarmas exactas dependen del post-procesador. | Muy alta (gemelo digital): ejecuta el mismo firmware *Virtual Controller* del controlador real. |
| **Programación y flexibilidad** | SPEL+ (estilo BASIC estructurado), ágil para tablas de puntos, `Pallet`, ciclos y E/S. | Interfaz gráfica más API en Python, C# y C++ con salida mediante post-procesadores. | RAPID (tipado estricto y modular para celdas complejas), trayectorias desde CAD y *Smart Components*. |
| **Integración CAD y E/S** | Importación CAD básica en el simulador; muy práctico para depurar E/S físicas en vivo (`Monitor de E/S`). | Importación CAD directa (`STEP`/`STL`) y generación rápida de trayectorias desde curvas o superficies. | Integración CAD completa, lógica de celda con *Smart Components* y simulación fiel de señales. |
| **Curva de aprendizaje** | Baja-media: puesta en marcha rápida en laboratorio. | Baja: directo para prototipar y comparar varios robots. | Media-alta: exige más tiempo inicial por la estructura de RAPID y el controlador virtual. |
| **Licenciamiento y requisitos** | Incluido con el hardware EPSON (con simulador en modo desarrollo). | Licencia educativa/comercial liviana en consumo de RAM y CPU. | Licencia educativa/comercial; requiere mayor capacidad de cómputo para la controladora virtual. |
| **Aplicaciones principales** | Celdas SCARA de ensamblaje, paletizado y *pick & place* rápido con ajuste en máquina. | Celdas multimarca, validación rápida de alcances, trayectorias CAD/CAM y scripts en Python. | Ingeniería detallada de celdas ABB con validación previa muy cercana a planta. |

---

## Ventajas, limitaciones y aplicaciones de cada herramienta

* **EPSON RC+ 7.0**
  * *Ventajas:* integra en una sola ventana programación, calibración de puntos (`.pts`), simulación 3D y monitoreo de E/S reales por USB; instrucciones nativas como `Jump` con `LimZ` y `Pallet` reducen drásticamente el código en ciclos *pick & place*.
  * *Limitaciones:* solo sirve para manipuladores EPSON y sus herramientas de importación y edición CAD son más sencillas que las de RoboDK o RobotStudio.
  * *Aplicaciones:* automatización de mesa, clasificación, paletizado ligero y ensamblaje de alta velocidad con robots SCARA y de 6 ejes de EPSON.
* **RoboDK**
  * *Ventajas:* permite trabajar con robots de distintos fabricantes en un mismo proyecto, importa geometría CAD con facilidad y se integra directamente con Python para generar trayectorias matemáticas o repetitivas.
  * *Limitaciones:* no ejecuta el firmware propietario del controlador real, por lo que pueden aparecer diferencias en tiempos de ciclo, alarmas de límites o sintaxis que exige revisar el post-procesador antes de cargar en el robot físico.
  * *Aplicaciones:* estudios de viabilidad multimarca, generación de trayectorias CAD/CAM (dibujo, fresado, dispensado) y prototipado rápido en docencia e ingeniería.
* **ABB RobotStudio**
  * *Ventajas:* ofrece simulación de muy alta fidelidad gracias al controlador virtual de ABB, depuración realista de señales con *Smart Components* y código RAPID listo para transferir casi sin ajustes al `IRC5`.
  * *Limitaciones:* es exclusivo de ABB, tiene una curva de aprendizaje más exigente y consume más recursos de la computadora al ejecutar controladores virtuales completos.
  * *Aplicaciones:* diseño, validación de tiempos de ciclo y puesta en marcha virtual de celdas industriales ABB de alta complejidad.

---

## Qué significa cada herramienta para el equipo

Desde nuestra experiencia en las tres prácticas del curso, cada plataforma cumple un papel distinto en el flujo de ingeniería robótica:

* **RoboDK** representa el entorno más práctico para diseñar y probar ideas rápido, sobre todo cuando se requiere Python para generar geometrías o cuando la celda usa equipos de marcas distintas (como ocurrió con el Motoman MH6 en el Laboratorio 2).
* **ABB RobotStudio** representa el estándar de validación previa en celda cerrada: exige más configuración al principio, pero da la confianza de que lo validado en el gemelo digital del IRB 140 se comportará casi igual en el controlador `IRC5` real.
* **EPSON RC+ 7.0** representa la vía más directa entre el código y el robot físico en tareas *pick & place*. Mantener los puntos en `robot1.pts` separados del código, contar con `Jump`/`Pallet` nativos y ver `DO_09` y `DI_09` en la misma ventana acortó de forma notable la depuración del reto del caballo en el LabSIR.

---

[← Trayectorias SPEL+](./06_trayectorias_spel_vs_plataformas.md) | [Inicio](../README.md) | [Gripper neumático →](./08_gripper_neumatico_vacio.md)
