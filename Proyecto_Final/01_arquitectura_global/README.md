# 01 - Arquitectura global e integración de línea

Resumen del flujo de coordinación de la **Estación 3 (PhantomX Pincher X100 P3)** con la interfaz hacia el **Yaskawa Motoman MH6** y el paso de salida hacia la **Estación 4**.

## Máquina de estados comunes

La máquina de estados vive en [`src/pincher_pvc_assembly/pincher_pvc_assembly/pvc_assembly_node.py`](../src/pincher_pvc_assembly/pincher_pvc_assembly/pvc_assembly_node.py) y reporta los seis estados pedidos en la guía:

- `IDLE`: sistema inicializado en reposo o en pose `HOME`.
- `READY`: listo para recibir pieza o arrancar un ciclo.
- `RUN`: ejecución paso a paso (`SCAN`, `MOTOMAN_POSITION_TUBE`, `PLAN`, `PRE_PICK`, `HOVER_PICK`, `PICK`, `GRIP`, `HOVER_LIFT`, `LIFT`, `PRE_PLACE`, `INSERT`, `RELEASE`, `RETRACT`, `VERIFY`, `HANDSHAKE_E4`).
- `WAIT`: en espera de material, confirmación visual o liberación de zona.
- `FAULT`: parada de emergencia (`ESTOP`), pérdida de referencia o violación de límites; bloquea cualquier reinicio hasta ejecutar `RESET`.
- `DONE`: ciclo terminado y transferencia confirmada hacia la estación siguiente.

## Contrato de exclusión mutua en E3

1. Al iniciar cada ciclo, el Pincher P3 sube a `SCAN` (`[0, -55, 100, 45, 50]°`) y marca la zona compartida como `LIBRE`.
2. Se espera la confirmación del tubo en el *fixture*, ya sea por detección visual (`/vision/tubo_pvc`) o con el botón manual de la HMI (`Confirmar Tubo Motoman OK`), registrando la intervención.
3. Solo cuando la zona queda asignada a `PINCHER_P3` se ejecuta el descenso vertical `TOP_DOWN` y la presentación sobre el útil.
4. Tras la verificación visual post-ensamble, se ejecuta la transferencia E3 -> E4 (solicitud, receptor libre, entrega, acuse de pieza presente y liberación de zona).

El diagrama completo de tópicos y servicios se encuentra en el [`README.md`](../README.md) principal.
