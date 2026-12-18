# 09 - Pruebas validadas, métricas del Cuadro 3 y muestras

En esta carpeta se reúnen las métricas consolidadas de las pruebas en hardware real y una selección de capturas anotadas. La mayoría corresponde a ciclos aprobados; también se incluyen 2 casos de fallo y reproceso para dejar constancia real de cómo responden las verificaciones y alarmas.

## Archivos de métricas y modelo

| Archivo | Descripción |
|---|---|
| [`metricas_racha_14_aprobados.csv`](metricas_racha_14_aprobados.csv) | **14/14 ciclos seguidos `E2_APROBADO`** (`2026-12-17 01:03-01:10`, tiempo medio `22.26 ± 1.63 s`). |
| [`resumen_racha_14_aprobados.json`](resumen_racha_14_aprobados.json) | Resumen de los indicadores del Cuadro 3 para la corrida validada. |
| [`pvc_rl_model.json`](pvc_rl_model.json) | Pesos y buffer de experiencia guardados por el clasificador RL en línea. |
| [`referencia_manual_plantilla.csv`](referencia_manual_plantilla.csv) | Tabla CSV de referencia manual (10 ciclos) para comparación. |
| [`comparar_manual_vs_auto.py`](comparar_manual_vs_auto.py) | Script CLI que imprime la tabla comparativa Manual vs. Automatizada. |

## Muestras incluidas en `muestras/` (10 aprobadas + 2 fallos controlados)

- **10 ciclos `E2_APROBADO`** (`*_anotada.jpg` y `*_meta.json`):
  - Racha de 14 aprobados: ciclos `#1`, `#2`, `#5`, `#10` y `#14` (`01:03-01:10`).
  - Corridas exitosas posteriores: `02:18` (ciclo `#3`), `02:25` (ciclo `#2`), `07:52` (ciclo `#1`) y validaciones con vector lateral en `09:00-09:01` (ciclos `#3` y `#4`).
- **2 casos de fallo/reproceso:**
  - `vision_20261216_203930_ciclo_1_E2_REPROCESO`: detección marcada como `incierta` y enviada a `REPROCESO` sin intentar un agarre riesgoso.
  - `vision_20261217_005843_ciclo_1_E2_RECHAZADO`: verificación post-ensamble negativa previa al ajuste final, registrada como `RECHAZADO`.

## Ejecución del comparador Manual vs. Automatizada

```bash
python3 09_pruebas_resultados/comparar_manual_vs_auto.py
```
