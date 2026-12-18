#!/usr/bin/env python3
"""Genera la tabla comparativa entre ejecucion manual y automatizada para la Estacion 3."""

import argparse
import csv
import os
import statistics
from typing import Dict, List


def load_csv(path: str) -> List[Dict[str, str]]:
    with open(path, encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def summarize_auto(rows: List[Dict[str, str]]) -> Dict[str, float]:
    n = max(1, len(rows))
    t_e3 = [float(r["tiempo_ciclo_e3_s"]) for r in rows]
    t_glob = [float(r["tiempo_ciclo_global_s"]) for r in rows]
    pick_ok = sum(int(r["pick_ok"]) for r in rows)
    mont_ok = sum(int(r["montaje_ok"]) for r in rows)
    return {
        "n": len(rows),
        "pick_pct": 100.0 * pick_ok / n,
        "montaje_pct": 100.0 * mont_ok / n,
        "t_mean": statistics.mean(t_e3),
        "t_std": statistics.stdev(t_e3) if len(t_e3) > 1 else 0.0,
        "t_min": min(t_e3),
        "t_max": max(t_e3),
        "t_glob_mean": statistics.mean(t_glob),
    }


def summarize_manual(rows: List[Dict[str, str]]) -> Dict[str, float]:
    n = max(1, len(rows))
    t_man = [float(r["tiempo_ciclo_manual_s"]) for r in rows]
    clas_ok = sum(int(r["clasificacion_ok"]) for r in rows)
    mont_ok = sum(int(r["montaje_ok"]) for r in rows)
    return {
        "n": len(rows),
        "clas_pct": 100.0 * clas_ok / n,
        "montaje_pct": 100.0 * mont_ok / n,
        "t_mean": statistics.mean(t_man),
        "t_std": statistics.stdev(t_man) if len(t_man) > 1 else 0.0,
        "t_min": min(t_man),
        "t_max": max(t_man),
    }


def main() -> None:
    base_dir = os.path.dirname(os.path.abspath(__file__))
    parser = argparse.ArgumentParser(description="Compara metricas automatizadas vs. referencia manual.")
    parser.add_argument(
        "--auto",
        default=os.path.join(base_dir, "metricas_racha_14_aprobados.csv"),
        help="CSV de ejecucion automatizada.",
    )
    parser.add_argument(
        "--manual",
        default=os.path.join(base_dir, "referencia_manual_plantilla.csv"),
        help="CSV de referencia manual.",
    )
    args = parser.parse_args()

    auto_s = summarize_auto(load_csv(args.auto))
    man_s = summarize_manual(load_csv(args.manual))

    print("| Indicador | Referencia Manual | Automatizada (Pincher P3) |")
    print("|---|---:|---:|")
    print(f"| Ciclos evaluados | {man_s['n']} | {auto_s['n']} |")
    print(f"| Exito de recogida / clasificacion | {man_s['clas_pct']:.1f} % | {auto_s['pick_pct']:.1f} % |")
    print(f"| Exito de montaje / aceptacion | {man_s['montaje_pct']:.1f} % | {auto_s['montaje_pct']:.1f} % |")
    print(f"| Tiempo de ciclo promedio E3 | {man_s['t_mean']:.2f} +/- {man_s['t_std']:.2f} s | {auto_s['t_mean']:.2f} +/- {auto_s['t_std']:.2f} s |")
    print(f"| Rango de tiempo de ciclo E3 | {man_s['t_min']:.2f}-{man_s['t_max']:.2f} s | {auto_s['t_min']:.2f}-{auto_s['t_max']:.2f} s |")
    print(f"| Tiempo de ciclo global estimado | - | {auto_s['t_glob_mean']:.2f} s |")


if __name__ == "__main__":
    main()
