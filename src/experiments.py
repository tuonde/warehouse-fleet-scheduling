"""Karşılaştırmalı deneyler.

  A) Ölçeklenebilirlik : robot sayısı x (atama algoritması, MAPF algoritması)
  B) Enerji politikası : batarya farkında vs. naive
  C) Şarj altyapısı    : şarj istasyonu sayısı (darboğaz analizi)
  D) Dayanıklılık      : arıza olasılığı

Her konfigürasyon birden çok seed ile koşulur; tüm algoritmalar aynı seed için aynı
sipariş akışını ve aynı arıza zamanlarını görür (adil karşılaştırma).

Çalıştırma (deponun ana klasöründen):
             python src/experiments.py            (tam deney seti, ~1 dk)
             python src/experiments.py --quick    (hızlı kontrol)
Çıktılar:    results/*.csv, results/*.png, results/summary.md
"""
import argparse
import csv
import os
from itertools import product
from multiprocessing import Pool

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from sim.config import SimConfig
from sim.simulator import Simulator

# çıktılar deponun kökündeki results/ klasörüne yazılır
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results")


def run_one(kw):
    return Simulator(SimConfig(**kw)).run()


def run_batch(configs, procs):
    with Pool(procs) as pool:
        return pool.map(run_one, configs)


def save_csv(rows, name):
    path = os.path.join(OUT, name)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    return path


def agg(rows, keys, metric):
    """keys'e göre gruplayıp metric ortalama ve std döndürür."""
    groups = {}
    for r in rows:
        groups.setdefault(tuple(r[k] for k in keys), []).append(r[metric])
    return {k: (float(np.nanmean(v)), float(np.nanstd(v))) for k, v in groups.items()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--procs", type=int, default=os.cpu_count() or 2)
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    seeds = [0, 1] if a.quick else [0, 1, 2, 3]
    steps = 800 if a.quick else 1500
    md = ["# Deney Sonuçları\n", f"Her nokta {len(seeds)} farklı seed ortalamasıdır, simülasyon süresi {steps} adım.\n"]

    # ------------------------------------------------------------------ A
    robots = [4, 8, 12, 16, 20]
    combos = [("greedy", "independent"), ("greedy", "prioritized"),
              ("hungarian", "independent"), ("hungarian", "prioritized")]
    cfgs = [dict(n_robots=n, allocator=al, planner=pl, seed=s, sim_steps=steps, task_rate=0.15)
            for n, (al, pl), s in product(robots, combos, seeds)]
    print(f"[A] ölçeklenebilirlik: {len(cfgs)} koşu")
    rowsA = run_batch(cfgs, a.procs)
    save_csv(rowsA, "A_scalability.csv")

    metrics = [("throughput_per_100", "Verim (sipariş / 100 adım)"),
               ("avg_cycle_time", "Ort. sipariş tamamlanma süresi (adım)"),
               ("conflict_waits", "Çakışma kaynaklı bekleme (adet)"),
               ("energy_per_task", "Sipariş başına enerji (% batarya)")]
    fig, axs = plt.subplots(2, 2, figsize=(12, 8))
    for ax, (m, label) in zip(axs.flat, metrics):
        g = agg(rowsA, ["allocator", "planner", "n_robots"], m)
        for al, pl in combos:
            ys = [g[(al, pl, n)][0] for n in robots]
            es = [g[(al, pl, n)][1] for n in robots]
            ax.errorbar(robots, ys, yerr=es, marker="o", capsize=3, label=f"{al} + {pl}",
                        ls="-" if pl == "prioritized" else "--")
        ax.set_title(label, fontsize=10)
        ax.set_xlabel("robot sayısı")
        ax.grid(alpha=.3)
        if m == "avg_cycle_time":
            ax.set_yscale("log")
    axs[0, 0].legend(fontsize=8)
    fig.suptitle("A) Ölçeklenebilirlik: atama ve MAPF algoritmaları (sipariş hızı 0.15/adım)")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "A_scalability.png"), dpi=120)
    plt.close(fig)

    md.append("\n## A) Ölçeklenebilirlik (sipariş hızı 0.15/adım, batarya farkında enerji)\n")
    md.append("| Robot | Atama | MAPF | Verim/100 adım | Ort. süre | p95 süre | Çakışma bekl. | Kilitlenme kaçışı | Çarpışma | Plan ms/adım |")
    md.append("|---|---|---|---|---|---|---|---|---|---|")
    G = {m: agg(rowsA, ["allocator", "planner", "n_robots"], m)
         for m in ["throughput_per_100", "avg_cycle_time", "p95_cycle_time", "conflict_waits",
                   "deadlock_escapes", "collisions", "avg_plan_ms"]}
    for n in robots:
        for al, pl in combos:
            k = (al, pl, n)
            md.append(f"| {n} | {al} | {pl} | {G['throughput_per_100'][k][0]:.2f} | {G['avg_cycle_time'][k][0]:.1f} | "
                      f"{G['p95_cycle_time'][k][0]:.1f} | {G['conflict_waits'][k][0]:.0f} | "
                      f"{G['deadlock_escapes'][k][0]:.0f} | {G['collisions'][k][0]:.0f} | {G['avg_plan_ms'][k][0]:.2f} |")

    # ------------------------------------------------------------------ B
    robotsB = [8, 12, 16]
    cfgs = [dict(n_robots=n, energy_policy=p, seed=s, sim_steps=steps, task_rate=0.15)
            for n, p, s in product(robotsB, ["aware", "naive"], seeds)]
    print(f"[B] enerji politikası: {len(cfgs)} koşu")
    rowsB = run_batch(cfgs, a.procs)
    save_csv(rowsB, "B_energy.csv")
    mB = [("depletions", "Bataryası yolda biten robot"), ("avg_cycle_time", "Ort. tamamlanma süresi"),
          ("tasks_done", "Tamamlanan sipariş"), ("charge_events", "Şarj olayı")]
    fig, axs = plt.subplots(1, 4, figsize=(15, 3.8))
    w = 0.38
    for ax, (m, label) in zip(axs, mB):
        g = agg(rowsB, ["energy_policy", "n_robots"], m)
        x = np.arange(len(robotsB))
        for i, p in enumerate(["aware", "naive"]):
            ax.bar(x + (i - .5) * w, [g[(p, n)][0] for n in robotsB], w,
                   yerr=[g[(p, n)][1] for n in robotsB], capsize=3,
                   label="batarya farkında" if p == "aware" else "naive")
        ax.set_xticks(x, [f"{n} robot" for n in robotsB])
        ax.set_title(label, fontsize=10)
        ax.grid(axis="y", alpha=.3)
    axs[0].legend(fontsize=8)
    fig.suptitle("B) Enerji politikası karşılaştırması (hungarian + prioritized)")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "B_energy.png"), dpi=120)
    plt.close(fig)

    md.append("\n## B) Enerji politikası (hungarian + prioritized)\n")
    md.append("| Robot | Politika | Tamamlanan | Ort. süre | Batarya biten | Yeniden atama | Şarj olayı | Sipariş başına enerji |")
    md.append("|---|---|---|---|---|---|---|---|")
    GB = {m: agg(rowsB, ["energy_policy", "n_robots"], m)
          for m in ["tasks_done", "avg_cycle_time", "depletions", "reassignments", "charge_events", "energy_per_task"]}
    for n in robotsB:
        for p in ["aware", "naive"]:
            k = (p, n)
            md.append(f"| {n} | {p} | {GB['tasks_done'][k][0]:.1f} | {GB['avg_cycle_time'][k][0]:.1f} | "
                      f"{GB['depletions'][k][0]:.1f} | {GB['reassignments'][k][0]:.1f} | "
                      f"{GB['charge_events'][k][0]:.1f} | {GB['energy_per_task'][k][0]:.2f} |")

    # ------------------------------------------------------------------ C
    chargers = [1, 2, 3, 4, 5]
    cfgs = [dict(n_robots=14, n_chargers=c, seed=s, sim_steps=steps, task_rate=0.18)
            for c, s in product(chargers, seeds)]
    print(f"[C] şarj altyapısı: {len(cfgs)} koşu")
    rowsC = run_batch(cfgs, a.procs)
    save_csv(rowsC, "C_chargers.csv")
    # ------------------------------------------------------------------ D
    fails = [0.0, 0.0005, 0.001, 0.002, 0.004]
    cfgs = [dict(n_robots=12, fail_prob=f, seed=s, sim_steps=steps, task_rate=0.15)
            for f, s in product(fails, seeds)]
    print(f"[D] arıza dayanıklılığı: {len(cfgs)} koşu")
    rowsD = run_batch(cfgs, a.procs)
    save_csv(rowsD, "D_failures.csv")

    fig, axs = plt.subplots(1, 2, figsize=(12, 4))
    gC = agg(rowsC, ["n_chargers"], "throughput_per_100")
    gCq = agg(rowsC, ["n_chargers"], "charge_queue_steps")
    ax = axs[0]
    ax.errorbar(chargers, [gC[(c,)][0] for c in chargers], yerr=[gC[(c,)][1] for c in chargers],
                marker="o", capsize=3, color="#2f7ed8", label="verim")
    ax.set_xticks(chargers)
    ax.set_xlabel("şarj istasyonu sayısı"); ax.set_ylabel("verim (sipariş / 100 adım)", color="#2f7ed8")
    ax2 = ax.twinx()
    ax2.plot(chargers, [gCq[(c,)][0] for c in chargers], "s--", color="#d1242f")
    ax2.set_ylabel("şarj kuyruğunda bekleme (robot-adım)", color="#d1242f")
    ax.set_title("C) Şarj altyapısı darboğazı (14 robot, 0.18 sipariş/adım)", fontsize=10)
    ax.grid(alpha=.3)
    gD = agg(rowsD, ["fail_prob"], "throughput_per_100")
    gDc = agg(rowsD, ["fail_prob"], "avg_cycle_time")
    ax = axs[1]
    ax.errorbar(fails, [gD[(f,)][0] for f in fails], yerr=[gD[(f,)][1] for f in fails],
                marker="o", capsize=3, color="#2f7ed8")
    ax.set_xlabel("robot başına adım başına arıza olasılığı"); ax.set_ylabel("verim", color="#2f7ed8")
    ax2 = ax.twinx()
    ax2.plot(fails, [gDc[(f,)][0] for f in fails], "s--", color="#e8890c")
    ax2.set_ylabel("ort. tamamlanma süresi", color="#e8890c")
    ax.set_title("D) Arızalara dayanıklılık (12 robot)", fontsize=10)
    ax.grid(alpha=.3)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "CD_chargers_failures.png"), dpi=120)
    plt.close(fig)

    md.append("\n## C) Şarj istasyonu sayısı (14 robot, 0.18 sipariş/adım)\n")
    md.append("| Şarj ist. | Verim/100 | Ort. süre | Kuyrukta bekleme (robot-adım) | Batarya biten |")
    md.append("|---|---|---|---|---|")
    gCc = agg(rowsC, ["n_chargers"], "avg_cycle_time")
    gCd = agg(rowsC, ["n_chargers"], "depletions")
    for c in chargers:
        md.append(f"| {c} | {gC[(c,)][0]:.2f} | {gCc[(c,)][0]:.1f} | {gCq[(c,)][0]:.0f} | {gCd[(c,)][0]:.1f} |")
    md.append("\n## D) Arıza olasılığı (12 robot)\n")
    md.append("| Arıza olasılığı | Arıza sayısı | Yeniden atama | Verim/100 | Ort. süre |")
    md.append("|---|---|---|---|---|")
    gDf = agg(rowsD, ["fail_prob"], "failures")
    gDr = agg(rowsD, ["fail_prob"], "reassignments")
    for f in fails:
        md.append(f"| {f} | {gDf[(f,)][0]:.1f} | {gDr[(f,)][0]:.1f} | {gD[(f,)][0]:.2f} | {gDc[(f,)][0]:.1f} |")

    with open(os.path.join(OUT, "summary.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(md) + "\n")
    print("Bitti. Çıktılar:", OUT)


if __name__ == "__main__":
    main()
