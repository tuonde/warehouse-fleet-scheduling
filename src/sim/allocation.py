"""Görev atama (Task Allocation).

  * GreedyAllocator    : FIFO. En eski sipariş, ona en yakın uygun robota verilir.
  * HungarianAllocator : Boştaki robotlar x bekleyen siparişler maliyet matrisi üzerinde
                         optimum atama (Kuhn-Munkres / scipy linear_sum_assignment).
                         Atama problemi bir 0-1 tamsayılı doğrusal programdır (MILP) ve
                         kısıt matrisi tümüyle unimodüler olduğundan LP gevşemesi tam sayı
                         optimumu verir; Hungarian bu MILP'in polinom zamanlı kesin çözümüdür.

Enerji farkındalığı (energy_policy == "aware"): robotun bataryası
  boş yol + yüklü yol + teslimden en yakın şarja dönüş + servis + güvenlik payı
için yetmiyorsa o atama yapılamaz (maliyet = sonsuz).
"""
import numpy as np
from scipy.optimize import linear_sum_assignment

INF = 1e9


def energy_needed(robot, task, wh, cfg) -> float:
    d1 = wh.dist(robot.pos, task.pickup)
    d2 = wh.dist(task.pickup, task.drop)
    d3 = wh.nearest_charger_dist(task.drop)
    service = (cfg.pick_time + cfg.drop_time) * cfg.e_idle
    return cfg.e_move * d1 + cfg.e_move_loaded * d2 + cfg.e_move * d3 + service + cfg.safety_margin


def assignment_cost(robot, task, wh, cfg, now) -> float:
    if cfg.energy_policy == "aware" and robot.battery < energy_needed(robot, task, wh, cfg):
        return INF
    d = wh.dist(robot.pos, task.pickup)
    age = now - task.release
    # yakın görev tercih edilir; uzun süre bekleyen siparişler öne çekilir
    return d - 0.3 * age


class GreedyAllocator:
    name = "greedy"

    def assign(self, robots, tasks, wh, cfg, now):
        pairs = []
        free = list(robots)
        for task in sorted(tasks, key=lambda t: t.release):
            if not free:
                break
            best, best_d = None, INF
            for r in free:
                if cfg.energy_policy == "aware" and r.battery < energy_needed(r, task, wh, cfg):
                    continue
                d = wh.dist(r.pos, task.pickup)
                if d < best_d:
                    best, best_d = r, d
            if best is not None:
                pairs.append((best, task))
                free.remove(best)
        return pairs


class HungarianAllocator:
    name = "hungarian"

    def __init__(self, max_tasks: int = 40):
        self.max_tasks = max_tasks

    def assign(self, robots, tasks, wh, cfg, now):
        if not robots or not tasks:
            return []
        tasks = sorted(tasks, key=lambda t: t.release)[: self.max_tasks]
        C = np.array([[assignment_cost(r, t, wh, cfg, now) for t in tasks] for r in robots])
        rows, cols = linear_sum_assignment(C)
        return [(robots[i], tasks[j]) for i, j in zip(rows, cols) if C[i, j] < INF / 2]


def make_allocator(kind):
    if kind == "greedy":
        return GreedyAllocator()
    if kind == "hungarian":
        return HungarianAllocator()
    raise ValueError(kind)
