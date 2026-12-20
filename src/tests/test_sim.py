"""Temel doğrulama testleri:  python src/tests/test_sim.py  (ya da pytest)"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from sim.config import SimConfig
from sim.simulator import Simulator
from sim.mapf import ReservationTable, space_time_astar
from sim.warehouse import Warehouse


def test_no_collisions_and_no_swaps():
    """Hiçbir adımda iki robot aynı hücrede olmamalı, iki robot yer değiştirmemeli."""
    for planner in ["prioritized", "independent"]:
        sim = Simulator(SimConfig(n_robots=16, sim_steps=600, task_rate=0.2, planner=planner, seed=7))
        prev = None
        for _ in range(600):
            sim.step()
            cur = {r.id: r.pos for r in sim.robots}
            assert len(set(cur.values())) == len(cur), f"vertex çakışması t={sim.t}"
            if prev:
                for i in cur:
                    for j in cur:
                        if i < j and cur[i] == prev[j] and cur[j] == prev[i] and cur[i] != cur[j]:
                            raise AssertionError(f"swap çakışması t={sim.t}")
            # robotlar yalnızca komşu hücreye hareket eder (DEAD kurtarma hariç)
            if prev:
                for r in sim.robots:
                    a, b = prev[r.id], cur[r.id]
                    assert abs(a[0] - b[0]) + abs(a[1] - b[1]) <= 1 or r.state.value == "CHARGING"
            prev = cur


def test_astar_avoids_reservation():
    wh = Warehouse()
    rt = ReservationTable(10)
    rt.add_path([(5, 0)] * 11)  # (5,0) hücresinde bekleyen bir robot
    path, ok = space_time_astar((3, 0), (8, 0), rt, wh, 10)
    assert ok and (5, 0) not in path


def test_energy_aware_prevents_most_depletions():
    aware = Simulator(SimConfig(n_robots=10, sim_steps=1200, energy_policy="aware", seed=1)).run()
    naive = Simulator(SimConfig(n_robots=10, sim_steps=1200, energy_policy="naive", seed=1)).run()
    assert aware["depletions"] < naive["depletions"]


def test_tasks_get_done():
    s = Simulator(SimConfig(n_robots=10, sim_steps=1000, seed=3)).run()
    assert s["tasks_done"] > 0.8 * s["tasks_arrived"]


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("OK ", name)
