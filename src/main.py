"""Tek bir simülasyon çalıştırır.

Örnekler:
  python src/main.py                         # canlı animasyon (varsayılan ayarlar)
  python src/main.py --robots 16 --planner independent
  python src/main.py --no-viz                # animasyonsuz, sadece sonuç özeti
  python src/main.py --gif demo.gif --frames 400
"""
import argparse
import json

from sim.config import SimConfig
from sim.simulator import Simulator


def parse():
    p = argparse.ArgumentParser(description="Depo filo planlama, MAPF ve enerji yönetimi simülasyonu")
    p.add_argument("--robots", type=int, default=10)
    p.add_argument("--chargers", type=int, default=3)
    p.add_argument("--steps", type=int, default=1500)
    p.add_argument("--rate", type=float, default=0.12, help="adım başına ortalama sipariş (Poisson)")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--allocator", choices=["greedy", "hungarian"], default="hungarian")
    p.add_argument("--planner", choices=["prioritized", "independent"], default="prioritized")
    p.add_argument("--energy", choices=["aware", "naive"], default="aware")
    p.add_argument("--fail-prob", type=float, default=0.0004)
    p.add_argument("--no-viz", action="store_true", help="animasyon gösterme")
    p.add_argument("--speed", type=int, default=1, help="animasyonda kare başına adım")
    p.add_argument("--gif", type=str, default=None, help="animasyonu GIF olarak kaydet")
    p.add_argument("--frames", type=int, default=300)
    return p.parse_args()


def main():
    a = parse()
    cfg = SimConfig(n_robots=a.robots, n_chargers=a.chargers, sim_steps=a.steps, task_rate=a.rate,
                    seed=a.seed, allocator=a.allocator, planner=a.planner, energy_policy=a.energy,
                    fail_prob=a.fail_prob)
    sim = Simulator(cfg)

    if a.gif:
        import matplotlib
        matplotlib.use("Agg")
        from sim.visualize import LiveView
        LiveView(sim, steps_per_frame=a.speed).save_gif(a.gif, frames=a.frames)
        print(f"GIF kaydedildi: {a.gif}")
    elif not a.no_viz:
        from sim.visualize import LiveView
        LiveView(sim, steps_per_frame=a.speed).show()
    else:
        sim.run(progress=True)

    print(json.dumps(sim.summary(), indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
