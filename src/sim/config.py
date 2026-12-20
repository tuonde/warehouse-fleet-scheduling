"""Simülasyon parametreleri.

Tüm deneyler tek bir SimConfig nesnesiyle tanımlanır; böylece algoritma
karşılaştırmalarında yalnızca ilgili alan değiştirilir.
"""
from dataclasses import dataclass, asdict


@dataclass
class SimConfig:
    # Filo ve senaryo
    n_robots: int = 10
    n_chargers: int = 3
    sim_steps: int = 1500
    task_rate: float = 0.12          # Poisson: zaman adımı başına gelen ortalama sipariş
    seed: int = 0

    # Algoritma seçimleri
    allocator: str = "hungarian"     # "greedy" | "hungarian"
    planner: str = "prioritized"     # "prioritized" (space-time A* + rezervasyon) | "independent"
    energy_policy: str = "aware"     # "aware" (batarya farkında) | "naive"

    # MAPF
    window: int = 16                 # space-time A* planlama penceresi (adım)
    replan_period: int = 4           # tüm filo kaç adımda bir yeniden planlanır
    deadlock_patience: int = 10      # bu kadar adım kıpırdayamayan robot kaçış hamlesi yapar

    # Operasyon süreleri (adım)
    pick_time: int = 3
    drop_time: int = 2

    # Enerji modeli (% batarya)
    e_move: float = 0.35             # boş hareket başına
    e_move_loaded: float = 0.55      # yüklü hareket başına
    e_idle: float = 0.03             # bekleme / servis başına
    charge_rate: float = 2.0         # şarj istasyonunda adım başına
    low_threshold_aware: float = 30.0
    low_threshold_naive: float = 8.0
    opportunistic_level: float = 60.0  # boşta + iş yoksa bu seviyenin altında şarja git (aware)
    leave_charger_level: float = 70.0  # aware: şarjdaki robot bu seviyenin üstündeyse iş alabilir
    charge_full: float = 90.0
    safety_margin: float = 10.0

    # Arızalar
    fail_prob: float = 0.0004        # aktif robot başına adım başına arıza olasılığı
    repair_time: int = 80
    rescue_time: int = 60            # bataryası biten robotun kurtarılma süresi

    def low_threshold(self) -> float:
        return self.low_threshold_aware if self.energy_policy == "aware" else self.low_threshold_naive

    def to_dict(self):
        return asdict(self)
