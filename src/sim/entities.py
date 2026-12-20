"""Robot ve görev (sipariş) veri modelleri."""
from dataclasses import dataclass, field
from enum import Enum
from typing import Optional, Tuple

Cell = Tuple[int, int]


class RState(str, Enum):
    IDLE = "IDLE"
    TO_PICKUP = "TO_PICKUP"
    PICKING = "PICKING"
    TO_DROPOFF = "TO_DROPOFF"
    DROPPING = "DROPPING"
    TO_CHARGER = "TO_CHARGER"
    CHARGING = "CHARGING"
    FAILED = "FAILED"      # mekanik arıza, onarım bekliyor
    DEAD = "DEAD"          # batarya bitti, kurtarılmayı bekliyor


# Yerinden kıpırdamayan durumlar (planlamada sabit engel gibi davranır)
STATIC_STATES = {RState.PICKING, RState.DROPPING, RState.CHARGING, RState.FAILED, RState.DEAD}
MOVING_STATES = {RState.TO_PICKUP, RState.TO_DROPOFF, RState.TO_CHARGER}


@dataclass
class Task:
    id: int
    pickup: Cell          # robotun durduğu koridor hücresi
    shelf: Cell           # raf hücresi (çizim için)
    station: int          # hedef paketleme istasyonu indeksi
    drop: Cell            # istasyon önündeki teslim hücresi
    release: int          # sisteme giriş zamanı
    assigned_robot: Optional[int] = None
    assign_time: Optional[int] = None
    first_assign_time: Optional[int] = None
    picked_time: Optional[int] = None
    done_time: Optional[int] = None
    reassigned: int = 0


@dataclass
class Robot:
    id: int
    pos: Cell
    battery: float
    home: Optional[Cell] = None
    state: RState = RState.IDLE
    goal: Optional[Cell] = None
    task: Optional[Task] = None
    plan: list = field(default_factory=list)
    timer: int = 0
    charger: Optional[Cell] = None
    in_charge_queue: bool = False
    stuck: int = 0
    escape_goal: Optional[Cell] = None
    escape_until: int = -1
    # istatistikler
    energy_used: float = 0.0
    distance: int = 0
    busy_steps: int = 0
    tasks_done: int = 0
    charges: int = 0

    @property
    def carrying(self) -> bool:
        return self.state in (RState.TO_DROPOFF, RState.DROPPING)
