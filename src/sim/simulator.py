"""Ayrık zamanlı depo filo simülatörü.

Her zaman adımında sırasıyla:
  1. yeni siparişler gelir (Poisson)
  2. rastgele arızalar / onarımlar / kurtarmalar
  3. enerji yönetimi: düşük bataryalı robotlar şarja yönlendirilir (şarj kuyruğu)
  4. görev atama (greedy / hungarian)
  5. hedeflerin güncellenmesi + kilitlenme (deadlock) kaçışı
  6. MAPF planlama (periyodik + olay tetiklemeli)
  7. çarpışmasız yürütme
  8. enerji tüketimi, batarya bitmesi
  9. durum geçişleri (toplama, teslim, şarj)
 10. metrik kaydı
"""
import time
import numpy as np

from .config import SimConfig
from .warehouse import Warehouse
from .entities import Robot, Task, RState, STATIC_STATES, MOVING_STATES
from .mapf import make_planner, resolve_moves
from .allocation import make_allocator


class Simulator:
    def __init__(self, cfg: SimConfig):
        self.cfg = cfg
        self.rng = np.random.default_rng(cfg.seed)
        self.wh = Warehouse(cfg.n_chargers)
        self.planner = make_planner(cfg.planner, self.wh, cfg.window)
        self.allocator = make_allocator(cfg.allocator)
        self.t = 0

        # Robotlar: önce park yerlerine, sonra sol ana koridora yerleştirilir
        starts = list(self.wh.parking) + [(x, y) for x in (1, 2) for y in range(self.wh.H)]
        self.robots = []
        for i in range(cfg.n_robots):
            home = self.wh.parking[i] if i < len(self.wh.parking) else None
            r = Robot(id=i, pos=starts[i], battery=float(self.rng.uniform(55, 100)), home=home)
            r.plan = [r.pos]
            self.robots.append(r)

        # Siparişler önceden üretilir (aynı seed => tüm algoritmalar aynı sipariş akışını görür)
        self.arrivals = {}
        tid = 0
        for step in range(cfg.sim_steps):
            for _ in range(self.rng.poisson(cfg.task_rate)):
                pu, shelf = self.wh.pickups[self.rng.integers(len(self.wh.pickups))]
                st = int(self.rng.integers(len(self.wh.stations)))
                task = Task(id=tid, pickup=pu, shelf=shelf, station=st,
                            drop=self.wh.stations[st]["access"], release=step)
                self.arrivals.setdefault(step, []).append(task)
                tid += 1
        # arıza zamanları da önceden çekilir (adil karşılaştırma için ayrı rng)
        self.fail_rng = np.random.default_rng(cfg.seed + 10_000)

        self.tasks = []
        self.pending = []
        self.done = []
        self.charger_owner = {c: None for c in self.wh.chargers}
        self.charge_queue = []
        self.replan = set(r.id for r in self.robots)

        self.stats = dict(conflict_waits=0, escapes=0, failures=0, depletions=0,
                          reassignments=0, charge_events=0, charge_queue_steps=0,
                          plan_time=0.0, plan_calls=0, collisions=0)
        self.history = dict(t=[], done=[], pending=[], avg_battery=[], moving=[], charging=[])
        self.events = []  # (t, mesaj) - görselleştirme için

    # ================================================================ yardımcılar
    def log(self, msg):
        self.events.append((self.t, msg))
        if len(self.events) > 200:
            self.events = self.events[-200:]

    def set_state(self, r, state, goal=None):
        r.state = state
        r.goal = goal
        self.replan.add(r.id)

    def release_task(self, r, reason):
        """Robottaki görevi bekleyen listeye geri koyar (yeniden atama)."""
        task = r.task
        if task is None:
            return
        task.assigned_robot = None
        task.assign_time = None
        task.reassigned += 1
        self.pending.append(task)
        self.stats["reassignments"] += 1
        r.task = None
        self.log(f"R{r.id} {reason}: görev #{task.id} yeniden kuyruğa alındı")

    def free_charger(self):
        for c, owner in self.charger_owner.items():
            if owner is None:
                return c
        return None

    def idle_goal(self, r):
        return r.home if r.home is not None else r.pos

    # ================================================================ adım
    def step(self):
        cfg, t = self.cfg, self.t

        # 1) yeni siparişler
        for task in self.arrivals.get(t, []):
            self.tasks.append(task)
            self.pending.append(task)

        # 2) arızalar, onarımlar, kurtarmalar
        for r in self.robots:
            if r.state == RState.FAILED:
                r.timer -= 1
                if r.timer <= 0:
                    self.set_state(r, RState.IDLE, self.idle_goal(r))
                    self.log(f"R{r.id} onarıldı")
            elif r.state == RState.DEAD:
                r.timer -= 1
                if r.timer <= 0:
                    ch = self.free_charger()
                    if ch is not None and not any(o.pos == ch for o in self.robots):
                        # robot çekilerek şarj istasyonuna taşınır
                        r.pos = ch
                        r.plan = [ch]
                        r.charger = ch
                        self.charger_owner[ch] = r.id
                        r.charges += 1
                        self.stats["charge_events"] += 1
                        self.set_state(r, RState.CHARGING, ch)
                        self.log(f"R{r.id} kurtarıldı, şarja alındı")
            elif r.state not in (RState.CHARGING,) and self.fail_rng.random() < cfg.fail_prob:
                if r.state in (RState.TO_PICKUP, RState.PICKING, RState.TO_DROPOFF, RState.DROPPING):
                    self.release_task(r, "arızalandı")
                if r.state == RState.TO_CHARGER and r.charger is not None:
                    self.charger_owner[r.charger] = None
                    r.charger = None
                self.drop_from_queue(r)
                self.set_state(r, RState.FAILED, None)
                r.timer = cfg.repair_time
                self.stats["failures"] += 1
                self.log(f"R{r.id} ARIZA ({cfg.repair_time} adım onarım)")

        # 3) enerji yönetimi
        self.energy_management()

        # 4) görev atama
        eligible = [r for r in self.robots if self.can_take_task(r)]
        if eligible and self.pending:
            for r, task in self.allocator.assign(eligible, self.pending, self.wh, cfg, t):
                self.pending.remove(task)
                if r.state == RState.CHARGING:
                    self.charger_owner[r.charger] = None
                    r.charger = None
                self.drop_from_queue(r)
                r.task = task
                task.assigned_robot = r.id
                task.assign_time = t
                if task.first_assign_time is None:
                    task.first_assign_time = t
                self.set_state(r, RState.TO_PICKUP, task.pickup)

        # 5) boştaki robotların hedefi + kilitlenme kaçışı
        for r in self.robots:
            if r.state == RState.IDLE and r.goal != self.idle_goal(r):
                r.goal = self.idle_goal(r)
                self.replan.add(r.id)
            self.deadlock_escape(r)

        # 6) planlama
        if t % cfg.replan_period == 0:
            self.replan = set(r.id for r in self.robots)
        if self.replan:
            t0 = time.perf_counter()
            self.planner.plan(self.robots, self.replan, t)
            self.stats["plan_time"] += time.perf_counter() - t0
            self.stats["plan_calls"] += 1
        self.replan = set()

        # 7) yürütme
        prio = self.planner.priority_key_fn(t, len(self.robots))
        desired, cancelled = resolve_moves(self.robots, prio)
        self.stats["conflict_waits"] += len(cancelled)
        for r in self.robots:
            nxt = desired[r.id]
            moved = nxt != r.pos
            if r.id in cancelled:
                r.plan = [r.pos]
                self.replan.add(r.id)
            else:
                r.plan = r.plan[1:] if len(r.plan) > 1 else [r.pos]
            if moved:
                r.pos = nxt
                r.distance += 1
            # takılma sayacı: hareket eden bir durumda ama ilerleyemiyor
            if r.state in MOVING_STATES and not moved and r.pos != r.goal:
                r.stuck += 1
            else:
                r.stuck = 0
            # 8) enerji
            self.consume_energy(r, moved)
        self.check_collisions()

        # 9) durum geçişleri
        for r in self.robots:
            self.transition(r)

        # 10) metrikler
        for r in self.robots:
            if r.state in (RState.TO_PICKUP, RState.PICKING, RState.TO_DROPOFF, RState.DROPPING):
                r.busy_steps += 1
        if self.charge_queue:
            self.stats["charge_queue_steps"] += len(self.charge_queue)
        h = self.history
        h["t"].append(t)
        h["done"].append(len(self.done))
        h["pending"].append(len(self.pending))
        h["avg_battery"].append(float(np.mean([r.battery for r in self.robots])))
        h["moving"].append(sum(r.state in MOVING_STATES for r in self.robots))
        h["charging"].append(sum(r.state == RState.CHARGING for r in self.robots))
        self.t += 1

    # ================================================================ enerji
    def can_take_task(self, r):
        cfg = self.cfg
        if r.state == RState.IDLE:
            return r.battery > cfg.low_threshold() and not r.in_charge_queue
        if r.state == RState.CHARGING and cfg.energy_policy == "aware":
            return r.battery >= cfg.leave_charger_level
        return False

    def drop_from_queue(self, r):
        if r.in_charge_queue:
            r.in_charge_queue = False
            if r.id in self.charge_queue:
                self.charge_queue.remove(r.id)

    def send_to_charger(self, r, ch):
        self.drop_from_queue(r)
        self.charger_owner[ch] = r.id
        r.charger = ch
        self.set_state(r, RState.TO_CHARGER, ch)

    def energy_management(self):
        cfg = self.cfg
        low = cfg.low_threshold()
        for r in self.robots:
            if r.state == RState.IDLE and r.battery <= low and not r.in_charge_queue:
                r.in_charge_queue = True
                self.charge_queue.append(r.id)
        # kuyruk: naive -> FIFO, aware -> en düşük batarya önce
        if cfg.energy_policy == "aware":
            self.charge_queue.sort(key=lambda rid: self.robots[rid].battery)
        while self.charge_queue:
            ch = self.free_charger()
            if ch is None:
                break
            rid = self.charge_queue[0]
            self.send_to_charger(self.robots[rid], ch)
        # aware: kritik robot için yeterince dolmuş bir robotu şarjdan çıkar (preemption)
        if cfg.energy_policy == "aware":
            for rid in list(self.charge_queue):
                waiting = self.robots[rid]
                donors = [r for r in self.robots if r.state == RState.CHARGING
                          and r.battery >= 50 and r.battery > waiting.battery + 25]
                if not donors:
                    break
                donor = max(donors, key=lambda r: r.battery)
                ch = donor.charger
                self.charger_owner[ch] = None
                donor.charger = None
                self.set_state(donor, RState.IDLE, self.idle_goal(donor))
                self.send_to_charger(waiting, ch)
                self.log(f"R{donor.id} şarjı R{waiting.id} için bıraktı")
        # fırsatçı şarj: iş yoksa ve istasyon boşsa yarı dolu robotlar şarja gider
        if cfg.energy_policy == "aware" and not self.pending and not self.charge_queue:
            for r in sorted(self.robots, key=lambda r: r.battery):
                if r.state == RState.IDLE and r.battery < cfg.opportunistic_level:
                    ch = self.free_charger()
                    if ch is None:
                        break
                    self.send_to_charger(r, ch)

    def consume_energy(self, r, moved):
        cfg = self.cfg
        if r.state in (RState.FAILED, RState.DEAD):
            return
        if r.state == RState.CHARGING:
            r.battery = min(100.0, r.battery + cfg.charge_rate)
            return
        if moved:
            e = cfg.e_move_loaded if r.carrying else cfg.e_move
        else:
            e = cfg.e_idle
        r.battery -= e
        r.energy_used += e
        if r.battery <= 0:
            r.battery = 0.0
            self.stats["depletions"] += 1
            if r.task is not None:
                self.release_task(r, "bataryası bitti")
            if r.charger is not None:
                self.charger_owner[r.charger] = None
                r.charger = None
            self.drop_from_queue(r)
            self.set_state(r, RState.DEAD, None)
            r.timer = cfg.rescue_time
            self.log(f"R{r.id} BATARYA BİTTİ - yolda kaldı")

    # ================================================================ geçişler
    def transition(self, r):
        cfg = self.cfg
        s = r.state
        # not: kaçış hamlesi sırasında r.goal geçici hedeftir, bu yüzden gerçek hedefler kontrol edilir
        if s == RState.TO_PICKUP and r.pos == r.task.pickup:
            r.escape_goal = None
            self.set_state(r, RState.PICKING, r.pos)
            r.timer = cfg.pick_time
        elif s == RState.PICKING:
            r.timer -= 1
            if r.timer <= 0:
                r.task.picked_time = self.t
                self.set_state(r, RState.TO_DROPOFF, r.task.drop)
        elif s == RState.TO_DROPOFF and r.pos == r.task.drop:
            r.escape_goal = None
            self.set_state(r, RState.DROPPING, r.pos)
            r.timer = cfg.drop_time
        elif s == RState.DROPPING:
            r.timer -= 1
            if r.timer <= 0:
                r.task.done_time = self.t
                self.done.append(r.task)
                r.tasks_done += 1
                r.task = None
                self.set_state(r, RState.IDLE, self.idle_goal(r))
        elif s == RState.TO_CHARGER and r.pos == r.charger:
            r.escape_goal = None
            self.set_state(r, RState.CHARGING, r.pos)
            r.charges += 1
            self.stats["charge_events"] += 1
        elif s == RState.CHARGING and r.battery >= cfg.charge_full:
            self.charger_owner[r.charger] = None
            r.charger = None
            self.set_state(r, RState.IDLE, self.idle_goal(r))

    def deadlock_escape(self, r):
        """Uzun süre ilerleyemeyen robot, kısa süreliğine rastgele yakın bir hücreye çekilir."""
        cfg = self.cfg
        if r.escape_goal is not None:
            if self.t >= r.escape_until or r.pos == r.escape_goal or r.state not in MOVING_STATES:
                real = {RState.TO_PICKUP: r.task.pickup if r.task else None,
                        RState.TO_DROPOFF: r.task.drop if r.task else None,
                        RState.TO_CHARGER: r.charger}.get(r.state)
                r.escape_goal = None
                if r.state in MOVING_STATES:
                    r.goal = real
                    self.replan.add(r.id)
            return
        if r.state in MOVING_STATES and r.stuck >= cfg.deadlock_patience:
            cand = [c for c in self.wh.free
                    if 2 <= abs(c[0] - r.pos[0]) + abs(c[1] - r.pos[1]) <= 4
                    and not any(o.pos == c for o in self.robots)]
            if cand:
                r.escape_goal = cand[self.rng.integers(len(cand))]
                r.escape_until = self.t + 6
                r.goal = r.escape_goal
                r.stuck = 0
                self.replan.add(r.id)
                self.stats["escapes"] += 1

    def check_collisions(self):
        seen = set()
        for r in self.robots:
            if r.pos in seen:
                self.stats["collisions"] += 1
            seen.add(r.pos)

    # ================================================================ çalıştırma
    def run(self, steps=None, progress=False):
        steps = steps or self.cfg.sim_steps
        for _ in range(steps):
            self.step()
            if progress and self.t % 250 == 0:
                print(f"  t={self.t}  tamamlanan={len(self.done)}  bekleyen={len(self.pending)}")
        return self.summary()

    def summary(self):
        cfg = self.cfg
        cycle = [t.done_time - t.release for t in self.done]
        waits = [t.first_assign_time - t.release for t in self.tasks if t.first_assign_time is not None]
        energy = sum(r.energy_used for r in self.robots)
        n_done = len(self.done)
        steps = max(self.t, 1)
        s = self.stats
        return {
            "allocator": cfg.allocator, "planner": cfg.planner, "energy_policy": cfg.energy_policy,
            "n_robots": cfg.n_robots, "n_chargers": cfg.n_chargers, "task_rate": cfg.task_rate,
            "fail_prob": cfg.fail_prob, "seed": cfg.seed, "steps": self.t,
            "tasks_arrived": len(self.tasks),
            "tasks_done": n_done,
            "throughput_per_100": 100.0 * n_done / steps,
            "avg_cycle_time": float(np.mean(cycle)) if cycle else float("nan"),
            "p95_cycle_time": float(np.percentile(cycle, 95)) if cycle else float("nan"),
            "avg_assign_wait": float(np.mean(waits)) if waits else float("nan"),
            "pending_at_end": len(self.pending),
            "total_energy": energy,
            "energy_per_task": energy / n_done if n_done else float("nan"),
            "charge_events": s["charge_events"],
            "charge_queue_steps": s["charge_queue_steps"],
            "depletions": s["depletions"],
            "failures": s["failures"],
            "reassignments": s["reassignments"],
            "conflict_waits": s["conflict_waits"],
            "deadlock_escapes": s["escapes"],
            "collisions": s["collisions"],
            "utilization": float(np.mean([r.busy_steps for r in self.robots])) / steps,
            "avg_plan_ms": 1000.0 * s["plan_time"] / steps,
        }
