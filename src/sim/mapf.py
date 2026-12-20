"""Multi-Agent Path Finding (MAPF).

İki planlayıcı:
  * PrioritizedPlanner  : Windowed Hierarchical Cooperative A* (WHCA*) tarzı.
                          Robotlar öncelik sırasıyla, zaman boyutlu (space-time) A* ile
                          planlanır; her plan bir rezervasyon tablosuna yazılır, sonraki
                          robotlar bu hücre-zaman çiftlerinden ve "yer değiştirme"
                          (edge/swap) çakışmalarından kaçınır.
  * IndependentPlanner  : Karşılaştırma tabanı. Her robot diğerlerini yok sayarak en kısa
                          yolu izler; çakışmalar yalnızca yürütme anında bekleyerek çözülür.

Ayrıca resolve_moves(): her iki planlayıcı için de fiziksel çarpışmayı imkansız kılan
güvenlik katmanı (aynı hücreye giriş ve karşılıklı yer değiştirme engellenir).
"""
import heapq
import math
from collections import defaultdict

from .entities import RState, STATIC_STATES


class ReservationTable:
    """(hücre, t) ve (u, v, t) kenar rezervasyonları. t, 'şimdi'ye göreli zamandır."""

    __slots__ = ("v", "e", "horizon")

    def __init__(self, horizon: int):
        self.v = set()
        self.e = set()
        self.horizon = horizon

    def add_path(self, path):
        H = self.horizon
        last = len(path) - 1
        prev = path[0]
        self.v.add((prev, 0))
        for t in range(1, H + 1):
            c = path[t] if t <= last else path[last]   # yol bitince hedefte bekler
            self.v.add((c, t))
            if c != prev:
                self.e.add((prev, c, t - 1))
            prev = c

    def can_move(self, u, v, t) -> bool:
        # vertex conflict yok VE karşı yönde aynı kenarı kullanan yok (swap conflict)
        return (v, t + 1) not in self.v and (v, u, t) not in self.e

    def goal_free_from(self, g, t) -> bool:
        for tt in range(t, self.horizon + 1):
            if (g, tt) in self.v:
                return False
        return True


def space_time_astar(start, goal, rt: ReservationTable, wh, horizon: int):
    """Zaman boyutlu A*. Dönüş: (yol, başarılı_mı). Yol[0] = start.

    Hedefe ulaşıp pencere sonuna kadar orada kalabiliyorsa tam yol döner; aksi halde
    pencere sonunda hedefe en yakın düğüme giden kısmi yol döner (WHCA*).
    Sezgisel fonksiyon: engelleri hesaba katan gerçek BFS mesafesi (admissible).
    """
    D = wh.dist_map(goal)
    h0 = D[start[1], start[0]]
    if math.isinf(h0):
        return [start], False
    nbrs = wh.nbrs_wait
    openh = [(h0, 0, start)]
    parent = {(start, 0): None}
    while openh:
        f, negt, c = heapq.heappop(openh)
        t = -negt
        if (c == goal and rt.goal_free_from(goal, t)) or t == horizon:
            path = []
            key = (c, t)
            while key is not None:
                path.append(key[0])
                key = parent[key]
            return path[::-1], True
        for n in nbrs[c]:
            if not rt.can_move(c, n, t):
                continue
            key = (n, t + 1)
            if key in parent:
                continue
            # tüm hamlelerin maliyeti 1 olduğundan g = t; ilk bulunan ebeveyn optimaldir
            parent[key] = (c, t)
            heapq.heappush(openh, (t + 1 + D[n[1], n[0]], -(t + 1), n))
    return [start], False


def gradient_path(start, goal, wh, max_len: int = 400):
    """Diğer robotları yok sayan en kısa yol (BFS mesafe haritasında iniş)."""
    D = wh.dist_map(goal)
    if math.isinf(D[start[1], start[0]]):
        return [start]
    path = [start]
    c = start
    while c != goal and len(path) < max_len:
        c = min(wh.nbrs[c], key=lambda n: D[n[1], n[0]])
        path.append(c)
    return path


def priority_class(r) -> float:
    if r.state in STATIC_STATES:
        return 0
    if r.state == RState.TO_CHARGER and r.battery < 15:
        return 1
    if r.state == RState.TO_DROPOFF:
        return 2
    if r.state in (RState.TO_PICKUP, RState.TO_CHARGER):
        return 3
    return 5  # IDLE / park


class PrioritizedPlanner:
    name = "prioritized"

    def __init__(self, wh, window: int):
        self.wh = wh
        self.window = window
        self.failures = 0

    def key(self, r, t, n, promoted):
        cls = 0.5 if (r.id in promoted and r.state not in STATIC_STATES) else priority_class(r)
        # takılan robotun önceliği artar; eşitlikte zamanla dönen sıra (açlığı önler)
        return (cls, -min(r.stuck, 60), (r.id + t // 50) % n)

    def plan(self, robots, replan_ids, t):
        n = len(robots)
        promoted = set()
        ids = set(replan_ids)
        for attempt in range(2):
            rt = ReservationTable(self.window)
            for r in robots:
                if r.id not in ids:
                    rt.add_path(r.plan or [r.pos])
            order = sorted((r for r in robots if r.id in ids),
                           key=lambda r: self.key(r, t, n, promoted))
            failed = []
            for r in order:
                if r.state in STATIC_STATES or r.goal is None:
                    path = [r.pos]
                else:
                    path, ok = space_time_astar(r.pos, r.goal, rt, self.wh, self.window)
                    if not ok:
                        failed.append(r.id)
                r.plan = path
                rt.add_path(path)
            if not failed:
                return
            # başarısız robotlar öne alınarak tüm filo yeniden planlanır
            self.failures += len(failed)
            promoted = set(failed)
            ids = {r.id for r in robots}

    def priority_key_fn(self, t, n):
        return lambda r: self.key(r, t, n, ())


class IndependentPlanner:
    name = "independent"

    def __init__(self, wh, window: int):
        self.wh = wh
        self.failures = 0

    def plan(self, robots, replan_ids, t):
        ids = set(replan_ids)
        for r in robots:
            if r.id not in ids:
                continue
            if r.state in STATIC_STATES or r.goal is None:
                r.plan = [r.pos]
            else:
                r.plan = gradient_path(r.pos, r.goal, self.wh)

    def priority_key_fn(self, t, n):
        return lambda r: (priority_class(r), -min(r.stuck, 60), (r.id + t // 50) % n)


def make_planner(kind, wh, window):
    if kind == "prioritized":
        return PrioritizedPlanner(wh, window)
    if kind == "independent":
        return IndependentPlanner(wh, window)
    raise ValueError(kind)


def resolve_moves(robots, prio_key):
    """Bir sonraki adım için hamleleri çarpışmasız hale getirir.

    Dönüş: (robot_id -> sonraki hücre, iptal edilen hamle sayısı olan id kümesi)
    Kurallar: iki robot aynı hücreye giremez (yerinde kalan kazanır, sonra öncelik);
    iki robot birbirinin hücresine geçemez (swap). Bir robot, o adımda hücresini
    terk eden robotun arkasından girebilir (takip).
    """
    byid = {r.id: r for r in robots}
    pos = {r.id: r.pos for r in robots}
    desired = {r.id: (r.plan[1] if len(r.plan) > 1 else r.pos) for r in robots}
    cancelled = set()
    changed = True
    while changed:
        changed = False
        occ = defaultdict(list)
        for rid, c in desired.items():
            occ[c].append(rid)
        for c, ids in occ.items():
            if len(ids) < 2:
                continue
            stayers = [i for i in ids if pos[i] == c]
            winner = stayers[0] if stayers else min(ids, key=lambda i: prio_key(byid[i]))
            for i in ids:
                if i != winner and desired[i] != pos[i]:
                    desired[i] = pos[i]
                    cancelled.add(i)
                    changed = True
        at = {p: i for i, p in pos.items()}
        for i, c in list(desired.items()):
            if c == pos[i]:
                continue
            j = at.get(c)
            if j is not None and j != i and desired[j] == pos[i]:
                desired[i] = pos[i]
                desired[j] = pos[j]
                cancelled.update((i, j))
                changed = True
    return desired, cancelled
