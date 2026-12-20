"""Depo haritası: raflar, koridorlar, paketleme istasyonları, şarj ve park alanları.

Koordinatlar (x, y) tuple'larıdır; grid[y, x] ile indekslenir.

Yerleşim (28 x 17):
  x=0        : şarj istasyonları + park yerleri
  x=1,2      : sol ana koridor (2 şerit)
  x=3..24    : raf blokları; aralarında 1 şeritlik dar koridorlar
  x=25,26    : sağ ana koridor (2 şerit)
  x=27       : duvar + paketleme istasyonları (robot istasyonun önündeki hücrede teslim eder)
"""
from collections import deque
import numpy as np

FREE, SHELF, STATION, WALL = 0, 1, 2, 3


class Warehouse:
    W, H = 28, 17
    SHELF_ROWS = [(1, 2), (4, 5), (7, 8), (10, 11), (13, 14)]
    SHELF_COLS = [(4, 9), (11, 16), (18, 23)]
    STATION_ROWS = [3, 9, 15]

    def __init__(self, n_chargers: int = 3):
        W, H = self.W, self.H
        g = np.zeros((H, W), dtype=int)
        for y0, y1 in self.SHELF_ROWS:
            for x0, x1 in self.SHELF_COLS:
                g[y0:y1 + 1, x0:x1 + 1] = SHELF
        g[:, W - 1] = WALL
        self.stations = []
        for y in self.STATION_ROWS:
            g[y, W - 1] = STATION
            self.stations.append({"cell": (W - 1, y), "access": (W - 2, y)})
        self.grid = g

        self.free = {(x, y) for y in range(H) for x in range(W) if g[y, x] == FREE}
        self.nbrs = {}
        for (x, y) in self.free:
            cand = ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1))
            self.nbrs[(x, y)] = [c for c in cand if c in self.free]
        # A* için "bekle" hamlesi dahil komşu listesi
        self.nbrs_wait = {c: self.nbrs[c] + [c] for c in self.free}

        # Toplama noktaları: rafa bitişik koridor hücreleri (erişim hücresi, raf hücresi)
        pickups = []
        for (x, y) in self.free:
            for dy in (-1, 1):
                yy = y + dy
                if 0 <= yy < H and g[yy, x] == SHELF:
                    pickups.append(((x, y), (x, yy)))
        self.pickups = sorted(pickups)

        ys = np.linspace(2, H - 3, n_chargers).round().astype(int)
        self.chargers = [(0, int(y)) for y in ys]
        self.parking = [(0, y) for y in range(H) if (0, y) not in self.chargers]

        self._dist_cache = {}

    # ------------------------------------------------------------------ mesafe
    def dist_map(self, goal):
        """goal hücresine olan gerçek (engelli) en kısa yol mesafeleri - BFS, önbellekli."""
        d = self._dist_cache.get(goal)
        if d is not None:
            return d
        d = np.full((self.H, self.W), np.inf)
        d[goal[1], goal[0]] = 0
        q = deque([goal])
        while q:
            c = q.popleft()
            dc = d[c[1], c[0]] + 1
            for n in self.nbrs[c]:
                if d[n[1], n[0]] == np.inf:
                    d[n[1], n[0]] = dc
                    q.append(n)
        self._dist_cache[goal] = d
        return d

    def dist(self, a, b) -> float:
        return float(self.dist_map(b)[a[1], a[0]])

    def nearest_charger_dist(self, c) -> float:
        return min(self.dist(c, ch) for ch in self.chargers)
