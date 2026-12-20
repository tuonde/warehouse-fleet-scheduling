"""Canlı görselleştirme (matplotlib).

Sol: depo haritası, robotlar (renk = durum), planlanan yollar, bekleyen siparişler.
Sağ üst: robot bataryaları. Sağ alt: tamamlanan / bekleyen sipariş eğrisi ve olay günlüğü.
"""
import matplotlib
import matplotlib.pyplot as plt
from matplotlib import animation
from matplotlib.colors import ListedColormap
from matplotlib.patches import Circle, Rectangle

from .entities import RState
from .warehouse import FREE, SHELF, STATION, WALL

STATE_COLORS = {
    RState.IDLE: "#9aa5b1",
    RState.TO_PICKUP: "#2f7ed8",
    RState.PICKING: "#1b4f9c",
    RState.TO_DROPOFF: "#e8890c",
    RState.DROPPING: "#b5650a",
    RState.TO_CHARGER: "#2aa876",
    RState.CHARGING: "#13744f",
    RState.FAILED: "#d1242f",
    RState.DEAD: "#5c1a1a",
}
STATE_TR = {
    RState.IDLE: "boşta", RState.TO_PICKUP: "rafa gidiyor", RState.PICKING: "topluyor",
    RState.TO_DROPOFF: "yük taşıyor", RState.DROPPING: "teslim ediyor",
    RState.TO_CHARGER: "şarja gidiyor", RState.CHARGING: "şarjda",
    RState.FAILED: "arızalı", RState.DEAD: "batarya bitti",
}


class LiveView:
    def __init__(self, sim, steps_per_frame=1):
        self.sim = sim
        self.spf = steps_per_frame
        wh = sim.wh
        self.fig = plt.figure(figsize=(14, 7.2))
        gs = self.fig.add_gridspec(3, 2, width_ratios=[2.3, 1], height_ratios=[1, 1, 0.62],
                                   wspace=0.12, hspace=0.45, left=0.02, right=0.98, top=0.88, bottom=0.04)
        self.ax = self.fig.add_subplot(gs[:, 0])
        self.ax_bat = self.fig.add_subplot(gs[0, 1])
        self.ax_tp = self.fig.add_subplot(gs[1, 1])
        self.ax_txt = self.fig.add_subplot(gs[2, 1])
        self.ax_txt.axis("off")

        # statik harita
        cmap = ListedColormap(["#f4f1ea", "#8d6e53", "#0f6e6e", "#3b3b3b"])
        self.ax.imshow(wh.grid, cmap=cmap, vmin=0, vmax=3, origin="upper")
        for c in wh.chargers:
            self.ax.add_patch(Rectangle((c[0] - .5, c[1] - .5), 1, 1, color="#bfe8d4", zorder=1))
            self.ax.text(c[0], c[1], "⚡", ha="center", va="center", fontsize=9, zorder=2)
        for c in wh.parking:
            self.ax.add_patch(Rectangle((c[0] - .5, c[1] - .5), 1, 1, color="#dde6f0", zorder=1))
        for i, s in enumerate(wh.stations):
            self.ax.text(s["cell"][0], s["cell"][1], f"P{i+1}", ha="center", va="center",
                         color="white", fontsize=8, weight="bold", zorder=2)
        self.ax.set_xticks([]); self.ax.set_yticks([])
        self.ax.set_xlim(-.5, wh.W - .5); self.ax.set_ylim(wh.H - .5, -.5)
        handles = [plt.Line2D([], [], marker="o", ls="", color=c, label=STATE_TR[s], markersize=8)
                   for s, c in STATE_COLORS.items()]
        handles.append(plt.Line2D([], [], marker="o", ls="", mfc="white", mec="#d1242f", mew=2,
                                  label="şarj kuyruğunda", markersize=8))
        handles.append(plt.Line2D([], [], marker="s", ls="", color="#ffb347", label="bekleyen sipariş",
                                  markersize=8))
        self.ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.005), ncol=6,
                       fontsize=8, frameon=False)
        self.dyn = []
        cfg = sim.cfg
        self.title = self.fig.suptitle("", fontsize=12)
        self.subtitle = (f"atama: {cfg.allocator}  |  MAPF: {cfg.planner}  |  enerji: {cfg.energy_policy}"
                         f"  |  {cfg.n_robots} robot, {cfg.n_chargers} şarj istasyonu")

    def draw(self):
        sim = self.sim
        for a in self.dyn:
            a.remove()
        self.dyn = []
        ax = self.ax
        # bekleyen siparişler (raf üzerinde turuncu kare)
        for task in sim.pending:
            self.dyn.append(ax.add_patch(Rectangle((task.shelf[0] - .35, task.shelf[1] - .35), .7, .7,
                                                   color="#ffb347", ec="#a15c00", lw=.8, zorder=3)))
        for r in sim.robots:
            col = STATE_COLORS[r.state]
            if r.task is not None and r.state in (RState.TO_PICKUP, RState.PICKING):
                sh = r.task.shelf
                self.dyn.append(ax.add_patch(Rectangle((sh[0] - .35, sh[1] - .35), .7, .7,
                                                       color="#9cc3f0", ec=col, lw=1.2, zorder=3)))
            if len(r.plan) > 1:
                xs = [c[0] for c in r.plan[:12]]
                ys = [c[1] for c in r.plan[:12]]
                self.dyn += ax.plot(xs, ys, "-", color=col, lw=1.6, alpha=.55, zorder=4)
            ring = r.in_charge_queue
            self.dyn.append(ax.add_patch(Circle(r.pos, .42, color=col, ec="#d1242f" if ring else "black",
                                                lw=2.2 if ring else .8, zorder=5)))
            self.dyn.append(ax.text(r.pos[0], r.pos[1], str(r.id), ha="center", va="center",
                                    color="white", fontsize=7, weight="bold", zorder=6))
            # mini batarya çubuğu
            bcol = "#2aa876" if r.battery > 50 else ("#e8b10c" if r.battery > 25 else "#d1242f")
            self.dyn.append(ax.add_patch(Rectangle((r.pos[0] - .4, r.pos[1] - .62), .8 * r.battery / 100, .12,
                                                   color=bcol, zorder=6)))

        # batarya grafiği
        b = self.ax_bat
        b.clear()
        ids = [r.id for r in sim.robots]
        bats = [r.battery for r in sim.robots]
        b.bar(ids, bats, color=[STATE_COLORS[r.state] for r in sim.robots])
        b.axhline(sim.cfg.low_threshold(), color="#d1242f", ls="--", lw=1)
        b.set_ylim(0, 100); b.set_title("Robot bataryaları (%)  — kesikli çizgi: şarj eşiği", fontsize=9)
        b.set_xticks(ids); b.tick_params(labelsize=7)

        # verim grafiği
        h = sim.history
        p = self.ax_tp
        p.clear()
        p.plot(h["t"], h["done"], color="#2f7ed8", label="tamamlanan sipariş")
        p.plot(h["t"], h["pending"], color="#e8890c", label="bekleyen sipariş")
        p.set_title("Sipariş akışı", fontsize=9); p.tick_params(labelsize=7)
        p.set_xlabel("zaman adımı", fontsize=8)
        p.legend(fontsize=7, loc="upper left", frameon=False)
        s = sim.stats
        info = (f"arıza: {s['failures']}   yeniden atama: {s['reassignments']}   "
                f"batarya biten: {s['depletions']}\nçakışma beklemesi: {s['conflict_waits']}   "
                f"kilitlenme kaçışı: {s['escapes']}   çarpışma: {s['collisions']}")
        tx = self.ax_txt
        tx.clear(); tx.axis("off")
        tx.text(0.0, 1.0, info, transform=tx.transAxes, fontsize=8, va="top", family="monospace")
        ev = [f"t={t}: {m}" for t, m in sim.events[-4:]]
        tx.text(0.0, 0.55, "Son olaylar:\n" + ("\n".join(ev) if ev else "-"), transform=tx.transAxes,
                fontsize=7.5, va="top", color="#444")
        self.title.set_text(f"Depo Filo Simülasyonu — t = {sim.t}   |   tamamlanan: {len(sim.done)}   "
                            f"bekleyen: {len(sim.pending)}\n{self.subtitle}")

    def _frame(self, i):
        for _ in range(self.spf):
            self.sim.step()
        self.draw()
        return []

    def show(self, frames=None):
        frames = frames or self.sim.cfg.sim_steps // self.spf
        self.draw()
        self.anim = animation.FuncAnimation(self.fig, self._frame, frames=frames, interval=60,
                                            repeat=False, blit=False)
        plt.show()

    def save_gif(self, path, frames=300, fps=12, dpi=70):
        self.draw()
        anim = animation.FuncAnimation(self.fig, self._frame, frames=frames, blit=False)
        anim.save(path, writer=animation.PillowWriter(fps=fps), dpi=dpi)
        plt.close(self.fig)

    def save_png(self, path, dpi=110):
        self.draw()
        self.fig.savefig(path, dpi=dpi)
