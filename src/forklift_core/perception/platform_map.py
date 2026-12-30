"""A low platform on the map from looks at it from several places: what each look saw of its top and of the floor round it, put
together, and the rectangles that make it up, each with the sides nobody has seen yet.

One look (platform_outline.cells) says of 2 cm cells whether the camera saw the platform's top or the floor there. The truck's place
on the map is 1 to 3 cm and about 1 deg off from stand to stand, so a look is first moved onto what the others saw. No scipy."""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np

CELL_M = 0.02
HALF_M = 2.5  # of the map about the point the person touched
MOVED = (0.03, 0.03, math.radians(1.2))  # what a stand is off by, 1 sigma
MOVE_COST = 20.0  # cells that have to agree better for a move of 1 sigma: 3 cm across an edge of 0.8 m are 60, two looks from
# opposite ends share no edge along their way and leave the truck's own place as it is
STRIP_M = 0.04
PARTS, LEAST_STRIPS = 3, 3  # rectangles at most; strips in one at least
PART_COST = 0.35  # m of ends off their rectangle's, summed over the strips, that one more has to save
LEAST_CELLS = 100  # 0.04 m2
TOUCH_M = 0.10  # a finger on the map is off by
GAP_M = 0.20  # a side with so long a stretch nobody saw the end of is not seen: a step can hide there
CLEAR = 0.25  # of a cell on the top at most, for the floor that shows an end: the truck's camera draws a far edge as a slope of 0.3 m
EDGE_CELLS, EDGE_LEAST = 2, 20  # the floor so near a cell of the rim makes it an edge; so many of them give the heading
ROW_M = 0.12  # two pixel rows of the camera 2.3 m off, and a cell: farther apart nothing says that the top goes on
SIDES = {"back": 0, "left": 1, "front": 2, "right": 3}  # quarter turns from the yaw to where it faces
LOOSE_OUT_M = 0.06  # its middle past the rectangles
LOOSE_CELLS, LOOSE_M, CRUMBS = 12, 0.8, 3  # a piece of the top seen by itself, so near: the platform may go on to it
NEXT_M, HIDDEN_M = 0.10, 0.60  # the floor this near an end shows it, farther by what the platform hides behind it from the lens, at most so much


@dataclass(frozen=True)
class Part:
    x: float  # its middle on the map
    y: float
    yaw: float
    depth: float  # along the yaw
    width: float
    unseen: tuple  # of ("front", "back", "right", "left"), the front where its yaw comes in (platforms.js EDGES): a side nobody saw the floor beside


def _turned(x, y, w):
    c, s = math.cos(w), math.sin(w)
    return x * c - y * s, x * s + y * c


def _touching(m, seed):
    """The cells of ``m`` one can reach from ``seed`` (cells) through neighbours."""
    f = seed & m
    while True:
        g = f.copy()
        g[1:] |= f[:-1]
        g[:-1] |= f[1:]
        g[:, 1:] |= f[:, :-1]
        g[:, :-1] |= f[:, 1:]
        g &= m
        if (g == f).all():
            return f
        f = g


def _all_along(at, n, each, share=0.5):
    """Whether a side of ``n`` pieces of ``each`` m was seen at the pieces ``at``: ``share`` of it at least, with no stretch of GAP_M between."""
    return len(at) >= share * n and float(np.diff(np.concatenate(([-1.0], at, [n]))).max() - 1) * each < GAP_M


class PlatformMap:
    def __init__(self, at):
        self.at, self.n = (float(at[0]), float(at[1])), round(2 * HALF_M / CELL_M)
        self.on, self.seen = np.zeros((self.n, self.n)), np.zeros((self.n, self.n))
        self.moved = []  # what each look was moved by: m, m, rad about the truck
        self.eyes = []  # (x, y) of the lens on the map, and how much of its distance to an end is hidden behind it

    def _index(self, x, y):
        i = np.floor((x - self.at[0] + HALF_M) / CELL_M).astype(int)
        j = np.floor((y - self.at[1] + HALF_M) / CELL_M).astype(int)
        return i, j, (i >= 0) & (j >= 0) & (i < self.n) & (j < self.n)

    def add(self, cells, pose, lens, top, lens_high):
        """What platform_outline.cells gave, from the truck, its ``lens`` (x, y) in it; ``pose``: the truck's on the map, (x, y, rad)."""
        cells = np.asarray(cells, float).reshape(-1, 3)
        if not len(cells):
            return
        by = self._onto(cells, pose) if self.on.any() and (cells[:, 2] > 0.5).any() else (0.0, 0.0, 0.0)
        x, y = _turned(cells[:, 0], cells[:, 1], pose[2] + by[2])
        i, j, ok = self._index(x + pose[0] + by[0], y + pose[1] + by[1])
        np.add.at(self.on, (i[ok], j[ok]), cells[ok, 2])
        np.add.at(self.seen, (i[ok], j[ok]), 1.0)
        self.moved.append(by)
        lx, ly = _turned(lens[0], lens[1], pose[2] + by[2])
        self.eyes.append((lx + pose[0] + by[0], ly + pose[1] + by[1], 0.0 if not top or lens_high <= top else top / (lens_high - top)))

    def is_there(self, parts) -> bool:
        """Whether ``parts`` are what was touched: on it to within TOUCH_M, or the floor was seen there and they are the nearest."""
        for p in parts:
            u, v = _turned(self.at[0] - p.x, self.at[1] - p.y, -p.yaw)
            if abs(u) < p.depth / 2 + TOUCH_M and abs(v) < p.width / 2 + TOUCH_M:
                return True
        m, r = self.n // 2, round(TOUCH_M / CELL_M)
        near = np.s_[m - r:m + r, m - r:m + r]
        return bool(parts) and int((self.seen[near] > 0).sum()) >= 10 and not (self.on[near] > 0.5 * self.seen[near]).any()

    def _loose(self, top, one, floor):
        """[(cell of ``one``, the middle of it)] of the pieces of ``top`` near ``one`` with no floor seen between them; far off a top is
        seen in crumbs, those within CRUMBS cells of each other are one piece."""
        reach, got = round(LOOSE_M / CELL_M), []
        rim = np.argwhere(one & ~(np.roll(one, 1, 0) & np.roll(one, -1, 0) & np.roll(one, 1, 1) & np.roll(one, -1, 1)))
        lo, hi = np.maximum(rim.min(0) - reach, 0), rim.max(0) + reach + 1
        rest = np.zeros_like(top)
        rest[lo[0]:hi[0], lo[1]:hi[1]] = (top & ~one)[lo[0]:hi[0], lo[1]:hi[1]]
        wide = rest.copy()
        for _ in range(CRUMBS):
            w = wide.copy()
            w[1:] |= wide[:-1]
            w[:-1] |= wide[1:]
            w[:, 1:] |= wide[:, :-1]
            w[:, :-1] |= wide[:, 1:]
            wide = w
        while rest.any():
            seed = np.zeros_like(top)
            seed[tuple(np.argwhere(rest)[0])] = True
            c = np.argwhere(_touching(wide, seed) & rest)
            rest[c[:, 0], c[:, 1]] = False
            if len(c) < LOOSE_CELLS:
                continue
            d = ((rim[:, None, :] - c[None, :, :]) ** 2).sum(-1)
            a, b = (q[k] for q, k in zip((rim, c), np.unravel_index(int(d.argmin()), d.shape), strict=True))
            way = np.rint(np.linspace(a, b, 2 * int(math.dist(a, b)) + 2)).astype(int)
            if d.min() <= reach**2 and not floor[way[:, 0], way[:, 1]].any():
                got.append((a, np.rint(c.mean(0)).astype(int)))
        return got

    def _next(self, x, y, wx, wy):
        """How far past an end at (x, y), its outside along (wx, wy), the floor may begin to be seen."""
        far = 0.0
        for ex, ey, part in self.eyes:
            d = math.hypot(x - ex, y - ey)
            if (x - ex) * wx + (y - ey) * wy > 0.5 * d:
                far = max(far, part * d)
        return NEXT_M + min(far, HIDDEN_M)

    def _onto(self, cells, pose):
        """The move by which the look agrees best with what is there, a stand's own scatter counted against it."""
        had = self.seen > 0
        share = np.where(had, self.on / np.maximum(self.seen, 1.0), 0.0)

        def off(v):
            x, y = _turned(cells[:, 0], cells[:, 1], pose[2] + v[2])
            i, j, ok = self._index(x + pose[0] + v[0], y + pose[1] + v[1])
            both = had[i[ok], j[ok]]
            wrong = np.abs(share[i[ok], j[ok]] - cells[ok, 2])[both].sum() if both.any() else 0.0
            return wrong + MOVE_COST * sum((q / s) ** 2 for q, s in zip(v, MOVED, strict=True))

        v = np.zeros(3)
        least, step = off(v), np.array([0.03, 0.03, math.radians(1.0)])
        while step[0] > 2e-3:
            better = False
            for k in range(3):
                for sign in (1.0, -1.0):
                    new = v.copy()
                    new[k] += sign * step[k]
                    if (c := off(new)) < least - 1e-9:
                        v, least, better = new, c, True
            if not better:
                step /= 2
        return tuple(float(q) for q in v)

    def parts(self, near=None) -> list[Part]:
        """The rectangles of the platform nearest ``near`` (the point touched), [] where none is seen."""
        share = self.on / np.maximum(self.seen, 1.0)
        top, floor, clear = ((self.seen > 0) & q for q in (share > 0.5, share <= 0.5, share < CLEAR))
        between = np.zeros_like(top)  # two rows of the camera
        between[1:-1] = top[:-2] & top[2:]
        between[:, 1:-1] |= top[:, :-2] & top[:, 2:]
        top = top | between & ~floor
        near = self.at if near is None else near
        mid = (np.arange(self.n) + 0.5) * CELL_M - HALF_M
        gx, gy = np.meshgrid(mid + self.at[0], mid + self.at[1], indexing="ij")
        far, one = np.hypot(gx - near[0], gy - near[1]), None
        left = top.copy()
        while left.any():
            seed = np.zeros_like(top)
            seed[np.unravel_index(int(np.where(left, far, np.inf).argmin()), top.shape)] = True
            f = _touching(top, seed)
            left &= ~f
            if f.sum() >= LEAST_CELLS:
                one = f
                break
        if one is None:
            return []
        rim = one & ~(np.roll(one, 1, 0) & np.roll(one, -1, 0) & np.roll(one, 1, 1) & np.roll(one, -1, 1))
        beside = floor.copy()  # elsewhere the rim is where the picture ends, or a pallet stands
        for _ in range(EDGE_CELLS):
            beside[1:-1, 1:-1] |= beside[:-2, 1:-1] | beside[2:, 1:-1] | beside[1:-1, :-2] | beside[1:-1, 2:]
        if (rim & beside).sum() >= EDGE_LEAST:
            rim &= beside
        fits = [self._cut(gx, gy, one, floor, clear, w) for w in self._ways(gx[rim], gy[rim])]
        parts = min(fits, key=lambda q: q[0])[1]
        for a, b in self._loose(top, one, floor):  # a side towards such a piece is not its end yet
            ax, ay, bx, by = (float(g[tuple(q)]) for q in (a, b) for g in (gx, gy))

            def out(p, x, y):
                u, v = _turned(x - p.x, y - p.y, -p.yaw)
                return max((u - p.depth / 2, "back"), (-u - p.depth / 2, "front"), (v - p.width / 2, "left"), (-v - p.width / 2, "right"))
            if min(out(p, bx, by)[0] for p in parts) < LOOSE_OUT_M:  # a crumb of an edge that is drawn there already
                continue
            k = min(range(len(parts)), key=lambda k: out(parts[k], ax, ay)[0])
            side = out(parts[k], bx, by)[1]
            if side not in parts[k].unseen:
                parts[k] = replace(parts[k], unseen=(*parts[k].unseen, side))
        for side in SIDES:
            parts = [self._as_far(p, side, gx, gy, top, floor, clear) if side in p.unseen else p for p in parts]
        return parts

    def _as_far(self, p, side, gx, gy, top, floor, clear):
        """The part with a side nobody saw the end of moved out to where two thirds of its width of top were still seen: far off the camera's rows are ROW_M apart,
        and it ended at the first such gap, a board of 1.7 m after 0.94 to 1.10 m by chance where 1.3 m of it were in view. The sides beside
        what came to it are seen where the floor was seen there too: it may be narrower there, or wider."""
        w = p.yaw + SIDES[side] * math.pi / 2
        long, wide = (p.width, p.depth) if SIDES[side] % 2 else (p.depth, p.width)
        u, v = _turned(gx - p.x, gy - p.y, -w)
        u, n = u - long / 2, max(1, round(wide / (3 * STRIP_M)))
        here = (u > 0) & (u < LOOSE_M) & (np.abs(v) < wide / 2) & (top | floor)
        ahead, k, on = u[here], np.floor((v[here] / wide + 0.5) * n).astype(int), top[here]
        ends = np.zeros(n)
        for j in range(n):
            o = np.argsort(ahead[k == j])
            for q, is_top in zip(ahead[k == j][o], on[k == j][o], strict=True):
                if not is_top or q - ends[j] > ROW_M:
                    break
                ends[j] = q
        more, open_ = float(np.sort(ends)[n // 3]), []
        for turn in (1, -1):
            x, y = _turned(long / 2 + more / 2, turn * wide / 2, w)
            past = clear & (u > 0) & (u < more) & (turn * v > wide / 2) & (turn * v < wide / 2 + self._next(p.x + x, p.y + y, -turn * math.sin(w), turn * math.cos(w)))
            if more >= GAP_M and not _all_along(np.unique(np.floor(u[past] / STRIP_M)), more / STRIP_M, STRIP_M, 0.0):
                open_.append(next(q for q in SIDES if SIDES[q] == (SIDES[side] + turn) % 4))
        return replace(p, x=p.x + more / 2 * math.cos(w), y=p.y + more / 2 * math.sin(w), unseen=(*p.unseen, *(q for q in open_ if q not in p.unseen)),
                       **{"width" if SIDES[side] % 2 else "depth": long + more})

    @staticmethod
    def _ways(x, y):
        """The two headings its sides run along: there the rim lies in the fewest lines. Each cell counts as the square it is: by their
        middles alone the map's own rows are the straightest lines, and a board on its corner was cut into steps along them."""
        ox, oy = np.meshgrid(*2 * [(np.arange(4) - 1.5) * CELL_M / 4])
        x, y = np.add.outer(x - x.mean(), ox).ravel(), np.add.outer(y - y.mean(), oy).ravel()

        def lines(w):
            u, v = _turned(x, y, -w)
            return sum(float((np.histogram(q, np.arange(-3.0, 3.0, 0.025))[0] ** 2).sum()) for q in (u, v))
        w = max((math.radians(q) for q in np.arange(0.0, 90.0, 1.0)), key=lines)
        w = max((w + math.radians(q) for q in np.arange(-1.0, 1.01, 0.25)), key=lines)
        return w, w + math.pi / 2

    @staticmethod
    def _steps(ends, at, strip, u, v, one, floor, next_):
        """``at``, where one rectangle ends across and the next begins, moved from between two strips to where most of the cells
        between their ends are on the right side: by whole strips a step was drawn up to 7 cm off. Where the top ends, if the floor
        is seen no farther past that than the platform hides (``next_``), as at the other ends; else it stays: the truck keeps off what is drawn."""
        at = list(at)
        for k in range(1, len(at) - 1):
            (a0, _), (b0, _) = ends[k - 1]
            (a1, _), (b1, _) = ends[k]
            can = np.arange(at[k - 1] + strip, at[k + 1] - strip, strip / 8)
            wrong, n, rows, sides = np.zeros(len(can)), 0, 0.0, {}
            for low, high, first in ((min(b0, b1), max(b0, b1), b0 > b1), (min(a0, a1), max(a0, a1), a0 < a1)):
                q = (u > low + CELL_M) & (u < high - CELL_M) & (v > at[k - 1]) & (v < at[k + 1]) & (one | floor)
                if q.any():
                    sides[bool(first)] = (low + high) / 2
                    rows += (high - low) / CELL_M
                n += int(q.sum())
                wrong += ((v[q][:, None] < can) != (one[q] == first)[:, None]).sum(0)
            if n >= EDGE_LEAST:
                low, high = (float(f(can[wrong <= wrong.min() + rows / 2])) for f in (np.min, np.max))  # but for a stray cell in some rows
                (first, mid), *both = sides.items()
                if high - low <= 2 * CELL_M:
                    at[k] = (low + high) / 2
                elif not both and high - low <= next_(mid, low if first else high, 1 if first else -1, 1):
                    at[k] = low + CELL_M / 2 if first else high - CELL_M / 2
                else:
                    at[k] = min(max(at[k], low + CELL_M / 2), high - CELL_M / 2)
        return at

    def _cut(self, gx, gy, one, floor, clear, w):
        """(what it costs, the rectangles) with the strips along ``w``."""
        x0, y0 = float(gx[one].mean()), float(gy[one].mean())
        u, v = _turned(gx - x0, gy - y0, -w)
        across = v[one]
        lo, hi = np.percentile(across, 0.5) - CELL_M / 2, np.percentile(across, 99.5) + CELL_M / 2
        n = max(LEAST_STRIPS, round((hi - lo) / STRIP_M))
        strip = (hi - lo) / n
        which = np.floor((v - lo) / strip).astype(int)
        cw, sw = math.cos(w), math.sin(w)

        def next_(a, b, way, side=0):  # at (a, b) of the strips' frame, outwards along them or, ``side``, across
            x, y = _turned(a, b, w)
            return self._next(x0 + x, y0 + y, *((-sw * way, cw * way) if side else (cw * way, sw * way)))
        ends, known = np.zeros((n, 2)), np.zeros((n, 2), bool)
        for k in range(n):
            mine = which == k
            q = np.sort(u[mine & one])
            if not len(q):
                ends[k] = np.nan
                continue
            a, b = q[min(1, len(q) - 1)] - CELL_M / 2, q[-min(2, len(q))] + CELL_M / 2
            beyond = u[mine & clear]
            mid = lo + (k + 0.5) * strip
            ends[k] = a, b
            known[k] = ((beyond < a) & (beyond > a - next_(a, mid, -1))).sum() >= 2, ((beyond > b) & (beyond < b + next_(b, mid, 1))).sum() >= 2
        there = np.isfinite(ends[:, 0])
        for q in (0, 1):
            ends[:, q] = np.interp(np.arange(n), np.flatnonzero(there), ends[there, q])

        def part(i, j):
            got, cost = [], 0.0
            for q in (0, 1):
                e, ok = ends[i:j, q], known[i:j, q]
                if ok.sum() * 3 >= j - i:  # the ends seen say where it ends; the others are where the picture did
                    m = float(np.median(e[ok]))
                    cost += float(np.abs(e[ok] - m).sum())
                else:
                    m = float(e.min() if q == 0 else e.max())
                got.append((m, _all_along(np.flatnonzero(ok), j - i, strip)))
            return cost, got

        best = {(0, 0): (0.0, [])}
        table = {(i, j): part(i, j) for i in range(n) for j in range(i + LEAST_STRIPS, n + 1)}
        for m in range(1, PARTS + 1):
            for j in range(1, n + 1):
                can = [(best[m - 1, i][0] + table[i, j][0] + PART_COST, [*best[m - 1, i][1], (i, j)])
                       for i in range(j) if (m - 1, i) in best and (i, j) in table]
                if can:
                    best[m, j] = min(can, key=lambda q: q[0])
        cost, cuts = min((best[m, n] for m in range(1, PARTS + 1) if (m, n) in best), key=lambda q: q[0])
        parts, at = [], self._steps([table[q][1] for q in cuts], [lo + i * strip for i, _ in cuts] + [hi], strip, u, v, one, floor, next_)
        for (i, j), lo_, hi_ in zip(cuts, at, at[1:], strict=False):
            (a, a_seen), (b, b_seen) = table[i, j][1]
            along = (u > a) & (u < b) & (clear | one)  # the floor there, or another part of it
            beside = {"right": along & (v < lo_ - CELL_M) & (v > lo_ - next_((a + b) / 2, lo_, -1, 1)), "left": along & (v > hi_ + CELL_M) & (v < hi_ + next_((a + b) / 2, hi_, 1, 1))}
            seen = {"front": a_seen, "back": b_seen,
                    **{k: _all_along(np.unique(np.floor((u[q] - a) / STRIP_M)), (b - a) / STRIP_M, STRIP_M) for k, q in beside.items()}}
            px, py = _turned((a + b) / 2, (lo_ + hi_) / 2, w)
            parts.append(Part(*(float(q) for q in (x0 + px, y0 + py, math.remainder(w, 2 * math.pi), b - a, hi_ - lo_)), tuple(k for k in seen if not seen[k])))
        return cost, parts


__all__ = ["Part", "PlatformMap"]
