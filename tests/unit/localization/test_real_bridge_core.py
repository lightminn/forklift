"""PR 7c-1a (docs/design/2026-11-25-real-sources-pr7.md 6.1, 2): the real-mode bridge's frames and its state machine
without ROS -- one session, an instance per start or seed with the existing L4 start check (a /pose for start scans
1, 5, 6, 7; the map load; scans on the walls near the start), end states only before the deadline, one scan in
flight, cancel to void, messages of an earlier instance ignored, protocol violations ending the session."""

import math
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.localization import real_bridge_core, slam_link, slam_map
from forklift_core.localization import slam_real_link as rl
from forklift_core.localization.real_bridge_core import (
    EDGE_MIN_NORMAL_EIG,
    LOAD_S,
    RESEND_S,
    WARMUP_S,
    HIDDEN_MIN,
    BridgeCore,
    clear_fraction,
    ended_short,
    endpoints,
    karto_edge_band,
    matched_wall_normal_eig,
    start_check_fraction,
)

MS = 1_000_000
RES = 0.05


def room() -> slam_map.Grid:
    data = np.zeros((100, 100), np.int8)
    data[0, :] = data[-1, :] = data[:, 0] = data[:, -1] = 100
    data[40:60, 30] = 100  # a feature, so poses are not symmetric
    return slam_map.Grid(data, (0.0, 0.0, 0.0), RES)


GRID = room()
BUNDLE = SimpleNamespace(map_id="m1", grid=GRID)
A = (2.5, 2.5, 0.0)
B = (2.0, 2.2, 0.3)


def ranges_at(pose, beams=360):
    x, y, yaw = pose
    angles = yaw - math.pi + np.arange(beams) * (2 * math.pi / beams)
    steps = np.arange(0.05, 8.0, RES / 2)
    px = x + np.cos(angles)[:, None] * steps[None, :]
    py = y + np.sin(angles)[:, None] * steps[None, :]
    rows, cols, inside = GRID.cells_of(np.column_stack((px.ravel(), py.ravel())))
    occ = np.zeros(rows.shape, bool)
    occ[inside] = GRID.occupied()[rows[inside], cols[inside]]
    occ = occ.reshape(beams, len(steps))
    return np.where(occ.any(axis=1), steps[occ.argmax(axis=1)], np.inf).astype(np.float32)


def scan_at(sid, pose, stamp_ns):
    return slam_link.Scan(sid, stamp_ns / 1e9, (0.0, 0.0, 0.0), ranges_at(pose), -math.pi, 2 * math.pi / 360, 0.1,
                          8.0)


class IO:
    def __init__(self):
        self.frames, self.started, self.stopped, self.published = [], [], [], []
        self.ns = 1_000 * MS
        self.stop_ok = True

    def send(self, frame):
        self.frames.append(rl.decode(frame[4:]))

    def start_instance(self, k, pose):
        self.started.append((k, pose))

    def stop_instance(self, k):
        self.stopped.append(k)
        return self.stop_ok

    def publish(self, k, scan, stamp_ns):
        self.published.append((k, scan.scan_id, stamp_ns))

    def now_ns(self):
        return self.ns

    def states(self):
        return [(f.id, f.kind) for f in self.frames if isinstance(f, rl.State)]

    def replies(self):
        return [(f.scan_id, f.status) for f in self.frames if isinstance(f, slam_link.Reply)]


def hello(deadline_ms=21_000, start=A, map_id="m1"):
    return rl.Hello(7, map_id, 1, start, deadline_ms * MS)


def bootstrap(core, io, k, pose_given, pose_true=None, *, with_map=True, map_grid=GRID, sid0=0, scan_of=None):
    """Seven start scans of the scene at ``pose_true``; slam_toolbox answers 1, 5, 6, 7 at ``pose_given``.
    ``scan_of(sid, stamp_ns)``: the scans instead of ``GRID``'s at ``pose_true``."""
    pose_true = pose_given if pose_true is None else pose_true
    if with_map:
        core.on_map(k, map_grid)  # slam_toolbox shows the graph it read as soon as it is active, before any scan
    core.on_instance_ready(k)
    for i in range(1, 8):
        io.ns += 50 * MS
        scan = scan_at(sid0 + i, pose_true, io.ns) if scan_of is None else scan_of(sid0 + i, io.ns)
        core.on_frame(rl.RealScan(scan, io.ns))
        if i in (1, 5, 6, 7):
            core.on_pose(k, io.ns, pose_given)
        else:
            io.ns += int(WARMUP_S * 1e9)
            core.tick()


# --- frames -----------------------------------------------------------------------------------------------------------
def test_frames_round_trip():
    for obj, enc in ((hello(), rl.encode_hello), (rl.Seed(3, 2, B, (0.1, 0.0, 0.0), 40, 5 * MS), rl.encode_seed),
                     (rl.Cancel(3, "boot_changed"), rl.encode_cancel), (rl.State(3, "void", "boot"), rl.encode_state)):
        assert rl.decode(enc(obj)[4:]) == obj
    s = scan_at(4, A, 1_234_567_891)
    back = rl.decode(rl.encode_scan(s, 1_234_567_891)[4:])
    assert back.stamp_ns == 1_234_567_891 and back.scan.scan_id == 4 and np.array_equal(back.scan.ranges_m, s.ranges_m)


@pytest.mark.parametrize("body", [b'[]\n', b'{"type": "hello", "session_epoch": 1, "map_id": "m", "start_id": 1, '
                                  b'"start_pose": null, "deadline_ns": 1}\n',
                                  b'{"type": "hello", "session_epoch": 1.5, "map_id": "m", "start_id": 1, '
                                  b'"start_pose": [0, 0, 0], "deadline_ns": 1}\n',
                                  b'{"type": "seed", "seed_id": 1}\n', b'{"type": "nope"}\n', b'not json\n',
                                  b'{"type": "state", "id": 1, "kind": "maybe"}\n'])
def test_malformed_frames_are_refused(body):
    with pytest.raises(ValueError):
        rl.decode(body)


# --- the start check ---------------------------------------------------------------------------------------------------
def test_a_start_goes_seeding_ready_for_scans_and_ready():
    io = IO()
    core = BridgeCore(io, BUNDLE, (0.0, 0.0, 0.0, 0.0))
    core.on_frame(hello())
    assert io.started == [(1, A)] and io.states() == [(1, "seeding")]
    bootstrap(core, io, 1, A)
    assert io.states() == [(1, "seeding"), (1, "ready_for_scans"), (1, "ready")]
    assert [s for _, s in io.replies()] == ["processed", "skipped", "skipped", "skipped", "processed", "processed",
                                            "processed"]
    io.ns += 100 * MS
    core.on_frame(rl.RealScan(scan_at(8, A, io.ns), io.ns))
    core.on_pose(1, io.ns, A)
    last = [f for f in io.frames if isinstance(f, slam_link.Reply)][-1]
    assert last.status == "processed" and last.map_id == "m1"  # the map id rides on replies once ready


def test_scans_off_the_walls_are_not_localized_and_no_fault():
    io = IO()
    core = BridgeCore(io, BUNDLE, (0.0, 0.0, 0.0, 0.0))
    core.on_frame(hello())
    bootstrap(core, io, 1, A, pose_true=(1.2, 3.6, 1.0))  # slam answers at A, the scans were taken elsewhere
    assert io.states()[-1] == (1, "not_localized") and not core.closed


# --- the grid's +x / +y edge (Karto) ------------------------------------------------------------------------------------
def karto_room(*, far_walls=False, corridor=False) -> slam_map.Grid:
    """What slam_toolbox 2.8.5's Karto makes of a rectangular room: its grid is round(extent / res) cells from the
    nearest hit and a hit goes into cell round((x - min) / res), so the walls at the +x / +y extremes fall outside it --
    only the -x / -y walls (row 0, column 0) are in the 5 m x 5 m grid. ``far_walls``: TEST ONLY, walls at 4.9 m too
    (row and column 98), for a room whose -x / -y walls are the ones outside. ``corridor``: TEST ONLY, only the two
    walls along x (rows 0 and 98)."""
    data = np.zeros((100, 100), np.int8)
    if corridor:
        data[0, :] = data[98, :] = 100
        return slam_map.Grid(data, (0.0, 0.0, 0.0), RES)
    data[0, :] = data[:, 0] = 100
    if far_walls:
        data[98, :] = data[:, 98] = 100
    return slam_map.Grid(data, (0.0, 0.0, 0.0), RES)


def rect_scan_of(pose, x0, x1, y0, y1, noise_m=0.005, beams=360):
    """Scans from ``pose`` into the rectangle's walls with uniform range error +-``noise_m`` (Codex C3a round 19's
    counterexample: a rectangle, 5 cm cells, +-5 mm)."""
    def scan_of(sid, stamp_ns):
        x, y, yaw = pose
        a = yaw - math.pi + np.arange(beams) * (2 * math.pi / beams)
        c, s = np.cos(a), np.sin(a)
        best = np.full(beams, np.inf)
        with np.errstate(divide="ignore", invalid="ignore"):
            for p, d, edges in ((x, c, (x0, x1)), (y, s, (y0, y1))):
                for e in edges:
                    t = (e - p) / d
                    best = np.where((t > 0) & (t < best), t, best)
        r = best + np.random.default_rng(sid).uniform(-noise_m, noise_m, beams)
        return slam_link.Scan(sid, stamp_ns / 1e9, (0.0, 0.0, 0.0), r.astype(np.float32), -math.pi,
                              2 * math.pi / beams, 0.1, 8.0)
    return scan_of


def edge_start(x0, x1, y0, y1, *, far_walls=False, corridor=False, pose=A):
    io = IO()
    grid = karto_room(far_walls=far_walls, corridor=corridor)
    core = BridgeCore(io, SimpleNamespace(map_id="m1", grid=grid), (0.0, 0.0, 0.0, 0.0))
    core.on_frame(hello(start=pose))
    bootstrap(core, io, 1, pose, map_grid=grid, scan_of=rect_scan_of(pose, x0, x1, y0, y1))
    return io, core


def test_the_walls_karto_dropped_past_the_grid_s_x_y_edge_are_not_judged():
    """ws1 jobs 24085 / 24089 (C3a real stack): the far walls lie in the last rounding bucket, outside the grid; the
    shared score read about half the endpoints on walls. The start check leaves the endpoints of that bucket past the
    +x / +y edges unjudged (lead decision (a), 2026-12-04)."""
    shared = slam_map.endpoint_fraction(karto_room(), A, rect_scan_of(A, 0.02, 5.01, 0.02, 5.01)(1, 0).ranges_m,
                                        -math.pi, 2 * math.pi / 360, 0.1, 8.0)
    assert shared < 0.65  # the shared score is unchanged (sim L4)
    io, core = edge_start(0.02, 5.01, 0.02, 5.01)
    assert io.states()[-1] == (1, "ready"), io.frames[-1]


def test_a_wall_karto_dropped_from_inside_the_last_cell_is_not_judged_either():
    """Codex edge round 1 P2: Karto drops the hits of grid x in [w - 0.5, w + 0.5) cells (round), so a far wall at
    4.98 m of a 5 m grid is gone although it lies inside the last floor cell."""
    io, core = edge_start(0.02, 4.98, 0.02, 4.98)
    assert io.states()[-1] == (1, "ready"), io.frames[-1]


def test_endpoints_in_the_band_are_no_evidence_of_a_match():
    """Codex edge round 1 P1: the band's endpoints are left unjudged, not counted on a wall -- a scan whose other
    endpoints are on no wall (here walls at 1 m, inside the grid's free space) is not localized, and the band never
    takes more than half of the scan out of the score."""
    io, core = edge_start(1.0, 5.01, 1.0, 5.01)
    assert io.states()[-1] == (1, "not_localized") and not core.closed
    grid = karto_room(far_walls=True)
    # a forward fan of 360 beams from x = 4.0: 359 end at x = 5.01 (the +x band), one on the wall at 4.9 m -- the one
    # judged endpoint cannot carry the scan
    pose = (4.0, 2.5, 0.0)
    a0, inc = -0.3, 0.6 / 359
    r = 1.01 / np.cos(a0 + inc * np.arange(360))
    r[0] = 0.92 / math.cos(a0)
    frac = start_check_fraction(grid, pose, r, a0, inc, 0.1, 8.0)
    assert frac <= 1 / 180  # one hit: at most one over half the scan


@pytest.mark.parametrize("walls, kw", [((0.02, 5.01, -3.0, 5.01), {"pose": (0.34, 4.60, 0.0)}),  # one wall
                                       ((-3.0, 5.01, 0.02, 4.92), {"corridor": True})])  # two parallel walls
def test_the_band_needs_matched_walls_facing_two_ways(walls, kw):
    """Codex edge rounds 2-3 P1: the hits on one wall (the -y wall 3 m out of the map; at the round-2 counterexample's
    pose the band took 0.40 past 0.80) or on two parallel walls (a corridor: spread out, but blind along it) cannot
    tell a slide along them. The band is left out only when the matched map walls' normals span both directions
    (the smaller eigenvalue of their mean n n^T >= EDGE_MIN_NORMAL_EIG); otherwise the score is the shared one."""
    io, core = edge_start(*walls, **kw)
    assert io.states()[-1] == (1, "not_localized") and not core.closed
    pose = kw.get("pose", A)
    grid = karto_room(corridor=kw.get("corridor", False))
    ranges = rect_scan_of(pose, *walls)(5, 0).ranges_m
    shared = slam_map.endpoint_fraction(grid, pose, ranges, -math.pi, 2 * math.pi / 360, 0.1, 8.0)
    assert start_check_fraction(grid, pose, ranges, -math.pi, 2 * math.pi / 360, 0.1, 8.0) == pytest.approx(shared)


def boxes_before(ranges, *spans, at_m=0.8):
    """The scan with things ``at_m`` from the laser over ``spans`` of its beams."""
    out = np.array(ranges, float)
    for a, b in spans:
        out[a:b] = np.minimum(out[a:b], at_m)
    return out


HID = (-math.pi, 2 * math.pi / 360, 0.1, 8.0)


@pytest.mark.parametrize("hidden, ok", [((60, 170), True), ((60, 250), False)])
def test_a_new_box_before_the_walls_says_nothing_against_the_place(hidden, ok):
    """docs/plans/2026-12-27-start-check-hidden.md: 110 of 360 beams on a box the map does not know; with over half of them hidden
    too few are left to say, as before."""
    ranges = boxes_before(ranges_at(A), hidden)
    assert start_check_fraction(GRID, A, ranges, *HID) < slam_map.READY_MIN  # what refused the right place for good
    assert (clear_fraction(GRID, A, ranges, *HID) >= HIDDEN_MIN) is ok


def test_points_past_the_walls_are_still_misses():
    """0.6 m aside, half of the points end past a wall or before it: what is past it is not hidden."""
    ranges = ranges_at(A)
    wrong = (A[0] + 0.6, A[1] - 0.5, A[2])
    short = ended_short(GRID, wrong[:2], endpoints(wrong, ranges, *HID))
    assert 0.2 < short.mean() < 0.8
    assert clear_fraction(GRID, wrong, ranges, *HID) < HIDDEN_MIN


@pytest.mark.parametrize("known, box, end", [(True, (60, 170), "ready"), (False, (60, 170), "not_localized"),
                                             (True, (60, 250), "not_localized")])
def test_with_walls_hidden_a_start_is_taken_where_it_is_known_otherwise_too(known, box, end):
    """Else the person says so once: their declaration's seed is known by their word."""
    io = IO()
    core = BridgeCore(io, BUNDLE, (0.0, 0.0, 0.0, 0.0))

    def scan_of(sid, ns):
        return slam_link.Scan(sid, ns / 1e9, (0.0, 0.0, 0.0), boxes_before(ranges_at(A), box), *HID)
    core.on_frame(rl.decode(rl.encode_hello(replace(hello(), known=known))[4:]))
    bootstrap(core, io, 1, A, scan_of=scan_of)
    assert io.states()[-1] == (1, end)
    hidden = box == (60, 170)
    if end != "ready":
        assert (rl.WALLS_HIDDEN in io.frames[-1].reason) is hidden
        io.ns += 50 * MS
        core.on_frame(rl.Seed(2, 1, A, (0.0, 0.0, 0.0), 1, io.ns + 21_000 * MS))
        bootstrap(core, io, 2, A, sid0=10, scan_of=scan_of)
        assert io.states()[-1] == (2, "ready" if hidden else "not_localized")


def eig_of(grid, *runs):
    """``matched_wall_normal_eig`` over runs of endpoints in beam order, every endpoint a hit."""
    points = np.vstack(runs)
    return matched_wall_normal_eig(grid, points, np.ones(len(points), bool))


def run(x0, y0, x1, y1, n):
    return np.column_stack((np.linspace(x0, x1, n), np.linspace(y0, y1, n)))


def test_a_few_normals_do_not_speak_for_every_hit():
    """Codex edge round 4 P1: 138 hits on a wall too sparse for a normal and a few hits on walls facing two ways -- the
    mean is over every hit, so the few do not make the walls face both directions."""
    data = np.zeros((100, 100), np.int8)
    data[::6, 0] = 100  # the -x wall, one cell in six: no normal from its neighbourhood
    data[50, 38:47] = 100  # a short wall along x
    data[58:67, 70] = 100  # a short wall along y
    grid = slam_map.Grid(data, (0.0, 0.0, 0.0), RES)
    sparse = run(0.01, 0.0, 0.01, 4.9, 138)
    along_x, along_y = run(2.0, 2.51, 2.2, 2.51, 5), run(3.51, 3.0, 3.51, 3.2, 5)
    assert eig_of(grid, along_x, along_y) >= 0.25  # alone they face both ways (each run's two ends have no normal)
    assert eig_of(grid, sparse, along_x, along_y) < EDGE_MIN_NORMAL_EIG


def test_thick_walls_give_no_normal_where_their_cells_fill_the_window():
    """Codex edge round 4 P1: a neighbourhood full of occupied cells has no least-spread direction; only a linear one
    (smaller / larger eigenvalue <= EDGE_NORMAL_LINEAR) gives a normal. Two parallel walls of different thickness stay
    one-way."""
    data = np.zeros((100, 100), np.int8)
    data[0:5, :] = 100  # 25 cm thick
    data[96:99, :] = 100  # 15 cm thick
    grid = slam_map.Grid(data, (0.0, 0.0, 0.0), RES)
    # hits inside the thick wall (row 2: its window is all occupied) and on the thin one (row 97)
    assert eig_of(grid, run(0.15, 0.12, 4.85, 0.12, 100), run(0.15, 4.87, 4.85, 4.87, 100)) < EDGE_MIN_NORMAL_EIG


def stub_grid() -> slam_map.Grid:
    """A thin wall along y ending at row 10 (column 50: its end cell's window is linear, normal x) and a thin wall
    along x (row 97, normal y)."""
    data = np.zeros((100, 100), np.int8)
    data[0:11, 50] = 100
    data[97, :] = 100
    return slam_map.Grid(data, (0.0, 0.0, 0.0), RES)


def test_a_map_normal_must_agree_with_the_surface_the_scan_saw():
    """Codex edge round 5 P1: at a wall's end the occupied cells can be linear across the face the beams hit (here a
    wall along y, normal x, while the scan runs along x past its end cell). A map normal counts only within 30 degrees
    of the scan's own surface normal there (fitted to the consecutive endpoints)."""
    grid = stub_grid()
    lead_in = run(2.35, 0.50, 2.47, 0.50, 20)  # along x, in free cells (no normal)
    on_end = run(2.48, 0.50, 2.52, 0.50, 15)  # in the wall's end cell (row 10, column 50: centre (2.50, 0.50))
    thin = run(2.0, 4.87, 2.7, 4.87, 15)
    assert eig_of(grid, lead_in, on_end, thin) < EDGE_MIN_NORMAL_EIG
    with pytest.MonkeyPatch.context() as mp:  # 91 degrees: any direction -- the end cell's normal comes back
        mp.setattr(real_bridge_core, "EDGE_SURFACE_DEG", 91.0)
        assert eig_of(grid, lead_in, on_end, thin) >= EDGE_MIN_NORMAL_EIG
    # a lone endpoint has no surface to compare with: no normal
    assert eig_of(grid, np.array([[3.53, 4.87]]), np.array([[2.50, 0.50]])) == 0.0


def test_the_scan_surface_is_fitted_over_a_span_longer_than_the_range_error():
    """Codex edge round 6 P1: a dense scan close to a wall (1440 beams, 0.10 m minimum range) puts its neighbouring
    endpoints a millimetre or two apart, so +-5 mm of range error turns the chord through them any way -- the end
    cell's normal across the face passed again. The scan's surface is the line fitted to the consecutive endpoints
    within EDGE_SURFACE_HALF_M of the hit, only where they span EDGE_SURFACE_SPAN_M and lie along a line."""
    grid = stub_grid()
    lead_in = run(2.35, 0.50, 2.47, 0.50, 20)
    on_end = run(2.4801, 0.50, 2.5199, 0.50, 97)  # 0.4 mm apart in the end cell, +-5 mm across the face
    on_end[:, 1] += np.random.default_rng(6).uniform(-0.005, 0.005, len(on_end))
    thin = run(2.0, 4.87, 2.5, 4.87, 50)
    assert eig_of(grid, lead_in, on_end, thin) < EDGE_MIN_NORMAL_EIG  # the chord of fbd22a23 gave 0.287


@pytest.mark.parametrize("x", [4.98, 4.96])  # in the band; just inside it (Codex edge round 8)
def test_hits_matched_only_through_the_dilation_give_no_direction(x):
    """Codex edge rounds 7-8 P1: an endpoint that is a hit only because the occupied cells are dilated by one (its own
    cell free) gave a map normal the walls it matched did not show, and the band was then left out -- in the band and
    just inside it alike. Such an endpoint still counts as a hit but gives no normal: here the -y wall's hits alone
    face one way."""
    data = np.zeros((100, 100), np.int8)
    data[0, :] = 100  # the -y wall
    data[:, 98] = 100  # a wall along y, one cell inside the +x edge
    grid = slam_map.Grid(data, (0.0, 0.0, 0.0), RES)
    on_minus_y = run(1.0, 0.01, 3.0, 0.01, 40)
    beside = run(x, 1.0, x, 3.0, 40)  # column 99, free: a hit through column 98's dilation
    points = np.vstack((on_minus_y, beside))
    hits = np.ones(len(points), bool)
    assert matched_wall_normal_eig(grid, points, hits) < EDGE_MIN_NORMAL_EIG
    on_column = run(4.91, 1.0, 4.91, 3.0, 40)  # on column 98 itself: its normal counts
    assert matched_wall_normal_eig(grid, np.vstack((on_minus_y, on_column)), hits) >= EDGE_MIN_NORMAL_EIG


def test_a_hit_s_own_cell_is_the_one_karto_put_it_in():
    """Codex edge round 9 P2: Karto puts a hit into cell round((x - origin) / resolution) -- the cells are centred on
    origin + i * resolution -- so walls 3 cm in from the origin are stored in row / column 1, while floor() reads the
    free cell 0. The own-cell test for a wall normal rounds as Karto does: at the exact pose the room is ready."""
    data = np.zeros((100, 100), np.int8)
    data[1, :] = data[:, 1] = 100  # walls at 3 cm, as Karto stores them
    grid = slam_map.Grid(data, (0.0, 0.0, 0.0), RES)
    ranges = rect_scan_of(A, 0.03, 5.01, 0.03, 5.01)(5, 0).ranges_m
    assert start_check_fraction(grid, A, ranges, -math.pi, 2 * math.pi / 360, 0.1, 8.0) >= 0.8
    io = IO()
    core = BridgeCore(io, SimpleNamespace(map_id="m1", grid=grid), (0.0, 0.0, 0.0, 0.0))
    core.on_frame(hello(start=A))
    bootstrap(core, io, 1, A, map_grid=grid, scan_of=rect_scan_of(A, 0.03, 5.01, 0.03, 5.01))
    assert io.states()[-1] == (1, "ready"), io.frames[-1]


def test_the_band_stops_at_the_other_axis_minus_edges():
    """Codex edge round 1 P2: Karto's dropped bucket is grid x in [w - 0.5, w + 0.5) cells; grid-local (5.01, -0.03)
    and (-0.03, 5.01) are past a -x / -y edge, which Karto keeps -- not band. Also with a yawed origin."""
    for yaw in (0.0, 0.5):
        grid = slam_map.Grid(karto_room().data, (1.0, -2.0, yaw), RES)
        c, s = math.cos(yaw), math.sin(yaw)
        local = np.array([(5.01, 2.5), (4.98, 2.5), (2.5, 5.01), (5.04, 2.5), (4.96, 2.5), (5.01, -0.03),
                          (-0.03, 5.01), (5.01, 5.01), (5.03, 5.03)])
        world = np.column_stack((1.0 + c * local[:, 0] - s * local[:, 1], -2.0 + s * local[:, 0] + c * local[:, 1]))
        assert karto_edge_band(grid, world).tolist() == [True, True, True, False, False, False, False, True, False]


@pytest.mark.parametrize("walls, far", [((0.02, 5.5, 0.02, 5.5), False),     # an open door / an object outside the map
                                        ((0.02, 5.08, 0.02, 5.08), False),   # more than one cell past the edge
                                        ((-0.03, 4.92, -0.03, 4.92), True)])  # past -x / -y, which Karto keeps
def test_endpoints_further_out_or_past_the_other_edges_are_not_walls(walls, far):
    """실차-전체-파이프라인 (2026-12-04): only the one-cell band past +x / +y counts, so ends beyond it -- an open door,
    an object outside the map -- or past the -x / -y edges do not make ready."""
    io, core = edge_start(*walls, far_walls=far)
    assert io.states()[-1] == (1, "not_localized") and not core.closed


def started(deadline_ms=21_000):
    io = IO()
    core = BridgeCore(io, BUNDLE, (0.0, 0.0, 0.0, 0.0))
    core.on_frame(hello(deadline_ms=deadline_ms))
    return io, core


def wait(core, io, seconds):
    for _ in range(int(round(seconds / 0.05))):
        io.ns += 50 * MS
        core.tick()


def test_no_scan_goes_in_before_the_loaded_graph_was_seen():
    """slam_toolbox shows a /map before any scan only of a graph it read (ws1 31873): the scans wait for it."""
    io, core = started()
    core.on_instance_ready(1)
    assert io.states() == [(1, "seeding")] and core.wants_map(1)
    wait(core, io, LOAD_S - 0.5)
    assert io.states() == [(1, "seeding")] and io.stopped == []
    core.on_map(1, GRID)
    assert io.states()[-1] == (1, "ready_for_scans") and not core.wants_map(1)


def test_a_graph_not_loaded_is_loaded_once_more_and_then_goes_on():
    io, core = started()
    core.on_instance_ready(1)
    wait(core, io, LOAD_S + 0.1)
    assert io.stopped == [1] and io.started == [(1, A), (2, A)] and not core.closed
    core.on_map(1, GRID)  # the first instance's: nothing
    assert core.wants_map(2)
    bootstrap(core, io, 2, A)
    assert io.states() == [(1, "seeding"), (1, "ready_for_scans"), (1, "ready")]
    assert core.failures[-1]["k"] == 1 and slam_map.NOT_LOADED in core.failures[-1]["why"]


def test_a_graph_not_loaded_twice_is_a_fault():
    io, core = started()
    core.on_instance_ready(1)
    wait(core, io, LOAD_S + 0.1)
    core.on_instance_ready(2)
    wait(core, io, LOAD_S + 0.1)
    assert core.closed and io.states()[-1] == (1, "fault") and len(io.started) == 2
    assert io.frames[-1].reason.startswith(slam_map.NOT_LOADED) and "0.000" in io.frames[-1].reason


def test_an_empty_map_is_no_loaded_graph():
    io, core = started()
    core.on_map(1, slam_map.Grid(np.zeros((100, 100), np.int8), (0.0, 0.0, 0.0), RES))
    core.on_instance_ready(1)
    assert io.states() == [(1, "seeding")]
    wait(core, io, LOAD_S + 0.1)
    assert io.stopped == [1]


def test_a_retry_that_does_not_stop_is_a_fault_and_a_cancel_voids_a_loading_seed():
    io, core = started()
    io.stop_ok = False
    core.on_instance_ready(1)
    wait(core, io, LOAD_S + 0.1)
    assert core.closed and "stopped" in io.frames[-1].reason
    io, core = ready_core()
    core.on_frame(rl.Seed(5, 2, B, (0.0, 0.0, 0.0), 1, io.ns + 20_000 * MS))
    core.on_instance_ready(2)
    core.on_frame(rl.Cancel(5, "boot_changed"))
    assert io.states()[-1] == (5, "void")
    wait(core, io, 2 * LOAD_S)
    assert not core.closed and len(io.started) == 2


def loading_seed(deadline_ms=20_000):
    io, core = ready_core()
    core.on_frame(rl.Seed(5, 2, B, (0.0, 0.0, 0.0), 1, io.ns + deadline_ms * MS))
    core.on_instance_ready(2)
    return io, core


def test_a_cancel_that_came_while_the_instance_was_stopped_is_taken_before_the_next_one_starts():
    """Codex: stopping takes up to a few seconds; a cancel read only after another start waits for two stops."""
    io, core = loading_seed()
    io.ns += int((LOAD_S + 0.1) * 1e9)
    core.tick()
    assert io.stopped == [1, 2] and len(io.started) == 2
    core.on_frame(rl.Cancel(5, "deadline"))  # the socket is read before the next tick
    assert io.states()[-1] == (5, "void") and io.stopped == [1, 2]
    core.tick()
    assert len(io.started) == 2 and not core.closed


def test_a_late_map_of_the_stopped_instance_is_not_the_next_ones():
    """Codex round 2: a callback that waited for the lock while its instance was stopped."""
    io, core = loading_seed()
    io.ns += int((LOAD_S + 0.1) * 1e9)
    core.tick()
    assert not core.wants_map(2)
    core.on_map(2, GRID)
    core.tick()
    assert len(io.started) == 3 and core.k == 3
    core.on_instance_ready(3)
    core.tick()
    assert core.cur["phase"] == "loading"  # no scan before its own map
    core.on_map(3, GRID)
    core.tick()
    assert core.cur["phase"] == "bootstrap"


def test_a_deadline_passed_while_the_instance_was_stopped_starts_no_other():
    io, core = loading_seed(deadline_ms=4_000)
    io.ns += int((LOAD_S + 0.1) * 1e9)
    core.tick()
    io.ns += 1_000 * MS
    core.tick()
    assert len(io.started) == 2 and core.cur["phase"] == "expired" and not core.closed
    core.on_frame(rl.Cancel(5, "deadline"))
    assert io.states()[-1] == (5, "void")


def test_a_seed_between_the_two_loads_is_a_protocol_fault():
    io, core = loading_seed()
    io.ns += int((LOAD_S + 0.1) * 1e9)
    core.tick()
    core.on_frame(rl.Seed(6, 3, A, (0.0, 0.0, 0.0), 1, io.ns + 20_000 * MS))
    assert core.closed


def test_no_load_is_tried_again_past_the_deadline():
    io, core = started(deadline_ms=2_000)
    core.on_instance_ready(1)
    wait(core, io, LOAD_S + 0.1)
    assert core.cur["phase"] == "expired" and len(io.started) == 1 and io.states() == [(1, "seeding")]


def test_a_loaded_graph_that_shows_less_of_the_survey_goes_on_and_says_how_much():
    data = GRID.data.copy()
    data[0, :40] = 0
    thin = slam_map.Grid(data, GRID.origin, RES)
    io, core = started()
    bootstrap(core, io, 1, A, map_grid=thin)
    share = slam_map.map_coverage(GRID, thin)
    assert io.states()[-1] == (1, "ready") and share < slam_map.MAP_LOADED_MIN
    assert f"{share:.3f}" in io.frames[-1].reason
    io, core = ready_core()
    assert next(f for f in io.frames if isinstance(f, rl.State) and f.kind == "ready").reason is None


def test_no_end_state_past_the_deadline():
    io = IO()
    core = BridgeCore(io, BUNDLE, (0.0, 0.0, 0.0, 0.0))
    core.on_frame(hello(deadline_ms=1_100))  # the seven scans take longer
    bootstrap(core, io, 1, A)
    assert io.states() == [(1, "seeding"), (1, "ready_for_scans")] and not core.closed


@pytest.mark.parametrize("first, second", [
    (lambda: hello(map_id="other"), None),
    (hello, hello),
    (lambda: rl.Seed(2, 1, B, (0.0, 0.0, 0.0), 1, 9 * 10**12), None),
])
def test_session_rules(first, second):
    io = IO()
    core = BridgeCore(io, BUNDLE, (0.0, 0.0, 0.0, 0.0))
    core.on_frame(first())
    if second is not None:
        core.on_frame(second())
    assert io.states()[-1][1] == "fault" and core.closed


# --- seeds, cancels, stale instances ------------------------------------------------------------------------------------
def ready_core():
    io = IO()
    core = BridgeCore(io, BUNDLE, (0.0, 0.0, 0.0, 0.0))
    core.on_frame(hello())
    bootstrap(core, io, 1, A)
    return io, core


def test_a_seed_stops_the_instance_and_starts_the_next_at_its_pose():
    io, core = ready_core()
    core.on_frame(rl.Seed(5, 2, B, (0.0, 0.0, 0.0), 1, io.ns + 20_000 * MS))
    assert io.stopped == [1] and io.started[-1] == (2, B) and io.states()[-1] == (5, "seeding")
    core.on_pose(1, io.ns, A)  # the old instance's late message
    core.on_map(1, GRID)
    assert not core.closed and core.counts["stale_instance"] == 1 and core.counts["late_maps"] == 1
    bootstrap(core, io, 2, B, sid0=100)
    assert io.states()[-1] == (5, "ready")


def test_a_seed_during_a_start_or_with_a_scan_in_flight_is_a_protocol_fault():
    io = IO()
    core = BridgeCore(io, BUNDLE, (0.0, 0.0, 0.0, 0.0))
    core.on_frame(hello())
    core.on_frame(rl.Seed(5, 2, B, (0.0, 0.0, 0.0), 1, 9 * 10**12))
    assert core.closed
    io, core = ready_core()
    io.ns += MS
    core.on_frame(rl.RealScan(scan_at(50, A, io.ns), io.ns))
    core.on_frame(rl.Seed(5, 2, B, (0.0, 0.0, 0.0), 1, 9 * 10**12))
    assert core.closed


def test_a_cancel_with_a_scan_in_flight_voids_the_seed_and_late_messages_change_nothing():
    """Start scan 5 sent, cancelled before its /pose: void, the slot free, the late /pose only counted."""
    io, core = ready_core()
    core.on_frame(rl.Seed(5, 2, B, (0.0, 0.0, 0.0), 1, io.ns + 20_000 * MS))
    core.on_map(2, GRID)
    core.on_instance_ready(2)
    for i in range(1, 6):
        io.ns += 50 * MS
        core.on_frame(rl.RealScan(scan_at(100 + i, B, io.ns), io.ns))
        if i == 1:
            core.on_pose(2, io.ns, B)
        elif i < 5:
            io.ns += int(WARMUP_S * 1e9)
            core.tick()
    core.on_frame(rl.Cancel(5, "boot_changed"))
    assert io.stopped == [1, 2] and io.states()[-1] == (5, "void") and core.awaited is None
    core.on_pose(2, io.ns, B)
    assert not core.closed and core.counts["stale_instance"] == 1
    core.on_frame(rl.Seed(6, 3, A, (0.0, 0.0, 0.0), 2, io.ns + 20_000 * MS))  # the next seed proceeds
    assert io.started[-1] == (3, A) and io.states()[-1] == (6, "seeding")


def test_a_cancel_of_a_ready_seed_still_voids_it():
    io, core = ready_core()
    core.on_frame(rl.Seed(5, 2, B, (0.0, 0.0, 0.0), 1, io.ns + 20_000 * MS))
    bootstrap(core, io, 2, B, sid0=100)
    core.on_frame(rl.Cancel(5, "moved"))
    assert io.states()[-1] == (5, "void") and io.stopped == [1, 2]


@pytest.mark.parametrize("cancel", [rl.Cancel(9, "x"), rl.Cancel(1, "x")])
def test_a_cancel_of_anything_but_the_current_seed_is_a_protocol_fault(cancel):
    io, core = ready_core()
    core.on_frame(cancel)
    assert core.closed


def test_a_stray_pose_of_the_current_instance_is_a_protocol_fault():
    io, core = ready_core()
    io.ns += MS
    core.on_frame(rl.RealScan(scan_at(50, A, io.ns), io.ns))
    core.on_pose(1, io.ns - 1, A)
    assert core.closed and io.states()[-1][1] == "fault"


def unanswered(core, io, sid=8):
    io.ns += 50 * MS
    stamp = io.ns
    core.on_frame(rl.RealScan(scan_at(sid, A, stamp), stamp))
    io.ns += int(RESEND_S * 1e9)
    core.tick()
    return stamp


def test_a_scan_slam_toolbox_dropped_is_sent_once_more_and_answered():
    """Mock day ws1 29871 (2026-12-17): slam_toolbox's message filter dropped one scan of 5243 and never answered it."""
    io, core = ready_core()
    n = len(io.published)
    io.ns += 50 * MS
    stamp = io.ns
    core.on_frame(rl.RealScan(scan_at(8, A, stamp), stamp))
    io.ns += int(RESEND_S * 1e9) - MS
    core.tick()
    assert len(io.published) == n + 1  # not before its time
    io.ns += MS
    core.tick()
    io.ns += 5_000 * MS
    core.tick()
    assert io.published[n:] == [(1, 8, stamp)] * 2 and core.counts["resent"] == 1  # once, the same stamp
    core.on_pose(1, stamp, A)
    assert io.replies()[-1] == (8, "processed") and not core.closed


def test_both_answers_of_a_scan_sent_twice_are_one_reply():
    """The first answer was only late: the second one comes with no scan, or the next one, in flight."""
    io, core = ready_core()
    stamp = unanswered(core, io)
    core.on_pose(1, stamp, A)
    n, correction = len(io.replies()), core.correction
    core.on_pose(1, stamp, B)
    io.ns += 50 * MS
    later = io.ns
    core.on_frame(rl.RealScan(scan_at(9, A, later), later))
    core.on_pose(1, stamp, B)
    assert len(io.replies()) == n and core.correction == correction and not core.closed
    assert core.counts["repeated_poses"] == 2
    core.on_pose(1, later, A)
    assert io.replies()[-1] == (9, "processed")


def test_a_second_answer_after_the_next_scan_was_sent_twice_too_is_no_fault():
    """A slow slam_toolbox answers late, and the next scan waits behind the second sending of this one."""
    io, core = ready_core()
    first = unanswered(core, io)
    core.on_pose(1, first, A)
    second = unanswered(core, io, sid=9)
    core.on_pose(1, first, A)
    core.on_pose(1, second, A)
    core.on_pose(1, second, A)
    assert not core.closed and io.replies()[-1] == (9, "processed") and core.counts["repeated_poses"] == 2


def test_a_start_scan_is_never_sent_twice():
    """slam_toolbox's own count of a new process's scans decides what it drops (2-4)."""
    io = IO()
    core = BridgeCore(io, BUNDLE, (0.0, 0.0, 0.0, 0.0))
    core.on_frame(hello())
    core.on_map(1, GRID)
    core.on_instance_ready(1)
    stamp = unanswered(core, io, sid=1)
    assert io.published == [(1, 1, stamp)]


def test_scan_order_rules():
    io = IO()
    core = BridgeCore(io, BUNDLE, (0.0, 0.0, 0.0, 0.0))
    core.on_frame(hello())
    core.on_frame(rl.RealScan(scan_at(1, A, io.ns), io.ns))  # before ready_for_scans
    assert core.closed
    io, core = ready_core()
    core.on_frame(rl.RealScan(scan_at(50, A, io.ns), io.ns))  # not after the last stamp
    assert core.closed


def test_a_stop_that_does_not_complete_and_a_failed_instance_are_faults():
    io, core = ready_core()
    io.stop_ok = False
    core.on_frame(rl.Seed(5, 2, B, (0.0, 0.0, 0.0), 1, io.ns + 20_000 * MS))
    assert core.closed and "stopped" in io.frames[-1].reason
    io = IO()
    core = BridgeCore(io, BUNDLE, (0.0, 0.0, 0.0, 0.0))
    core.on_frame(hello(deadline_ms=2_000))
    core.on_instance_failed(1, "lifecycle configure failed")
    io.ns = 3_000 * MS
    core.tick()  # no end state of its own: the executor's deadline ends it (round 3 P2-1)
    assert not core.closed and core.cur["phase"] == "failed" and "lifecycle" in core.failures[-1]["why"]


# --- Codex 7c-1a round 1 ----------------------------------------------------------------------------------------------
def test_the_deadline_is_read_again_after_the_map_check(monkeypatch):
    """P2-2: the check starts 1 ms before the deadline and ends 1 ms after it -- no ready."""
    import forklift_core.localization.real_bridge_core as core_mod

    io = IO()
    core = BridgeCore(io, BUNDLE, (0.0, 0.0, 0.0, 0.0))
    core.on_frame(hello())
    real = core_mod.slam_map.localized

    def slow(*a):
        io.ns = core.cur["deadline_ns"] + MS
        return real(*a)

    monkeypatch.setattr(core_mod.slam_map, "localized", slow)
    bootstrap(core, io, 1, A)
    assert io.states()[-1] == (1, "ready_for_scans") and core.cur["phase"] == "expired"


def test_a_seed_after_an_expired_start_check_is_refused_but_its_cancel_voids_it():
    io, core = ready_core()
    core.on_frame(rl.Seed(5, 2, B, (0.0, 0.0, 0.0), 1, io.ns + 2_000 * MS))
    core.on_map(2, GRID)
    core.on_instance_ready(2)
    io.ns += 3_000 * MS
    for i in range(1, 8):
        io.ns += 50 * MS
        core.on_frame(rl.RealScan(scan_at(200 + i, B, io.ns), io.ns))
        if i in (1, 5, 6, 7):
            core.on_pose(2, io.ns, B)
        else:
            io.ns += int(WARMUP_S * 1e9)
            core.tick()
    assert core.cur["phase"] == "expired"
    core.on_frame(rl.Cancel(5, "deadline"))
    assert io.states()[-1] == (5, "void")
    io2, core2 = ready_core()
    core2.on_frame(rl.Seed(5, 2, B, (0.0, 0.0, 0.0), 1, io2.ns - 1))  # already past
    core2.on_instance_ready(2)
    bootstrap(core2, io2, 2, B, sid0=300)
    core2.on_frame(rl.Seed(6, 3, A, (0.0, 0.0, 0.0), 1, io2.ns + 20_000 * MS))
    assert core2.closed


def test_wants_map_until_adopted():
    io = IO()
    core = BridgeCore(io, BUNDLE, (0.0, 0.0, 0.0, 0.0))
    core.on_frame(hello())
    assert core.wants_map(1)
    bootstrap(core, io, 1, A)
    assert not core.wants_map(1) and not core.wants_map(2)


# --- Codex 7c-1a round 2 ----------------------------------------------------------------------------------------------
def test_a_bring_up_failure_waits_for_a_cancel_until_the_deadline():
    """P2-2: a lifecycle failure at 20.15 s of a seed whose cancel was decided at 19.9 s: the cancel still voids it."""
    io, core = ready_core()
    core.on_frame(rl.Seed(5, 2, B, (0.0, 0.0, 0.0), 1, io.ns + 20_000 * MS))
    io.ns += 20_150 * MS
    core.on_instance_failed(2, "lifecycle get timed out")
    assert not core.closed
    core.on_frame(rl.Cancel(5, "boot_changed"))
    assert io.states()[-1] == (5, "void")


def test_a_bring_up_failure_never_ends_the_start_on_its_own():
    """Round 3 P2-1: failure at 20.15 s, a tick at 20.16 s, the cancel decided at 19.9 s lands at 20.4 s -- void."""
    io, core = ready_core()
    core.on_frame(rl.Seed(5, 2, B, (0.0, 0.0, 0.0), 1, io.ns + 20_000 * MS))
    t0 = io.ns
    io.ns = t0 + 20_150 * MS
    core.on_instance_failed(2, "lifecycle get timed out")
    io.ns = t0 + 20_160 * MS
    core.tick()
    assert not core.closed and core.failures[-1]["why"] == "lifecycle get timed out"
    io.ns = t0 + 20_400 * MS
    core.on_frame(rl.Cancel(5, "boot_changed"))
    assert io.states()[-1] == (5, "void")


def test_a_string_pose_is_no_pose():
    body = (b'{"type": "hello", "session_epoch": 1, "map_id": "m", "start_id": 1, "start_pose": "123", '
            b'"deadline_ns": 1}\n')
    with pytest.raises(ValueError):
        rl.decode(body)


# --- one calibration (plan 2.3, unlock U2b) -----------------------------------------------------------------------------
LASER = (0.0, 0.0, 0.25, 0.0)  # in the plane of the scene's casts (the L4 check reads the laser pose)


def test_a_hello_with_the_bridges_laser_gets_laser_checked_on_every_ready():
    io = IO()
    core = BridgeCore(io, BUNDLE, LASER)
    sent = (-0.0005, 0.0004, 0.2509, math.radians(0.09))  # within 1 mm / 0.1 deg
    core.on_frame(rl.Hello(7, "m1", 1, A, 21_000 * MS, sent))
    bootstrap(core, io, 1, A)
    ready = [f for f in io.frames if isinstance(f, rl.State) and f.kind == "ready"]
    assert ready and ready[-1].laser_checked == rl.laser_digest(sent)
    assert all(f.laser_checked is None for f in io.frames if isinstance(f, rl.State) and f.kind != "ready")
    core.on_frame(rl.Seed(5, 2, B, (0.0, 0.0, 0.0), 1, io.ns + 20_000 * MS))
    bootstrap(core, io, 2, B, sid0=100)
    last = [f for f in io.frames if isinstance(f, rl.State)][-1]
    assert (last.id, last.kind, last.laser_checked) == (5, "ready", rl.laser_digest(sent))


@pytest.mark.parametrize("sent", [(0.0011, 0.0, 0.25, 0.0), (0.0, -0.0011, 0.25, 0.0), (0.0, 0.0, 0.2489, 0.0),
                                  (0.0, 0.0, 0.25, math.radians(0.11)), (0.0, 0.0, 0.25, math.tau + 0.01)])
def test_a_hello_with_another_laser_is_a_fault(sent):
    io = IO()
    core = BridgeCore(io, BUNDLE, LASER)
    core.on_frame(rl.Hello(7, "m1", 1, A, 21_000 * MS, sent))
    assert core.closed and io.started == []
    [st] = [f for f in io.frames if isinstance(f, rl.State)]
    assert st.kind == "fault" and st.reason.startswith("laser_mismatch")


def test_a_full_turn_of_yaw_is_the_same_laser():
    io = IO()
    core = BridgeCore(io, BUNDLE, LASER)
    core.on_frame(rl.Hello(7, "m1", 1, A, 21_000 * MS, (0.0, 0.0, 0.25, math.tau)))
    assert not core.closed


def test_a_hello_without_the_field_asks_nothing_and_gets_no_laser_checked():
    """The HIL and observe runs' hello: no comparison, no laser_checked (their executors require none)."""
    io = IO()
    core = BridgeCore(io, BUNDLE, LASER)
    core.on_frame(hello())
    bootstrap(core, io, 1, A)
    assert io.states()[-1] == (1, "ready")
    assert all(f.laser_checked is None for f in io.frames if isinstance(f, rl.State))


def test_the_laser_fields_round_trip_and_malformed_ones_are_refused():
    h = rl.Hello(7, "m1", 1, A, 5, (-0.34, 0.0, 0.25, 0.1))
    assert rl.decode(rl.encode_hello(h)[4:]) == h
    st = rl.State(1, "ready", None, "a" * 64)
    assert rl.decode(rl.encode_state(st)[4:]) == st
    for body in (b'{"type": "hello", "session_epoch": 1, "map_id": "m", "start_id": 1, "start_pose": [0, 0, 0], '
                 b'"deadline_ns": 1, "base_from_laser": [0, 0, 0]}\n',
                 b'{"type": "hello", "session_epoch": 1, "map_id": "m", "start_id": 1, "start_pose": [0, 0, 0], '
                 b'"deadline_ns": 1, "base_from_laser": [0, 0, 0, "x"]}\n',
                 b'{"type": "state", "id": 1, "kind": "ready", "laser_checked": "short"}\n',
                 b'{"type": "state", "id": 1, "kind": "ready", "laser_checked": 5}\n'):
        with pytest.raises(ValueError):
            rl.decode(body)
