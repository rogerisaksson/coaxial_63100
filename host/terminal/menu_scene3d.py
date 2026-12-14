"""True 3D Braille vector-holotable engine for the front-page hardware topology showcase.

Projects a 3D Host PC/GPU, active NAT/EMU/SIM tier engine, branching RS485 buses, reduced
3D machines (including a reclining 3D humanoid tree), and graphical Coaxial 63100 board
medallions onto the 2x4 square-dot Braille matrix (`coaxial.graphics.raster`) with zero GC cycles.
"""
import math

from rich.text import Text

from coaxial.graphics.raster import BRAILLE, BRAILLE_BITS, DOTS_X, DOTS_Y

#: Humanoid RS485 bus names in top-to-bottom visual tree order around the reclining 3D robot.
ROBOT_TREE_BUSES: tuple[str, ...] = ('LA', 'LL', 'AX', 'RL', 'RA')

#: Compact 3D reclining humanoid skeleton from `machine.body.figure` proportions (metres).
#: Body axis lies along +X (feet left, head right), Y up off table, Z lateral (left -Z, right +Z).
_HUM_AX: tuple[tuple[tuple[float, float, float], tuple[float, float, float]], ...] = (
    ((0.02, 0.00, 0.00), (0.20, 0.02, 0.00)), ((0.20, 0.02, 0.00), (0.48, 0.05, 0.00)),
    ((0.48, 0.05, 0.00), (0.58, 0.07, 0.00)), ((0.44, 0.04, 0.20), (0.44, 0.04, -0.20)),
    ((0.00, 0.00, 0.14), (0.00, 0.00, -0.14)),
)
#: Left-side arm and leg chains (mirrored across Z for right side).
_ARM_CHAIN: tuple[tuple[float, float, float], ...] = (
    (0.44, 0.04, -0.20), (0.26, 0.02, -0.42), (0.02, 0.05, -0.50), (-0.08, 0.06, -0.54),
)
_LEG_CHAIN: tuple[tuple[float, float, float], ...] = (
    (0.00, 0.00, -0.14), (-0.38, 0.04, -0.22), (-0.76, 0.01, -0.24), (-0.86, 0.11, -0.26),
)


def _mirror_chain(chain: tuple[tuple[float, float, float], ...], sign: float,
                  ) -> tuple[tuple[tuple[float, float, float], tuple[float, float, float]], ...]:
    pts = tuple((x, y, z * sign) for x, y, z in chain)
    return tuple((pts[k], pts[k + 1]) for k in range(len(pts) - 1))


_HUM_PARTS: tuple[tuple[str, tuple[tuple[tuple[float, float, float], tuple[float, float, float]], ...]], ...] = (
    ('AX', _HUM_AX), ('LA', _mirror_chain(_ARM_CHAIN, 1.0)), ('RA', _mirror_chain(_ARM_CHAIN, -1.0)),
    ('LL', _mirror_chain(_LEG_CHAIN, 1.0)), ('RL', _mirror_chain(_LEG_CHAIN, -1.0)),
)
#: 3D bus attachment points aligned top-to-bottom (`LA, LL, AX, RL, RA`) for zero-crossing tree routing.
_HUM_ANCHORS: dict[str, tuple[float, float, float]] = {
    'LA': (0.26, 0.02, -0.42), 'LL': (-0.38, 0.04, -0.22), 'AX': (0.58, 0.07, 0.00),
    'RL': (-0.38, 0.04, 0.22), 'RA': (0.26, 0.02, 0.42), 'IN': (-0.42, 0.00, 0.00),
}


class View3D:
    """Precomputed 3D perspective camera transform for a local object frame."""

    __slots__ = ('cx', 'cy', 'scale', 'dist', 'cyaw', 'syaw', 'cpit', 'spit')

    def __init__(self, cx: float, cy: float, scale: float, yaw: float, pitch: float, dist: float = 5.5):
        self.cx, self.cy, self.scale, self.dist = cx, cy, scale, dist
        self.cyaw, self.syaw = math.cos(yaw), math.sin(yaw)
        self.cpit, self.spit = math.cos(pitch), math.sin(pitch)

    def project(self, x: float, y: float, z: float) -> tuple[float, float, float]:
        """Project 3D point `(x, y, z)` to `(px, py, tz)` on the square-dot Braille grid."""
        x1 = x * self.cyaw + z * self.syaw
        z1 = -x * self.syaw + z * self.cyaw
        y2 = y * self.cpit - z1 * self.spit
        z2 = y * self.spit + z1 * self.cpit
        denom = self.dist - z2
        w = self.dist / denom if denom > 0.35 else self.dist / 0.35
        return self.cx + x1 * self.scale * w, self.cy - y2 * self.scale * w, z2


class Braille3D:
    """Flat, cycle-free 2x4 square-dot Braille canvas with named theme styles and ASCII overlays."""

    __slots__ = ('w_cells', 'h_cells', 'w_px', 'h_px', 'bits', 'prio', 'sty', 'chars')

    def __init__(self, w_cells: int, h_cells: int):
        self.w_cells = max(16, int(w_cells))
        self.h_cells = max(5, int(h_cells))
        self.w_px = self.w_cells * DOTS_X
        self.h_px = self.h_cells * DOTS_Y
        n = self.w_cells * self.h_cells
        self.bits: list[int] = [0] * n
        self.prio: list[int] = [0] * n
        self.sty: list[str] = [''] * n
        self.chars: dict[int, tuple[str, str]] = {}

    def plot(self, x: float, y: float, style: str, priority: int) -> None:
        """Light one Braille sub-pixel at `(x, y)` and assign `style` when `priority` wins."""
        ix = int(math.floor(x + 0.5))
        iy = int(math.floor(y + 0.5))
        if 0 <= ix < self.w_px and 0 <= iy < self.h_px:
            idx = (iy // DOTS_Y) * self.w_cells + (ix // DOTS_X)
            self.bits[idx] |= BRAILLE_BITS[ix & 1][iy & 3]
            if priority >= self.prio[idx]:
                self.prio[idx] = priority
                self.sty[idx] = style

    def dot2(self, x: float, y: float, style: str, priority: int) -> None:
        """Light a 2x2 sub-pixel beacon at `(x, y)` for bright joints and packet pulses."""
        self.plot(x, y, style, priority)
        self.plot(x + 1.0, y, style, priority)
        self.plot(x, y + 1.0, style, priority)
        self.plot(x + 1.0, y + 1.0, style, priority)

    def line(self, x0: float, y0: float, x1: float, y1: float, style: str, priority: int,
             stride: int = 1) -> None:
        """Rasterize a straight Braille segment; `stride > 1` draws a dashed technical line."""
        dx, dy = x1 - x0, y1 - y0
        steps = max(1, int(math.hypot(dx, dy) + 0.5))
        inv = 1.0 / float(steps)
        for s in range(0, steps + 1, max(1, stride)):
            u = s * inv
            self.plot(x0 + dx * u, y0 + dy * u, style, priority)

    def circle(self, cx: float, cy: float, r: float, style: str, priority: int, segs: int = 20) -> None:
        """Rasterize a geometrically round Braille circle (dots are square on 2x4)."""
        if r <= 0.4:
            self.plot(cx, cy, style, priority)
            return
        prev_x, prev_y = cx + r, cy
        for k in range(1, segs + 1):
            a = k * (math.tau / float(segs))
            nx, ny = cx + r * math.cos(a), cy + r * math.sin(a)
            self.line(prev_x, prev_y, nx, ny, style, priority)
            prev_x, prev_y = nx, ny

    def line3(self, p0: tuple[float, float, float], p1: tuple[float, float, float],
              view: View3D, style: str, priority: int, stride: int = 1) -> None:
        """Project and rasterize a 3D line segment through `view`."""
        x0, y0, _z0 = view.project(*p0)
        x1, y1, _z1 = view.project(*p1)
        self.line(x0, y0, x1, y1, style, priority, stride=stride)

    def ring3(self, center: tuple[float, float, float],
              u: tuple[float, float, float], v: tuple[float, float, float],
              r: float, view: View3D, style: str, priority: int,
              segs: int = 24, spin: float = 0.0, spokes: int = 0) -> None:
        """Project a 3D circle spanned by orthogonal unit axes `u, v`, with optional spinning spokes."""
        cx, cy, cz = center
        ux, uy, uz = u
        vx, vy, vz = v
        pts: list[tuple[float, float]] = []
        for k in range(segs):
            a = spin + k * (math.tau / float(segs))
            ca, sa = math.cos(a) * r, math.sin(a) * r
            px, py, _pz = view.project(cx + ux * ca + vx * sa,
                                       cy + uy * ca + vy * sa,
                                       cz + uz * ca + vz * sa)
            pts.append((px, py))
        for k in range(segs):
            x0, y0 = pts[k]
            x1, y1 = pts[(k + 1) % segs]
            self.line(x0, y0, x1, y1, style, priority)
        if spokes > 0:
            ox, oy, _oz = view.project(cx, cy, cz)
            for k in range(spokes):
                a = spin + k * (math.tau / float(spokes))
                ca, sa = math.cos(a) * r, math.sin(a) * r
                px, py, _pz = view.project(cx + ux * ca + vx * sa,
                                           cy + uy * ca + vy * sa,
                                           cz + uz * ca + vz * sa)
                self.line(ox, oy, px, py, style, priority)

    def box3(self, center: tuple[float, float, float], hx: float, hy: float, hz: float,
             view: View3D, back_style: str, front_style: str, priority: int) -> None:
        """Draw a 3D wireframe box shading nearer edges brighter than far edges."""
        cx, cy, cz = center
        corners = [
            (cx + sx * hx, cy + sy * hy, cz + sz * hz)
            for sx in (-1.0, 1.0) for sy in (-1.0, 1.0) for sz in (-1.0, 1.0)
        ]
        proj = [view.project(*pt) for pt in corners]
        edges = ((0, 1), (2, 3), (4, 5), (6, 7),
                 (0, 2), (1, 3), (4, 6), (5, 7),
                 (0, 4), (1, 5), (2, 6), (3, 7))
        z_mid = sum(p[2] for p in proj) / 8.0
        for a, b in edges:
            xa, ya, za = proj[a]
            xb, yb, zb = proj[b]
            near = 0.5 * (za + zb) >= z_mid
            self.line(xa, ya, xb, yb, front_style if near else back_style,
                      priority + (1 if near else 0))

    def trace(self, pts: list[tuple[float, float]], wire_style: str, pulse_style: str,
              priority: int, now: float, phase_off: float = 0.0, active: bool = True) -> None:
        """Draw a multi-segment bus trace with a smooth animated packet pulse travelling along it."""
        if len(pts) < 2:
            return
        segs: list[tuple[float, float, float, float, float]] = []
        total = 0.0
        for k in range(len(pts) - 1):
            x0, y0 = pts[k]
            x1, y1 = pts[k + 1]
            length = math.hypot(x1 - x0, y1 - y0)
            self.line(x0, y0, x1, y1, wire_style, priority, stride=1 if active else 2)
            if length > 0.1:
                segs.append((x0, y0, x1, y1, length))
                total += length
        if not active or total <= 1.0:
            return
        travel = ((now * 0.65 + phase_off) % 1.0) * total
        acc = 0.0
        for x0, y0, x1, y1, length in segs:
            if acc + length >= travel:
                u = (travel - acc) / length
                px, py = x0 + (x1 - x0) * u, y0 + (y1 - y0) * u
                self.dot2(px - 0.4, py - 0.4, pulse_style, priority + 3)
                break
            acc += length

    def coaxial_node(self, cx: float, cy: float, r: float,
                     main_style: str, dim_style: str, pulse_style: str,
                     priority: int, now: float, idx: int = 0) -> None:
        """Draw a graphical circular Coaxial 63100/63020 PCB node medallion with live phase dot."""
        segs = 20 if r >= 3.5 else 14
        self.circle(cx, cy, r, main_style, priority, segs=segs)
        if r >= 4.2:
            # Large detailed single/dual-node medallion: inner stator ring + 3-phase coils + MCU core.
            self.circle(cx, cy, r * 0.52, dim_style, priority, segs=14)
            self.dot2(cx - 0.5, cy - 0.5, pulse_style, priority + 2)
            for k in range(3):
                a = now * 1.8 + idx * 1.1 + k * (math.tau / 3.0)
                self.line(cx + math.cos(a) * (r * 0.52), cy + math.sin(a) * (r * 0.52),
                          cx + math.cos(a) * (r * 0.94), cy + math.sin(a) * (r * 0.94),
                          pulse_style, priority + 1)
        else:
            # Compact Coaxial board medallion (quad / 20-node humanoid tree): ring + core + phase spark.
            self.plot(cx, cy, pulse_style, priority + 2)
            a = now * 2.4 + idx * 0.85
            self.plot(cx + math.cos(a) * r, cy + math.sin(a) * r, pulse_style, priority + 2)

    def stamp(self, col: int, row: int, text: str, style: str) -> None:
        """Overlay pure single-cell ASCII text onto cell `(col, row)`."""
        if not (0 <= row < self.h_cells):
            return
        base = row * self.w_cells
        for k, ch in enumerate(text):
            c = col + k
            if 0 <= c < self.w_cells:
                self.chars[base + c] = (ch, style)

    def render(self) -> list[Text]:
        """Convert the canvas into run-length-batched single-cell `rich.text.Text` rows."""
        rows: list[Text] = []
        w, bits, sty, chars = self.w_cells, self.bits, self.sty, self.chars
        for r in range(self.h_cells):
            base = r * w
            line = Text(no_wrap=True, overflow='crop')
            run_chars: list[str] = []
            run_style = ''
            for c in range(w):
                idx = base + c
                ov = chars.get(idx)
                if ov is not None:
                    ch, st = ov
                else:
                    b = bits[idx]
                    ch, st = (chr(BRAILLE + b), sty[idx]) if b else (' ', '')
                if st != run_style and run_chars:
                    line.append(''.join(run_chars), style=run_style)
                    run_chars = [ch]
                    run_style = st
                else:
                    run_chars.append(ch)
                    run_style = st
            if run_chars:
                line.append(''.join(run_chars), style=run_style)
            rows.append(line)
        return rows


def draw_reclining_humanoid(c: Braille3D, cx: float, cy: float, scale: float,
                            emu_buses: frozenset[str], now: float) -> dict[str, tuple[float, float]]:
    """Draw the reduced reclining 3D holographic humanoid coloured per RS485 bus; return bus anchor points."""
    # Elevated 58-deg isometric surgical-holotable camera so arms, torso, head, and legs read unmistakably.
    view = View3D(cx, cy, scale, yaw=-0.18 + 0.12 * math.sin(now * 0.45),
                  pitch=1.02 + 0.08 * math.cos(now * 0.35), dist=5.0)

    def b_sty(bus: str) -> tuple[str, str]:
        return ('node.emu', 'node.emu.pulse') if bus in emu_buses else ('node.sim', 'node.sim.pulse')

    # Head skull ring, ribcage ellipse, and pelvis ring in true 3D perspective.
    ax_s, _ax_p = b_sty('AX')
    c.ring3((0.68, 0.08, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.12, view, ax_s, 6, segs=18)
    c.ring3((0.32, 0.04, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), 0.17, view, ax_s, 5, segs=16)
    c.ring3((0.02, 0.00, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), 0.13, view, ax_s, 5, segs=14)
    # Torso side contour rails connecting ribcage to pelvis for sculpted gynoid waist.
    for sz in (1.0, -1.0):
        c.line3((0.44, 0.04, 0.19 * sz), (0.20, 0.02, 0.11 * sz), view, ax_s, 5)
        c.line3((0.20, 0.02, 0.11 * sz), (0.00, 0.00, 0.15 * sz), view, ax_s, 5)

    for bus, segs in _HUM_PARTS:
        s_main, s_pulse = b_sty(bus)
        for p0, p1 in segs:
            c.line3(p0, p1, view, s_main, 6)
            jx, jy, _jz = view.project(*p0)
            c.dot2(jx - 0.3, jy - 0.3, s_pulse, 7)

    return {bus: view.project(*pt)[:2] for bus, pt in _HUM_ANCHORS.items()}


def draw_quad_3d(c: Braille3D, cx: float, cy: float, scale: float,
                 main: str, dim: str, pulse: str, now: float) -> list[tuple[float, float]]:
    """Draw a 3D hovering X-frame quadcopter with 4 spinning rotor discs; return 4 rotor hub points."""
    view = View3D(cx, cy, scale, yaw=0.45 + now * 0.30, pitch=0.48, dist=5.5)
    c.box3((0.0, 0.0, 0.0), 0.22, 0.10, 0.22, view, dim, main, 5)
    arms = ((0.65, 0.02, 0.65), (-0.65, 0.02, 0.65), (-0.65, 0.02, -0.65), (0.65, 0.02, -0.65))
    hubs: list[tuple[float, float]] = []
    for k, tip in enumerate(arms):
        c.line3((0.0, 0.0, 0.0), tip, view, dim, 5)
        c.ring3((tip[0], tip[1] + 0.08, tip[2]), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0),
                0.34, view, main, 6, segs=16, spin=now * (6.0 if k % 2 == 0 else -6.0), spokes=2)
        hx, hy, _hz = view.project(*tip)
        c.plot(hx, hy, pulse, 7)
        hubs.append((hx, hy))
    return sorted(hubs, key=lambda pt: pt[1])


def draw_helicopter_3d(c: Braille3D, cx: float, cy: float, scale: float,
                       main: str, dim: str, pulse: str, now: float) -> tuple[float, float]:
    """Draw a 3D T-REX 700 helicopter with spinning main and tail rotors; return hub point."""
    view = View3D(cx, cy, scale, yaw=-0.35 + 0.25 * math.sin(now * 0.45), pitch=0.34, dist=5.5)
    # Canopy fuselage + twin skids + tail boom.
    c.box3((-0.18, -0.05, 0.0), 0.36, 0.20, 0.18, view, dim, main, 5)
    c.line3((0.18, 0.0, 0.0), (1.05, 0.04, 0.0), view, main, 6)
    for sz in (-0.22, 0.22):
        c.line3((-0.45, -0.40, sz), (0.25, -0.40, sz), view, dim, 4)
        c.line3((-0.25, -0.25, sz * 0.7), (-0.25, -0.40, sz), view, dim, 4)
        c.line3((0.05, -0.25, sz * 0.7), (0.05, -0.40, sz), view, dim, 4)
    # Main mast + spinning main rotor disc + vertical tail rotor disc.
    c.line3((-0.10, 0.15, 0.0), (-0.10, 0.46, 0.0), view, pulse, 6)
    c.ring3((-0.10, 0.46, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0),
            0.88, view, main, 6, segs=24, spin=now * 5.0, spokes=2)
    c.ring3((1.05, 0.06, 0.06), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
            0.22, view, pulse, 6, segs=14, spin=now * 7.0, spokes=2)
    return view.project(0.20, 0.0, 0.0)[:2]


def draw_ornithopter_3d(c: Braille3D, cx: float, cy: float, scale: float,
                        main: str, dim: str, pulse: str, now: float) -> list[tuple[float, float]]:
    """Draw a 3D 4-wing Dune ornithopter with live-flapping wings; return `[fore_pt, aft_pt]`."""
    view = View3D(cx, cy, scale, yaw=-0.42 + 0.18 * math.sin(now * 0.5), pitch=0.40, dist=5.5)
    c.box3((0.0, 0.0, 0.0), 0.62, 0.14, 0.16, view, dim, main, 5)
    c.line3((0.62, 0.0, 0.0), (0.98, 0.22, 0.24), view, dim, 5)
    c.line3((0.62, 0.0, 0.0), (0.98, 0.22, -0.24), view, dim, 5)
    flap_f = 0.34 * math.sin(now * 3.4)
    flap_a = 0.34 * math.sin(now * 3.4 + 1.1)
    for bx, flap in ((-0.20, flap_f), (0.14, flap_a)):
        for sz in (1.0, -1.0):
            root = (bx, 0.08, 0.14 * sz)
            tip = (bx + 0.16, 0.08 + flap, 0.96 * sz)
            trail = (bx + 0.30, 0.06 + flap * 0.85, 0.82 * sz)
            c.line3(root, tip, view, main, 6)
            c.line3(tip, trail, view, pulse, 6)
            c.line3(trail, (bx + 0.12, 0.05, 0.14 * sz), view, dim, 5)
    return [view.project(-0.18, 0.08, 0.16)[:2], view.project(0.16, 0.08, -0.16)[:2]]


def draw_aerobat_3d(c: Braille3D, cx: float, cy: float, scale: float,
                    main: str, dim: str, pulse: str, now: float) -> tuple[float, float]:
    """Draw a 3D gently banking aerobatic monoplane with spinning nose propeller; return hub point."""
    view = View3D(cx, cy, scale, yaw=-0.48 + 0.22 * math.sin(now * 0.5),
                  pitch=0.32 + 0.12 * math.cos(now * 0.6), dist=5.5)
    # Fuselage spine + swept mid-wing + tailplane + vertical fin.
    c.line3((-0.78, 0.0, 0.0), (0.86, 0.0, 0.0), view, main, 6)
    c.box3((-0.10, 0.02, 0.0), 0.38, 0.11, 0.11, view, dim, main, 5)
    for sz in (1.0, -1.0):
        c.line3((-0.26, 0.0, 0.08 * sz), (-0.10, 0.04, 0.95 * sz), view, main, 6)
        c.line3((-0.10, 0.04, 0.95 * sz), (0.12, 0.04, 0.90 * sz), view, main, 6)
        c.line3((0.12, 0.04, 0.90 * sz), (0.08, 0.0, 0.08 * sz), view, dim, 5)
        c.line3((0.64, 0.0, 0.04 * sz), (0.84, 0.02, 0.38 * sz), view, dim, 5)
        c.line3((0.84, 0.02, 0.38 * sz), (0.86, 0.0, 0.04 * sz), view, dim, 5)
    c.line3((0.62, 0.0, 0.0), (0.84, 0.32, 0.0), view, main, 6)
    c.line3((0.84, 0.32, 0.0), (0.86, 0.0, 0.0), view, dim, 5)
    c.ring3((-0.80, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0),
            0.34, view, pulse, 6, segs=16, spin=now * 7.0, spokes=2)
    return view.project(0.0, 0.0, 0.0)[:2]


def draw_board_3d(c: Braille3D, cx: float, cy: float, scale: float,
                  main: str, dim: str, pulse: str, now: float) -> tuple[float, float]:
    """Draw a 3D slowly turning Coaxial 63100 circular inverter PCB + BLDC outrunner bell."""
    view = View3D(cx, cy, scale, yaw=now * 0.45, pitch=0.46, dist=5.5)
    # Circular PCB slab (bottom + top rings) + central STM32H753 QFP + BLDC motor bell above.
    c.ring3((0.0, -0.18, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.78, view, dim, 5, segs=24)
    c.ring3((0.0, -0.06, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.78, view, main, 6, segs=24)
    c.box3((0.0, -0.02, 0.0), 0.24, 0.08, 0.24, view, dim, pulse, 6)
    c.ring3((0.0, 0.36, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0),
            0.52, view, 'value', 6, segs=20, spin=now * 3.5, spokes=3)
    c.ring3((0.0, 0.16, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.52, view, dim, 5, segs=20)
    return view.project(0.78, -0.06, 0.0)[:2]


def draw_atlas_3d(c: Braille3D, cx: float, cy: float, scale: float, now: float) -> tuple[float, float]:
    """Draw a 3D rotating 3-tier hexagonal architecture prism for SYSTEM ATLAS."""
    view = View3D(cx, cy, scale, yaw=now * 0.40, pitch=0.42, dist=5.5)
    layers = ((-0.45, 'frame.hud'), (0.0, 'name'), (0.45, 'value'))
    for y, sty in layers:
        c.ring3((0.0, y, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.62, view, sty, 5, segs=6)
    for k in range(6):
        a = k * (math.tau / 6.0)
        x, z = 0.62 * math.cos(a), 0.62 * math.sin(a)
        c.line3((x, -0.45, z), (x, 0.45, z), view, 'frame.hud', 4, stride=2)
    return view.project(0.62, 0.0, 0.0)[:2]
