"""The 3D engine, stage by stage, against exact expectations."""
import math
import sys

from coaxial.draw import orientation
from coaxial.draw.orientation import _qmul
from coaxial.graphics import engine, raster, shading
from tools.render.oracle import DISTANCE, cube, oracle

from render_approach_kit import (
    test_approach, test_backdrop_cache, test_fan_lines, test_ladder,
    test_nothing_on_the_board, test_scroll, test_the_alphabet,
    test_the_approach_at_its_edges, test_the_gynoid,
)
from render_halftone_kit import (
    test_key_light, test_steady, test_the_crew_paints_one_pose_behind,
    test_the_face_is_a_halftone, test_the_face_is_held_while_the_pose_holds,
    test_triad,
)
from render_outline_kit import (
    test_ink_never_leans_below_the_floor, test_outline,
    test_the_art_stops_at_its_disc, test_the_edge_is_the_rasters_silhouette,
    test_the_outline_holds_together,
)
from render_stereo_kit import (
    test_stereotypes, test_the_decimate_keeps_the_bore,
    test_the_preload_is_adopted,
)

WIDTH, HEIGHT = 100, 50


class Report:
    def __init__(self):
        self.passed = self.failed = 0

    def check(self, name, ok, detail=''):
        self.passed += bool(ok)
        self.failed += (not ok)
        print('  %s  %-58s %s' % ('PASS' if ok else 'FAIL', name, detail))


def quat_pose(rx, ry, rz, order='xyz'):
    """The same rotation through quaternions - the independent path."""
    def turn(axis, deg):
        h = math.radians(deg) / 2.0
        s = math.sin(h)
        return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(h))

    parts = {'x': turn((1, 0, 0), rx), 'y': turn((0, 1, 0), ry),
             'z': turn((0, 0, 1), rz)}
    q = (0.0, 0.0, 0.0, 1.0)
    for name in order:
        q = _qmul(q, parts[name])
    return orientation.matrix(q)


def spin(m, v):
    return tuple(m[3 * r] * v[0] + m[3 * r + 1] * v[1]
                 + m[3 * r + 2] * v[2] for r in range(3))


def near(a, b, tol=1e-9):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def test_pose(report):
    m = engine.pose(90, 0, 0)
    report.check('pose: Rx90 takes Y to Z', near(spin(m, (0, 1, 0)),
                                                 (0, 0, 1)))
    m = engine.pose(0, 0, 90)
    report.check('pose: Rz90 takes X to Y', near(spin(m, (1, 0, 0)),
                                                 (0, 1, 0)))
    a = engine.pose(90, 0, 90, 'xyz')
    b = engine.pose(90, 0, 90, 'zyx')
    report.check('pose: order matters', not near(a, b, 1e-6))
    for rot in ((45, 45, 45), (30, 0, 120), (75, 20, 130)):
        want = quat_pose(*rot)
        got = engine.pose(*rot)
        report.check('pose: x%dy%dz%d matches the quaternion path' % rot,
                     near(got, want, 1e-9))


def test_camera(report):
    cam = engine.camera(WIDTH, HEIGHT, 1.0, distance=DISTANCE)
    eye = (1, 0, 0, 0, 1, 0, 0, 0, 1)
    x, y, _w = engine.project(cam, eye, (0, 0, 0))
    report.check('camera: origin projects to centre',
                 abs(x - cam['cx']) < 1e-9 and abs(y - cam['cy']) < 1e-9)
    x1, _y, _w = engine.project(cam, eye, (0.5, 0, 0))
    report.check('camera: +X projects right', x1 > cam['cx'])
    _x, y1, _w = engine.project(cam, eye, (0, 0.5, 0))
    report.check('camera: +Y projects up', y1 < cam['cy'])
    double = engine.camera(WIDTH, HEIGHT, 1.0, distance=DISTANCE,
                           zoom=2.0)
    x2, _y, _w = engine.project(double, eye, (0.5, 0, 0))
    report.check('camera: zoom 2 doubles the offset',
                 abs((x2 - cam['cx']) - 2 * (x1 - cam['cx'])) < 1e-9)
    # Far camera approaches orthographic: symmetric points project
    # symmetrically.
    far = engine.camera(WIDTH, HEIGHT, 1.0, distance=60.0)
    ax, _y, _w = engine.project(far, eye, (0.5, 0, 0.5))
    bx, _y, _w = engine.project(far, eye, (-0.5, 0, -0.5))
    lop = abs((ax - far['cx']) + (bx - far['cx']))
    report.check('camera: D=60 is near-orthographic',
                 lop < 0.02 * abs(ax - far['cx']),
                 'asymmetri %.4f' % lop)


def interior(rows, x, y):
    me = rows[y][x]
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        nx, ny = x + dx, y + dy
        if 0 <= ny < len(rows) and 0 <= nx < len(rows[0]) \
                and rows[ny][nx] != me:
            return False
    return True


def test_shade_units(report):
    cam = {'width': 1, 'height': 1, 'distance': DISTANCE, 'scale': 10.0,
           'cx': 0.5, 'cy': 0.5}
    eye = (1, 0, 0, 0, 1, 0, 0, 0, 1)

    def one(tz, top=0, sun=0, art=None, shadow=None, step=0.0,
            pivot=2.0, slope=1.0, floor=0.55):
        depth = [1.0 / (DISTANCE - tz)]
        return engine.shade(depth, bytearray([top]), bytearray([sun]),
                            cam, eye, pivot, slope, floor, art=art,
                            shadow=shadow, shadow_step=step)[0]

    report.check('shade: tz 0 is the near class', one(0.0) == 2)
    report.check('shade: tz -1 is the far class', one(-1.0) == 1)
    report.check('shade: the floor holds bare geometry at "."',
                 one(-3.0) == 1)
    report.check('shade: floor 0 lets geometry go blank',
                 one(-3.0, floor=0.0) == 0)
    art = (['.'], 1, 1, [[2]])
    report.check('shade: art ink 2 rides the base',
                 one(0.0, top=1, art=art) == 2)
    art = (['.'], 1, 1, [[1]])
    report.check('shade: art ink 1 steps one down',
                 one(0.0, top=1, art=art) == 1)
    art = (['.'], 1, 1, [[0]])
    report.check('shade: art blank opens the cell',
                 one(0.0, top=1, art=art) == 0)

    # One cell of the dot raster, 2 wide by 4 tall: five subsamples hit, the
    # nearest (0.9) sits at lane 1 row 3 with top set and sun clear, and the
    # reached mask is those five dots' braille bits.
    depth2 = [0.5, 0.0,
              0.7, 0.0,
              0.0, 0.6,
              0.8, 0.9]
    top2 = bytearray([0, 0, 0, 0, 0, 0, 0, 1])
    sun2 = bytearray([1, 1, 1, 1, 1, 1, 1, 0])
    fdepth, ftop, fsun, cover, reached = engine.fold(depth2, top2, sun2,
                                                     1, 1)
    hit = (raster.BRAILLE_BITS[0][0] | raster.BRAILLE_BITS[0][1]
           | raster.BRAILLE_BITS[1][2] | raster.BRAILLE_BITS[0][3]
           | raster.BRAILLE_BITS[1][3])
    report.check('fold: nearest subsample, its flags, 5/8 coverage and '
                 'the reached dots as braille bits',
                 (fdepth, bytes(ftop), bytes(fsun), cover, bytes(reached))
                 == ([0.9], b'\x01', b'\x00', [0.625], bytes([hit])))
    fine = engine.fine(engine.camera(10, 5, 1.0))
    report.check('fine: the dot camera is 2x4 the cells, square samples',
                 (fine['width'], fine['height'], fine['aspect'],
                  fine['scale'] / engine.camera(10, 5, 1.0)['scale'])
                 == (20, 20, 1.0, 2.0))
    always = ([9.0], 1, 1.0, (1, 0, 0), (0, 1, 0), (0, 0, 1))
    report.check('shade: a shadowed art cell steps down',
                 one(0.0, top=1, sun=1, art=(['.'], 1, 1, [[2]]),
                     shadow=always, step=1.0) == 1)
    report.check('shade: no sun flag, no shadow test',
                 one(0.0, top=1, sun=0, art=(['.'], 1, 1, [[2]]),
                     shadow=always, step=1.0) == 2)


def test_chain(report):
    solid, half = cube()
    reach = math.sqrt(sum(h * h for h in half))
    pivot, slope, floor = (shading.PIVOT, shading.SLOPE,
                           shading.FLOOR)
    for rot in ((0, 0, 0), (45, 45, 45), (30, 0, 0), (0, 60, 25),
                (75, 20, 130), (10, 80, 200)):
        cam = engine.camera(WIDTH, HEIGHT, reach, distance=DISTANCE)
        m = engine.pose(*rot)
        depth, top, sun = engine.raster(solid, m, cam)
        got = engine.shade(depth, top, sun, cam, m, pivot, slope, floor)
        want = oracle(m, cam, half, pivot, slope, floor)
        hit = miss = 0
        for y in range(HEIGHT):
            for x in range(WIDTH):
                if not interior(want, x, y):
                    continue
                same = got[y * WIDTH + x] == want[y][x]
                hit += same
                miss += not same
        share = hit / float(hit + miss or 1)
        report.check('chain: cube x%dy%dz%d matches the oracle' % rot,
                     share >= 0.995, '%.1f%% inre' % (100 * share))


def main():
    report = Report()
    print('\n-- the robot --')
    test_the_gynoid(report)
    print('\n-- the 3D engine, stage by stage --')
    test_pose(report)
    test_camera(report)
    test_shade_units(report)
    test_chain(report)
    test_outline(report)
    test_the_edge_is_the_rasters_silhouette(report)
    test_ink_never_leans_below_the_floor(report)
    test_the_decimate_keeps_the_bore(report)
    test_the_preload_is_adopted(report)
    test_the_art_stops_at_its_disc(report)
    test_the_outline_holds_together(report)
    test_stereotypes(report)
    test_key_light(report)
    test_the_face_is_a_halftone(report)
    test_triad(report)
    test_steady(report)
    test_the_face_is_held_while_the_pose_holds(report)
    test_the_crew_paints_one_pose_behind(report)
    test_scroll(report)
    test_fan_lines(report)
    test_backdrop_cache(report)
    test_approach(report)
    test_nothing_on_the_board(report)
    test_the_approach_at_its_edges(report)
    test_ladder(report)
    test_the_alphabet(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
