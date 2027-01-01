"""The heliquad in MuJoCo (`Sky`): four rotors of variable pitch, each in its own air."""
import math

from machine import libm
from machine.aircraft import heliquad_form as form, pitched, quad
from machine.aircraft.helicopter import sky as hsky
from machine.aircraft.heliquad.airframe import (AIR_TURNS, BODY_CDA, COLL_RAD, DISC_M, DRIVE_ROTORS, FOOT_M, GEAR, GOV_RAD_S, GRAZE_M, K_DRAG, RHO, ROTOR_AT, ROTOR_DRAGS,
                                                HEAD, INERTIA, MASS_KG, ROTOR, ROTOR_R, ROTOR_TURNS, SHAFTS, SKID_M, SPINS, STILL, drive_loads, mjcf, pitches, pulled, pushed, rotor_edge, rotored)
from machine.aircraft.heliquad import crossed
from machine.aircraft.heliquad.arms import Arms
from machine.aircraft.heliquad.blades import Blades, asked
from machine.aircraft.heliquad.heads import Heads, SLOW_RAD_S
from machine.aircraft.quad import STEP_S
from machine.aircraft.weather import wind_at


#: What the instruments are shaken by as it flies whole, m/s^2: each rotor a tenth of a gram out of balance at its tip, 9 N round with it, the four anyhow. An angle that never comes back, rad.
UNEVEN_M_S2, GOLDEN = 1.9, 2.399963
#: What a drive's plate weighs with its motor and its board, kg.
PLATE_KG = 0.65
#: Where along the hull each rotor's board stands, m from the craft's middle: its own instruments are on that.
BOARDS_Z = tuple(1e-3 * form.drive_z(end, ahead, form.BOARD_Z) for _name, _side, end, ahead in form.ROTORS)
#: By what each board is shaken, m/s a N s, by what knocks at the end of a rotor's arm, and so the boards at that end of the hull the most; and by what knocks in its motor, on the same plate as its
#: own board: {the rotor: a board each}.
ARMED = {k: [abs(1.0 / MASS_KG + at[2] * z / INERTIA[0]) for z in BOARDS_Z] for k, at in enumerate(ROTOR_AT)}
PLATED = {k: [1.0 / PLATE_KG if board == k else by for board, by in enumerate(row)] for k, row in ARMED.items()}


class Sky(hsky.Sky):

    """The heliquad in MuJoCo on the floor among `things`."""

    _force_key, _disc, _kind = 'ahead', (DISC_M, ROTOR_R), 'heliquad'
    _rotors, _loads = DRIVE_ROTORS, staticmethod(drive_loads)
    _turns, _drags = ROTOR_TURNS, ROTOR_DRAGS
    #: What the drives' loads are told besides the controls: the air each disc met last, and the motors' speed.
    share = STILL
    #: What of its energy a rotor that has struck gives each turn, a helicopter's head's; its gear, and its drive's drag, N m a (rad/s)^2; how near the ground a tip strikes that, m.
    whips, _gear_drag, near = 0.03, (GEAR, K_DRAG), 0.02

    def __init__(self, things=()):
        self.ahead, self.gave, self.flaps, self.pulls, self.heads, self.many = 0.0, Arms(), Blades(), [0.0] * len(ROTOR_AT), Heads(), 0
        self.knocked, self.met, self.passes, self.shed = 0.0, (), (math.inf,) * len(crossed.PAIRS), set()
        self.stood, self.whirls, self.borne, self.shakes = [0.0] * len(ROTOR_AT), (0.0,) * len(ROTOR_AT), [0.0] * len(ROTOR_AT), (0.0,) * len(ROTOR_AT)
        hsky.init_sky(self, mjcf(things), SKID_M + FOOT_M, {'disc%d' % k: GRAZE_M for k in range(len(ROTOR_AT))})

    def reset(self, at=(0.0, 0.0)):
        super().reset(at)
        self.gave.reset()
        self.flaps.reset()
        self.heads.whole()
        self.pulls = [0.0] * len(ROTOR_AT)
        self.stood, self.whirls, self.borne, self.shakes = [0.0] * len(ROTOR_AT), (0.0,) * len(ROTOR_AT), [0.0] * len(ROTOR_AT), (0.0,) * len(ROTOR_AT)

    def _rubbed(self, place):
        """A blade's tip on the floor at `place` (`quad.Sky._rubbed`), going there at its own rotor's speed besides: the rotor's whose hub is nearest, that turns against its drag
        on the frame."""
        x, z, u, w = quad.Sky._rubbed(self, place)
        off, rows = [p - q for p, q in zip(place, self._qp)], self._turn.tolist()

        def far(hub):
            """(`place` from a rotor's `hub`, the world's axes), m."""
            return [o - sum(r * h for r, h in zip(row, hub)) for o, row in zip(off, rows)]
        reach, shaft, spin, speed = min(((far(hub), shaft, spin, speed) for hub, shaft, spin, speed in zip(ROTOR_AT, SHAFTS, SPINS, self.speeds)),
                                        key=lambda row: sum(v * v for v in row[0]))
        (rx, ry, rz), (ax, ay, az), turn = reach, (sum(r * s for r, s in zip(row, shaft)) for row in rows), -spin * speed / GEAR
        return x, z, u + turn * (ay * rz - az * ry), w + turn * (ax * ry - ay * rx)

    def bladed(self, whole, heads=range(len(ROTOR_AT))):
        """Whether the blades of the rotors `heads` are on: broken, their disc comes on nothing any more."""
        self.shed = set() if whole else self.shed | set(heads)
        for k in heads:
            self.model.geom('disc%d' % k).contype = self.model.geom('disc%d' % k).conaffinity = int(whole)

    def struck(self, first=False):
        """The rotors whose lowest tips are on the ground now and, as the craft `first` strikes, those that do: the nearest its own boom where that was struck, the two whose blades met, the lowest
        where the ground was, the foremost where another thing."""
        rows, (vx, vy, vz), high = self._turn.tolist(), self._qv[:3], self._qp[1]
        up = rows[1]

        def lowest(hub, shaft):
            """How high a rotor's lowest tip stands, its `hub` and its `shaft` the frame's."""
            leans = sum(r * s for r, s in zip(up, shaft))
            return high + sum(r * h for r, h in zip(up, hub)) - ROTOR_R * math.sqrt(max(0.0, 1.0 - leans * leans))
        low = [lowest(hub, shaft) for hub, shaft in zip(ROTOR_AT, SHAFTS)]
        ahead = [sum(v * sum(r * h for r, h in zip(row, hub)) for v, row in zip((vx, vy, vz), rows)) for hub in ROTOR_AT]
        ones = {'boom': [self.flaps.nearest()], 'floor': [low.index(min(low))], 'blades': self.met}.get(self.hit or '', [ahead.index(max(ahead))])
        return [k for k, tip in enumerate(low) if tip < self.near or (first and k in ones)]

    def thrown(self, push, off, head=0):
        """The frame hit once by the blades of the rotor `head`: `push` N s in the world, `off` its hub, m, the world's ways."""
        hub = [a - b for a, b in zip(ROTOR_AT[head], (0.0, self._disc[0], 0.0))]
        super().thrown(push, tuple(o + sum(r * h for r, h in zip(row, hub)) for o, row in zip(off, self._turn.tolist())))

    def state(self, copy=True):
        """`helicopter.Sky.state`'s, its 'speeds' what the four turn at together, a law's two slots; each drive's own 'drives', and the
        'pitch' its blades stand at, rad; what is 'borne' by each drive, N m; how hard each board's own instruments are shaken, 'shakes' m/s^2; what is 'gone' of each
        rotor, in a strike its blades, how hard that 'knocked' it at the most since the flight's last step, N s, and what is left to hear of blades that tore out, 'torn'."""
        out, whole = super().state(copy), not self.heads.crippled
        out['pitch'] = [COLL_RAD * p for p in (pitches(self.controls) if whole else self.stood)]
        out.update(borne=self.borne, shakes=self.shakes, gone=['blades' if k in self.shed else what for k, what in enumerate(self.heads.lost)], knocked=self.knocked, torn=self.heads.torn)
        mean = math.sqrt(sum(w * w for w in self.speeds) / len(self.speeds))
        out['drives'], out['speeds'] = self.speeds, (mean, mean)
        if copy:                                                    # a picture's: how far the arms have given at each hub, and each rotor's blades
            out['flex'] = dict(self.gave.told(), blades=self.flaps.told())
        return out

    def lose(self, what, k):
        """The part `what` (`heads.LOST`) of the rotor `k` lost as it flies."""
        self.heads.lose(what, k, pitches(self.controls), self.speeds)

    def loads(self):
        """What each drive's rotor takes of its whole pitch's drag now; one off its belt, or bare, nothing."""
        if not self.heads.crippled:
            return super().loads()
        airs, across, _mean = self.share
        edge = rotor_edge(across, GOV_RAD_S)
        return tuple(bears * pitched.load(HEAD, pulled(p, air, w), air, edge, w) for bears, p, air, w in zip(self.heads.bears, self.stood, airs, self.whirls))

    def _near(self, over):
        """What each disc has of the floor under its wake (`quad.ground`), that goes down by the craft's own up where its blades are pitched `over`, else the other way."""
        height, (rx, ry, rz) = self._qp[1], self._xm[3:6]
        up = ry if over else -ry
        return [quad.ground((height + rx * x + ry * y + rz * z) / up if up > 0.0 else 0.0, ROTOR_R) for x, y, z in ROTOR_AT]

    def _shaken(self, speeds, dt):
        """What each board's instruments are shaken by in `dt` s, m/s^2: its rotors at `speeds`, as their motors', no better balanced than they are, and what knocks about, at the end of an arm
        (ARMED) or in a motor (PLATED)."""
        squares = sum(w * w * w * w for w in speeds) / (len(speeds) * GOV_RAD_S * GOV_RAD_S * GOV_RAD_S * GOV_RAD_S)
        felt, shares = [UNEVEN_M_S2 * math.sqrt(squares)] * len(BOARDS_Z), PLATED if 'drive' in self.heads.lost else ARMED
        for k, hard in self.heads.knocks:
            felt = [had + hard / dt * share for had, share in zip(felt, shares.get(k, ()))]
        return felt

    def _lost(self, stood, speeds, airs, across, dt):
        """(what each rotor's blades are pitched to, of the collective's whole; how fast it turns, as its motor) with a part of one lost, its servos holding `stood`, its motors at `speeds`
        (`heads.Heads.step`): the frame knocked by what is loose, and blades that have come into others struck."""
        out = self.heads.step(stood, speeds, airs, rotor_edge(across, sum(speeds) / len(speeds)), dt)
        self._knocked()
        return out

    def rounds(self, motors):
        """The `motors` so many rad round now: the blades of a side's two rotors held clear of one another as their arms and they themselves bend (`crossed`), or struck. As slow as at their idle, and
        both going the same way where they meet, the one but pushes the other; a rotor that has none strikes nothing."""
        shafts, spots, _goes = self.gave.stands()
        turns = self.whirls if self.heads.crippled else self.speeds
        self.passes = crossed.passes([at + slip for at, slip in zip(motors, self.heads.slipped)], shafts, spots, self.flaps.told())
        bare = [k for k, what in enumerate(self.heads.lost) if what == 'blades']
        met = [pair for pair, air in zip(crossed.PAIRS, self.passes) if air < crossed.TOUCH_M and not set(bare) & set(pair) and max(turns[k] for k in pair) > SLOW_RAD_S]
        self.hit, self.met = ('blades', met[0]) if self.hit is None and met else (self.hit, self.met)

    def _knocked(self):
        """The frame thrown by what is loose at its rotors, each knock another way: by its own number of them."""
        self.knocked = max([self.knocked] + [hard for _k, hard in self.heads.knocks])
        for k, hard in self.heads.knocks:
            self.many += 1
            way, up = GOLDEN * self.many, float(libm.sin(float(self.many)))
            flat = hard * math.sqrt(1.0 - up * up)
            self.thrown((flat * float(libm.cos(way)), hard * up, flat * float(libm.sin(way))), (0.0, 0.0, 0.0), k)

    def _airs(self, wind, air):
        """The air through each disc along its shaft, m/s: the frame's own way there, turning, against the `wind` and, past the
        first's that `wind` has, that disc's own eddy."""
        xm, h = self._xm, self._qp[1] - self.rest
        vx, vy, vz, wx, wy, wz = self._qv[:6]
        gx, gy, gz = (v - w for v, w in zip((vx, vy, vz), wind))
        (_xx, upx, onx), (_yx, upy, ony), (_zx, upz, onz) = xm[:3], xm[3:6], xm[6:9]
        uy, uz = upx * gx + upy * gy + upz * gz, onx * gx + ony * gy + onz * gz
        felt = [wind_at(eddy, h) for eddy, _at in zip(air['eddies'], ROTOR_AT)] if air is not None else [(0.0, 0.0, 0.0)] * len(ROTOR_AT)
        first, out = felt[0], []
        for (x, y, z), (_ax, ay, az), eddy in zip(ROTOR_AT, SHAFTS, felt):
            ex, ey, ez = (a - b for a, b in zip(first, eddy))
            ey, ez = upx * ex + upy * ey + upz * ez, onx * ex + ony * ey + onz * ez
            out.append((uy + wz * x - wx * z + ey) * ay + (uz + wx * y - wy * x + ez) * az)
        return out

    def step(self, command, dt, air=None, driven=False):
        self.rack.load[:] = asked(self.pulls, self.speeds, pitches(self.controls))                    # what its blades ask of its servos, as they stood
        speeds, controls, wind, _along, across = self._unpack_and_wind(command, dt, air, driven)
        xm, near = self._xm, self._near(controls[0] >= 0.0)
        shafts, spots, goes = self.gave.stands()
        airs = [through + go for through, go in zip(self._airs(wind, air), goes)]
        stood, speeds = self._lost(pitches(controls), speeds, airs, across, dt) if self.heads.crippled else (pitches(controls), speeds)
        rows = [(thrust * lifts, drag * bears) for (thrust, drag), lifts, bears in zip(rotored(speeds, stood, airs, across, near), self.heads.lifts, self.heads.bears)]
        gx, gy, gz = (v - w for v, w in zip(self._qv[:3], wind))
        moves = (xm[0] * gx + xm[3] * gy + xm[6] * gz, xm[1] * gx + xm[4] * gy + xm[7] * gz, xm[2] * gx + xm[5] * gy + xm[8] * gz), self._qv[3:6]
        self.pulls = [thrust for thrust, _drag in rows]
        puts = [[lifts * put for put in row] for row, lifts in zip(self.flaps.step(self.pulls, speeds, stood, moves, self.gave.bent(), dt), self.heads.lifts)]
        push, moment, self.lift = pushed(rows, shafts, spots, puts)
        steps = max(1, int(round(dt / STEP_S)))
        self.shakes = self._shaken(speeds, dt)
        self.gave.step(rows, puts, steps)
        self.hit = 'boom' if self.hit is None and self.flaps.spare() < 0.0 else self.hit
        self.share, self.stood, self.whirls = (airs, across, sum(speeds) / len(speeds)), stood, speeds
        self.borne = [drag / GEAR + ROTOR.b * w for (_thrust, drag), w in zip(rows, self.speeds)]
        self.ahead, dk = push[2], 0.5 * RHO * BODY_CDA
        ab0, ab1, ab2 = (g * m for g, m in zip(self.gives, moment))
        ab1 -= (AIR_TURNS[0] * abs(self._qv[4]) + AIR_TURNS[1]) * self._qv[4]
        for _ in range(steps):
            aside, lift, _ahead = push
            ax, ay, az = (self.ahead * r for r in (xm[2], xm[5], xm[8]))
            self._substep(aside, lift, *wind, dk, ab0, ab1=ab1, ab2=ab2, px=ax, py=ay, pz=az)
