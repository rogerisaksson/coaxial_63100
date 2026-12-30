"""The robot's room's loose things: free bodies on the floor, held there by their feet's grip alone.

    xml = loose.body('table', True, (x, 0.0, z), geoms)  # its free body (joint FREE + name) on the floor, else welded
    pairs = loose.things(model)                    # [(body, joint)] of the model's loose things
    things = loose.free(model)                     # each loose thing's joint and its feet, once a model
    loose.home(model, data, things)                # each where the robot's world stands it, asleep (the robot's world laid anew)
    loose.stick(model, data, things)               # a pass: still ones asleep, one touched or moved woken
    share = loose.shares(model, things, default)   # each geom's sliding friction over its friction at rest

A thing's feet are its geoms that stand on the floor where the robot's world stands it; a foot grips as GRIPS
says of what it is - classic stiction and friction against an ordinary wooden floor, at rest and sliding: its
geom states its grip at rest, and a foot that yields slides on its sliding grip's share of it, as every contact of
the world does (`stiction`, `shares`). A thing's geoms meet the floor, the room's still things and the robot (MEETS, as its rug's):
with the floor's own bits a chair met none of the floor and fell through. Stumbled into, a chair, the table,
the bed or the lamp moves; sat on carelessly, a chair.
"""

import math

from machine import libm_bound

#: What a foot is and its grip on a wooden floor, (at rest, sliding): wood on wood; a lamp's felted foot.
GRIPS = {'wood': (0.45, 0.35), 'felt': (0.30, 0.20)}
#: A thing moving under half of this every way, m/s, is still.
SLIDE_M_S = 0.01
#: A thing still this long, s - under half SLIDE_M_S every way -, touched by nothing that moves (the world's
#: still geoms alone, things asleep), sleeps: its geoms meet by the world's type alone, none of the world's
#: meeting them - the robot and things awake still do, as they meet the world -, its weight borne at its
#: centre of mass, MuJoCo solving none of it (24 glides standing were its step's 130 us where 79; a chair
#: shoved over lay on its back on the floor, awake), held where it fell asleep till something awake that moves
#: touches it or a shove moves it (a 60 kg bed sat on moved 2.5 mm/s without its glides and snapped back each
#: pass, throwing the robot off). Laid in the robot's world asleep, at rest as it was built: laid awake, it
#: settled on its glides after the robot's eyes first saw it, and the robot's registry told it anew each look
#: - its estimate the mean of them -, the robot's planner and its peeks with it; its weight borne
#: alone, the two forces' last bits turned it 1e-34 a step, the robot's room's classes told anew each look
#: (1.8 ms). MuJoCo's own sleep (`mjENBL_SLEEP`) poses the world's geoms once: the robot's floor's slabs
#: moved, a chair fell through.
SLEEP_S = 1.0
#: A loose thing's free joint's name begins so; what its geoms meet.
FREE, MEETS = 'free_', ' contype="3" conaffinity="3"'


def foot(what):
    """A foot's grip, of what it is (GRIPS) at rest: its friction over the floor's (`priority`), MuJoCo's torsion
    and roll."""
    return ' priority="2" friction="%g 0.005 0.0001"' % GRIPS[what][0]


def body(name, free, at, geoms):
    """A loose thing's body `name` at `at` (x, y, z): `free` (its joint FREE + `name`, the robot's world's), else
    welded where it stands (the robot's law's body); `geoms` its geoms' XML, posed in it."""
    joint = '<freejoint name="%s%s"/>' % (FREE, name) if free else ''
    return '<body name="%s" pos="%g %g %g">%s%s</body>' % ((name,) + tuple(at) + (joint, ''.join(geoms)))


def things(m):
    """[(body, its joint)] of model `m`'s loose things."""
    return [(b, m.body_jntadr[b]) for b in range(m.nbody)
            if m.body_jntadr[b] >= 0 and m.joint(m.body_jntadr[b]).name.startswith(FREE)]


def free(m):
    """(each loose thing's joint's first dof [n], its first coordinate (n,), its feet (k,), each foot's thing (k,),
    each foot's grip at rest and sliding (k, 2), its body (n,), each thing's (feet, at rest, sliding, its geoms, what
    they meet by type and affinity) [n], whether each slides, sleeps, since when still and where it lies asleep [n],
    the world's type, those asleep as `stick` holds them (`held_asleep`)) of model `m`: a foot a geom of it standing on the
    floor where the robot's world stands it - a glide's sphere its radius over it -, of a grip GRIPS knows."""
    import numpy as np
    mujoco = libm_bound.mujoco()
    dofs, at, feet, of, grips, bodies = [], [], [], [], [], []
    rest, sphere = {round(s, 6): (s, k) for s, k in GRIPS.values()}, mujoco.mjtGeom.mjGEOM_SPHERE
    for b, j in things(m):
        for g in range(m.body_geomadr[b], m.body_geomadr[b] + m.body_geomnum[b]):
            half = m.geom_size[g][0] if m.geom_type[g] == sphere else m.geom_size[g][1]
            low = m.body_pos[b][1] + m.geom_pos[g][1] - half
            grip = rest.get(round(float(m.geom_friction[g][0]), 6))
            if abs(low) < 1e-6 and grip is not None:
                feet.append(g)
                of.append(len(dofs))
                grips.append(grip)
        dofs.append(int(m.jnt_dofadr[j]))
        at.append(int(m.jnt_qposadr[j]))
        bodies.append(b)
    feet, of, grips = np.array(feet, int), np.array(of, int), np.array(grips, float).reshape(-1, 2)
    owned = [np.arange(m.body_geomadr[b], m.body_geomadr[b] + m.body_geomnum[b]) for b in bodies]
    per = [(feet[of == k], grips[of == k, 0], grips[of == k, 1], owned[k], m.geom_contype[owned[k]].copy(),
            m.geom_conaffinity[owned[k]].copy()) for k in range(len(dofs))]
    world = int(np.bitwise_or.reduce(m.geom_contype[m.geom_bodyid == 0], initial=0))
    live = m.body_weldid[m.geom_bodyid] != 0
    held: list = [np.zeros(0, int)] * 3 + [np.zeros(0), np.zeros(0, int), np.full(m.ngeom, -1, int), live, None]
    return (dofs, np.array(at, int), feet, of, grips, np.array(bodies, int), per,
            [[False, False, 0.0, None] for _ in dofs], world, held)


def shares(m, things, default):
    """(ngeom,) each geom of model `m`'s sliding friction over its friction at rest, for the world's contacts' stick
    (`stiction.laid`): a loose thing's foot's as GRIPS says of what it is (`free`'s `things`), `default` every
    other's."""
    import numpy as np
    feet, grips = things[2], things[4]
    out = np.full(m.ngeom, float(default))
    out[feet] = grips[:, 1] / grips[:, 0]
    return out


def home(m, d, things):
    """Each loose thing (`free`'s `things`) where the robot's world stands it - its body's pose in the model, as a
    scene or a look round moves it -, its feet stuck, asleep: the robot's world laid anew zeroes every coordinate,
    and the chairs stood in it where it starts; from the model's first coordinates a bed moved in it
    went back to where it was built."""
    mujoco = libm_bound.mujoco()
    _dofs, at, _feet, _of, _grips, bodies, _per, state, _world, _held = things
    for q, b in zip(at, bodies):
        d.qpos[q:q + 3], d.qpos[q + 3:q + 7] = m.body_pos[b], m.body_quat[b]
    if state:
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
    for k, s in enumerate(state):
        s[0], s[2] = False, d.time
        _asleep(m, d, things, k)


def _held_down(in_c, held, d, low, m, things, state):
    """The things asleep held where they lie, those a push reached woken."""
    c = held[7] if in_c else None
    woke = woke_now(d, held, low) if c is None else c(d)
    if woke:
        t = d.time
        for k in woke:
            _woken(m, d, things, int(k))
            state[int(k)][2] = t
        d.qpos[held[1]], d.qvel[held[2]] = held[3], 0.0
    elif c is None:
        d.qpos[held[1]], d.qvel[held[2]] = held[3], 0.0


def stick(m, d, things, in_c=True):
    """A pass of the robot's loose things (`free`'s `things`), after MuJoCo's steps: a thing still SLEEP_S - under
    half SLIDE_M_S every way -, touched by nothing that moves, asleep (`_alone`); one asleep
    that something awake touches or that moves woken (`woke_now`), the others held where they lie, still - all at
    once (`held_asleep`): one by one, six asleep were 16 us of each pass; told in C where `in_c` (wbc_world_held,
    `woke_now` its twin): its numpy views of MuJoCo's contacts 25 us of the robot's stand's every pass, 4 % of
    it."""
    dofs, _at, _feet, _of, _grips, _bodies, _per, state, _world, held = things
    low = 0.5 * SLIDE_M_S
    if len(held[4]):
        _held_down(in_c, held, d, low, m, things, state)
    if len(held[4]) == len(dofs):
        return
    qv, t = d.qvel, d.time
    for k, v in enumerate(dofs):
        s = state[k]
        if s[1]:
            continue
        speed = math.hypot(qv[v], qv[v + 2])
        moves = speed >= low or abs(qv[v + 1]) >= low
        rests = not moves and t - s[2] >= SLEEP_S
        if rests and _alone(m, d, things, k):
            _asleep(m, d, things, k)
        if moves or rests:
            s[2] = t


def woke_now(d, held, low):
    """The things asleep (`held`) that wake this pass, in their order: touched by something awake that moves
    (`_touched`), or moving past `low` themselves (wbc_world_held's twin)."""
    moved = abs(d.qvel[held[0]]) > low
    return sorted(set(_touched(d, held)) | {int(held[4][i // 3]) for i in moved.nonzero()[0]})


def _touched(d, held):
    """Which things asleep (`held`) something awake that moves now touches: the twin of `_alone` - none on a pass whose
    contacts hold none of theirs, told by one look at its pairs (each column and each partner looked up apart, 27 us
    of the robot's walk's every pass)."""
    n = d.ncon
    if not n:
        return ()
    pairs = d.contact.geom[:n]
    k = held[5][pairs]
    if not (k >= 0).any():
        return ()
    live = held[6][pairs]
    return set(k[:, 0][(k[:, 0] >= 0) & live[:, 1] & (k[:, 1] < 0)].tolist()
               + k[:, 1][(k[:, 1] >= 0) & live[:, 0] & (k[:, 0] < 0)].tolist())


def _alone(m, d, things, k):
    """Whether nothing that moves touches thing `k`: what touches it the world's still geoms alone, or things asleep -
    the robot, a thing awake or the door touching it, it stays awake."""
    import numpy as np
    b, n, bodies = things[5][k], d.ncon, things[5]
    b1, b2 = m.geom_bodyid[d.contact.geom1[:n]], m.geom_bodyid[d.contact.geom2[:n]]
    other = np.concatenate([b2[b1 == b], b1[b2 == b]])
    asleep = bodies[[s[1] for s in things[7]]]
    return bool(((m.body_weldid[other] == 0) | np.isin(other, asleep)).all())


def _asleep(m, d, things, k):
    """Thing `k` asleep where it lies: its geoms meeting by the world's type alone - none of the world's meeting them,
    the robot and things awake as they meet the world -, its weight borne at its centre of mass in its own coordinates
    (`mj_applyFT` into `qfrc_applied`, which the robot's world never clears: `xfrc_applied` it clears at a reset and a
    shove), still."""
    import numpy as np
    mujoco = libm_bound.mujoco()
    dof, q, b, geoms = things[0][k], things[1][k], things[5][k], things[6][k][3]
    m.geom_contype[geoms], m.geom_conaffinity[geoms] = things[8], 0
    borne = np.zeros(m.nv)
    mujoco.mj_applyFT(m, d, -m.opt.gravity * m.body_subtreemass[b], np.zeros(3), d.xipos[b], int(b), borne)
    d.qfrc_applied[dof:dof + 6] = borne[dof:dof + 6]
    d.qvel[dof:dof + 6] = 0.0
    things[7][k][1], things[7][k][3] = True, d.qpos[q:q + 7].copy()
    held_asleep(things)


def _woken(m, d, things, k):
    """Thing `k` awake: its geoms meeting all they met, its weight its own."""
    dof, (_feet, _rest, _slide, geoms, contype, conaffinity) = things[0][k], things[6][k]
    m.geom_contype[geoms], m.geom_conaffinity[geoms] = contype, conaffinity
    d.qfrc_applied[dof:dof + 6] = 0.0
    things[7][k][1] = False
    held_asleep(things)


def held_asleep(things):
    """The things asleep (`free`'s `things`) laid as `stick` holds them, at once: their velocities along the floor
    and up, their coordinates, their velocities, where each lies, which they are, each geom's asleep thing, the geoms of
    what moves, and their hold a pass in C (`tools.cores.world.held`)."""
    import numpy as np
    dofs, at, per, state, live = things[0], things[1], things[6], things[7], things[9][6]
    ks = [k for k, s in enumerate(state) if s[1]]
    by_geom = np.full(len(live), -1, int)
    for k in ks:
        by_geom[per[k][3]] = k
    from tools.cores import world
    held = [np.array([dofs[k] + j for k in ks for j in range(3)], int),
            np.array([at[k] + j for k in ks for j in range(7)], int),
            np.array([dofs[k] + j for k in ks for j in range(6)], int),
            np.concatenate([state[k][3] for k in ks]) if ks else np.zeros(0), np.array(ks, int), by_geom, live]
    things[9][:] = held + [world.held(held[0], held[4], held[1], held[3], held[2], by_geom, live, nthing=len(state),
                                      low=0.5 * SLIDE_M_S)]
