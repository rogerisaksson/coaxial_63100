"""What bears the robot through a stunt's phases: its ZMP and its legs' springs as each phase pans it."""
from machine.texts import ortho
from machine.senses.observer import TINY
from machine.texts.acts import SUPPORT
from machine.texts.acts_nodes import LEGS, NODES, sprung

#: The robot's legs' modes: at the furniture's gain through a cross-fade onto it, back toward their rest
#: through a pan to its soles (`legs`).
LEGS_MODES = tuple(m for node in LEGS for m in NODES[node])


def _soled(p, weighs, zmp):
    """Whether phase `p` puts the robot on its soles and its hands alone, its ZMP let go till then."""
    return weighs is not None and weighs[0] + weighs[ortho.PALMAR] >= 1.0 and p.zmp is None and zmp != SUPPORT


def supported(ps, modes):
    """`ps`, each after a cross-fade on the support it gave the robot - the furniture's, its ZMP let go, till
    one gives its soles back - where its stunts' own (`stance_hold`) would hold its polygon; a preload before
    a cross-fade onto its soles pans what bears it to the share that fade waits for (the handover's liftoff),
    its ZMP in its support as they take it and its legs' springs back from the furniture's gain toward their
    rest by that share (`panned`, `legs`). Left to the fade, the seat bore 0.9-1.1 of the robot through the
    lean and one sole took it at the thrust, 33/156 N; panned with its legs at the seat's -24 dB, one sole
    took it through the lean and rolled its 13 deg. A phase whose pan puts the robot on its soles and its hands
    alone (a move's landing: off a seat over its popliteal height, `chair-dismount`, its fists still on the
    seat) gives its ZMP to its support and its legs their rest as a fade onto them does: let go till the
    rise's fade, it bore one sole at a time (141/0, 0/389 N), stepping at 14 s, knees 73-77 deg."""
    out, zmp, weighs, springs_of = [], None, None, None
    for p, then in zip(ps, ps[1:] + [None]):
        weighs = p.weighs if p.weighs is not None else weighs
        soled = _soled(p, weighs, zmp)
        zmp = p.zmp if p.zmp is not None else SUPPORT if soled else zmp
        springs_of = p.springs if all(m in p.springs for m in LEGS_MODES) else springs_of
        pan = panned(p, then, weighs)
        share = pan[0] if pan else 1.0 if soled else None
        springs = {**legs(springs_of, share, modes), **p.springs} if share is not None and springs_of else p.springs
        out.append(p._replace(zmp=SUPPORT if pan else zmp, weighs=pan or weighs, springs=springs))
    return out


def legs(seat, plantar, modes):
    """The legs' modes' springs `plantar` of the way from the furniture's gain on them (`seat`, its
    cross-fade's springs) to their rest (`modes`)."""
    return {m: sprung(m, seat[m][0] / modes[m][1] + plantar * (1.0 - seat[m][0] / modes[m][1]), 1.0, modes)
            for m in LEGS_MODES}


def panned(p, then, weighs):
    """A preload's pan: the robot's soles at the share the cross-fade `then` waits for, what bore it off its
    hands the rest as it was split, its hands none - its arms hang in the lean (`acts._envelope`) -; its soles
    all of it where its hands alone bore it off them (`transfer-egress-dip`); None where `p` is no such
    preload."""
    soles = then.waits[1] if then is not None and then.waits and then.waits[0] == 'soles' and weighs else None
    if p.stage != 'preload' or soles is None or weighs[0] >= 1.0:
        return None
    rest = 1.0 - weighs[0] - weighs[ortho.PALMAR]
    return (soles + (1.0 - soles) * (rest <= 0.0),) + tuple(w * (k != ortho.PALMAR) * (1.0 - soles) / max(rest, TINY)
                                                          for k, w in enumerate(weighs[1:], 1))
