"""The walk's step: where a sole that rolls lands, one row for its beat, how far off its edge it is."""
import numpy as np

#: The robot is walked at this much more drive than its walk's own, and measured from and to, s; how far its head may nod
#: then, deg, and its knee be bent as a sole lands. At 5 % more the walk before nodded 25 deg.
MORE, WALKED, NODS_DEG, LANDS_DEG = 1.08, (6.0, 12.0), 8.0, 20.0


def test_a_sole_that_rolls_lands_further_on(report):
    """A sole set down flat lands a whole step's offset short of the robot's capture point, one that rolls as the walk's does
    LAND_SHARE of it (`stride.lands`, `landings.meets`), and lets its hip down none before its heel rises (`stride.dips`); no gait
    whose rock is none lands any other way than flat."""
    from machine.law import landings, latent, modal, stride
    from machine.process import sprung
    rolled = [stride.rolls(rock) for rock in (0.0, 0.5 * stride.ROLLED, stride.ROLLED, 2.0 * stride.ROLLED)]
    shares, dips = [float(stride.lands(roll)) for roll in rolled], [float(stride.dips(roll)) for roll in rolled]
    middle = 0.5 * (1.0 + stride.LAND_SHARE)
    report.check('flat the whole of the offset, half a roll half way, a walk\'s roll %g and no less past it' % stride.LAND_SHARE,
                 np.allclose(shares, (1.0, middle, stride.LAND_SHARE, stride.LAND_SHARE), atol=1e-12), shares)
    report.check('flat its hip is let %.0f mm down first, rolling none' % (1e3 * stride.DIP_M),
                 np.allclose(dips, (stride.DIP_M, 0.5 * stride.DIP_M, 0.0, 0.0), atol=1e-12), dips)
    xi, c, flat = np.array([0.36, 0.0]), np.zeros(2), np.array([[-0.1, 0.1], [-0.1, -0.1]])
    turns, om = 2.0 * np.pi * 1.1, 3.3
    ahead = [float(landings.meets(xi, c, flat, 1.2, om, turns, 0.19, share=s)[0, 0]) for s in (1.0, stride.LAND_SHARE)]
    step_s = np.pi / turns
    short = 1.2 * step_s / (np.exp(om * step_s) - 1.0)
    report.check('the sole that rolls meets the capture point that much nearer', abs((ahead[1] - ahead[0]) - (1.0 - stride.LAND_SHARE) * short) < 1e-9,
                 '%.1f mm for %.1f' % (1e3 * (ahead[1] - ahead[0]), 1e3 * (1.0 - stride.LAND_SHARE) * short))
    rows = {e[0]: np.frombuffer(e[1], latent.WIRE)['p'] for e in sprung.entries(None)}
    rocks = {name: float(np.nanmax(np.r_[0.0, rows[name][:, latent.AMP.start + modal.ROCK]])) for name in ('ice_walk', 'strafe_left', 'spin_left', 'walk_back', 'walk')
             if name in rows}
    report.check('on ice, sidestepping, turning on the spot and backing the soles are set down flat; walking they roll',
                 len(rocks) == 5 and rocks.pop('walk') >= stride.ROLLED and set(rocks.values()) == {0.0}, rocks)


def test_the_walk_has_one_row(report):
    """The walk goes on by its own row after a brake or a leap (`se2.WALK_ON_WIRE`): its beat, its drive and its amplitudes are
    those of the walk's row in the robot's text."""
    from machine.law import latent, modal, se2
    from machine.process import sprung
    text = next(np.frombuffer(e[1], latent.WIRE)['p'][0] for e in sprung.entries(None) if e[0] == 'walk')
    on = np.frombuffer(se2.WALK_ON_WIRE, latent.WIRE)['p'][0]
    at = {'beat': latent.HZ, **{name: latent.AMP.start + getattr(modal, name) for name in ('DRIVE', 'ROCK', 'LIST', 'TURN', 'ARMS')}}
    apart = {name: (float(text[i]), float(on[i])) for name, i in at.items() if abs(float(text[i]) - float(on[i])) > 1e-6}
    report.check("the walk told on goes at the text's beat, drive and amplitudes", not apart, apart or {k: round(float(on[i]), 3) for k, i in at.items()})


def test_the_walk_stands_off_its_edge(report):
    """W held with a twelfth more drive than the walk's own: its head still, its knee no more bent as a sole lands. With the
    soles landed as if each bore on a point the walk was on its edge as built: at a twentieth more a leg reached its length
    before its sole was down, one step in two, and the trunk was thrown 25 deg."""
    from machine.law import se2_gaits
    from tools.sim.handover import parsed, ran
    row = ran(parsed('drive=%.3f' % (MORE * se2_gaits.STRIDE_DRIVE)), play='w12 -1', window=WALKED)
    report.check('at %d %% more drive the robot walks on, its head nodding under %g deg, its knee landing under %g' % (
        round(100.0 * (MORE - 1.0)), NODS_DEG, LANDS_DEG),
        bool(row['stood']) and not row['stumbles'] and row.get('head_pitch_pp', 99.0) < NODS_DEG and row.get('land_knee', 99.0) < LANDS_DEG,
        {k: row.get(k) for k in ('stood', 'fell', 'stumbles', 'v', 'head_pitch_pp', 'land_knee', 'hip_passes')})


TESTS = [test_a_sole_that_rolls_lands_further_on, test_the_walk_has_one_row, test_the_walk_stands_off_its_edge]
