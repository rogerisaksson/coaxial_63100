"""The thermal identification's judge walked whole: quiet, middling and loud samples at each knowing."""
from coaxial.kalman import thermal_ident as ident
from coaxial.kalman.thermal_ident import Identifier
from walked_kit import Replayed, walked

#: A sample's innovation over its noise: well under RATIO_STABLE, between it and RATIO_UNCERTAIN, well past that.
QUIET, MIDDLING, LOUD = 1.0, 0.5 * (ident.RATIO_STABLE + ident.RATIO_UNCERTAIN), 2.0 * ident.RATIO_UNCERTAIN
#: How well the online quantities are known, as a share of a threshold: inside SIGMA_STABLE, between it and
#: SIGMA_CONVERGING, past that.
WELL, ROUGHLY, LITTLE = 'well', 'roughly', 'little'


def _known(judge):
    """How well `judge` knows its online quantities, by its own thresholds."""
    return WELL if judge._known(ident.SIGMA_STABLE) else ROUGHLY if judge._known(ident.SIGMA_CONVERGING) else LITTLE


class Judge(Replayed):

    """`Identifier._judge` told a sample's ratio, its covariance laid at one of three knowings."""

    WORDS = {
        'a quiet sample': lambda j: j.sample(QUIET),
        'a middling sample': lambda j: j.sample(MIDDLING),
        'a loud sample': lambda j: j.sample(LOUD),
        'known well': lambda j: j.known(0.5, ident.SIGMA_STABLE),
        'known roughly': lambda j: j.known(0.5, [a + b for a, b in zip(ident.SIGMA_STABLE, ident.SIGMA_CONVERGING)]),
        'known little': lambda j: j.known(2.0, ident.SIGMA_CONVERGING),
    }
    ONCE = ('known well', 'known roughly', 'known little')
    STANDS = (
        ('stable, and not STABLE_RUNS quiet samples behind it', lambda s: s['state'] != ident.STABLE or s['runs'] == ident.STABLE_RUNS),
        ('quiet samples counted, and neither converging nor stable',
         lambda s: s['runs'] == 0 or s['state'] in (ident.CONVERGING, ident.STABLE)),
    )
    AFTER = {
        'a loud sample': (('a loud sample, and not uncertain after it', lambda _was, now, _no: now['state'] == ident.UNCERTAIN),),
        'a middling sample': (('a middling sample, and a quiet one counted or a state left',
                               lambda was, now, _no: now['state'] == was['state'] or (was['state'], now['state']) == (
                                   ident.UNCERTAIN, ident.CONVERGING)),
                              ('a middling sample amid a run of quiet ones, and the run counts on',
                               lambda was, now, _no: was['state'] != ident.CONVERGING or now['runs'] == 0)),
        'a quiet sample': (('a quiet sample, and less sure after it', lambda was, now, _no: ident.STATES.index(now['state']) >= ident.STATES.index(was['state'])),
                           ('a quiet sample of one known little, and converging', lambda was, now, _no: was['known'] != LITTLE or now['state'] == was['state'])),
    }

    def fresh(self):
        self.judge = Identifier()
        self.known(2.0, ident.SIGMA_CONVERGING)

    def sample(self, ratio):
        self.judge.innovation_k = ratio * self.judge.noise_k
        self.judge._judge()

    def known(self, share, sigmas):
        for k in range(ident.PARAMS):
            self.judge.p[k][k] = (share * sigmas[k]) ** 2

    def state(self):
        judge = self.judge
        return {'state': judge.state, 'runs': min(judge.stable_runs, ident.STABLE_RUNS), 'known': _known(judge)}


def test_a_judge_in_every_order(report):
    """Quiet, middling and loud samples at each knowing, in every order: stable only with STABLE_RUNS quiet samples behind
    it, a loud sample uncertain at once, a middling one ending a run of quiet ones, and a quiet one never less sure."""
    walk = walked(Judge())
    report.check("the thermal identification's judge told anything in any order is stable only by its quiet runs",
                 walk.right, walk.said())


TESTS = (test_a_judge_in_every_order,)
