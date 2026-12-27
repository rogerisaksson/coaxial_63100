"""The CRT's phosphor state walked whole: profiles cycled and set, jolts weak, strong, locked."""
from terminal.ui import phosphor
from walked_kit import Replayed, walked

#: A jolt's strengths, and the time a word tells them at, s: one instant, so that none has decayed at the next.
WEAK, STRONG, AT = 0.2, 0.9, 100.0
#: A jolt's level as a state tells it: none, the lock's, a weak one's, a strong one's - by what set it.
QUIET = 'quiet'


def _level():
    level = phosphor.jolt_level(AT)[0]
    return QUIET if level == 0.0 else min((WEAK, phosphor.LOCK_AMP, STRONG), key=lambda amp: abs(amp - level))


class Tube(Replayed):

    """`phosphor`'s module state (`_STATE[]`) told at one instant: which profile, how hard the last jolt."""

    WORDS = {
        'the next profile': lambda t: phosphor.cycle_profile() and None,
        'the first profile set': lambda t: phosphor.set_profile(phosphor.PROFILES[0]) and None,
        'no such profile set': lambda t: phosphor.set_profile('no such') and None,
        'a weak jolt': lambda t: phosphor.jolt(WEAK, now=AT),
        'a strong jolt': lambda t: phosphor.jolt(STRONG, now=AT),
        'an alarm': lambda t: phosphor.jolt(STRONG, alarm=True, now=AT),
        'a sync lock': lambda t: phosphor.sync_lock(now=AT),
        'reset': lambda t: phosphor.reset_transient(),
    }
    ONCE = ('the first profile set', 'no such profile set', 'a weak jolt', 'a strong jolt', 'an alarm', 'a sync lock', 'reset')
    STANDS = (
        ('a profile the tube has none of', lambda s: s['profile'] in phosphor.PROFILES),
        ('an alarm told, and no jolt of it', lambda s: not s['alarm'] or s['level'] != QUIET),
    )
    AFTER = {
        'a weak jolt': (('a weak jolt, and a stronger one before it forgotten',
                         lambda was, now, _no: was['level'] != STRONG or now['level'] == STRONG),),
        'a strong jolt': (('a strong jolt, and a weaker level after it', lambda _was, now, _no: now['level'] == STRONG),),
        'reset': (('reset, and a jolt stands', lambda _was, now, _no: now['level'] == QUIET and not now['alarm']),),
        'the next profile': (('the next profile, and the same one', lambda was, now, _no: now['profile'] != was['profile']),),
    }

    def fresh(self):
        phosphor.reset_transient()
        phosphor.set_profile(phosphor.PROFILES[0])

    def state(self):
        level, alarm = phosphor.jolt_level(AT)
        return {'profile': phosphor.profile(), 'level': _level(), 'alarm': bool(alarm and level)}


def test_a_tube_s_phosphor_in_every_order(report):
    """Profiles cycled and set, jolts weak, strong, alarmed and locked, and reset, in every order: the profile is one the
    tube has, a weak jolt never forgets a stronger one still standing, and reset leaves none."""
    kept = phosphor.profile()
    try:
        walk = walked(Tube())
    finally:
        phosphor.reset_transient()
        phosphor.set_profile(kept)
    report.check("the tube's phosphor told anything in any order keeps a profile it has and its strongest jolt", walk.right,
                 walk.said())


TESTS = (test_a_tube_s_phosphor_in_every_order,)
