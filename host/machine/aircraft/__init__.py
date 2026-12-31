"""The crafts: two quads, two helicopters, the ornithopter and the aerobat, their air and courses."""
import glob
import os

from machine.errors import MachineError

#: The crafts' texts (lisp/aircraft), each kind's own by its kind - the quad and the heliquad, that the quad's page flies; the 550 class helicopter,
#: and the 700 class one of our own, that its page flies -: COAXIAL_QUAD, COAXIAL_HELIQUAD, COAXIAL_HELICOPTER, COAXIAL_HELI700, COAXIAL_ORNITHOPTER or COAXIAL_AEROBAT
#: in the environment names another a process flies as that kind - a variant, `<own>_<variant>.lisp`: its own vehicle (its blocks: frame, rotors, governor, masses)
#: on its kind's flights (lisp/aircraft/flights/<own>.lisp).
LISP = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'lisp', 'aircraft')
CRAFTS = {'quad': 'quadcopter', 'heliquad': 'heliquad', 'helicopter': 'helicopter', 'heli700': 'heli700', 'ornithopter': 'ornithopter', 'aerobat': 'aerobat'}
#: How many boards each kind flies on, one a motor (its airframe's DRIVES): told here for a page that counts them and flies none.
BOARDS = {'quad': 4, 'heliquad': 4, 'helicopter': 1, 'heli700': 1, 'ornithopter': 2, 'aerobat': 1}


def variants(kind):
    """Every text that flies as `kind`: its own, then its variants by name."""
    own = CRAFTS[kind]
    return [own] + sorted(os.path.basename(p)[:-5] for p in glob.glob(os.path.join(LISP, own + '_*.lisp')))


def text(kind):
    """The path of the text this process flies as `kind`: its own, or the one COAXIAL_<KIND> names."""
    name = os.environ.get('COAXIAL_' + kind.upper(), CRAFTS[kind])
    path = os.path.join(LISP, name + '.lisp')
    if not os.path.isfile(path):
        raise MachineError('no %s text %s: %s' % (kind, name, ', '.join(variants(kind))))
    return path
