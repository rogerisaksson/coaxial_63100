"""The crafts: two quads, two helicopters, the ornithopter and the aerobat, their air and courses."""
import glob
import os

from machine.errors import MachineError

#: The crafts' texts (lisp/aircraft), each kind's own, or the one its COAXIAL_ variable names.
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
