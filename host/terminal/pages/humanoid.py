"""HUMANOID: a slender gynoid walking, the twenty joints on virtual actuators."""
from terminal.loader import call, common

HEADLINE, KEY, WHAT = 'HUMANOID', 'H', 'gynoid on virtual actuators'
#: The page's place in the menu, and its name.
ORDER, NAME = 65, 'humanoid'
#: The control system its page lays, compiled behind the front page while it is behind (`terminal.compiling`).
COMPILED = 'robot'


def run(args, name):
    from terminal.views import show_humanoid
    extra = ['--fusta', args.fusta] if getattr(args, 'fusta', None) else []
    return call(show_humanoid.main, common(args) + extra)
