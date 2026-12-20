"""The 3D engine's demo and bench: its live console, or held to its oracle and the CAD renders.

    python -X utf8 -m tools.render.demo                  # the live console, the exporter's cube
    python -X utf8 -m tools.render.demo --model board    # the board instead
    python -X utf8 -m tools.render.demo --test --show    # tests/test_render.py, the calibration, then a still
    python -X utf8 -m tools.render.demo --fit            # the shading constants fitted

With none of --test, --calibration, --show or --fit the live console (terminal/views/show_render.py): x/y/z step
the pose, SPACE spins, M swaps the model, the wheel zooms, Q leaves. Each of the others runs in turn, in host/,
by this interpreter. render/render_demo.ps1 hands this its words.
"""
import argparse
import os
import subprocess
import sys

from tools.dev import suites_named

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

#: What is run: the live console (terminal/views/), and of this folder the calibration, the still and the fit.
CONSOLE, CALIBRATION, STILL, FIT = 'show_render.py', 'facecheck.py', 'rendershow.py', 'lightfit.py'


def ran(*words):
    """`words` run by this interpreter in host/, as a script: its exit code."""
    return subprocess.call([sys.executable, '-X', 'utf8', *words], cwd=HOST)


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('--test', action='store_true', help='tests/test_render.py, then the calibration')
    parser.add_argument('--calibration', action='store_true',
                        help="tools/render/facecheck.py: the engine against the exporter's renders")
    parser.add_argument('--show', action='store_true', help='tools/render/rendershow.py: a still of --model at --pose')
    parser.add_argument('--fit', action='store_true', help='tools/render/lightfit.py: the shading constants fitted')
    parser.add_argument('--model', default='cube', help='the exporter\'s model: cube or board')
    parser.add_argument('--pose', default='x45y45z45', help="the still's pose, each axis's degrees")
    args = parser.parse_args(argv)
    if not (args.test or args.calibration or args.show or args.fit):
        return ran(os.path.join('terminal', 'views', CONSOLE), '--model', args.model)
    code = ran(os.path.join('tests', suites_named.RENDER)) if args.test else 0
    if args.test or args.calibration:
        print("\n-- calibration against the exporter's renders --------------", flush=True)
        ran(os.path.join('tools', 'render', CALIBRATION))
    if args.show:
        print(flush=True)
        ran(os.path.join('tools', 'render', STILL), '--model', args.model, '--pose', args.pose)
    if args.fit:
        print('\n-- fitting the shading constants ---------------------------', flush=True)
        ran(os.path.join('tools', 'render', FIT))
    return code


if __name__ == '__main__':
    sys.exit(main())
