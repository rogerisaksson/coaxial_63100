#!/usr/bin/env python3
"""The front page's choices kept for the install page, which comes before its packages.

    python -X utf8 host/tools/setup/front.py --write     # tools/setup/front.json and setup/front.ans written anew

front.json: each entry's key, name, kana and what it is, as the front page lists them (host/terminal/loader.py).
front.ans: the install page as it opens, still, 80 cells by 24: what setup.sh and setup.ps1 show where there is no
python yet to draw it. Both written here, not by hand; tests/test_setup.py holds them to what this writes.
"""
import argparse
import json
import os
import sys

from tools import REPO
from tools.setup import page
from tools.setup.console import SIZE

#: The still picture both shells show.
STILL = os.path.join(REPO, 'setup', 'front.ans')


def entries():
    """[[key, name, kana, what]] of the front page's own list."""
    from terminal import loader
    from terminal.ui.chrome import KANA
    return [[key, name, KANA[name][0] if name in KANA else '', what.upper()]
            for key, name, what in loader.listing()[0]]


def texts():
    """{path: what it holds} of both files."""
    listed = entries()
    return {page.FRONT: json.dumps({'written by': 'tools/setup/front.py --write, not by hand', 'entries': listed},
                                   ensure_ascii=False, indent=1) + '\n',
            STILL: '\n'.join(page.still(*SIZE, listed)) + '\n'}


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('--write', action='store_true', help='both files written')
    args = parser.parse_args(argv)
    for path, text in texts().items():
        if args.write:
            with open(path, 'w', encoding='utf-8', newline='\n') as f:
                f.write(text)
        print('%s %s' % ('wrote' if args.write else 'holds', os.path.relpath(path, REPO)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
