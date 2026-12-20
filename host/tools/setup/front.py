#!/usr/bin/env python3
"""The front page's choices kept for the install page, which comes before its packages.

    python -X utf8 host/tools/setup/front.py --write     # front.json, setup/front.ans and setup/fetch.ans written anew

front.json: each entry's key, name, kana and what it is, as the front page lists them (host/terminal/loader.py).
front.ans: the install page as it opens, still, 80 cells by 24; fetch.ans: the panel in its box's place while a python
is fetched. Both are what setup.sh and setup.ps1 show where there is no python yet to draw them, in the middle of the
terminal: the first line the picture's cells, then where the panel's words stand and its bar, which the shells fill in.
All written here, not by hand; tests/test_setup.py holds them to what this writes.
"""
import argparse
import json
import os
import sys

from tools import REPO
from tools.setup import page, pictures
from tools.setup.console import SIZE

#: The still pictures both shells show: the page, and the panel while its python is fetched.
STILL, FETCH = os.path.join(REPO, 'setup', 'front.ans'), os.path.join(REPO, 'setup', 'fetch.ans')


def entries():
    """[[key, name, kana, what]] of the front page's own list."""
    from terminal import loader
    from terminal.ui.chrome import KANA
    return [[key, name, KANA[name][0] if name in KANA else '', what.upper()]
            for key, name, what in loader.listing()[0]]


def picture(sheet):
    """A sheet as the shells read it: its cells, the rows of the panel's words and bar, the bar's column and cells, all
    from 0, as one line; then its rows."""
    told = sheet.cols, sheet.rows, pictures.WORD_Y, pictures.BAR_Y, pictures.BAR_X, pictures.BAR_W
    return '\n'.join([' '.join(map(str, told)), *sheet.lines()]) + '\n'


def texts():
    """{path: what it holds} of the three files."""
    listed = entries()
    return {page.FRONT: json.dumps({'written by': 'tools/setup/front.py --write, not by hand', 'entries': listed},
                                   ensure_ascii=False, indent=1) + '\n',
            STILL: picture(pictures.still(*SIZE, listed)), FETCH: picture(pictures.fetching())}


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('--write', action='store_true', help='the files written')
    args = parser.parse_args(argv)
    for path, text in texts().items():
        if args.write:
            with open(path, 'w', encoding='utf-8', newline='\n') as f:
                f.write(text)
        print('%s %s' % ('wrote' if args.write else 'holds', os.path.relpath(path, REPO)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
