#!/usr/bin/env python3
"""Stop hook: an answer that does not open with the state it stands in is sent back, once.

CLAUDE.md asks it of every response and names the states in its table; told in words alone, 12 of 14 answers that ended a turn
had it (docs/findings/agent_text.md). Reads the hook's JSON on stdin; silent where the answer opens so, where one has been sent
back already - a turn never loops on this -, and where CLAUDE.md names no state.
"""
import json
import os
import re
import sys

#: The page that names the states; a state as it is written there and as an answer opens on it, bold or quoted at will.
TOLD, STATE = 'CLAUDE.md', re.compile(r'\[STATE \d: [A-Z]+\]')
OPENS = re.compile(r'[\s*`#>]*(\[STATE \d: [A-Z]+\])')
REASON = ('Every response opens with the state it stands in (CLAUDE.md): one of %s. Say that state first, then the answer '
          'again in few words.')


def states(root):
    """The states CLAUDE.md of `root` names, in order."""
    try:
        with open(os.path.join(root, TOLD), encoding='utf-8') as f:
            return list(dict.fromkeys(STATE.findall(f.read())))
    except OSError:
        return []


def last(event):
    """The answer that ends the turn: told by the event, else the last words of its transcript."""
    said = event.get('last_assistant_message')
    if isinstance(said, str):
        return said
    text = ''
    try:
        with open(event.get('transcript_path') or '', encoding='utf-8') as f:
            for line in f:
                row = json.loads(line)
                parts = (row.get('message') or {}).get('content') if row.get('type') == 'assistant' else None
                text = next((part['text'] for part in reversed(parts if isinstance(parts, list) else [])
                             if part.get('type') == 'text'), text)
    except (OSError, ValueError):
        return ''
    return text


def sent_back(event, root):
    """Why the turn `event` ends is not let end, None where it is."""
    named, said = states(root), last(event)
    opens = OPENS.match(said)
    if event.get('stop_hook_active') or not named or not said.strip() or (opens and opens.group(1) in named):
        return None
    return REASON % ', '.join(named)


def main():
    try:
        event = json.load(sys.stdin)
    except ValueError:
        return 0
    why = sent_back(event, os.environ.get('CLAUDE_PROJECT_DIR') or event.get('cwd') or os.getcwd())
    if why:
        print(json.dumps({'decision': 'block', 'reason': why}))
    return 0


if __name__ == '__main__':
    sys.exit(main())
