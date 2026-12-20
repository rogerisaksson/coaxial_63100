"""The robot's language model: chosen for this machine, its daemon tuned and started, pulled.

The server's program is each system's own to install; once it is here this is alike: coaxial_ollama.capability says
which tag, as the runner and dbg.py ask, coaxial_ollama.daemon the settings a long session needs and whether it answers.
"""
import os
import subprocess

from tools import HOST
from tools.setup import said

#: How often the daemon is asked after it was started, a couple of seconds between.
TRIES = 10


def chosen(report, tag, prefer):
    """The tag this machine runs: `tag` where one is named, else the capability's choice, its reasons said."""
    from coaxial_ollama import capability
    host = capability.probe()
    report.row(said.OK, 'this machine', host.line())
    if tag:
        report.row(said.OK, 'model choice', tag + '  (as asked)')
        return tag
    choice = capability.choose(host, prefer=prefer)
    report.row(said.OK, 'model choice', '%s  (%s)' % (choice.tag, choice.why))
    for warning in choice.warnings:
        report.row(said.NOTE, 'model choice', warning)
    if 'num_gpu' in choice.options:     # a split model wants the layer count on every call: dbg.py and the runner pass it
        report.left('%s runs split across GPU and CPU here: `dbg -m auto` passes num_gpu=%s, a bare `ollama run` does not'
                    % (choice.tag, choice.options['num_gpu']), later=True)
    return choice.tag


def _tuned(report):
    """The settings that keep the server from dying of std::bad_alloc partway through a bench session."""
    from coaxial_ollama import daemon
    name, what = 'daemon tuning', 'prompt cache off, checkpoints capped'
    changed = [] if report.check else daemon.tune()
    if changed:
        report.row(said.DONE, name, '%s - %s' % (', '.join(changed), what))
    elif daemon.tuned() is False:
        report.row(said.NOTE, name, 'the running daemon predates it - board_chat restarts it once')
    else:
        report.row(said.OK, name, what)


def _on_disk():
    """The models pulled here, read off the daemon's own folder where the daemon does not answer."""
    root = os.environ.get('OLLAMA_MODELS') or os.path.expanduser(os.path.join('~', '.ollama', 'models'))
    library = os.path.join(root, 'manifests', 'registry.ollama.ai', 'library')
    names = sorted(os.listdir(library)) if os.path.isdir(library) else []
    return ['%s:%s' % (name, tag) for name in names for tag in sorted(os.listdir(os.path.join(library, name)))]


def _served(report):
    """The models the daemon has, started where nothing answers; None where it still does not."""
    from coaxial_ollama import daemon
    name, tags = 'ollama serve', daemon.tags()
    if tags is None and report.check:
        held = _on_disk()
        report.row(said.OK, name, 'idle, started on demand - %d model(s) on disk' % len(held))
        return held
    if tags is None:
        report.row(said.DOING, name, 'nothing answers - started')
        daemon.started(daemon.ollama())
        tags = daemon.tags(tries=TRIES)
    if tags is None:
        report.row(said.FAILED, name, 'started, and nothing answers')
        return None
    held = [model['name'] for model in tags.get('models') or ()]
    report.row(said.OK, name, '%d model(s)%s' % (len(held), ': ' + ', '.join(held) if held else ''))
    return held


def laid(report, tag='', prefer='speed'):
    """The model on this machine's daemon: chosen, its daemon tuned and answering, pulled where it is not here."""
    from coaxial_ollama import daemon
    tag = chosen(report, tag, prefer)
    if daemon.ollama() is None:
        report.row(said.MISSING, 'model', tag)
        report.left('ollama pull ' + tag)
        return
    _tuned(report)
    held = _served(report)
    stem = tag.split(':')[0]            # by its stem, as coaxial_ollama/client.py's have() does
    have = [name for name in held or () if name.split(':')[0] == stem]
    if have:
        report.row(said.OK, 'model', ', '.join(have))
        return
    report.row(said.MISSING, 'model', tag)
    code = 1 if report.check or held is None else subprocess.call([daemon.ollama() or 'ollama', 'pull', tag], cwd=HOST)
    if code:
        report.left('ollama pull ' + tag)
    if not report.check:
        report.row(said.FAILED if code else said.DONE, 'model', tag)
