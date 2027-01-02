"""The board's models for a Renode: one source of them all, their assembly kept once compiled."""
import ctypes
import glob
import hashlib
import os
import re
import threading

from tools import REPO
from tools.emu.probes import find_renode

#: Where a Renode's work is written - its composed script, a limb's outgrows a command line - and the models kept.
WORK = os.path.join(REPO, 'build', 'emu')
#: A source's models compiled: the source's name less its ending, and the Renode's place hashed.
ASSEMBLY = '%s.%s.dll'

#: A model's `using` lines, and where its namespace opens: `one_source` moves the first inside the second.
_USING = re.compile(r'^using [^;(]+;[ \t]*\n', re.M)
_NAMESPACE = re.compile(r'^namespace [\w.]+\s*\{[ \t]*\n', re.M)


def one_source(lines):
    """`lines` with its models' includes (`include @x.cs`) as one loading of them all (`loading`), where the
    first stood. Renode compiles each included model an assembly of its own, against all it has loaded: the
    board's 15 took 5.9 s of a Renode's 15.4 to its machine and left it 517-1 166 MB private, 1 472 at its
    peak; one source 6.8 s, 355 MB, 480. Each model's `using` lines go inside its namespace, where they name
    what they did; the source lies in WORK under its text's hash, written once, whole, for every Renode laid
    beside - one a change of a model, and they are small."""
    models = [line for line in lines if line.startswith('include @') and line.endswith('.cs')]
    if not models:
        return lines
    parts = []
    for line in models:
        with open(os.path.join(REPO, line[len('include @'):]), encoding='utf-8') as f:
            text = f.read()
        body = _USING.sub('', text)
        opened = _NAMESPACE.search(body)
        if opened is None:
            raise RuntimeError('%s opens no namespace block to keep its using lines in' % line)
        parts.append(body[:opened.end()] + ''.join(_USING.findall(text)) + body[opened.end():])
    source = '\n'.join(parts)
    path = os.path.join(WORK, 'models_%s.cs' % hashlib.sha256(source.encode()).hexdigest()[:16])
    if not os.path.exists(path):
        _whole(path, source.encode())
    at = lines.index(models[0])
    return ([line for line in lines[:at] if line not in models] + loading(path)
            + [line for line in lines[at + 1:] if line not in models])


def _whole(path, data):
    """`data` at `path` whole or not at all: written beside it, then moved over; left where another holds the file."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    part = '%s.%d.%d' % (path, os.getpid(), threading.get_ident())
    with open(part, 'wb') as f:
        f.write(data)
    try:
        os.replace(part, path)
    except OSError:
        os.remove(part)


def assembly(source):
    """Where the models' source `source` is kept compiled, for the Renode this host runs: beside it, under the
    source's hash and the Renode's place."""
    return ASSEMBLY % (source[:-len('.cs')], hashlib.sha256(str(find_renode()).encode()).hexdigest()[:8])


def _short_nt(path):
    """Windows 8.3 short path for `path` when available, else `path`."""
    windll = getattr(ctypes, 'windll', None)
    if os.name != 'nt' or windll is None:
        return path
    buf = ctypes.create_unicode_buffer(32768)
    return buf.value if windll.kernel32.GetShortPathNameW(path, buf, len(buf)) else path


def renode_path(path):
    """Renode `@path` token, relative to `REPO` (or 8.3 short path on Windows) when spaced."""
    full = os.path.abspath(str(path))
    clean = full.replace(os.sep, '/')
    if not any(ch.isspace() for ch in clean):
        return '@' + clean
    try:
        rel = os.path.relpath(full, REPO).replace(os.sep, '/')
    except ValueError:
        rel = clean
    use_rel = not rel.startswith('..') and not any(ch.isspace() for ch in rel)
    return '@' + (rel if use_rel else _short_nt(full).replace(os.sep, '/'))


def _compiling(source):
    """The monitor's line that compiles the models' source `source`."""
    return 'include %s' % renode_path(source)


def loading(source):
    """The monitor's lines that load the models of `source`: their assembly as a Renode compiled it (`kept`), read
    in with no compiler - one board laid in 4.6 s against 7.8, 302 MB private against 413, 369 at its peak against
    522 -, the source compiled where no assembly is kept or Renode will not read the one kept. Renode's own
    cache of compiled models (`compiler-cache-enabled`) loads none back: it looks a cached assembly up by the
    name of a run gone."""
    kept_at = assembly(source).replace(os.sep, '/')
    if not os.path.exists(kept_at) or "'" in kept_at + source:
        return [_compiling(source)]
    return ['python', '"""', 'from Antmicro.Renode.Utilities import TypeManager', 'try:',
            "    TypeManager.Instance.ScanFile(r'%s')" % kept_at, 'except Exception:',
            "    monitor.Parse('%s')" % _compiling(source), '"""']


def source_of(lines):
    """The models' one source a script's `lines` load, None where they load none."""
    named = re.search(r'@(\S*models_[0-9a-f]{16}\.cs)', '\n'.join(lines))
    return os.path.normpath(os.path.join(REPO, named.group(1))) if named else None


def unmodelled(lines):
    """`lines` without their models' loading, compiled or read in: a Renode that holds the models already
    (`tools.emu.warm`) runs the rest."""
    source = source_of(lines)
    if source is None:
        return lines
    for block in (loading(source), [_compiling(source)]):
        for at in range(len(lines) - len(block) + 1):
            if lines[at:at + len(block)] == block:
                return lines[:at] + lines[at + len(block):]
    return lines


def kept(port, lines):
    """The assembly the Renode on `port` compiled of the models `lines` load, kept for the next (`assembly`):
    Renode leaves the one it compiled in its temp, and a Renode that read the kept one in compiled none."""
    source = source_of(lines)
    built = glob.glob(os.path.join(WORK, 'temp_%d' % port, 'renode-*', '*.dll'))
    if source is not None and len(built) == 1:
        with open(built[0], 'rb') as f:
            _whole(assembly(source), f.read())
