#!/usr/bin/env python3
"""The setup steps alike on every system, run by the python setup lays into, their rows said.

    python -X utf8 host/tools/setup/shared.py hooks packages emulator          # laid, each where it was not
    python -X utf8 host/tools/setup/shared.py packages --check                 # looked at, nothing laid
    python -X utf8 host/tools/setup/shared.py packages --with leaks            # an optional set of packages too

setup.ps1 (setup/shared.ps1) and setup.sh (tools/setup/unix.py) run the same steps on the same lines (tools/setup/
said.py), so one recipe is kept, not one a shell: only what a system alone has - its package manager, its installers,
its python - is its own setup's. Standard library alone till `packages` has laid the rest.
"""
import argparse
import importlib.util
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from tools import HOST, REPO  # noqa: E402 - the standard library's alone, as this runs before what it installs
from tools.dev.suites_named import OLLAMA_TOOLS  # noqa: E402
from tools.setup import packages, ran, renode, said  # noqa: E402

#: Where git finds the repo's hooks; its filter: the editor's build preset read as the one the terminal runs
#: (.gitattributes, filter=preset), and the files it reads, whose size in the index an unfiltered checkout misstates.
HOOKS_KEY, HOOKS, FILTER = 'core.hooksPath', '.githooks', "sed -E 's#build/(Debug|Release)#build/Release#'"
FILTERED = ('.clangd', os.path.join('.vscode', 'c_cpp_properties.json'))
#: The firmware's presets, and what a build says of itself.
PRESETS, BUILT = ('Debug', 'Release'), re.compile(r'^BUILD\s+(\S+)\s+(.*)$', re.M)
#: The firmware's build and the emulator, in host/; the image the emulator runs.
BUILDS, EMULATES = os.path.join('tools', 'target', 'build_and_flash.py'), os.path.join('tools', 'emu', 'emulator.py')
IMAGE = os.path.join(REPO, 'build', PRESETS[0], 'coaxial_63100.elf')
#: The robot's meshes as the terminal lays them before its first page (host/terminal/warmup.py), each of their parts
#: counted as it is begun; the CAD kernel they are cut by, which an Intel Mac has no wheel of (host/requirements.txt).
KERNEL, MESHES = 'cadquery', (
    'from coaxial.graphics import head_coax as head; '
    'head.warm_robot_meshes(lambda share, what: print("%d%% %s" % (100 * share, what), flush=True)); '
    'assert head.robot_meshes_current(), "not laid"')
#: A suite that needs no board and no model: whether host/ runs at all.
SUITE = os.path.join('tests', OLLAMA_TOOLS)
#: What a step that imports the packages says where they are not laid.
WAITS = 'after the python packages above'


def _held(key, value):
    """Whether git's configuration here has `value` at `key`: a hooks folder by any path to this repo's own."""
    held = ran.git('config', '--get', key)[1]
    return held == value or (key == HOOKS_KEY and bool(held) and os.path.realpath(os.path.join(REPO, held)) in [
        os.path.join(checkout, HOOKS) for checkout in ran.checkouts()])


def hooks(report, _args):
    """The repo's own hooks and its filter in git's configuration of this checkout."""
    report.head('checkout')
    if not os.path.exists(os.path.join(REPO, '.git')) or ran.git('rev-parse', '--git-dir')[0]:
        report.row(said.NOTE, 'git hooks', 'no checkout here: a copy of the files, its changes held to no rule')
        return
    wanted = ((HOOKS_KEY, HOOKS, 'git hooks', 'a file past the token budget or setup faulting stops a commit'),
              ('filter.preset.clean', FILTER, 'git filter', "the editor's Debug or Release pick is no change"))
    for key, value, name, what in wanted:
        if _held(key, value):
            report.row(said.OK, name, what)
        elif report.check:
            report.row(said.MISSING, name, what)
            report.left('git config %s "%s"' % (key, value))
        else:
            ran.git('config', key, value)
            report.row(said.DONE, name, what)
    for path in () if report.check else FILTERED:   # its size taken anew, nothing staged (.githooks/pre-commit too)
        if ran.git('diff', '--quiet', '--', path)[0] == 0:
            ran.git('add', '--', path)


def cores(report, _args):
    """The host's C cores, each built where it is not and its warnings said, each asked again in a process of its own."""
    report.head('host cores')
    if report.check:
        return
    report.row(said.DOING, 'host cores', 'built where not yet')
    code, words = ran.heard([sys.executable, '-X', 'utf8', packages.LAID, 'cores'], cwd=HOST)
    warned = [text for text in words.splitlines() if ', warned ' in text]
    if code or warned:
        report.row(said.FAILED, 'host cores', warned[0] if warned else ran.last(words))
        report.left('python host/tools/dev/environment.py cores - read which core and why')
        return
    report.row(said.DONE, 'host cores', '%d built, none warned' % len(re.findall(r'^built ', words, re.M)))


def meshes(report, _args):
    """The robot's links and its head as the terminal draws them, minutes of a processor that its first opening would
    wait for; not laid here, it lays them itself: told, no fault."""
    if report.check:
        return
    report.head('drawings')
    if importlib.util.find_spec(KERNEL) is None:
        report.row(said.NOTE, 'robot meshes', 'no CAD kernel is made for this system and processor')
        return
    report.row(said.DOING, 'robot meshes', 'laid where not yet')
    code, words = ran.heard([sys.executable, '-X', 'utf8', '-c', MESHES], cwd=HOST)
    report.row(said.NOTE if code else said.DONE, 'robot meshes',
               'laid as the terminal opens: ' + ran.last(words) if code else 'links, head and face')


def firmware(report, _args):
    """Both images built from their sources, Debug and Release, each with no warning."""
    if report.check:
        return
    report.head('firmware')
    for preset in PRESETS:
        name = 'image ' + preset
        report.row(said.DOING, name, 'built')
        code, words = ran.heard([sys.executable, '-X', 'utf8', BUILDS, '--build-only', '--said', '--preset', preset],
                                cwd=HOST)
        told = BUILT.findall(words)
        if code == 0 and told and ' 0 warnings' in told[-1][1]:
            report.row(said.DONE, name, told[-1][1])
            continue
        report.row(said.FAILED, name, ' '.join(told[-1]) if told else ran.last(words))
        report.left('python host/tools/target/build_and_flash.py --build-only --preset %s - read its output' % preset)


def emulated(report, _args):
    """The Debug image run on the emulator until it answers the library."""
    if report.check:
        return
    report.head('emulated board')
    name = 'image on Renode'
    lacks = None if os.path.exists(IMAGE) else 'the build above did not leave one'
    lacks = lacks or (None if renode.found() else 'no Renode here')
    if lacks:
        report.row(said.NOTE, name, lacks)
        return
    report.row(said.DOING, name, 'asked through the library')
    code, word = ran.host(EMULATES, '--world', 'bench', '--check')
    report.row(said.FAILED if code else said.DONE, name, word)
    if code:
        report.left('python host/tools/emu/emulator.py --check - the image did not answer on Renode')


def notebooks(report, _args):
    """The papers in notebook_examples/ behind their sources, written and run (tools/notebooks/current.py)."""
    report.head('notebooks')
    if not packages.whole():
        report.row(said.MISSING, 'notebooks', WAITS)
        return
    if not report.check:
        report.row(said.DOING, 'notebooks', 'each held to its sources')
    code, behind = ran.host('-m', 'tools.notebooks.current', '--behind')
    if code == 0 and not behind:
        report.row(said.OK, 'notebooks', "each paper its sources', each run")
    elif code:
        report.row(said.FAILED, 'notebooks', behind)
        report.left('python -m tools.notebooks.current --behind failed - run it in host/')
    elif report.check:
        report.row(said.MISSING, 'notebooks', 'behind their sources: ' + behind)
        report.left('python -m tools.notebooks.current   (in host/)')
    else:
        report.row(said.DOING, 'notebooks', 'behind their sources: ' + behind)
        code, word = ran.host('-m', 'tools.notebooks.current')
        report.row(said.FAILED if code else said.DONE, 'notebooks', word if code else 'laid')
        if code:
            report.left('python -m tools.notebooks.current failed - run it in host/ and read which paper')


def suite(report, _args):
    """Whether host/ runs: a suite that needs no board and no model, to its end."""
    report.head('checks')
    if not packages.whole():
        report.row(said.MISSING, 'host test suite', WAITS)
        return
    if not report.check:
        report.row(said.DOING, 'host test suite', 'one that needs no board and no model')
    code, word = ran.host(SUITE)
    report.row(said.FAILED if code else said.OK, 'host test suite', word)
    if code:
        report.left('python tests/test_ollama_tools.py failed - run it in host/ and read the output')


def engine(report, _args):
    """The gate in containers here (tools/setup/containers.py)."""
    from tools.setup import containers
    containers.laid(report)


def path(report, _args):
    """The python a new shell, the hooks and .mcp.json find: the one setup lays into."""
    from tools.setup import shells
    shells.laid(report)


def kept(report, _args):
    """What setup laid kept as its inputs stand (tools/setup/current.py): the launcher asks nothing till one moves."""
    from tools.setup import current
    report.head('record')
    report.row(said.DONE, 'what setup laid', os.path.relpath(current.keep(), REPO).replace(os.sep, '/'))


def language(report, args):
    """The robot's language model on this machine's own daemon (tools/setup/model.py)."""
    from tools.setup import model
    if not packages.whole():
        report.row(said.MISSING, 'model', WAITS)
        return
    model.laid(report, args.model, args.prefer)


#: The steps by name, in the order setup runs them.
STEPS = {'hooks': hooks, 'path': path, 'packages': lambda report, args: packages.laid(report, args.words),
         'emulator': lambda report, _args: renode.laid(report), 'model': language, 'containers': engine, 'cores': cores,
         'meshes': meshes, 'firmware': firmware, 'emulated': emulated, 'notebooks': notebooks, 'suite': suite,
         'kept': kept}


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('steps', nargs='+', choices=sorted(STEPS), help='the steps, run in the order named')
    parser.add_argument('--check', action='store_true', help='looked at, nothing laid')
    parser.add_argument('--changes', action='store_true', help='what is there already unsaid')
    parser.add_argument('--with', dest='words', action='append', default=[], choices=packages.WORDS,
                        help='an optional set of packages too')
    parser.add_argument('--model', default='', help='the tag `model` pulls, not the one this machine carries')
    parser.add_argument('--prefer', default='speed', choices=('speed', 'capability'), help="what `model`'s choice is for")
    args = parser.parse_args(argv)
    # what the steps run finds this python as `python`, as a shell does after env.sh or env.ps1
    os.environ['PATH'] = os.path.dirname(sys.executable) + os.pathsep + os.environ.get('PATH', '')
    report = said.Report(check=args.check, changes=args.changes, child=True)
    for step in args.steps:
        STEPS[step](report, args)
    return 0


if __name__ == '__main__':
    sys.exit(main())
