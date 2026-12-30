"""What the atlas ties each page to: the robot's its own, each craft's loop in its own page's system."""
import importlib

ROBOT, FLYERS = 'host/terminal/pages/humanoid.py', ('quad', 'helicopter', 'ornithopter', 'aerobat')


def page_of(tree, name):
    """A page's node by its module's name."""
    return tree.at['host/terminal/pages/%s.py' % name]


def craft_of(name):
    """The craft the page `name` flies: the control system it lays (its COMPILED), the quad's page the heliquad, the helicopter's the 700 class one."""
    return importlib.import_module('terminal.pages.%s' % name).COMPILED


def test_each_page_comes_to_its_own(report):
    """The atlas's ties from symbol to symbol (tools/dev/atlas_calls.py) take a page's `run` to what it calls,
    none to the menu that starts every page nor to what a module imported runs as a script: the robot's pass's
    makers all the robot's, its law, stack and senses its own alone; the crafts' own the flyers' and
    theirs alone, none of them coming to its law; each craft's loop - the tick its view gives its runner,
    the sky and law it steps - in its system (terminal/views/atlas/apps.py, tools/dev/atlas_flow.py)."""
    import ast
    from terminal.views.atlas import apps, scene
    from tools.dev import atlas_calls, atlas_flow, atlas_tree
    tree = atlas_tree.build()
    systems, served, reached = apps.systems(tree), apps.served(tree), apps.reached(tree)
    robot, flyers = tree.at[ROBOT], {page_of(tree, f) for f in FLYERS}
    menu = any('host/terminal/menu.py::main' in keys for keys in reached.values())
    makers = {tree.up[n] for n in atlas_flow.makers(tree).values() if n >= 0}
    own = {scene.short(tree, f): {scene.short(tree, p) for p in ps} for f, ps in served.items()}
    robot_own = {f: own[f] for f in ('law/', 'stack/', 'senses/')}
    crafts = own.get('aircraft/', set())
    report.check("a page's run to what it calls, none to the menu; the robot's pass's makers the robot's, its law, "
                 "stack and senses its own alone", sum(map(len, tree.calls.values())) > 10000 and not menu
                 and makers <= systems[robot] and all(ps == {'humanoid.py'} for ps in robot_own.values()),
                 '%d ties; menu reached %s; the robot\'s own %s' % (sum(map(len, tree.calls.values())), menu, robot_own))
    report.check("the crafts' own the flyers' alone, none of them coming to the robot's law",
                 crafts == {scene.short(tree, p) for p in flyers}
                 and not any(f in systems[p] for p in flyers for f, ps in served.items() if robot in ps and len(ps) == 1),
                 'aircraft/ %s' % sorted(crafts))
    rows = dict(atlas_calls.named(ast.parse("import x\nx.y = 1\ndef main():\n    x.go()\nif __name__ == '__main__':\n"
                                            "    main()\nelse:\n    x.seen()\n")))
    scripts = [k for keys in reached.values() for k in keys if k.endswith('::' + atlas_calls.SCRIPT)]
    quad_main = sorted(scene.short(tree, p) for p in flyers if 'host/terminal/views/show_heliquad.py::main' in reached[p])
    report.check("a module imported runs its own code, a script's guard not - its else does -, the guard a row "
                 "of its own: no page comes to what another page's view runs as a script",
                 rows[''] == ['x', 'x.seen', 'x.y'] and rows[atlas_calls.SCRIPT] == ['main'] and not scripts
                 and quad_main == ['quad.py'], 'rows %s; the quad view\'s main reached by %s' % (rows, quad_main))
    ticks, flies = atlas_flow.ticks(tree), atlas_flow.flying(tree)
    loops = {}
    for f in FLYERS:
        page = page_of(tree, f)
        flown = {t for k in reached[page] for t in flies.get(k, ())}
        loops[f] = (sorted(t.split('/')[-2] for t in flown),
                    {n for t in flown for a, b, _k, _l in ticks[t] for n in (a, b)} <= systems[page])
    sky = tree.at['host/machine/aircraft/%s/sky.py' % craft_of('helicopter')]
    report.check("each craft flies the tick its own view gives its runner, its loop's files - the sky and law it "
                 "steps - in its system", all(names == [craft_of(f)] and held for f, (names, held) in loops.items())
                 and sky in systems[page_of(tree, 'helicopter')], str(loops))
