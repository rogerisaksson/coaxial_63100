"""What a change to host/tools/dev/ reaches: the relay, its machines, the gate, the commit's rules."""
from tools.dev.suites import OLLAMA
from tools.dev.suites_named import (ATLAS, CI, CI_LEDGER, CONTAINER_RELAY, DEPENDS, DESK, LAYOUT, METACOMPILER, MIRRORS,
                                    OLLAMA_RUNNER, ORTHO_TEXTS, PLACED, PLATFORM, SETUP, SMART, SPREAD, STRUCTURE,
                                    VERIFIED, WALKED, WORKFLOW)

#: host/tools/dev/'s rows of the path map (`touches.TOUCHES`), before `('host/tools/', OLLAMA)`: a path takes the
#: first row that prefixes it (scope.pick), so a longer prefix stands above a shorter one of its own.
DEV = (
    ('host/tools/dev/pinned.py',               (DEPENDS, STRUCTURE)),
    ('host/tools/dev/depends.py',              (DEPENDS, STRUCTURE)),
    ('host/tools/dev/leak_audit.py',           (DEPENDS, STRUCTURE)),
    ('host/tools/dev/hang_audit.py',           (DEPENDS, STRUCTURE)),
    ('host/tools/dev/hang_static.py',          (DEPENDS, STRUCTURE)),
    ('host/tools/dev/pre_commit.py',           (DEPENDS, VERIFIED, STRUCTURE)),
    ('host/tools/dev/ci.py',                   (CI, VERIFIED, WORKFLOW, STRUCTURE)),
    # A commit told of its tree's whole relays: the relay keeps them, the pre-commit reads them (test_verified).
    ('host/tools/dev/verified.py',             (VERIFIED, STRUCTURE)),
    ('host/tools/dev/machine_detector.py',     (CI, WORKFLOW, SPREAD, STRUCTURE)),
    # The machines that stand in flags, walked or waiting (test_walked), and the commit's rule on them (test_layout).
    ('host/tools/dev/machines',                (WALKED, LAYOUT, STRUCTURE)),
    # The relay: its jobs' admission and cores (test_ci_ledger), a job sent its emulator's (test_placed).
    ('host/tools/dev/focus.py',                (CI, CI_LEDGER, PLACED, PLATFORM, STRUCTURE)),
    ('host/tools/dev/bookings.py',             (CI, CI_LEDGER, CONTAINER_RELAY, PLACED, STRUCTURE)),
    ('host/tools/dev/arithmetic.py',           (PLATFORM, CI, STRUCTURE)),
    ('host/tools/dev/metal.py',                (PLATFORM, CI, STRUCTURE)),
    ('host/tools/dev/ledger.py',               (CI, CI_LEDGER, CONTAINER_RELAY, STRUCTURE)),
    # The machine's cores, commit and processes: the relay's and the ledger's asks, the batch's widths.
    ('host/tools/dev/census.py',               (CI, CI_LEDGER, WORKFLOW, PLACED, STRUCTURE)),
    ('host/tools/dev/background.py',           (CI, STRUCTURE)),
    # A program's job: what a build and a setup step began ended with it.
    ('host/tools/dev/jobs.py',                 (CI, SETUP, STRUCTURE)),
    # The desk's own service: the wheel's app lowered while neither it nor a game is in front.
    ('host/tools/dev/foreground.py',           (DESK, STRUCTURE)),
    ('host/tools/dev/linux',                   (WORKFLOW, CONTAINER_RELAY, STRUCTURE)),
    ('host/tools/dev/workflow.py',             (WORKFLOW, SPREAD, STRUCTURE)),
    # What the gate asks of GitHub itself: a machine of a scarce platform, the spent runs, setup each tenth push.
    ('host/tools/dev/given.py',                (WORKFLOW, SPREAD, STRUCTURE)),
    ('host/tools/dev/run_tidy.py',             (SPREAD, STRUCTURE)),
    ('host/tools/dev/github.py',               (SPREAD, SETUP, STRUCTURE)),
    # Which platform of the gate each suite runs on at a seed, and those it does not run on yet.
    ('host/tools/dev/spread',                  (SPREAD, VERIFIED, STRUCTURE)),
    # The relay's choice of suites, the path map and the tiers: test_smart holds them.
    ('host/tools/dev/scope.py',                OLLAMA + (SMART,)),
    ('host/tools/dev/suites',                  OLLAMA + (SMART,)),
    ('host/tools/dev/suite_names.py',          OLLAMA + (SMART, MIRRORS)),
    ('host/tools/dev/touches',                 OLLAMA + (SMART,)),
    # The README, laid out of its source and the tree: test_layout holds it, a structural suite.
    ('host/tools/dev/readme.py',               (STRUCTURE, OLLAMA_RUNNER)),
    # The atlas, the maps it composes and the page it lays: test_atlas holds them to the tree.
    ('host/tools/dev/atlas',                   (ATLAS, STRUCTURE)),
    ('host/tools/dev/host_map.py',             (ATLAS, STRUCTURE)),
    ('host/tools/dev/target_map.py',           (ATLAS, STRUCTURE)),
    # What a page's keys read in a pseudoconsole as VS Code's terminal writes to it: Windows only, no suite runs it.
    ('host/tools/dev/conpty_input.py',         (STRUCTURE,)),
    # A VS Code of its own driven over DevTools: what a page makes of what VS Code hands it (no suite runs it).
    ('host/tools/dev/vscode_input.py',         (STRUCTURE,)),
    # The commit's rules on its texts and on what it adds, the ratchets and the tables they lay, the linters: the
    # pre-commit's own kits hold them (test_depends), the tables laid test_mirrors, the prose rule test_layout too.
    ('host/tools/dev/lint.py',                 (DEPENDS, STRUCTURE)),
    ('host/tools/dev/c_warned.py',             (DEPENDS, STRUCTURE)),
    ('host/tools/dev/unrun.py',                (DEPENDS, MIRRORS, STRUCTURE)),
    ('host/tools/dev/typed.py',                (DEPENDS, MIRRORS, STRUCTURE)),
    ('host/tools/dev/typed_rows.py',           (DEPENDS, MIRRORS, STRUCTURE)),
    ('host/tools/dev/misra',                   (DEPENDS, MIRRORS, STRUCTURE)),
    ('host/tools/dev/stacked',                 (DEPENDS, MIRRORS, STRUCTURE)),
    ('host/tools/dev/power10.py',              (DEPENDS, STRUCTURE)),
    ('host/tools/dev/measured.py',             (DEPENDS, STRUCTURE)),
    ('host/tools/dev/moves.py',                (DEPENDS, STRUCTURE)),
    ('host/tools/dev/bare_codes.py',           (DEPENDS, STRUCTURE)),
    ('host/tools/dev/known_numbers.py',        (DEPENDS, STRUCTURE)),
    ('host/tools/dev/magic_',                  (DEPENDS, MIRRORS, STRUCTURE)),
    ('host/tools/dev/once.py',                 (DEPENDS, MIRRORS, STRUCTURE)),
    ('host/tools/dev/named.py',                (DEPENDS, LAYOUT, STRUCTURE)),
    ('host/tools/dev/module_names.py',         (DEPENDS, MIRRORS, STRUCTURE)),
    ('host/tools/dev/doc_names.py',            (DEPENDS, MIRRORS, STRUCTURE)),
    ('host/tools/dev/schemes.py',              (DEPENDS, MIRRORS, STRUCTURE)),
    ('host/tools/dev/commit_rules.py',         (DEPENDS, PLATFORM, STRUCTURE)),
    ('host/tools/dev/incoming.py',             (DEPENDS, STRUCTURE)),
    ('host/tools/dev/blobs.py',                (DEPENDS, STRUCTURE)),
    ('host/tools/dev/hot_',                    (DEPENDS, ORTHO_TEXTS, STRUCTURE)),
    ('host/tools/dev/leak_',                   (DEPENDS, STRUCTURE)),
    ('host/tools/dev/hang_',                   (DEPENDS, STRUCTURE)),
    ('host/tools/dev/same_',                   (DEPENDS, STRUCTURE)),
    ('host/tools/dev/token_budget.py',         (DEPENDS, MIRRORS, METACOMPILER, STRUCTURE)),
    ('host/tools/dev/warned.py',               (DEPENDS, STRUCTURE)),
    ('host/tools/dev/within.py',               (DEPENDS, STRUCTURE)),
    ('host/tools/dev/enrolled.py',             (DEPENDS, SMART, STRUCTURE)),
    ('host/tools/dev/fused.py',                (DEPENDS, PLATFORM, STRUCTURE)),
    ('host/tools/dev/arity.py',                (DEPENDS, PLATFORM, STRUCTURE)),
)
