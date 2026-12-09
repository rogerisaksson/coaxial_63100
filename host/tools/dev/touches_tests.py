"""What a change to host/tests/'s shared kit modules reaches: each kit, its owning suites."""
from tools.dev.suites import (
    AERO_CORE, BEDSIDE, COMPILED, CONFORMANCE, CONTROLLER, CORE, EMULATOR,
    GROUNDWORK, SENSORLESS, WBC_CORE, WIRE,
)

#: host/tests/'s kit rows of the path map (`touches.TOUCHES`), before `('host/tests/', ())`.
TESTS = (
    ('host/tests/aero_kit.py',                 (AERO_CORE, WIRE, EMULATOR)),
    ('host/tests/cores_kit.py',                (WBC_CORE, COMPILED)),
    ('host/tests/emulator_kit.py',             (EMULATOR,)),
    ('host/tests/ground_kit.py',               (GROUNDWORK, BEDSIDE)),
    ('host/tests/atlas_kit.py',                ('test_views_atlas.py',)),
    ('host/tests/controller_kit.py',           (CONTROLLER,)),
    ('host/tests/controller_machine_kit.py',   (CONTROLLER,)),
    ('host/tests/conformance_bus_kit.py',      (CONFORMANCE, EMULATOR, WIRE)),
    ('host/tests/conformance_map_kit.py',      (CONFORMANCE, EMULATOR, WIRE)),
    ('host/tests/modbus_rtu_kit.py',           (CORE,)),
    ('host/tests/sensorless_commission_kit.py', (SENSORLESS,)),
    ('host/tests/sensorless_thermal_kit.py',   (SENSORLESS,)),
    ('host/tests/ollama_docs_kit.py',          ('test_ollama_tools.py',)),
    ('host/tests/ollama_tools_debug_kit.py',   ('test_ollama_tools.py',)),
    ('host/tests/ollama_tools_replies_kit.py', ('test_ollama_tools.py',)),
    ('host/tests/ollama_intent_kit.py',        ('test_ollama_prompt.py',)),
    ('host/tests/ollama_prompt_kit.py',        ('test_ollama_prompt.py',)),
    ('host/tests/ollama_link_pull_kit.py',     ('test_ollama_link.py',)),
    ('host/tests/ollama_runner_client_kit.py', ('test_ollama_runner.py',)),
    ('host/tests/ollama_runner_ui_kit.py',     ('test_ollama_runner.py',)),
)
