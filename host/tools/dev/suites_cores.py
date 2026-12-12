"""The C cores' suites, each core built for this host and run beside its twin (`suites` reads them)."""

CORE = 'test_modbus_core.py'

SHTP = 'test_shtp_core.py'

DRIVE = 'test_drive_core.py'
DRIVE_OBSERVER = 'test_drive_observer.py'

FILTER = 'test_filter_core.py'

#: The thermal envelope and the applications' networks as the C that will run on the board.
THERMAL, THERMAL_APP = 'test_thermal_core.py', 'test_thermal_app.py'

#: The acquisition engine as the C that will run on the board - the
#: ring, the window, the ladder, the tone, the live accumulator -
#: hardware-free; before, tested only by the
#: bench after a flash.
DAQ_CORE = 'test_daq_core.py'
BOARD_MEM = 'test_board_mem.py'

#: The bootloader's state machine as the C that will run - the chunk
#: stream, the bitmap, the seal - on a RAM flash, before any register
#: is touched (docs/BOOT.md).
BOOT_CORE = 'test_boot_core.py'
#: The host's client, `load` and the front door's own-image step through that C.
BOOT_CLIENT = 'test_boot_client.py'

#: machine/'s parts and feedback as the C a board will loop on, stepped beside
#: host/machine/rig/parts.py.
CTRL_CORE = 'test_ctrl_core.py'

#: What the motors turn (world/): loads and bodies against closed forms.
WORLD_CORE = 'test_world_core.py'

#: Model servos as bought (world/src/world_servo.c, `machine.body.rc_servo`): datasheet speeds, dead bands
#: and frames against closed forms, the twin the core's bits.
SERVO_CORE = 'test_servo_core.py'
