"""What a change to the bootloader, a board's image or the wire's maps reaches: a prefix, its suites."""
from tools.dev.suites_named import (BASELINES, BOARD_IMAGE, BOOT, BOOT_CLIENT, BOOT_CORE, SIMULATED, STRUCTURE, WIRE,
                                    WIRE_MAP)

#: The bootloader's, the image's and the maps' rows of the path map (`touches.TOUCHES`) in its order.
BOOTS = (
    ('boot/',                                  (BOOT_CORE, BOOT_CLIENT, BOARD_IMAGE, WIRE_MAP, STRUCTURE)),
    ('host/coaxial/devices/boot.py',           (BOOT, BOOT_CLIENT, BOARD_IMAGE, STRUCTURE)),
    ('host/coaxial/devices/master.py',         (BOOT, BASELINES, STRUCTURE)),
    # Which image a board runs, the question about it and the record of its loads.
    ('host/coaxial/devices/owning.py',         (BOARD_IMAGE, BOOT_CLIENT, BASELINES, STRUCTURE)),
    ('host/coaxial/devices/answers.py',        (BOARD_IMAGE, BOOT_CLIENT, BASELINES, STRUCTURE)),
    # What runs where, and the commit that built it: the host that matches a board, laid from git.
    ('host/coaxial/devices/versions.py',       (BOARD_IMAGE, BASELINES, STRUCTURE)),
    ('host/coaxial/devices/lineage.py',        (BOARD_IMAGE, BASELINES, STRUCTURE)),
    ('host/tools/target/hosts.py',             (BOARD_IMAGE, BASELINES, STRUCTURE)),
    # The wire's kept maps and what is laid of them.
    ('host/tools/dev/wire_map',                (WIRE_MAP, STRUCTURE)),
    ('host/coaxial/comm/since.py',             (WIRE_MAP, SIMULATED, WIRE, STRUCTURE)),
    ('host/coaxial/devices/images.py',         (BOARD_IMAGE, STRUCTURE)),
    ('host/coaxial/devices/baselines.py',      (BOARD_IMAGE, BASELINES, BOOT, STRUCTURE)),
    ('host/tools/target/baselines.py',         (BASELINES, STRUCTURE)),
    ('host/coaxial/devices/loads.py',          (BOARD_IMAGE, STRUCTURE)),
    ('host/coaxial/simulated/boot.py',         (BOOT, BOOT_CORE, STRUCTURE)),
    ('host/tools/target/flash_nodes.py',       (BOOT, STRUCTURE)),
    ('host/tools/target/current.py',           (BOOT, BOARD_IMAGE, STRUCTURE)),
    # Git's hooks after a pull, a rebase and a checkout run that check.
    ('.githooks/post-',                        (BOOT,)),
)
