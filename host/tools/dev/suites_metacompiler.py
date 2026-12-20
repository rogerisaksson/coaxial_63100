"""The static meta-compiler's suites (`suites.METACOMPILERS`): suites.py stood at its budget."""

from tools.dev.suites_named import (METACOMPILER, METACOMPILER_BUS, METACOMPILER_CRAFTS, METACOMPILER_JOINTS,
                                    METACOMPILER_PACK, METACOMPILER_RIG, METACOMPILER_SOLVER)

#: The meta-compiler's suites, last of the structure family in every run.
METACOMPILERS = (METACOMPILER, METACOMPILER_CRAFTS, METACOMPILER_RIG, METACOMPILER_SOLVER, METACOMPILER_JOINTS,
                 METACOMPILER_PACK, METACOMPILER_BUS)
