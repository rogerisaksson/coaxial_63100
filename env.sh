# This project's environment in the current shell (env.ps1's on Windows): source ./env.sh [--quiet]
#
# The environment setup.sh laid (.venv) active, then what host/tools/dev/shell.py says run: python in UTF-8,
# the tools it finds before PATH, and its commands (cbuild, cflash and the rest) as functions.

coaxial_root="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
if [ -f "$coaxial_root/.venv/bin/activate" ]; then
  # shellcheck disable=SC1091
  . "$coaxial_root/.venv/bin/activate"
  eval "$(python -X utf8 "$coaxial_root/host/tools/dev/shell.py" --sh ${1:+"$1"})"
else
  echo "env.sh: no environment at $coaxial_root/.venv - run ./setup.sh" >&2
fi
