# This project's environment in the current shell (env.ps1's on Windows): source ./env.sh [--quiet]
#
# The environment setup.sh laid (.venv) active, then what host/tools/dev/shell.py says run: python in UTF-8,
# the tools it finds before PATH, its commands (cbuild, cflash and the rest) as functions, and COAXIAL_LAID where
# all the terminal runs on is here as setup laid it last (tools/setup/current.py).

coaxial_root="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
unset COAXIAL_LAID
if [ -f "$coaxial_root/.venv/bin/activate" ]; then
  # shellcheck disable=SC1091
  . "$coaxial_root/.venv/bin/activate"
  eval "$(python -X utf8 "$coaxial_root/host/tools/dev/shell.py" --sh ${1:+"$1"})"
elif [ "${1:-}" != --quiet ]; then
  echo "env.sh: no environment at $coaxial_root/.venv - run ./setup.sh" >&2
fi
