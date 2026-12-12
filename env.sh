# This project's environment in the current shell (env.ps1's on Windows): source ./env.sh
#
# Python in UTF-8 whatever the locale, the environment setup.sh laid (.venv) active, and the firmware's build
# by its CMake preset: cbuild [Debug|Release]. The system's packages put their tools on PATH themselves.

export PYTHONUTF8=1
coaxial_root="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
if [ -f "$coaxial_root/.venv/bin/activate" ]; then
  # shellcheck disable=SC1091
  . "$coaxial_root/.venv/bin/activate"
else
  echo "env.sh: no environment at $coaxial_root/.venv - run ./setup.sh" >&2
fi

cbuild() {  # the firmware built by its CMake preset, Debug unless told
  (cd "$coaxial_root" && cmake --preset "${1:-Debug}" && cmake --build --preset "${1:-Debug}")
}
