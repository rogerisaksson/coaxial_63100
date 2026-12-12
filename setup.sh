#!/usr/bin/env bash
# From a clone to the terminal on Linux or macOS (setup.ps1's on Windows): a Python 3.12 or newer made sure of,
# then host/tools/dev/setup_unix.py on the same words, which does the rest (--help lists them):
#
#     ./setup.sh --check        every dependency, nothing installed: the plan (exit 0: nothing outstanding)
#     ./setup.sh [--yes]        the plan installed after one yes (--yes: none)
#     ./setup.sh --firmware     with the firmware's toolchain: cmake, ninja, arm-none-eabi-gcc
#     ./setup.sh --ollama       with ollama, the server of the robot's language model
#     ./setup.sh --warm         the machines' control systems compiled too (tools.sim.warmed)
set -euo pipefail

root="$(cd "$(dirname "$0")" && pwd)"
have() { command -v "$1" >/dev/null 2>&1; }
found_python() {  # 3.14 as the gate is, else 3.12, else any 3.12 or newer
  local candidate
  for candidate in python3.14 python3.12 python3; do
    if have "$candidate" && "$candidate" -c 'import sys; sys.exit(sys.version_info < (3, 12))' 2>/dev/null; then
      command -v "$candidate"
      return 0
    fi
  done
}
python="$(found_python || true)"
if [ -z "$python" ]; then
  case "$(uname -s)" in
    Linux) packages=(python3 python3-venv python3-dev) ;;
    Darwin) packages=(python@3.14) ;;
    *) echo "setup.sh: $(uname -s) is neither Linux nor macOS - on Windows: setup.ps1" >&2; exit 2 ;;
  esac
  printf 'python     none of 3.12 or newer\nplan:\n  system packages: %s\n' "${packages[*]}"
  case " $* " in *" --check "*) exit 1 ;; esac
  case " $* " in
    *" --yes "*) ;;
    *) read -r -p "install python? [y/N] " answer
       case "$answer" in y|Y|yes) ;; *) echo "nothing installed"; exit 1 ;; esac ;;
  esac
  if [ "$(uname -s)" = Linux ]; then
    sudo=""; [ "$(id -u)" -eq 0 ] || sudo="sudo"
    $sudo apt-get update -q
    DEBIAN_FRONTEND=noninteractive $sudo apt-get install -y -q "${packages[@]}"
  else
    brew install "${packages[@]}"
  fi
  python="$(found_python || true)"
  [ -n "$python" ] || { echo "setup.sh: still no Python 3.12 or newer" >&2; exit 1; }
fi
exec "$python" "$root/host/tools/dev/setup_unix.py" "$@"
