#!/usr/bin/env bash
# From a clone to the terminal on Linux or macOS (setup.ps1's on Windows): the system's packages, this
# project's Python environment held to host/constraints.txt as CI and the Linux containers lay it, the C
# cores built for this host.
#
#     ./setup.sh --check        every dependency, nothing installed: the plan (exit 0: nothing outstanding)
#     ./setup.sh [--yes]        the plan installed after one yes (--yes: none)
#     ./setup.sh --firmware     with the firmware's toolchain: cmake, ninja, arm-none-eabi-gcc
#     ./setup.sh --ollama       with ollama, the server of the robot's language model
#     ./setup.sh --warm         the machines' control systems compiled too (tools.sim.warmed)
#
# Linux takes its packages from apt (sudo), macOS from Homebrew and the Xcode command line tools. The
# environment is .venv beside this file; every shell afterwards: source ./env.sh
set -euo pipefail

root="$(cd "$(dirname "$0")" && pwd)"
check=false yes=false firmware=false ollama=false warm=false
for arg in "$@"; do
  case "$arg" in
    --check) check=true ;;
    --yes) yes=true ;;
    --firmware) firmware=true ;;
    --ollama) ollama=true ;;
    --warm) warm=true ;;
    -h|--help) sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "setup.sh: $arg is none of --check --yes --firmware --ollama --warm" >&2; exit 2 ;;
  esac
done

os="$(uname -s)"
todo=()        # what the plan installs, a line each
packages=()    # the system's packages it asks for

casks=()       # macOS's casks, installed apart from its formulas

have() { command -v "$1" >/dev/null 2>&1; }
say() { printf '%-10s %s\n' "$1" "$2"; }

found_python() {  # the Python the environment is made of: 3.14 as the gate is, else 3.12, else any 3.12 or newer
  local candidate
  for candidate in python3.14 python3.12 python3; do
    if have "$candidate" && "$candidate" -c 'import sys; sys.exit(sys.version_info < (3, 12))' 2>/dev/null; then
      command -v "$candidate"
      return 0
    fi
  done
}
python="$(found_python || true)"

case "$os" in
  Linux)
    have apt-get || { echo "setup.sh: apt-get not found - install the packages below by hand" >&2; }
    [ -n "$python" ] || packages+=(python3 python3-venv python3-dev)
    [ -n "$python" ] && ! "$python" -c 'import ensurepip, venv' 2>/dev/null \
      && packages+=("python$("$python" -c 'import sys; print("%d.%d" % sys.version_info[:2])')-venv")
    # its headers, which the C extensions (quick, libm_quick) compile against: Ubuntu's Python comes without them
    [ -n "$python" ] && ! "$python" -c 'import os, sys, sysconfig
sys.exit(not os.path.isfile(os.path.join(sysconfig.get_paths()["include"], "Python.h")))' 2>/dev/null \
      && packages+=("python$("$python" -c 'import sys; print("%d.%d" % sys.version_info[:2])')-dev")
    have cc || packages+=(build-essential)
    have git || packages+=(git)
    # what MuJoCo's renderer and the views' GPU raster load, the packages CI's host job installs
    dpkg -s libegl1 libgl1-mesa-dri >/dev/null 2>&1 || packages+=(libegl1 libgl1-mesa-dri)
    if $firmware; then
      have cmake || packages+=(cmake)
      have ninja || packages+=(ninja-build)
      have arm-none-eabi-gcc || packages+=(gcc-arm-none-eabi)
    fi
    ;;
  Darwin)
    xcode-select -p >/dev/null 2>&1 || todo+=("xcode-select --install   (the C compiler: clang)")
    have brew || todo+=("Homebrew from https://brew.sh   (the packages below)")
    [ -n "$python" ] || packages+=(python@3.14)
    if $firmware; then
      have cmake || packages+=(cmake)
      have ninja || packages+=(ninja)
      have arm-none-eabi-gcc || casks+=(gcc-arm-embedded)
    fi
    ;;
  *) echo "setup.sh: $os is neither Linux nor macOS - on Windows: setup.ps1" >&2; exit 2 ;;
esac
if $ollama && ! have ollama; then
  todo+=("ollama   (https://ollama.com/download)")
fi

say machine "$os $(uname -m)"
say python "${python:-none of 3.12 or newer}"
venv="$root/.venv"
if [ -x "$venv/bin/python" ] && "$venv/bin/python" -c 'import mujoco, rich, numpy' 2>/dev/null; then
  say venv "$venv"
else
  todo+=("the environment $venv: host/requirements.txt held to host/constraints.txt, host itself editable")
fi
[ ${#casks[@]} -eq 0 ] || todo=("casks: ${casks[*]}" "${todo[@]}")
[ ${#packages[@]} -eq 0 ] || todo=("system packages: ${packages[*]}" "${todo[@]}")
if [ ${#todo[@]} -eq 0 ]; then
  say plan "nothing outstanding"
else
  printf 'plan:\n'; printf '  %s\n' "${todo[@]}"
fi
$check && exit $(( ${#todo[@]} > 0 ))
if [ ${#todo[@]} -gt 0 ] && ! $yes; then
  read -r -p "install the plan? [y/N] " answer
  case "$answer" in y|Y|yes) ;; *) echo "nothing installed"; exit 1 ;; esac
fi

if [ ${#packages[@]} -gt 0 ]; then
  if [ "$os" = Linux ]; then
    sudo=""; [ "$(id -u)" -eq 0 ] || sudo="sudo"
    $sudo apt-get update -q
    DEBIAN_FRONTEND=noninteractive $sudo apt-get install -y -q "${packages[@]}"
  else
    brew install "${packages[@]}"
  fi
fi
[ ${#casks[@]} -eq 0 ] || brew install --cask "${casks[@]}"
if $ollama && ! have ollama && [ "$os" = Darwin ]; then
  brew install ollama
fi
python="$(found_python || true)"
[ -n "$python" ] || { echo "setup.sh: still no Python 3.12 or newer" >&2; exit 1; }

# The environment, as .github/actions/inputs lays CI's: the requirements held to the constraints, the
# editable package's build requirements, then the package itself, no index asked for it.
if [ ! -x "$venv/bin/python" ]; then
  "$python" -m venv "$venv"
fi
build_requires() {  # the editable package's build-system requirements, a line each
  "$venv/bin/python" -c "import sys, tomllib; print('\n'.join(tomllib.load(open(sys.argv[1], 'rb'))['build-system']['requires']))" \
    "$root/host/pyproject.toml"
}
build_reqs=()
while IFS= read -r req; do [ -n "$req" ] && build_reqs+=("$req"); done < <(build_requires)
"$venv/bin/python" -m pip install -q --upgrade pip
"$venv/bin/python" -m pip install -q --retries 10 --timeout 60 -r "$root/host/requirements.txt" \
  -c "$root/host/constraints.txt" "${build_reqs[@]}"
"$venv/bin/python" -m pip install -q --no-deps --no-build-isolation -e "$root/host"

# The C cores built for this host once, before a page opens on them (the front page's warm-up builds the same).
# A core that cannot build goes on without its C, so each is asked again from the disk in a process of its own.
cd "$root/host"
cores=(raster quick aero mppi stand libm_quick wbc prefetch identify vision way native)
PYTHONUTF8=1 "$venv/bin/python" -X utf8 -c "
import importlib, sys
from tools.cores import build
for name in sys.argv[1:]:
    core = importlib.import_module('tools.cores.' + name)
    if not core.current():
        core.ensure()
for name, said in sorted(build.WARNED.items()):
    print('built     %s%s' % (name, ', warned %d times, the first: %s' % (len(said), said[0]) if said else ''))
" "${cores[@]}"
missing="$(PYTHONUTF8=1 "$venv/bin/python" -X utf8 -c "
import importlib, sys
print(' '.join(name for name in sys.argv[1:] if not importlib.import_module('tools.cores.' + name).current()))
" "${cores[@]}")"
[ -z "$missing" ] || { echo "setup.sh: not built: $missing - the compiler said why above" >&2; exit 1; }
if $firmware && have arm-none-eabi-gcc; then
  PYTHONUTF8=1 "$venv/bin/python" -X utf8 -m tools.target.current
fi
if $warm; then
  PYTHONUTF8=1 "$venv/bin/python" -X utf8 -m tools.sim.warmed
fi
echo "ready: source ./env.sh, then ./system_terminal.sh"
