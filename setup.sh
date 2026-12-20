#!/usr/bin/env bash
# From a clone to the terminal on Linux or macOS (setup.ps1's on Windows): a Python CI runs made sure of, then
# host/tools/setup/unix.py on the same words, which does the rest (--help lists them):
#
#     ./setup.sh --check        every dependency, nothing installed: the plan (exit 0: nothing outstanding)
#     ./setup.sh [--yes]        the plan installed after one yes (--yes: none)
#     ./setup.sh --firmware     with the firmware's toolchain and Renode; --containers, --ollama, --warm, --all
#     ./setup.sh --page         the terminal's install page (host/tools/setup/page.py), as system_terminal.sh opens it
set -euo pipefail

root="$(cd "$(dirname "$0")" && pwd)"
have() { command -v "$1" >/dev/null 2>&1; }
# The Pythons CI runs host/ on, its floor and the newest, as setup.ps1 reads them: gate.yml's one stated default.
gate="$(sed -n "s/.*PYTHONS:.*'\([0-9. ]*\)'.*/\1/p" "$root/.github/workflows/gate.yml" | head -n 1)"
floor="${gate%% *}" newest="${gate##* }"
brewed() {  # Homebrew's folder on PATH: a new Mac's shells have it only after its own line in their profile
  local folder
  for folder in /opt/homebrew/bin /usr/local/bin; do
    if [ -x "$folder/brew" ] && ! have brew; then PATH="$folder:$PATH"; fi
  done
}
fits() {  # a python that runs, between the floor and the newest; macOS' own is a stub where no tools are installed
  case "$(uname -s) $1" in "Darwin /usr/bin/"*) xcode-select -p >/dev/null 2>&1 || return 1 ;; esac
  "$1" -c "import sys; n = lambda v: tuple(map(int, v.split('.'))); \
sys.exit(not n('$floor') <= sys.version_info[:2] <= n('$newest'))" >/dev/null 2>&1
}
found_python() {  # the newest first, then whatever python3 is, then a standalone one laid below
  local minor="${newest#3.}" candidate
  while [ "$minor" -ge "${floor#3.}" ]; do
    for candidate in "python3.$minor" "$HOME"/.local/share/uv/python/cpython-3."$minor".*/bin/python3."$minor"; do
      candidate="$(command -v "$candidate" 2>/dev/null || true)"
      if [ -n "$candidate" ] && fits "$candidate"; then echo "$candidate"; return 0; fi
    done
    minor=$((minor - 1))
  done
  candidate="$(command -v python3 2>/dev/null || true)"
  if [ -n "$candidate" ] && fits "$candidate"; then echo "$candidate"; fi
}
standalone() {  # a distribution whose python is older than the floor: CPython's standalone build, per user
  curl -LsSf https://astral.sh/uv/install.sh | env UV_INSTALL_DIR="$root/.cache/uv" UV_NO_MODIFY_PATH=1 sh
  "$root/.cache/uv/uv" python install "$newest"
}
install_python() {
  local sudo=""; [ "$(id -u)" -eq 0 ] || sudo="sudo"
  if [ "$(uname -s)" = Darwin ]; then
    if ! have brew; then  # it lays the command line tools - clang, git - with itself
      sudo -v
      NONINTERACTIVE=1 /bin/bash -c "$(curl -fsSL https://raw.githubusercontent.com/Homebrew/install/HEAD/install.sh)"
      brewed
    fi
    HOMEBREW_NO_ASK=1 brew install "python@$newest"  # on a terminal it asks y or n of what it would install
    return
  fi
  if have apt-get; then
    $sudo apt-get update -q
    $sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y -q python3 python3-venv python3-dev curl ca-certificates
  elif have dnf; then $sudo dnf install -y -q python3 python3-devel curl
  elif have zypper; then
    $sudo zypper --non-interactive install curl
    $sudo zypper --non-interactive install "python${newest/./}" "python${newest/./}-devel" || true
  elif have pacman; then $sudo pacman -Sy --noconfirm --needed python curl
  fi
  [ -n "$(found_python || true)" ] || standalone
}
asked() {  # the install page's still picture, before there is a python to draw it: Enter or I installs, Q leaves
  local key
  if ! [ -t 0 ] || ! [ -t 1 ]; then echo "nothing laid here yet: run ./setup.sh" >&2; return 1; fi
  printf '\033[2J\033[H'; cat "$root/setup/front.ans"
  while IFS= read -rsn1 key; do
    case "$key" in ''|i|I) printf '\033[2J\033[H'; return 0 ;; q|Q) printf '\033[2J\033[H'; return 1 ;; esac
  done
  return 1
}

case "$(uname -s)" in
  Linux|Darwin) ;;
  *) echo "setup.sh: $(uname -s) is neither Linux nor macOS - on Windows: setup.ps1" >&2; exit 2 ;;
esac
brewed
python="$(found_python || true)"
page=""; go=""
case " $* " in *" --page "*) page=yes ;; esac
if [ -z "$python" ]; then
  if [ -n "$page" ]; then
    asked || exit 1
    go="--go"
  else
    printf -- '-- plan\n  missing python                     none of %s-%s, what CI runs\n' "$floor" "$newest"
    case " $* " in
      *" --check "*) exit 1 ;;
      *" --yes "*) ;;
      *) read -r -p "  install python $newest ?  [y/N] " answer || answer=""
         case "$answer" in y|Y|yes) ;; *) echo "  nothing installed"; exit 1 ;; esac ;;
    esac
  fi
  install_python
  python="$(found_python || true)"
  [ -n "$python" ] || { echo "setup.sh: still no Python of $floor-$newest - read the output above" >&2; exit 1; }
fi
if [ -n "$page" ]; then exec "$python" -X utf8 "$root/host/tools/setup/page.py" $go; fi
exec "$python" -X utf8 "$root/host/tools/setup/unix.py" "$@"
