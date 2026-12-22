#!/usr/bin/env bash
# From a clone to the terminal on Linux or macOS (setup.ps1's on Windows): a Python CI runs made sure of - the machine's
# own, else the one setup/python.txt names, fetched into .cache/setup -, then host/tools/setup/unix.py on the same
# words, which does the rest (--help lists them):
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
# This machine's row of setup/python.txt, none on a processor it has not, and the folder its python is kept in.
here="$(uname -s) $(uname -m)" bytes=0 digest="" url=""
while read -r system machine size sum from; do
  if [ "$system $machine" = "$here" ]; then bytes="$size" digest="$sum" url="$from"; fi
done < "$root/setup/python.txt"
own="$root/.cache/setup/python-${digest:0:12}"
part="$own.part"

fits() {  # a python that runs, between the floor and the newest; macOS' own is a stub where no tools are installed
  case "$(uname -s) $1" in "Darwin /usr/bin/"*) xcode-select -p >/dev/null 2>&1 || return 1 ;; esac
  "$1" -c "import sys; n = lambda v: tuple(map(int, v.split('.'))); \
sys.exit(not n('$floor') <= sys.version_info[:2] <= n('$newest'))" >/dev/null 2>&1
}
found_python() {  # the one fetched once: .venv stands on it, whatever a package brought since; then the newest of the
  local minor="${newest#3.}" candidate      # machine's, Homebrew's where no shell has its folder yet; then python3
  if [ -x "$own/bin/python3" ] && fits "$own/bin/python3"; then echo "$own/bin/python3"; return 0; fi
  while [ "$minor" -ge "${floor#3.}" ]; do
    for candidate in "python3.$minor" "/opt/homebrew/bin/python3.$minor" "/usr/local/bin/python3.$minor"; do
      candidate="$(command -v "$candidate" 2>/dev/null || true)"
      if [ -n "$candidate" ] && fits "$candidate"; then echo "$candidate"; return 0; fi
    done
    minor=$((minor - 1))
  done
  candidate="$(command -v python3 2>/dev/null || true)"
  if [ -n "$candidate" ] && fits "$candidate"; then echo "$candidate"; fi
}
reaches() { have tar && have gzip && { have curl || have wget; }; }
reaching() {  # what fetches and unpacks, by the system's package manager on an image that comes without
  local sudo=""; [ "$(id -u)" -eq 0 ] || sudo="sudo"
  if have apt-get; then
    $sudo apt-get update -q || true     # one source that does not answer: the install says whether it mattered
    $sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y -q curl ca-certificates tar gzip
  elif have dnf; then $sudo dnf install -y -q curl tar gzip
  elif have zypper; then $sudo zypper --non-interactive install curl tar gzip
  elif have pacman; then $sudo pacman -Sy --noconfirm --needed curl tar gzip
  fi
  reaches
}
fetched() {  # fetched and unpacked beside its place, held to its sum, tried, then put there whole: what failed its code
  rm -rf "$part" "$own" && mkdir -p "$part" || return 3
  reaches || reaching || return 5
  if have curl; then curl -fsSL --retry 3 -o "$part/archive" "$url"; else wget -q -O "$part/archive" "$url"; fi || return 1
  if have sha256sum; then sha256sum "$part/archive"; else shasum -a 256 "$part/archive"; fi | grep -q "^$digest" || return 2
  tar -xzf "$part/archive" -C "$part" || return 3
  fits "$part/python/bin/python3" || return 4
  mv "$part/python" "$own" && rm -rf "$part"
}
why() {  # what a code of `fetched` says, in the panel and without it
  local host="${url#https://}"
  case "$1" in
    1) echo "NO ANSWER FROM ${host%%/*}: IS THERE A NETWORK?" ;;
    2) echo "NOT THE BYTES ITS SUM SAYS: FETCHED WRONG" ;;
    3) echo "IT DOES NOT UNPACK: IS THE DISK FULL?" ;;
    5) echo "NO curl, wget OR tar HERE: LAY THEM FIRST" ;;
    *) echo "IT DOES NOT RUN HERE: LAY PYTHON $floor-$newest" ;;
  esac
}

case "$(uname -s)" in
  Linux|Darwin|FreeBSD) ;;
  *) echo "setup.sh: $(uname -s) is none of Linux, macOS and FreeBSD - on Windows: setup.ps1" >&2; exit 2 ;;
esac
python="$(found_python || true)"
page="" go=""
case " $* " in *" --page "*) page=yes ;; esac
if [ -z "$python" ]; then
  if [ -z "$url" ]; then echo "setup.sh: no python to fetch for $here - lay one of $floor-$newest and run again" >&2; exit 1; fi
  if [ -n "$page" ]; then
    if ! [ -t 0 ] || ! [ -t 1 ]; then echo "nothing laid here yet: run ./setup.sh" >&2; exit 1; fi
    # shellcheck disable=SC1091
    . "$root/setup/page.sh"
    opened || exit 1
    go="--go"
  else
    printf -- '-- plan\n  missing python                     none of %s-%s, what CI runs\n' "$floor" "$newest"
    case " $* " in
      *" --check "*) exit 1 ;;
      *" --yes "*) ;;
      *) read -r -p "  fetch python $newest into .cache/setup ?  [y/N] " answer || answer=""
         case "$answer" in y|Y|yes) ;; *) echo "  nothing installed"; exit 1 ;; esac ;;
    esac
    fetched || { code=$?; rm -rf "$part"; echo "setup.sh: $(why "$code") - then run again" >&2; exit 1; }
  fi
  python="$own/bin/python3"
fi
if [ -n "$page" ]; then exec "$python" -X utf8 "$root/host/tools/setup/page.py" $go; fi
exec "$python" -X utf8 "$root/host/tools/setup/unix.py" "$@"
