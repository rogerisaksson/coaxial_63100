#!/usr/bin/env bash
# The terminal: the front page and the board's live views, one process (system_terminal.ps1's on Windows).
#
#     ./system_terminal.sh                       the front page, the board native:// (the firmware's cores here)
#     ./system_terminal.sh humanoid              straight to a page or an item by name
#     ./system_terminal.sh --port emulator://    the image on Renode; a serial port the bench's (/dev/ttyACM0)
#     ./system_terminal.sh --simulated           no cable: the stand-in
#     ./system_terminal.sh --frames 300          stop after so many frames - the smoke
#
# Best in a terminal that speaks the kitty keyboard protocol - VS Code 1.109's, kitty, WezTerm, foot, iTerm2,
# Ghostty -: keys held as held (WASD), not as their autorepeat (terminal.ui.kitty).
set -euo pipefail

root="$(cd "$(dirname "$0")" && pwd)"
# shellcheck disable=SC1091
. "$root/env.sh"
args=("$@")
case " $* " in
  *" --port "*|*" --port="*|*" --simulated "*) ;;
  *) args+=(--port native://) ;;
esac
cd "$root/host"
exec python -X utf8 -m terminal "${args[@]}"
