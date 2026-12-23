#!/usr/bin/env bash
# The terminal: the front page and the board's live views, one process - python -m terminal, its arguments
# passed on as given (-h lists them); system_terminal.ps1 is the same on Windows. Where COAXIAL_LAID is unsaid
# (env.sh) setup's page comes first (setup.sh --page): INSTALL on a machine with nothing laid, UPDATE where setup
# is behind the checkout, nothing asked where nothing is. Best in a terminal that speaks the kitty keyboard
# protocol (VS Code's, kitty, WezTerm, foot, iTerm2, Ghostty): keys held as held.
set -euo pipefail
root="$(cd "$(dirname "$0")" && pwd)"
# shellcheck disable=SC1091
. "$root/env.sh" --quiet
if [ -z "${COAXIAL_LAID:-}" ]; then
  bash "$root/setup.sh" --page || exit 1
  # shellcheck disable=SC1091
  . "$root/env.sh" --quiet
fi
cd "$root/host"
exec python -X utf8 -m terminal "$@"
