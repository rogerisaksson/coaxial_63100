# The install page before there is a python to draw it, sourced by setup.sh: its box, then the panel that says how far
# the python of its own is, both still pictures of host/tools/setup/front.py's in the terminal's middle. A spinner and
# a bar are all that moves; host/tools/setup/page.py draws its first frame over the panel. setup/page.ps1 is Windows'.
# shellcheck shell=bash disable=SC2154
spins=(⠋ ⠙ ⠹ ⠸ ⠼ ⠴ ⠦ ⠧ ⠇ ⠏) turn=0 pid="" tty=""
left() {  # the terminal given back as it was, what was being fetched stopped and its part removed
  if [ -n "$pid" ]; then kill -- "-$pid" 2>/dev/null || true; rm -rf "$part"; fi
  if [ -n "$tty" ]; then stty "$tty"; fi
  printf '\033[?25h\033[?1049l'
}
picture() {  # a picture in the terminal's middle: its first line its cells, then where its words and its bar stand
  local line k=0 size; size="$(stty size 2>/dev/null || echo 24 80)"
  { read -r wide tall word_y bar_y bar_x bar_w
    top=$(((${size% *} - 1 - tall) / 2 + 1)) side=$(((${size#* } - wide) / 2 + 1))
    if [ "$top" -lt 1 ]; then top=1; fi; if [ "$side" -lt 1 ]; then side=1; fi
    printf '\033[2J'
    while IFS= read -r line; do printf '\033[%d;%dH%s' "$((top + k))" "$side" "$line"; k=$((k + 1)); done
  } < "$1"
}
worded() { printf '\033[%d;%dH\033[%sm%s \033[%sm%-46s\033[0m' "$((top + word_y))" "$((side + bar_x))" "$1" "$2" "$3" "$4"; }
turned() {  # the panel as it stands: the spinner and the bar by the bytes that are here
  local k bar="" got=0 word="FETCHING PYTHON $newest"
  if [ -d "$own" ]; then got="$bytes"
  elif [ -f "$part/archive" ]; then got=$(($(wc -c < "$part/archive")))
  elif ! reaches; then word="LAYING curl"; fi
  if [ "$got" -ge "$bytes" ]; then got="$bytes" word="CHECKING AND UNPACKING IT"; fi
  for ((k = 0; k < bar_w * got / bytes; k++)); do bar+="⣿"; done
  turn=$(((turn + 1) % ${#spins[@]}))
  worded '1;38;5;51' "${spins[turn]}" '1;38;5;44' "$word"
  printf '\033[%d;%dH\033[38;5;214m%s\033[0m' "$((top + bar_y))" "$((side + bar_x))" "$bar"
  printf '\033[%d;%dH\033[38;5;66m%3d%%  %d.%d OF %d.%d MB\033[0m' "$((top + bar_y))" "$((side + bar_x + bar_w + 1))" \
    "$((100 * got / bytes))" "$((got / 1000000))" "$((got / 100000 % 10))" "$((bytes / 1000000))" "$((bytes / 100000 % 10))"
}
key() { IFS= read -rsn1 pressed || pressed=q; }
offered() {  # the page's box: whether INSTALL was chosen
  picture "$root/setup/front.ans"
  while key; do case "$pressed" in ''|i|I) return 0 ;; q|Q) return 1 ;; esac; done
}
watched() {  # the python fetched under its panel, again at Enter where it failed: whether it is there
  local code
  if ! reaches && [ "$(id -u)" -ne 0 ]; then printf '\033[?1049l'; sudo -v || return 1; printf '\033[?1049h'; fi
  mkdir -p "$root/.cache/setup"
  while :; do
    picture "$root/setup/fetch.ans"
    # a group of its own, so that all of it can be stopped; the keyboard not its: apt sets a terminal it finds there
    # to wait for a key, and the panel stood still at the next one it looked for
    set -m; fetched < /dev/null > "$own.log" 2>&1 & pid=$!; set +m
    tty="$(stty -g)"; stty -icanon -echo min 0 time 1        # a key waited for a tenth of a second: the panel's pace
    while kill -0 "$pid" 2>/dev/null; do
      turned
      case "$(dd bs=1 count=1 2>/dev/null)" in q|Q) return 1 ;; esac
    done
    stty "$tty"; tty=""
    code=0; wait "$pid" 2>/dev/null || code=$?
    pid=""
    if [ "$code" -eq 0 ]; then return 0; fi
    rm -rf "$part"
    worded '1;38;5;196' '✗' '38;5;214' "$(why "$code")"
    printf '\033[%d;%dH\033[38;5;66m%-50s\033[0m' "$((top + bar_y))" "$((side + bar_x))" "ENTER: AGAIN  |  Q: EXIT"
    while key; do case "$pressed" in '') break ;; q|Q) return 1 ;; esac; done
  done
}
opened() {  # the page till its python is there: whether it is - left by Q or Ctrl-C, the terminal is as it was
  trap left EXIT
  printf '\033[?1049h\033[?25l'
  offered && watched
}
