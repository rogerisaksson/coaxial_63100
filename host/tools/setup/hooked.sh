# Sourced by each hook: the python setup laid first on PATH - .venv's, the main checkout's where a worktree has none -
# so a commit from an editor or a plain shell finds it. On Windows setup puts its python on the user's PATH.
for venv in "$PWD/.venv" "$(git rev-parse --path-format=absolute --git-common-dir 2>/dev/null)/../.venv"; do
  if [ -x "$venv/bin/python" ]; then
    PATH="$venv/bin:$PATH"
    export PATH
    break
  fi
done
