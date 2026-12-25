#!/usr/bin/env bash
# A red job's log tail as a comment on its commit, public like the repository: a red run is read without the Actions
# UI. Under what failed, the commands that repeat it: the whole run as its seed laid it, and one suite of it alone.
#
#     GH_TOKEN=... bash .github/red.sh LOG 'host (x86-64, Python 3.12, part 3/11, seed 1087)' [SEED RUNNER PYTHON]
set -u
log="$1" what="$2" seed="${3:-}" runner="${4:-}" python="${5:-}"

tail -c 60000 "$log" > tail.log 2>/dev/null || echo "no gate ran: a step before it failed" > tail.log
again=
if [ -n "$seed" ]; then
  gate="gh workflow run gate.yml --ref $GITHUB_REF_NAME" probe="gh workflow run probe.yml --ref $GITHUB_REF_NAME"
  again="$(printf '\nAgain: `%s -f seed=%s`; a suite of it alone: `%s -f probe=SUITE -f runner=%s -f python=%s`.' \
    "$gate" "$seed" "$probe" "$runner" "$python")"
fi
# from a file: a Windows runner's command line holds 32 767 characters, and a red there told nothing at all
{ printf 'CI %s failed.%s Log tail:\n\n~~~\n' "$what" "$again"; cat tail.log; printf '\n~~~\n'; } > body.md
gh api "repos/$GITHUB_REPOSITORY/commits/$GITHUB_SHA/comments" -F body=@body.md || true
