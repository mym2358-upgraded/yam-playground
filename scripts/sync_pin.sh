#!/usr/bin/env bash
# Re-pin i2rt to whatever lab42 currently pins, and show what changed.
# This is the entire update ritual. Run it whenever you pull lab42.
#
#   bash scripts/sync_pin.sh            # follow lab42's origin/main
#   bash scripts/sync_pin.sh --check    # report drift, change nothing
#   bash scripts/sync_pin.sh <sha>      # pin explicitly
set -euo pipefail

cd "$(dirname "$0")/.."
LAB42="${LAB42:-$HOME/lab42}"
SUB=third_party/i2rt
ARG="${1:-}"

say() { printf '\033[1;36m==>\033[0m %s\n' "$*"; }
die() { printf '\033[1;31mERROR:\033[0m %s\n' "$*" >&2; exit 1; }

[ -e "$SUB/.git" ] || die "$SUB is not checked out -- run scripts/bootstrap.sh first"

if [ "$ARG" = "--check" ] || [ -z "$ARG" ]; then
  [ -d "$LAB42/.git" ] || die "no lab42 checkout at $LAB42"
  git -C "$LAB42" fetch -q origin main 2>/dev/null || say "could not fetch lab42 (offline?), using local refs"
  WANT=$(git -C "$LAB42" ls-tree origin/main submodules/i2rt 2>/dev/null | awk '{print $3}')
  [ -n "$WANT" ] || WANT=$(git -C "$LAB42" ls-tree HEAD submodules/i2rt | awk '{print $3}')
else
  WANT="$ARG"
fi
[ -n "$WANT" ] || die "could not resolve target commit"

HAVE=$(git -C "$SUB" rev-parse HEAD)

echo
printf '  playground : %s  (%s)\n' "${HAVE:0:12}" "$(git -C "$SUB" describe --tags --always 2>/dev/null || echo '?')"
printf '  lab42      : %s\n' "${WANT:0:12}"

git -C "$SUB" fetch -q --filter=blob:none origin
UPSTREAM=$(git -C "$SUB" rev-parse origin/main 2>/dev/null || echo "")
if [ -n "$UPSTREAM" ]; then
  BEHIND=$(git -C "$SUB" rev-list --count "$WANT..$UPSTREAM" 2>/dev/null || echo "?")
  printf '  i2rt main  : %s  (lab42 is %s commits behind upstream)\n' "${UPSTREAM:0:12}" "$BEHIND"
fi
echo

if [ "$HAVE" = "$WANT" ]; then
  say "already in sync"
  exit 0
fi

say "changes between your pin and lab42's:"
git -C "$SUB" log --oneline --no-decorate "$HAVE..$WANT" 2>/dev/null | head -40 || true

# Config and robot-model changes alter physical behaviour, not just the API. Call them out.
CHANGED=$(git -C "$SUB" diff --name-only "$HAVE" "$WANT" -- 'i2rt/robots/config' 'i2rt/robot_models' 2>/dev/null || true)
if [ -n "$CHANGED" ]; then
  printf '\n\033[1;33m!! hardware data changed -- re-verify on the bench before trusting a saved trajectory:\033[0m\n'
  echo "$CHANGED" | sed 's/^/     /'
fi

if [ "$ARG" = "--check" ]; then
  echo
  say "--check: nothing changed. Re-run without it to apply."
  exit 0
fi

echo
git -C "$SUB" checkout -q --detach "$WANT"
git add "$SUB"
git commit -qm "bump i2rt pin to lab42's ${WANT:0:12}"
say "pinned. Re-running uv sync"
uv sync
say "done"
