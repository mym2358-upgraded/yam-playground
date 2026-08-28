#!/usr/bin/env bash
# One-time setup. Creates the git repo, adds i2rt as a submodule, pins it to whatever
# commit lab42 pins, and syncs the venv.
#
#   bash scripts/bootstrap.sh                  # read the pin from ~/lab42
#   bash scripts/bootstrap.sh <sha>            # pin explicitly
#   LAB42=/path/to/lab42 bash scripts/bootstrap.sh
set -euo pipefail

cd "$(dirname "$0")/.."
ROOT="$PWD"
LAB42="${LAB42:-$HOME/lab42}"
EXPLICIT_PIN="${1:-}"

say() { printf '\033[1;36m==>\033[0m %s\n' "$*"; }
die() { printf '\033[1;31mERROR:\033[0m %s\n' "$*" >&2; exit 1; }

# --- git version -----------------------------------------------------------------
# --filter on submodule/clone needs >= 2.36. Ubuntu 22.04 ships 2.34.
GIT_VER=$(git --version | awk '{print $3}')
if [ "$(printf '%s\n2.36.0\n' "$GIT_VER" | sort -V | head -1)" != "2.36.0" ]; then
  die "git $GIT_VER is too old for blobless clones (need >= 2.36).
     sudo add-apt-repository ppa:git-core/ppa && sudo apt update && sudo apt install git"
fi

command -v uv >/dev/null || die "uv not found. curl -LsSf https://astral.sh/uv/install.sh | sh"

# --- build deps ------------------------------------------------------------------
# i2rt pulls ruckig, which has no wheel and compiles C++ at install time.
for pkg in gcc python3-dev; do :; done
if ! command -v gcc >/dev/null; then
  say "gcc missing -- run: sudo apt install build-essential python3-dev"
fi

# --- resolve the pin -------------------------------------------------------------
if [ -n "$EXPLICIT_PIN" ]; then
  PIN="$EXPLICIT_PIN"
  say "using explicit pin $PIN"
else
  [ -d "$LAB42/.git" ] || die "no lab42 checkout at $LAB42 (set LAB42=... or pass a sha)"
  # Prefer origin/main over the local HEAD: you may be sitting on a feature branch
  # whose submodule pointer differs from what the team actually runs.
  PIN=$(git -C "$LAB42" ls-tree origin/main submodules/i2rt 2>/dev/null | awk '{print $3}')
  [ -n "$PIN" ] || PIN=$(git -C "$LAB42" ls-tree HEAD submodules/i2rt | awk '{print $3}')
  [ -n "$PIN" ] || die "could not read lab42's i2rt pin (is submodules/i2rt registered?)"
  say "lab42 pins i2rt at $PIN"
fi

# --- repo ------------------------------------------------------------------------
if [ ! -d .git ]; then
  say "git init"
  git init -q
  git add -A
  git commit -qm "yam playground scaffold"
fi

# --- submodule -------------------------------------------------------------------
# Clone blobless first, then register. i2rt's full history is 300MB+ of binaries; a
# *shallow* clone does not help because the pin lags the tip, which forces git to
# deep-fetch anyway. --filter=blob:none fetches only the blobs for the checked-out
# commit (~7MB) and works regardless of where the pin sits.
if [ ! -e third_party/i2rt/.git ]; then
  say "cloning i2rt (blobless)"
  mkdir -p third_party
  git clone --filter=blob:none git@github.com:i2rt-robotics/i2rt.git third_party/i2rt
fi

say "checking out pin"
git -C third_party/i2rt fetch --filter=blob:none origin
git -C third_party/i2rt checkout -q --detach "$PIN"

if ! git config --file .gitmodules --get submodule.third_party/i2rt.path >/dev/null 2>&1; then
  say "registering submodule"
  git submodule add -f git@github.com:i2rt-robotics/i2rt.git third_party/i2rt
fi

git add .gitmodules third_party/i2rt 2>/dev/null || true
git commit -qm "pin i2rt to lab42's submodule commit ${PIN:0:12}" 2>/dev/null || say "pin already committed"

# Make pin bumps legible in diffs and status.
git config diff.submodule log
git config status.submodulesummary 1

# --- venv ------------------------------------------------------------------------
say "uv sync (compiles ruckig, ~20s)"
uv sync

say "done. Try:  uv run yam-read --seconds 3"
say "Real hardware:  uv run yam-read --no-sim --cfg.channel can0"
printf '\n\033[1;33mi2rt is pinned to %s\033[0m -- run scripts/sync_pin.sh to follow lab42.\n' "${PIN:0:12}"
