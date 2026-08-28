# yam-playground

A small standalone repo for testing the YAM, pinned to **the same i2rt commit lab42 pins**.

Cloning lab42 is slow and heavy; this is ~7 MB of i2rt plus a few hundred lines. But it
deliberately does *not* drift from lab42: `scripts/sync_pin.sh` follows lab42's submodule
pointer, so anything that works here reproduces on a station.

## Setup

```bash
bash scripts/bootstrap.sh          # reads lab42's pin from ~/lab42, clones i2rt, uv sync
```

Needs `git >= 2.36`, `uv`, and `build-essential python3-dev` (i2rt compiles ruckig from
source at install time — there is no wheel).

If your lab42 checkout lives elsewhere: `LAB42=/path/to/lab42 bash scripts/bootstrap.sh`.
No lab42 at all? Pass the commit directly: `bash scripts/bootstrap.sh <sha>`.

## Staying in sync

```bash
bash scripts/sync_pin.sh --check   # am I drifting from lab42?
bash scripts/sync_pin.sh           # follow it, and uv sync
```

That is the whole update ritual. Run it whenever you pull lab42.

`--check` also reports how far behind upstream `i2rt/main` lab42's pin is, and flags when
a bump touches `i2rt/robots/config/` or `i2rt/robot_models/` — those change how the arm
*physically behaves* (motor types, kp/kd, gripper limits, gravity-comp model), not just
the API, so a saved trajectory is worth re-verifying on the bench after one.

## Run

Everything defaults to `sim=True`. `SimRobot` implements the same protocol as hardware and
is what i2rt's entire test suite runs on, so get the logic right there first.

```bash
uv run yam-read --seconds 5                          # read-only state loop
uv run yam-move --target 0 0 0 0 0 0 0.5             # ramp to a pose and hold
uv run yam-record record --out traj.npy --seconds 10
uv run yam-record replay --path traj.npy
```

On hardware, add `--no-sim` and name your station:

```bash
uv run yam-read --no-sim --cfg.channel can_right --cfg.arm yam_ultra_2
```

Bring the CAN buses up first (1 Mbit/s):

```bash
sudo bash third_party/i2rt/scripts/reset_all_can.sh
ip link show can0        # confirm 'state UP'
```

## The bit that will bite you

**`--cfg.arm` must match the physical arm.** The driver encodes every MIT-mode command
with the declared motor type's constants, so running a `yam_ultra_2` as `yam_ultra` is
**2.8× torque on joint 4**, with no error anywhere. i2rt's startup register checks catch
it; they are left enabled.

Variants: `yam`, `yam_pro`, `yam_ultra`, `yam_ultra_2`, `big_yam`.
Grippers: `linear_4310`, `crank_4310`, `linear_3507`, `flexible_4310`, `yam_teaching_handle`, `no_gripper`.

## Layout

```
yam_playground/robot.py      the ONLY module that imports i2rt (pin bumps stay a one-file diff)
yam_playground/safety.py     EStop, LoopTimer, RateClamp, ramp_to, hold
yam_playground/scripts/      read_state, move_to, record_replay
scripts/bootstrap.sh         one-time setup
scripts/sync_pin.sh          follow lab42's pin
third_party/i2rt             submodule, pinned (never edit — fixes go upstream)
```

## Conventions

Matched to lab42/i2rt so anything you graduate upstream passes their CI unchanged:
Python 3.11, `tyro` for CLIs (never argparse), ruff at 119 chars with `ANN` on, `logger`
not `print`.

## Safety rules encoded here

From `yam-abc-reproduce/CONTRIBUTING.md` — each one cost someone hours on hardware:

- Action limits are in **rad/s**, not radians, so they are control-rate invariant.
- Ramp to the first pose; never `command_joint_pos` a far target (the arm snaps).
- **E-STOP holds pose.** "Relax" is a different thing: zero torque, the arm goes limp and
  drops what it is holding. `hold()` is the former; nothing here relaxes for you.
- Every failure path tears down what it built — a half-built arm that keeps its control
  thread alive hammers the bus and makes every retry fail differently.
- Processes release hardware on the way out (SIGTERM handled; never rely on `kill -9`).
- Never poll a hardware bus from a background timer.
