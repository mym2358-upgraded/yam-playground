"""Record a trajectory by hand-guiding, then replay it under a rate clamp.

Same shape as i2rt/examples/record_replay_trajectory, with the two things that example
leaves to you: an E-STOP that actually interrupts, and a rad/s clamp on replay.

    uv run yam-record record --out ./traj.npy --seconds 10
    uv run yam-record replay --path ./traj.npy            # sim
    uv run yam-record replay --path ./traj.npy --no-sim --cfg.channel can_right

Recording on real hardware assumes the arm is backdrivable (teaching handle, or an arm
you have deliberately relaxed). This script does not relax it for you -- a relaxed arm
goes limp and falls unless it is supported.
"""

from __future__ import annotations

import logging
from pathlib import Path

import numpy as np
import tyro

from yam_playground.robot import ArmConfig, describe, open_robot
from yam_playground.safety import EStop, LoopTimer, RateClamp, hold, ramp_to

logger = logging.getLogger(__name__)


def record(
    out: Path = Path("./traj.npy"),
    cfg: ArmConfig = ArmConfig(),  # noqa: B008
    sim: bool = True,
    hz: float = 30.0,
    seconds: float = 10.0,
) -> None:
    """Capture joint positions at a fixed rate. Commands nothing.

    Args:
        out: Where to write the .npy bundle (trajectory + timestamps + rate).
        cfg: Arm identity.
        sim: Use SimRobot.
        hz: Sample rate. 30 Hz is the house standard for teleop and policy alike.
        seconds: Recording length. Ctrl-C stops early and still saves.
    """
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)-7s %(message)s")
    estop = EStop().install()
    timer = LoopTimer(hz)
    frames: list[np.ndarray] = []
    stamps: list[float] = []

    import time

    with open_robot(cfg, sim=sim) as robot:
        describe(robot)
        logger.info("recording %.1fs at %.0f Hz -- move the arm now (Ctrl-C to stop early)", seconds, hz)
        for _ in range(int(seconds * hz)):
            if estop.is_set():
                break
            frames.append(np.copy(np.asarray(robot.get_joint_pos(), dtype=np.float64)))
            stamps.append(time.time())
            timer.sleep()

    if not frames:
        logger.error("nothing recorded")
        return
    out.parent.mkdir(parents=True, exist_ok=True)
    np.save(
        out,
        {
            "trajectory": np.asarray(frames),
            "timestamps": np.asarray(stamps),
            "frequency": hz,
            "arm": cfg.arm,
            "gripper": cfg.gripper,
        },
    )
    logger.info("saved %d frames (%.1fs) to %s", len(frames), len(frames) / hz, out)


def replay(
    path: Path = Path("./traj.npy"),
    cfg: ArmConfig = ArmConfig(),  # noqa: B008
    sim: bool = True,
    max_rad_s: float = 1.0,
    approach_s: float = 3.0,
    speed: float = 1.0,
) -> None:
    """Ramp to the first frame, then stream the rest under a speed clamp.

    Args:
        path: The .npy bundle written by `record`.
        cfg: Arm identity. A trajectory recorded on one arm variant is not portable to
            another -- the gripper units and joint limits differ.
        sim: Use SimRobot.
        max_rad_s: Per-joint speed cap. The clamp is in rad/s so it stays meaningful
            if you change the replay rate.
        approach_s: Ramp duration to the first frame. This is the step that stops the
            arm snapping when it starts somewhere else.
        speed: Playback rate multiplier. >1 replays faster; the clamp still applies.
    """
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)-7s %(message)s")
    estop = EStop().install()

    data = np.load(path, allow_pickle=True).item()
    traj = np.asarray(data["trajectory"], dtype=np.float64)
    hz = float(data.get("frequency", 30.0)) * speed
    recorded_arm = data.get("arm")
    if recorded_arm and recorded_arm != cfg.arm:
        logger.warning("trajectory was recorded on '%s' but you are replaying on '%s'", recorded_arm, cfg.arm)

    clamp = RateClamp(max_rad_s=max_rad_s)
    timer = LoopTimer(hz)

    with open_robot(cfg, sim=sim) as robot:
        describe(robot)
        if np.asarray(robot.get_joint_pos()).shape != traj[0].shape:
            raise SystemExit(
                f"trajectory has {traj.shape[1]} dofs, robot has {np.asarray(robot.get_joint_pos()).shape[0]}"
            )

        if not ramp_to(robot, traj[0], duration_s=approach_s, estop=estop.event):
            hold(robot)
            return

        logger.info("replaying %d frames at %.0f Hz, clamped to %.2f rad/s", len(traj), hz, max_rad_s)
        commanded = np.copy(traj[0])
        for i, frame in enumerate(traj):
            if estop.is_set():
                logger.warning("E-STOP at frame %d/%d", i, len(traj))
                break
            commanded = clamp(commanded, frame, timer.dt)
            robot.command_joint_pos(commanded)
            timer.sleep()

        hold(robot)
        if clamp.clamped_ticks:
            logger.warning(
                "%d/%d frames hit the clamp -- replay lagged the recording, raise --max-rad-s or slow it with --speed",
                clamp.clamped_ticks,
                len(traj),
            )
        logger.info("done")


def entrypoint() -> None:
    tyro.cli({"record": record, "replay": replay})


if __name__ == "__main__":
    entrypoint()
