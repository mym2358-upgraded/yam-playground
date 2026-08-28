"""Read-only state loop. Start here on any new station -- it commands nothing.

uv run yam-read                                  # sim
uv run yam-read --no-sim --cfg.channel can_right --cfg.arm yam_ultra_2
"""

from __future__ import annotations

import logging

import numpy as np
import tyro

from yam_playground.robot import ArmConfig, describe, open_robot
from yam_playground.safety import EStop, LoopTimer

logger = logging.getLogger(__name__)


def main(cfg: ArmConfig, sim: bool = True, hz: float = 30.0, seconds: float | None = None) -> None:
    """Print joint state at a fixed rate. Never commands the arm.

    Args:
        cfg: Arm identity (arm variant, gripper, CAN channel).
        sim: Use i2rt's SimRobot instead of real hardware. Default on, on purpose.
        hz: Read rate.
        seconds: Stop after this long. None runs until Ctrl-C.
    """
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)-7s %(message)s")
    estop = EStop().install()
    timer = LoopTimer(hz)
    ticks = 0
    limit = None if seconds is None else int(seconds * hz)

    with open_robot(cfg, sim=sim) as robot:
        describe(robot)
        while not estop.is_set() and (limit is None or ticks < limit):
            obs = robot.get_observations()
            q = np.asarray(obs.get("joint_pos", robot.get_joint_pos()), dtype=np.float64)
            print(
                f"\rq = {np.array2string(q, precision=4, suppress_small=True, floatmode='fixed')}", end="", flush=True
            )
            ticks += 1
            timer.sleep()
        print()
        if timer.overruns:
            logger.warning("%d/%d ticks overran %.1f Hz -- the loop body is too slow", timer.overruns, ticks, hz)


def entrypoint() -> None:
    tyro.cli(main)


if __name__ == "__main__":
    entrypoint()
