"""Move to a joint pose, safely: ramp there, hold, then release cleanly.

uv run yam-move --target 0 0 0 0 0 0 0.5
uv run yam-move --no-sim --cfg.channel can_right --target 0 -0.3 0.3 0 0 0 0.0 --duration-s 3
"""

from __future__ import annotations

import logging

import numpy as np
import tyro

from yam_playground.robot import ArmConfig, describe, open_robot
from yam_playground.safety import EStop, hold, ramp_to

logger = logging.getLogger(__name__)


def main(
    target: tuple[float, ...],
    cfg: ArmConfig = ArmConfig(),  # noqa: B008 - tyro reads the default for nested CLI args
    sim: bool = True,
    duration_s: float = 3.0,
    hold_s: float = 2.0,
) -> None:
    """Ramp the arm to a joint pose and hold it there.

    Args:
        target: Full joint vector [j0..j5, gripper]. Arm joints in radians.
        cfg: Arm identity (arm variant, gripper, CAN channel).
        sim: Use i2rt's SimRobot instead of real hardware.
        duration_s: How long the ramp takes. Longer is safer; do not go below ~1.5s
            for a pose far from the current one.
        hold_s: How long to hold the pose before releasing.
    """
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)-7s %(message)s")
    estop = EStop().install()
    goal = np.asarray(target, dtype=np.float64)

    with open_robot(cfg, sim=sim) as robot:
        describe(robot)
        start = np.asarray(robot.get_joint_pos(), dtype=np.float64)
        if goal.shape != start.shape:
            raise SystemExit(f"--target has {goal.shape[0]} values, robot has {start.shape[0]} dofs")

        travel = float(np.max(np.abs(goal - start)))
        logger.info("largest joint travel: %.3f rad at %.3f rad/s average", travel, travel / max(duration_s, 1e-6))
        if not sim and travel > 1.5:
            logger.warning("that is a long way to move on hardware -- confirm the arm is clear")

        if not ramp_to(robot, goal, duration_s=duration_s, estop=estop.event):
            hold(robot)
            return

        logger.info("holding for %.1fs", hold_s)
        deadline_ticks = int(hold_s * 50)
        import time

        for _ in range(deadline_ticks):
            if estop.is_set():
                break
            robot.command_joint_pos(goal)  # keep refreshing so the driver does not time out
            time.sleep(0.02)
        hold(robot)
        logger.info("done -- arm is still energized and holding; power off or relax deliberately")


def entrypoint() -> None:
    tyro.cli(main)


if __name__ == "__main__":
    entrypoint()
