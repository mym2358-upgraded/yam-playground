"""The only module that imports i2rt.

Everything else in this package talks to the object this hands back, which satisfies
i2rt's ``Robot`` protocol (``get_joint_pos`` / ``command_joint_pos`` /
``get_observations`` / ``close``). Keeping the import boundary in one file is what makes
an i2rt pin bump a one-file diff instead of a repo-wide one.
"""

from __future__ import annotations

import dataclasses
import logging
from collections.abc import Iterator
from contextlib import contextmanager
from typing import Any

import numpy as np

logger = logging.getLogger(__name__)


@dataclasses.dataclass
class ArmConfig:
    """Station identity. Get `arm` wrong and nothing errors -- it just misbehaves.

    The driver encodes every MIT-mode command with the declared motor type's constants,
    so running a `yam_ultra_2` as `yam_ultra` silently rescales torque by 2.8x on joint 4.
    i2rt's startup register checks catch it, which is why they are left on below.
    """

    arm: str = "yam"  # yam | yam_pro | yam_ultra | yam_ultra_2 | big_yam
    gripper: str = "linear_4310"  # linear_4310 | crank_4310 | linear_3507 | flexible_4310 |
    #                               yam_teaching_handle | no_gripper
    channel: str = "can0"  # stations use udev names: can_left / can_right
    ee_mass: float | None = None  # extra end-effector mass for gravity comp, kg


@contextmanager
def open_robot(cfg: ArmConfig, sim: bool = True) -> Iterator[Any]:
    """Build a YAM and guarantee it is torn down.

    Note the default: ``sim=True``. ``SimRobot`` implements the same protocol as the
    hardware path and is what i2rt's entire test suite exercises, so develop against it
    and flip to ``--no-sim`` only once the logic is right.

    The try/except/finally is the point. If construction succeeds but the caller raises,
    a half-built arm that keeps its control thread alive keeps hammering the bus and makes
    every subsequent retry fail differently.
    """
    from i2rt.robots.get_robot import get_yam_robot
    from i2rt.robots.utils import ArmType, GripperType

    logger.info(
        "opening YAM arm=%s gripper=%s channel=%s sim=%s",
        cfg.arm,
        cfg.gripper,
        "sim" if sim else cfg.channel,
        sim,
    )
    robot = get_yam_robot(
        channel=cfg.channel,
        arm_type=ArmType.from_string_name(cfg.arm),
        gripper_type=GripperType.from_string_name(cfg.gripper),
        sim=sim,
        ee_mass=cfg.ee_mass,
    )
    try:
        yield robot
    finally:
        try:
            robot.close()
        except Exception:  # noqa: BLE001 - teardown must not mask the original error
            logger.exception("robot.close() failed")


def describe(robot: Any) -> None:
    """Log what the driver thinks it is holding. Run this before trusting anything else."""
    q = np.asarray(robot.get_joint_pos(), dtype=np.float64)
    logger.info("dofs=%d (arm joints + gripper)", q.shape[0])
    logger.info("joint_pos=%s", np.array2string(q, precision=4, suppress_small=True))

    info = robot.get_robot_info() or {}
    limits = info.get("gripper_limits")
    if limits is not None:
        lo, hi = float(limits[0]), float(limits[1])
        logger.info("gripper_limits (raw motor units) closed=%.4f open=%.4f span=%.4f", lo, hi, hi - lo)
        if abs(hi - lo) < 1e-3:
            logger.warning("gripper range is collapsed -- calibration likely failed, the jaws will barely move")
    for key in ("kp", "kd", "joint_limits", "gravity_comp_factor"):
        if key in info:
            logger.info("%s=%s", key, info[key])


def normalize_gripper(raw: float, limits: tuple[float, float] | None) -> float:
    """Raw gripper motor units -> [0, 1] where 0 is closed and 1 is open.

    i2rt speaks raw motor units; the 0-1 convention is a wrapper-level choice (it is what
    yam-abc-reproduce uses). Be explicit about which layer you are on -- this is the single
    most common source of confusion at the boundary.
    """
    if limits is None:
        return float(np.clip(raw, 0.0, 1.0))
    lo, hi = limits
    if hi == lo:
        return float(np.clip(raw, 0.0, 1.0))
    return float(np.clip((raw - lo) / (hi - lo), 0.0, 1.0))


def denormalize_gripper(norm: float, limits: tuple[float, float] | None) -> float:
    """[0, 1] -> raw gripper motor units."""
    if limits is None:
        return float(np.clip(norm, 0.0, 1.0))
    lo, hi = limits
    return float(lo + np.clip(norm, 0.0, 1.0) * (hi - lo))
