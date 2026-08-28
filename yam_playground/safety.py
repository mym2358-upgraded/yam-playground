"""Safety primitives every script here goes through.

The rules encoded below are not style preferences -- each one comes from a failure
that cost someone hours on real hardware (see yam-abc-reproduce/CONTRIBUTING.md):

* Action limits are specified in **rad/s**, not radians, so they are control-rate
  invariant. Never pass raw policy/IK output to the arms unclamped.
* The follower is eased to the first target rather than snapped to it.
* E-STOP means *stop commanding and hold pose*. It is not "relax" -- a relaxed arm
  goes limp and drops whatever it is holding.
* Every failure path tears down what it built. A half-built arm that keeps its
  control thread alive hammers the CAN bus at kHz rates and makes every retry fail
  differently.
"""

from __future__ import annotations

import logging
import signal
import time
from threading import Event
from types import FrameType

import numpy as np

logger = logging.getLogger(__name__)


class EStop:
    """A latching stop flag wired to SIGINT and SIGTERM.

    Install once at the top of a script. Every loop and every ramp polls it, so
    Ctrl-C stops commanding within one tick instead of unwinding through a traceback
    while the background control thread keeps driving the arm.
    """

    def __init__(self) -> None:
        self._event = Event()
        self._previous: dict[int, object] = {}

    def install(self) -> EStop:
        for sig in (signal.SIGINT, signal.SIGTERM):
            self._previous[sig] = signal.getsignal(sig)
            signal.signal(sig, self._handle)
        return self

    def _handle(self, signum: int, frame: FrameType | None) -> None:  # noqa: ARG002
        if not self._event.is_set():
            logger.warning("E-STOP (signal %s) -- ceasing commands, holding pose", signum)
        self._event.set()

    @property
    def event(self) -> Event:
        return self._event

    def is_set(self) -> bool:
        return self._event.is_set()

    def trip(self) -> None:
        self._event.set()


class LoopTimer:
    """Fixed-rate loop pacing on a monotonic deadline.

    Uses ``time.monotonic`` (never ``time.time``, which can step backwards under NTP)
    and sleeps to an absolute deadline rather than for a fixed duration, so the loop
    does not drift by the cost of the body on every tick.
    """

    def __init__(self, hz: float) -> None:
        if hz <= 0:
            raise ValueError("hz must be positive")
        self.dt = 1.0 / hz
        self._next: float | None = None
        self.overruns = 0

    def sleep(self) -> None:
        now = time.monotonic()
        if self._next is None:
            self._next = now + self.dt
            return
        self._next += self.dt
        remaining = self._next - now
        if remaining > 0:
            time.sleep(remaining)
        else:
            self.overruns += 1
            self._next = now  # we are late; re-anchor rather than sprint to catch up


class RateClamp:
    """Speed-based per-step action limiting.

    ``max_rad_s`` is the cap on how fast any single joint may be *asked* to move.
    Because the cap is a speed, changing the loop rate does not change how aggressive
    the motion is -- which is exactly why the limit is not expressed in radians.

    The gripper element is clamped separately: it is a normalized/raw axis rather than
    a joint angle, so a shared rad/s budget would be meaningless.
    """

    def __init__(self, max_rad_s: float = 1.0, max_gripper_per_s: float = 2.0, warn_every_s: float = 1.0) -> None:
        self.max_rad_s = max_rad_s
        self.max_gripper_per_s = max_gripper_per_s
        self._warn_every_s = warn_every_s
        self._last_warn = 0.0
        self.clamped_ticks = 0

    def __call__(self, current: np.ndarray, target: np.ndarray, dt: float) -> np.ndarray:
        current = np.asarray(current, dtype=np.float64)
        target = np.asarray(target, dtype=np.float64)
        if current.shape != target.shape:
            raise ValueError(f"shape mismatch: current {current.shape} vs target {target.shape}")

        budget = np.full(current.shape, self.max_rad_s * dt)
        budget[-1] = self.max_gripper_per_s * dt  # trailing element is the gripper

        delta = target - current
        excess = np.abs(delta) > budget
        if np.any(excess):
            self.clamped_ticks += 1
            now = time.monotonic()
            if now - self._last_warn >= self._warn_every_s:
                self._last_warn = now
                worst = int(np.argmax(np.abs(delta) - budget))
                logger.warning(
                    "action clamped on joint %d: requested %.4f rad this tick, allowed %.4f "
                    "(raise --max-rad-s only if you know why)",
                    worst,
                    float(delta[worst]),
                    float(budget[worst]),
                )
        return current + np.clip(delta, -budget, budget)


def ramp_to(
    robot: object,
    target: np.ndarray,
    duration_s: float = 2.0,
    hz: float = 100.0,
    estop: Event | None = None,
) -> bool:
    """Ease the arm from wherever it is to ``target`` before any streaming begins.

    This is the step people skip. ``command_joint_pos`` sets a target for the driver's
    background control thread; handing it a pose far from the current one makes the arm
    snap. Every replay path in i2rt ramps to waypoint 0 first.

    Implemented by interpolation rather than by calling ``robot.move_joints`` because
    that method blocks -- it cannot observe the E-STOP while it runs, and it does not
    exist on every Robot implementation.

    Returns True if the ramp completed, False if it was aborted.
    """
    target = np.asarray(target, dtype=np.float64).reshape(-1)
    start = np.asarray(robot.get_joint_pos(), dtype=np.float64).reshape(-1)
    if start.shape != target.shape:
        raise ValueError(f"target has {target.shape[0]} dofs, robot reports {start.shape[0]}")

    timer = LoopTimer(hz)
    steps = max(1, int(duration_s * hz))
    logger.info(
        "ramping to target over %.1fs (max joint delta %.3f rad)", duration_s, float(np.max(np.abs(target - start)))
    )

    for i in range(1, steps + 1):
        if estop is not None and estop.is_set():
            logger.warning("ramp aborted by E-STOP at %d/%d", i, steps)
            return False
        alpha = i / steps
        # Smoothstep: zero velocity at both ends, so the arm does not jerk on entry or exit.
        alpha = alpha * alpha * (3.0 - 2.0 * alpha)
        robot.command_joint_pos(start * (1.0 - alpha) + target * alpha)
        timer.sleep()
    return True


def hold(robot: object) -> None:
    """Stop moving but stay energized at the current pose.

    This is the E-STOP semantic. Deliberately NOT ``relax`` -- relaxing zeroes torque
    and the arm goes limp, dropping anything it holds and falling under gravity unless
    it is physically supported.
    """
    try:
        robot.command_joint_pos(robot.get_joint_pos())
    except Exception:  # noqa: BLE001 - a teardown path must never raise
        logger.exception("failed to command hold pose")
