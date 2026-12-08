"""Scripted waypoint follower that solves the single-sphere course levels."""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray

from modular_sphere.envs.courses import LEVELS, OBS_SLICES, Level


class WaypointPolicy:
    """Velocity-tracking waypoint follower using only the observation and the level waypoints.

    Desired velocity points at the next waypoint (slowing down within ``BRAKE`` of it); the force
    is a proportional velocity feedback plus the feed-forward of the viscous damping.
    """

    KV = 3.0
    BRAKE = 0.6
    FINAL_SPEED = 0.8
    DAMPING = 0.69  # viscous damping feed-forward [N s/m]

    def __init__(self, level: int | Level) -> None:
        self.level = LEVELS[level] if isinstance(level, int) else level
        self.reset()

    def reset(self) -> None:
        self._i = 0

    def act(self, obs: NDArray[np.float64]) -> NDArray[np.float64]:
        pos, vel = obs[OBS_SLICES["pos"]][:2], obs[OBS_SLICES["vel"]][:2]
        wps = self.level.waypoints
        while (
            self._i < len(wps)
            and np.linalg.norm(np.asarray(wps[self._i][:2]) - pos) < wps[self._i][2]
        ):
            self._i += 1
        if self._i < len(wps):
            target, vmax = np.asarray(wps[self._i][:2]), wps[self._i][3]
        else:
            target, vmax = pos + obs[OBS_SLICES["goal_rel"]], self.FINAL_SPEED
        err = target - pos
        dist = max(float(np.linalg.norm(err)), 1e-9)
        v_des = vmax * err / dist * min(1.0, dist / self.BRAKE)
        return np.clip(self.KV * (v_des - vel) + self.DAMPING * v_des, -1.0, 1.0)
