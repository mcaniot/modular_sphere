"""Scripted swarm expert: the whole swarm climbs the steps one sphere at a time."""

from __future__ import annotations

import numpy as np
from numpy.typing import NDArray

from modular_sphere.envs.swarm import ACT_DIM, GRAVITY, N_SPHERES, PUSH, STEP_X, Course, obs_slices


class SwarmClimbPolicy:
    """Scripted, centralised ant-like solution: the whole swarm climbs one sphere at a time.

    The sphere closest to the step face becomes the base; the others are climbers, in decreasing
    x order. The base holds against the face in line with the goal. Each climber in turn lines up
    behind the base (the next one waits at a staging point), both request a link, the climber
    pushes into the base and lifts, orbiting over it, then releases on top and rolls to its slot
    in the gathering zone. The last climber stays at the platform edge as a helper: it links with
    the base, which lifts and pivots over the helper onto the platform. Everyone then gathers.

    On a ``course`` of several steps, the swarm repeats this at each face: below the last step,
    released spheres wait on a line in front of the next face, out of the climbing lane, and the
    next step starts as soon as the base is up.
    """

    KV = 3.0
    BRAKE = 0.4
    VMAX = 0.8
    DAMPING = 0.69  # feed-forward of the slide damping
    ALIGN_TOL = 0.03
    TOP_MARGIN = 0.015
    STAGE = 0.3  # climber waits this far behind its slot until the base is in place [m]
    EDGE_X = STEP_X + 0.035  # helper centre on the platform, within link range of the base [m]
    SLOT_PITCH = 0.22  # hexagonal packing pitch of the gathering slots [m]
    PULL_HEIGHT = 0.25  # shaped pull: energy of a rest this far above the helper's centre [m] ...
    PUMP_BAND = 0.02  # ... reached with a lift ramp over this height [m]

    WAIT_X = 0.2  # waiting line behind the next face [m] ...
    WAIT_DY = 0.3  # ... its first slots this far from the climbing lane, then this pitch [m]

    def __init__(
        self, n_spheres: int = N_SPHERES, radius: float = 0.1, course: Course | None = None
    ) -> None:
        self.n, self.r = n_spheres, radius
        self.course = Course() if course is None else course
        self.slices = obs_slices(n_spheres)
        self.reset()

    def reset(self) -> None:
        self._level = 0  # index of the step being climbed
        self._roles: tuple[str, list[str]] | None = None
        self._k = 0  # index of the active climber, len(climbers) during the final pull-up
        self._lifting = False
        self._up: set[str] = set()  # spheres released on the platform

    def _track(
        self, o: NDArray[np.float64], target: NDArray[np.float64], vmax: float | None = None
    ) -> NDArray[np.float64]:
        err = target - o[self.slices["pos"]][:2]
        dist = max(float(np.linalg.norm(err)), 1e-9)
        v_des = (self.VMAX if vmax is None else vmax) * err / dist * min(1.0, dist / self.BRAKE)
        return self.KV * (v_des - o[self.slices["vel"]][:2]) + self.DAMPING * v_des

    def _slots(self, goal: NDArray[np.float64]) -> list[NDArray[np.float64]]:
        """``n`` hexagonal slots around the goal, farthest from the step first."""
        cells = [(0.0, 0.0)]
        ring = 1
        while len(cells) < self.n:
            for side in range(6):
                a0, a1 = np.deg2rad(60 * side), np.deg2rad(60 * (side + 1))
                corner0 = ring * np.array([np.cos(a0), np.sin(a0)])
                corner1 = ring * np.array([np.cos(a1), np.sin(a1)])
                for s in range(ring):
                    t = s / ring
                    cells.append(tuple((1 - t) * corner0 + t * corner1))
            ring += 1
        slots = [goal[:2] + self.SLOT_PITCH * np.asarray(c) for c in cells[: self.n]]
        return sorted(slots, key=lambda s: -s[0])

    def _wait_slots(self, face: float, y: float) -> list[NDArray[np.float64]]:
        """``n`` slots on a line in front of the next ``face``, alternating sides of the lane
        ``y``, closest first; slots past the side walls move to the other side."""
        lim = 2.0 - 3 * self.r
        dys = [self.WAIT_DY * (1 + j // 2) * (1 if j % 2 == 0 else -1) for j in range(4 * self.n)]
        ys = [v for v in (y + dy for dy in dys) if abs(v) <= lim][: self.n]
        if len(ys) < self.n:
            raise ValueError(f"no room for {self.n} waiting slots in front of a step")
        return [np.array([face - self.WAIT_X, v]) for v in ys]

    def _settled(self, o: NDArray[np.float64], xy: NDArray[np.float64],
                 tol: float | None = None) -> bool:  # fmt: skip
        """Sphere of observation ``o`` within ``tol`` (default ``ALIGN_TOL``) of ``xy``, at rest."""
        tol = self.ALIGN_TOL if tol is None else tol
        return bool(np.linalg.norm(o[:2] - xy) < tol and np.linalg.norm(o[3:5]) < 0.1)

    def _spots(self, face: float, y: float, back: float = -np.inf
               ) -> tuple[NDArray[np.float64], ...]:  # fmt: skip
        """Base, climber, staging and helper-edge spots of a climb at ``face`` on the lane ``y``;
        the staging point stays on the current floor, off the previous step's edge ``back``."""
        base = np.array([face - self.r - 0.01, y])
        climb = base - (2 * self.r + 0.03, 0.0)
        stage = np.array([max(climb[0] - self.STAGE, back + self.r + 0.05), y])
        edge = np.array([face + self.EDGE_X - STEP_X, y])
        return base, climb, stage, edge

    def _linked(self, o: NDArray[np.float64], i: int, j: int) -> bool:
        """Linked flag of sphere ``j`` in the observation ``o`` of sphere ``i``."""
        others = o[self.slices["others"]].reshape(self.n - 1, 7)
        return bool(others[(j - i) % self.n - 1, 6] > 0.5)

    def _lift(
        self, holder: NDArray[np.float64], lifter: NDArray[np.float64]
    ) -> NDArray[np.float64]:
        fy = self.KV * (holder[1] - lifter[1]) - lifter[4]  # stay in line with the holder
        return np.array([0.3, fy, 1.0, 1.0])

    def _pump(self, lifter: NDArray[np.float64], holder: NDArray[np.float64]) -> float:
        """Lift command of an energy-based swing-up (Astrom and Furuta, 2000): full lift until the
        lifter's specific energy relative to the holder, g dz + |v|^2 / 2 (free of the mass),
        approaches that of a rest ``PULL_HEIGHT`` above the holder, then a ramp down to zero."""
        pos, vel = self.slices["pos"], self.slices["vel"]
        e = GRAVITY * (lifter[pos][2] - holder[pos][2]) + 0.5 * float(lifter[vel] @ lifter[vel])
        gap = GRAVITY * self.PULL_HEIGHT - e
        return float(np.clip(gap / (GRAVITY * self.PUMP_BAND), 0.0, 1.0))

    def _climb_step(
        self,
        ob: NDArray[np.float64],
        oc: NDArray[np.float64],
        base_xy: NDArray[np.float64],
        climb_xy: NDArray[np.float64],
        stage_xy: NDArray[np.float64],
        lifting: bool,
    ) -> tuple[NDArray[np.float64], NDArray[np.float64], bool]:
        """Climb (the climber goes over the base): base and climber actions and the new
        lifting flag."""
        act_b, act_c = np.zeros(ACT_DIM), np.zeros(ACT_DIM)
        if not lifting:
            base_ready = np.linalg.norm(ob[:2] - base_xy) < self.ALIGN_TOL
            act_b[:2] = self._track(ob, base_xy)
            act_c[:2] = self._track(oc, climb_xy if base_ready else stage_xy)
            lifting = self._settled(ob, base_xy) and self._settled(oc, climb_xy)
        if lifting:
            act_b[:] = PUSH
            act_c[:] = self._lift(ob, oc)
        return act_b, act_c, lifting

    def _pull_step(
        self,
        ob: NDArray[np.float64],
        oh: NDArray[np.float64],
        base_xy: NDArray[np.float64],
        edge_xy: NDArray[np.float64],
        linked: bool,
        lifting: bool,
        shaped: bool = False,
    ) -> tuple[NDArray[np.float64], NDArray[np.float64], bool]:
        """Pull (the helper at the edge pulls the base up): base and helper actions and the new
        lifting flag. ``shaped`` meters the lift by energy (``_pump``) instead of full lift, which
        launches the base and can drag the helper off the edge (light spheres)."""
        act_b, act_h = np.zeros(ACT_DIM), np.zeros(ACT_DIM)
        if not lifting:
            act_b[:2] = self._track(ob, base_xy)
            act_h[:2] = self._track(oh, edge_xy, vmax=0.3)
            lifting = self._settled(ob, base_xy) and self._settled(oh, edge_xy)
        if lifting and not linked:
            act_h[:2] = self._track(oh, edge_xy, vmax=0.3)  # hold the edge, link first
            act_b[:] = PUSH
            act_h[3] = 1.0
        elif lifting:
            act_h[:] = PUSH
            act_b[:] = self._lift(oh, ob)
            if shaped:
                act_b[2] = self._pump(ob, oh)
        return act_b, act_h, lifting

    def act(self, obs: dict[str, NDArray[np.float64]]) -> dict[str, NDArray[np.float64]]:
        agents = sorted(obs, key=lambda a: int(a.rsplit("_", 1)[1]))
        o0 = obs[agents[0]]
        goal = o0[self.slices["pos"]] + o0[self.slices["goal_rel"]]
        course, level = self.course, self._level
        face, last = course.faces[level], level == len(course.faces) - 1
        back = course.faces[level - 1] if level > 0 else -np.inf
        base_xy, climb_xy, stage_xy, edge_xy = self._spots(face, goal[1], back)
        if self._roles is None:
            order = sorted(agents, key=lambda a: -obs[a][0])
            self._roles = (order[0], order[1:])
        base, climbers = self._roles
        ends = self._slots(goal) if last else self._wait_slots(course.faces[level + 1], goal[1])
        slots = dict(zip([*climbers, base], ends, strict=True))
        ob = obs[base]
        act = {a: np.zeros(ACT_DIM) for a in agents}
        for a in self._up:
            act[a][:2] = self._track(obs[a], slots[a])
        if self._k < len(climbers):  # a climber goes over the base
            climber = climbers[self._k]
            oc = obs[climber]
            act[base], act[climber], self._lifting = self._climb_step(
                ob, oc, base_xy, climb_xy, stage_xy, self._lifting
            )
            if self._lifting and oc[2] > course.floor(level) + 3 * self.r - self.TOP_MARGIN:
                self._up.add(climber)
                self._k, self._lifting = self._k + 1, False
        elif base not in self._up:  # the last climber, at the edge, pulls the base up
            helper = climbers[-1]
            oh = obs[helper]
            linked = self._linked(oh, agents.index(helper), agents.index(base))
            act[base], act[helper], self._lifting = self._pull_step(
                ob, oh, base_xy, edge_xy, linked, self._lifting
            )
            if self._lifting and linked and ob[2] > oh[2] + self.r and ob[0] > oh[0] - 0.05:
                self._up.add(base)
        elif not last and all(self._settled(obs[a], slots[a], 0.1) for a in agents):
            # everyone waits in front of the next face: next step, new roles
            self._level += 1
            self._roles, self._k, self._up, self._lifting = None, 0, set(), False
        return {a: np.clip(v, -1.0, 1.0) for a, v in act.items()}
