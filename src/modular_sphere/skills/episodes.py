"""Scheduler episodes with the active skill call of every sphere at every step, the data of the
per-skill world models (``skills.world_model``)."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

import numpy as np
from numpy.typing import NDArray

from modular_sphere.data.base import ArrayDataset
from modular_sphere.envs.swarm import ACT_DIM, Course, SphereSwarmStepEnv
from modular_sphere.skills.core import SkillCall
from modular_sphere.skills.scheduler import SkillScheduler

Array = NDArray[np.float64]
SKILL_IDS = {"idle": 0, "roll": 1, "climb": 2, "pull": 3}
N_CATS = 2 * len(SKILL_IDS)  # skill id * 2 + role in the call
MAX_FACES = 3
STEP_KEYS = ("links", "cat", "ref", "rise", "group")


def _slot(items: list[Any], item: Any) -> int:
    """Index of ``item`` in ``items`` by identity, appended first if new."""
    if not any(item is x for x in items):
        items.append(item)
    return next(k for k, x in enumerate(items) if x is item)


def course_faces(course: Course) -> Array:
    """(face x, floor in front, rise) of each step face, nan padded to ``MAX_FACES`` rows."""
    f = np.full((MAX_FACES, 3), np.nan)
    f[: len(course.faces)] = [
        (x, course.floor(k), course.rises[k]) for k, x in enumerate(course.faces)
    ]
    return f


def call_ref(call: SkillCall) -> Array:
    """Frame of a call: origin (x, y, z) as in ``skill_features`` and the step rise."""
    x0 = float(call.target[0]) if call.name == "roll" else call.face
    return np.array([x0, float(call.target[1]), call.floor, call.rise])


@dataclass
class Episodes(ArrayDataset):
    """Scheduler episodes padded to ``T`` steps: states (E, T+1, N, 9), executed actions
    (E, T, N, 4), links (E, T, N, N), valid steps (E, T); per step and sphere: category
    ``cat`` (skill id * 2 + role), call frame origin ``ref`` (nan: idle, own frame), call rise,
    and ``group`` (call index, ``-1 - i`` for idle sphere ``i``); course faces (E, MAX_FACES, 3)
    as (face x, floor in front, rise), nan padded; success per episode."""

    spheres: Array
    actions: Array
    links: NDArray[np.bool_]
    valid: NDArray[np.bool_]
    cat: NDArray[np.int64]
    ref: Array
    rise: Array
    group: NDArray[np.int64]
    faces: Array
    success: NDArray[np.bool_]


def record_episode(sched: SkillScheduler, seed: int, course: Course | None = None,
                   dynamics: Callable[[SphereSwarmStepEnv, int], None] | None = None,
                   perturb: Callable[[Array], Array] | None = None) -> dict[str, Any]:  # fmt: skip
    """One closed-loop episode of ``sched`` (as ``evaluate_schedule``), with the active call of
    every sphere at every step; ``perturb`` maps the scheduler's actions to the executed ones."""
    env = SphereSwarmStepEnv(n_spheres=sched.n, course=course)
    if dynamics is not None:
        dynamics(env, seed)
    obs, _ = env.reset(seed=seed)
    sp = env.spheres()
    sched.reset(sp[:, :3], env.goal, course)
    xs, acts, lks, rows, runs = [sp], [], [], [], []
    info: dict[str, Any] = {}
    while env.agents:
        links = env.links
        act = sched.act([obs[a] for a in env.possible_agents], sp, links)
        if perturb is not None:
            act = perturb(act)
        row = np.full(sched.n, -1)
        for i, run in sched.runs.items():
            row[i] = _slot(runs, run)
        obs, _, _, _, infos = env.step(dict(zip(env.possible_agents, act, strict=True)))
        info = infos[env.possible_agents[0]]
        sp = env.spheres()
        xs.append(sp)
        acts.append(act)
        lks.append(links)
        rows.append(row)
    return {"x": np.stack(xs), "a": np.stack(acts), "l": np.stack(lks), "c": np.stack(rows),
            "calls": [r.call for r in runs], "ok": bool(info["is_success"]),
            "faces": course_faces(env.course)}  # fmt: skip


class HeldNoise:
    """Temporally correlated exploration: with probability ``p`` per segment, a Gaussian offset
    (``sigma`` on fx, fy, lift of every sphere) held for a segment of 1 to ``max_len`` steps, the
    shape of ``WMVerifier``'s candidates; white per-step noise leaves held offsets unseen."""

    def __init__(self, seed: int, sigma: float = 0.3, p: float = 0.5, max_len: int = 10) -> None:
        self.rng, self.sigma, self.p, self.max_len = np.random.default_rng(seed), sigma, p, max_len
        self.left, self.off = 0, np.zeros(3)

    def __call__(self, act: Array) -> Array:
        if self.left == 0:
            self.left = int(self.rng.integers(1, self.max_len + 1))
            on = self.rng.random() < self.p
            self.off = on * self.sigma * self.rng.standard_normal((len(act), 3))
        self.left -= 1
        out = act.copy()
        out[:, :3] = np.clip(out[:, :3] + self.off, -1.0, 1.0)
        return out


def pad_episodes(eps: list[dict[str, Any]]) -> Episodes:
    e, t, n = len(eps), max(len(d["a"]) for d in eps), eps[0]["x"].shape[1]
    out = Episodes(
        spheres=np.zeros((e, t + 1, n, 9)),
        actions=np.zeros((e, t, n, ACT_DIM)),
        links=np.zeros((e, t, n, n), dtype=bool),
        valid=np.zeros((e, t), dtype=bool),
        cat=np.zeros((e, t, n), dtype=np.int64),
        ref=np.full((e, t, n, 3), np.nan),
        rise=np.zeros((e, t, n)),
        group=np.tile(-1 - np.arange(n), (e, t, 1)),
        faces=np.full((e, MAX_FACES, 3), np.nan),
        success=np.array([d["ok"] for d in eps]),
    )
    for i, d in enumerate(eps):
        k = len(d["a"])
        out.spheres[i, : k + 1], out.spheres[i, k + 1 :] = d["x"], d["x"][-1]
        out.actions[i, :k], out.links[i, :k], out.valid[i, :k] = d["a"], d["l"], True
        out.faces[i] = d["faces"]
        for s, a in np.argwhere(d["c"] >= 0):
            c = d["c"][s, a]
            call = d["calls"][c]
            ref = call_ref(call)
            out.cat[i, s, a] = 2 * SKILL_IDS[call.name] + call.agents.index(a)
            out.ref[i, s, a], out.rise[i, s, a], out.group[i, s, a] = ref[:3], ref[3], c
    return out


def sphere_context(calls: dict[int, SkillCall], n: int) -> dict[str, NDArray[Any]]:
    """Per-sphere ``cat``, ``ref``, ``rise``, ``group`` (as in ``Episodes``) of the active calls
    (sphere -> its call; spheres without a call are idle)."""
    cat, ref = np.zeros(n, dtype=np.int64), np.full((n, 3), np.nan)
    rise, group = np.zeros(n), -1 - np.arange(n)
    ids: list[SkillCall] = []
    for i, call in calls.items():
        r = call_ref(call)
        cat[i] = 2 * SKILL_IDS[call.name] + call.agents.index(i)
        ref[i], rise[i] = r[:3], r[3]
        group[i] = _slot(ids, call)
    return {"cat": cat, "ref": ref, "rise": rise, "group": group}
