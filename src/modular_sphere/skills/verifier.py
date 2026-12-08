"""The policy proposes, a world model verifies: candidate action chunks around the skill policy
scored by a learned world model or by the simulator (oracle)."""

from __future__ import annotations

from collections import deque
from collections.abc import Callable

import mujoco
import numpy as np
import torch
from numpy.typing import NDArray

from modular_sphere.envs.swarm import Course, SphereSwarmStepEnv
from modular_sphere.skills.core import (
    SkillCall,
    SkillValue,
    skill_features,
    swarm_action,
)
from modular_sphere.skills.episodes import MAX_FACES, sphere_context
from modular_sphere.skills.scheduler import Executor, ExecutorFactory, SkillScheduler
from modular_sphere.skills.wam import SkillWAM
from modular_sphere.skills.world_model import SwarmWM

Array = NDArray[np.float64]
# cost (K,) of end states (K, N, 9) with links (K, N, N) for a call; lower is better
Objective = Callable[[SkillCall, torch.Tensor, torch.Tensor], torch.Tensor]


class WMVerifier:
    """The policy proposes, the world model verifies. For every skill call, the WAM executor's
    action chunk plus ``k - 1`` Gaussian offsets (``sigma`` on fx, fy, lift, constant over the
    chunk; candidate 0 is the policy's chunk) are rolled out ``horizon`` steps in the swarm world
    model ``wm`` (other spheres keep their last executed action, links stay fixed); the candidate
    whose end state has the fewest predicted steps to go (the skill's ``SkillValue``) is executed
    (its first action) if it beats the policy's chunk by ``margin`` steps.

    ``executor(wams)`` is an ``ExecutorFactory`` for ``SkillScheduler``; before an episode set
    ``scheduler`` and ``course``, and after every step ``last`` (N, 4), the executed actions."""

    def __init__(self, wm: SwarmWM, values: dict[str, SkillValue], k: int = 16,
                 sigma: float = 0.3, horizon: int = 10, margin: float = 1.0,
                 seed: int = 0) -> None:  # fmt: skip
        self.wm, self.values, self.k, self.sigma = wm, values, k, sigma
        self.horizon, self.margin = horizon, margin
        self.gen = torch.Generator(device=wm.stats.device).manual_seed(seed)
        self.scheduler: SkillScheduler | None = None
        self.course: Course | None = None
        self.last: Array | None = None
        self.overrides = 0  # executed candidates other than the policy's
        # replaces ``score`` (for example a simulator oracle): (call, act, spheres, links) -> (K,)
        self.scorer: Callable[[SkillCall, torch.Tensor, Array, NDArray[np.bool_]],
                              torch.Tensor] | None = None  # fmt: skip
        # replaces the value as cost of the end states, e.g. ``progress_cost``
        self.objective: Objective | None = None

    def _faces(self) -> torch.Tensor:
        c = Course() if self.course is None else self.course
        f = np.full((MAX_FACES, 3), np.nan)
        f[: len(c.faces)] = [(x, c.floor(i), c.rises[i]) for i, x in enumerate(c.faces)]
        return torch.as_tensor(f, dtype=torch.float32, device=self.wm.stats.device)

    @torch.no_grad()
    def choose(self, call: SkillCall, chunk: torch.Tensor, spheres: Array,
               links: NDArray[np.bool_]) -> torch.Tensor:  # fmt: skip
        """First action (A, 4) of the best candidate around the policy's chunk (H, A, 4)."""
        cand, act = self.candidates(call, chunk, len(spheres))
        togo = (self.scorer or self.score)(call, act, spheres, links)
        best = int(torch.argmin(togo))
        if togo[best] + self.margin >= togo[0]:
            best = 0
        self.overrides += best != 0
        return cand[best, 0]

    def candidates(self, call: SkillCall, chunk: torch.Tensor, n: int
                   ) -> tuple[torch.Tensor, torch.Tensor]:  # fmt: skip
        """Candidate chunks of the call's spheres (K, H, A, 4) and swarm actions (K, H, N, 4)."""
        dev, ag, kk = self.wm.stats.device, list(call.agents), self.k
        h = min(self.horizon, chunk.shape[0])
        cand = chunk[:h][None].repeat(kk, 1, 1, 1)
        off = self.sigma * torch.randn(kk, 1, len(ag), 3, generator=self.gen, device=dev)
        off[0] = 0.0
        cand[..., :3] = (cand[..., :3] + off).clamp(-1.0, 1.0)
        cand[..., 3] = torch.where(cand[..., 3] > 0, 1.0, -1.0)  # as executed (swarm_action)
        last = np.zeros((n, 4)) if self.last is None else self.last
        act = torch.as_tensor(last, dtype=torch.float32, device=dev).repeat(kk, h, 1, 1)
        act[:, :, ag] = cand
        return cand, act

    @torch.no_grad()
    def score(self, call: SkillCall, act: torch.Tensor, spheres: Array,
              links: NDArray[np.bool_]) -> torch.Tensor:  # fmt: skip
        """Predicted steps to go (K,) of the call after the swarm actions (K, H, N, 4)."""
        x = self.predict(act, spheres, links)
        lk = torch.as_tensor(links, device=x.device).expand(len(x), *links.shape)
        if self.objective is not None:
            return self.objective(call, x, lk)
        return self.values[call.name](skill_features(call, x, lk))

    @torch.no_grad()
    def predict(self, act: torch.Tensor, spheres: Array, links: NDArray[np.bool_]) -> torch.Tensor:
        """Predicted sphere states (K, N, 9) after the swarm actions (K, H, N, 4)."""
        if self.scheduler is None:
            raise RuntimeError("set WMVerifier.scheduler before running an episode")
        dev, n, kk, h = self.wm.stats.device, len(spheres), act.shape[0], act.shape[1]
        calls = {i: r.call for i, r in self.scheduler.runs.items()}
        ctx = {}
        for key, v in sphere_context(calls, n).items():
            t = torch.as_tensor(v, device=dev)
            ctx[key] = (t.float() if key in ("ref", "rise") else t).expand(kk, *v.shape)
        ctx["links"] = torch.as_tensor(links, device=dev).expand(kk, n, n)
        ctx["faces"] = self._faces().expand(kk, -1, -1)
        x = torch.as_tensor(spheres, dtype=torch.float32, device=dev).repeat(kk, 1, 1)
        for t in range(h):
            x = self.wm.step(x, act[:, t], ctx)
        return x

    def executor(self, wams: dict[str, SkillWAM]) -> ExecutorFactory:
        """WAM executors (newest chunk) whose chunks pass through ``choose``."""

        def make(call: SkillCall, n: int) -> Executor:
            wam = wams[call.name]
            hist: deque[torch.Tensor] = deque(maxlen=wam.history)
            dev = wam.feat_mean.device

            @torch.no_grad()
            def act(obs: list[Array], spheres: Array, links: NDArray[np.bool_]) -> Array:
                x = torch.as_tensor(spheres, dtype=torch.float32, device=dev)
                f = skill_features(call, x, torch.as_tensor(links, device=dev))
                if not hist:
                    hist.extend([f] * wam.history)
                hist.append(f)
                _, chunk = wam(torch.stack(list(hist))[None])
                a = self.choose(call, chunk[0].to(self.wm.stats.device), spheres, links)
                return swarm_action(n, call.agents, a.cpu().numpy())

            return act

        return make


def simulator_rollouts(env: SphereSwarmStepEnv, act: torch.Tensor) -> tuple[Array, Array]:
    """Sphere states (K, N, 9) and links (K, N, N) after executing each candidate's swarm
    actions (K, H, N, 4) in ``env`` from its current state, which is restored afterwards."""
    spec = mujoco.mjtState.mjSTATE_INTEGRATION
    s0 = np.empty(mujoco.mj_stateSize(env.model, spec))
    mujoco.mj_getState(env.model, env.data, s0, spec)
    eq, grp = env.model.eq_data.copy(), env.model.tendon_group.copy()
    saved = (env._steps, env._prev_dist, list(env.agents))
    xs, lks = [], []
    for a in act.cpu().numpy():
        for t in range(len(a)):
            if env.agents:
                env.step(dict(zip(env.possible_agents, a[t], strict=True)))
        xs.append(env.spheres())
        lks.append(env.links)
        mujoco.mj_setState(env.model, env.data, s0, spec)
        env.model.eq_data[:], env.model.tendon_group[:] = eq, grp
        env._steps, env._prev_dist, env.agents = saved[0], saved[1], list(saved[2])
        mujoco.mj_forward(env.model, env.data)
    return np.stack(xs), np.stack(lks)


def simulator_scorer(env: SphereSwarmStepEnv, values: dict[str, SkillValue],
                     objective: Objective | None = None
                     ) -> Callable[[SkillCall, torch.Tensor, Array, NDArray[np.bool_]],
                                   torch.Tensor]:  # fmt: skip
    """``WMVerifier.scorer`` with the simulator as world model (an oracle upper bound)."""

    def score(call: SkillCall, act: torch.Tensor, spheres: Array, links: NDArray[np.bool_]
              ) -> torch.Tensor:  # fmt: skip
        x, lk = simulator_rollouts(env, act)
        xt = torch.as_tensor(x, dtype=torch.float32, device=act.device)
        lt = torch.as_tensor(lk, device=act.device)
        if objective is not None:
            return objective(call, xt, lt)
        return values[call.name](skill_features(call, xt, lt))

    return score


def progress_cost(call: SkillCall, x: torch.Tensor, links: torch.Tensor, radius: float = 0.1
                  ) -> torch.Tensor:  # fmt: skip
    """Geometric distance [cm] (K,) of end states (K, N, 9) to the call's termination event
    (``SkillController.done``), a cost that needs no learned value: roll, xy distance to the
    target; climb, height the climber still lacks; pull, height and x the base still lacks
    relative to the helper."""
    ag = list(call.agents)
    if call.name == "roll":
        tgt = torch.as_tensor(call.target, dtype=x.dtype, device=x.device)
        d = (x[:, ag[0], :2] - tgt).norm(dim=-1)
    elif call.name == "climb":
        d = (call.floor + 3 * radius - x[:, ag[0], 2]).clamp_min(0.0)
    else:
        h, b = ag
        d = (x[:, h, 2] + radius - x[:, b, 2]).clamp_min(0.0)
        d = d + (x[:, h, 0] - 0.05 - x[:, b, 0]).clamp_min(0.0)
    return 100.0 * d
