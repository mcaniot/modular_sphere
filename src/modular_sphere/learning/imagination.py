"""Policy improvement in a learned swarm world model (optional extra ``torch``).

``improve_with_ppo`` (used by ``tools/train_swarm.py``): PPO on world-model rollouts with a KL to
the imitation policy. ``improve_in_imagination`` keeps the Dreamer-style actor-critic (Hafner et
al., 2023) on lambda-returns with a behaviour-cloning regulariser (as TD3+BC, Fujimoto & Gu,
2021); it exploited the model (0 % real success).
"""

from __future__ import annotations

import torch
from torch import nn

from modular_sphere.data.swarm import SwarmDataset
from modular_sphere.envs.reach import STEP_PENALTY, SUCCESS_BONUS
from modular_sphere.envs.swarm import ACT_DIM, STEP_H, gather_radius
from modular_sphere.learning.policy import PolicyNet, SwarmPolicy
from modular_sphere.nn import mlp
from modular_sphere.world_models.graph import SwarmWorldModel


def task_reward(
    x: torch.Tensor, prev_x: torch.Tensor, goal: torch.Tensor, radius: float = 0.1
) -> tuple[torch.Tensor, torch.Tensor]:
    """Reward and success of ``SphereSwarmStepEnv`` from raw sphere states (B, N, 9)."""
    n = x.shape[1]
    mean_dist = (x[..., :3] - goal[:, None]).norm(dim=-1).mean(-1)
    prev = (prev_x[..., :3] - goal[:, None]).norm(dim=-1).mean(-1)
    in_zone = (x[..., :2] - goal[:, None, :2]).norm(dim=-1) <= gather_radius(n)
    success = (in_zone & (x[..., 2] > STEP_H + radius / 2)).all(-1).float()
    return prev - mean_dist - STEP_PENALTY + SUCCESS_BONUS * success, success


def local_obs(x: torch.Tensor, links: torch.Tensor, goal: torch.Tensor) -> torch.Tensor:
    """Torch twin of ``SphereSwarmStepEnv._observations``: (B, N, 9), (B, N, N), (B, 3) ->
    (B, N, obs_dim) local observations, others in cyclic order after each agent."""
    n = x.shape[1]
    idx = (torch.arange(n)[:, None] + torch.arange(1, n)[None, :]) % n  # (N, N-1)
    pos, vel = x[..., :3], x[..., 3:6]
    rel = torch.cat(
        [
            pos[:, idx] - pos[:, :, None],
            vel[:, idx] - vel[:, :, None],
            torch.gather(links, 2, idx[None].expand(x.shape[0], -1, -1).to(x.device))[..., None],
        ],
        dim=-1,
    )
    own = torch.cat([x, goal[:, None] - pos], dim=-1)
    return torch.cat([own, rel.flatten(2)], dim=-1)


class _Critic(nn.Module):
    """Value of the global state, invariant to the sphere order (Deep Sets)."""

    def __init__(self, hidden: int) -> None:
        super().__init__()
        self.sphere = mlp(9 + 3 + 1, hidden, hidden)
        self.head = mlp(2 * hidden, 1, hidden)

    def forward(self, x: torch.Tensor, links: torch.Tensor, goal: torch.Tensor) -> torch.Tensor:
        feat = torch.cat([x, x[..., :3] - goal[:, None], links.sum(-1, keepdim=True)], dim=-1)
        enc = self.sphere(feat)
        return self.head(torch.cat([enc.mean(1), enc.amax(1)], dim=-1)).squeeze(-1)


def improve_in_imagination(
    policy: SwarmPolicy,
    model: SwarmWorldModel | list[SwarmWorldModel],
    data: SwarmDataset,
    iterations: int = 2000,
    horizon: int = 15,
    batch_size: int = 256,
    gamma: float = 0.99,
    lam: float = 0.95,
    bc_weight: float = 1.0,
    noise: float = 0.1,
    lr: float = 1e-4,
    uncertainty_weight: float = 100.0,
    critic_warmup: int = 200,
    value_weight: float = 1.0,
    seed: int = 0,
) -> list[dict[str, float]]:
    """Fine-tune ``policy`` in place on imagined rollouts of ``model`` (world models frozen).

    Actor gradients flow through the differentiable world model (Dreamer's dynamics
    backpropagation for continuous actions); the binary attach channel uses a straight-through
    sign. Each update adds the behaviour-cloning loss on a dataset batch of expert labels.
    With an ensemble, each imagined step follows one random member (MBPO, Janner et al., 2019) and
    the reward is penalised by ``uncertainty_weight`` times the members' disagreement, the largest
    std of the predicted sphere positions in metres (MOPO, Yu et al., 2020): without it the policy
    exploits model errors (imagined return up, MuJoCo success down). The first ``critic_warmup``
    iterations train only the critic, on rollouts of the unchanged policy. ``value_weight`` scales
    the critic bootstrap in the actor objective (0: pure model return over ``horizon``).
    """
    torch.manual_seed(seed)
    dev = policy.device
    models = model if isinstance(model, list) else [model]
    params = [p for m in models for p in m.net.parameters()]
    for p in params:
        p.requires_grad_(False)
    t = policy._t
    sph, links, goal = t(data.spheres), t(data.links), t(data.goal)
    valid = torch.as_tensor(data.valid, device=dev)
    obs_all = t(data.obs[:, :-1][data.valid].reshape(-1, data.obs.shape[-1]))
    exp_all = t(data.expert[data.valid].reshape(-1, ACT_DIM))
    e_idx, t_idx = torch.nonzero(valid, as_tuple=True)
    critic = _Critic(policy.hidden).to(dev)
    target = _Critic(policy.hidden).to(dev)
    target.load_state_dict(critic.state_dict())
    actor_opt = torch.optim.Adam(policy.net.parameters(), lr=lr)
    critic_opt = torch.optim.Adam(critic.parameters(), lr=3e-4)
    gen = torch.Generator(device="cpu").manual_seed(seed)
    log: list[dict[str, float]] = []
    for it in range(iterations):
        pick = torch.randint(e_idx.numel(), (batch_size,), generator=gen).to(dev)
        e, s = e_idx[pick], t_idx[pick]
        x, lk, g = sph[e, s], links[e, s], goal[e]
        xs, lks, rewards, conts = [x], [lk], [], []
        alive = torch.ones(batch_size, device=dev)
        spread = torch.zeros((), device=dev)
        for _ in range(horizon):
            out = policy.net(local_obs(x, lk, g), policy.stats)
            cont = (out[..., :3] + noise * torch.randn_like(out[..., :3])).clamp(-1, 1)
            soft = torch.tanh(out[..., 3:])
            attach = soft + (torch.sign(soft) - soft).detach()  # straight-through
            prev, act = x, torch.cat([cont, attach], dim=-1)
            preds = [m.step(x, lk, act) for m in models]
            x, lk = preds[int(torch.randint(len(preds), (1,), generator=gen))]
            r, done = task_reward(x, prev, g)
            if len(preds) > 1:
                pos = torch.stack([p[0][..., :3] for p in preds])
                u = pos.std(0).norm(dim=-1).amax(-1)
                r, spread = r - uncertainty_weight * u, spread + u.mean() / horizon
            rewards.append(r * alive)
            alive = alive * (1 - done)
            conts.append(alive)
            xs.append(x)
            lks.append(lk)
        with torch.no_grad():
            values_t = [target(xi, li, g) for xi, li in zip(xs, lks, strict=True)]
        values = [critic(xi.detach(), li.detach(), g) for xi, li in zip(xs, lks, strict=True)]
        ret = values_t[-1]
        returns = []
        for k in reversed(range(horizon)):  # TD(lambda) through the imagined trajectory
            ret = rewards[k] + gamma * conts[k] * ((1 - lam) * values_t[k + 1] + lam * ret)
            returns.append(ret)
        returns = returns[::-1]
        # Actor: maximise the discounted model return plus the critic bootstrap, differentiably
        # (rewards through the model) + BC.
        actor_ret = torch.zeros_like(values[-1])
        disc = 1.0
        for k in range(horizon):
            actor_ret = actor_ret + disc * rewards[k]
            disc *= gamma
        actor_ret = actor_ret + value_weight * disc * conts[-1] * target(xs[-1], lks[-1], g)
        bc_pick = torch.randint(obs_all.shape[0], (batch_size * 4,), generator=gen).to(dev)
        bc = policy.loss(obs_all[bc_pick], exp_all[bc_pick]).mean()
        actor_loss = -actor_ret.mean() + bc_weight * bc
        if it >= critic_warmup:  # an untrained critic's value gradients would steer the actor
            actor_opt.zero_grad(set_to_none=True)
            actor_loss.backward()
            nn.utils.clip_grad_norm_(policy.net.parameters(), 1.0)
            actor_opt.step()
        critic_loss = torch.stack(
            [((v - r.detach()) ** 2).mean() for v, r in zip(values[:-1], returns, strict=True)]
        ).mean()
        critic_opt.zero_grad(set_to_none=True)
        critic_loss.backward()
        critic_opt.step()
        with torch.no_grad():
            for p, q in zip(target.parameters(), critic.parameters(), strict=True):
                p.lerp_(q, 0.02)
        if it % 50 == 0:
            metrics = {"return": actor_ret.mean(), "bc": bc, "critic": critic_loss,
                       "uncertainty": spread}  # fmt: skip
            log.append({"it": it, **{k: float(v.detach()) for k, v in metrics.items()}})
    for p in params:
        p.requires_grad_(True)
    return log


def ppo_dist(
    out: torch.Tensor, log_std: torch.Tensor
) -> tuple[torch.distributions.Normal, torch.distributions.Bernoulli]:
    """Gaussian fx, fy, lift and Bernoulli attach from raw policy outputs (..., 4)."""
    return (
        torch.distributions.Normal(out[..., :3], log_std.exp().expand_as(out[..., :3])),
        torch.distributions.Bernoulli(logits=out[..., 3]),
    )


def _bernoulli_kl(logits_p: torch.Tensor, logits_q: torch.Tensor) -> torch.Tensor:
    """KL(p || q) of Bernoullis from logits, finite for saturated probabilities."""
    log_p, log_q = nn.functional.logsigmoid(logits_p), nn.functional.logsigmoid(logits_q)
    log_np, log_nq = nn.functional.logsigmoid(-logits_p), nn.functional.logsigmoid(-logits_q)
    return log_p.exp() * (log_p - log_q) + log_np.exp() * (log_np - log_nq)


def _log_prob(
    dists: tuple[torch.distributions.Normal, torch.distributions.Bernoulli],
    cont: torch.Tensor,
    attach: torch.Tensor,
) -> torch.Tensor:
    """Joint log-probability of the swarm action (sum over agents and channels): (B,)."""
    return dists[0].log_prob(cont).sum((-1, -2)) + dists[1].log_prob(attach).sum(-1)


def improve_with_ppo(
    policy: SwarmPolicy,
    models: SwarmWorldModel | list[SwarmWorldModel],
    data: SwarmDataset,
    iterations: int = 200,
    horizon: int = 30,
    batch_size: int = 256,
    epochs: int = 4,
    minibatch: int = 1024,
    gamma: float = 0.99,
    lam: float = 0.95,
    clip: float = 0.2,
    kl_weight: float = 1.0,
    time_penalty: float = 0.05,
    uncertainty_weight: float = 100.0,
    log_std: float = -1.5,
    lr: float = 3e-5,
    seed: int = 0,
    anchor: SwarmPolicy | None = None,
) -> list[dict[str, float]]:
    """Fine-tune ``policy`` in place with PPO (Schulman et al., 2017) on world-model rollouts.

    Unlike ``improve_in_imagination`` no gradient goes through the model or into a critic's value
    of the actor's action, which removes the two exploits seen there (model contacts, critic
    overestimation). Execution stays decentralised; the team reward and a centralised critic on the
    global state follow MAPPO (Yu et al., 2022). The policy is Gaussian on fx, fy, lift around the
    network output (fixed std ``exp(log_std)``) and Bernoulli on attach; deployment uses the mean.
    The reward is the task reward minus ``time_penalty`` per step (speed objective) and the
    ensemble disagreement penalty (MOPO); a KL term keeps the policy near its initial (DAgger)
    behaviour (or near ``anchor``, the policy to stay close to over several calls), the trust
    region against the greedy short-horizon reward.
    """
    torch.manual_seed(seed)
    dev = policy.device
    models = models if isinstance(models, list) else [models]
    t = policy._t
    sph, links, goal = t(data.spheres), t(data.links), t(data.goal)
    e_idx, t_idx = torch.nonzero(torch.as_tensor(data.valid, device=dev), as_tuple=True)
    ref_policy = anchor or policy
    reference = PolicyNet(ref_policy.n, ref_policy.hidden).to(dev)
    reference.load_state_dict(ref_policy.net.state_dict())
    log_std_t = torch.tensor(log_std, device=dev)
    critic = _Critic(policy.hidden).to(dev)
    actor_opt = torch.optim.Adam(policy.net.parameters(), lr=lr)
    critic_opt = torch.optim.Adam(critic.parameters(), lr=3e-4)
    gen = torch.Generator(device="cpu").manual_seed(seed)
    log: list[dict[str, float]] = []
    for it in range(iterations):
        pick = torch.randint(e_idx.numel(), (batch_size,), generator=gen).to(dev)
        x, lk, g = sph[e_idx[pick], t_idx[pick]], links[e_idx[pick], t_idx[pick]], goal[e_idx[pick]]
        buf: dict[str, list[torch.Tensor]] = {k: [] for k in ("x", "lk", "obs", "c", "a", "lp")}
        rewards, alives, success = [], [], torch.zeros(batch_size, device=dev)
        alive = torch.ones(batch_size, device=dev)
        with torch.no_grad():
            for _ in range(horizon):
                obs = local_obs(x, lk, g)
                dists = ppo_dist(policy.net(obs, policy.stats), log_std_t)
                cont, attach = dists[0].sample(), dists[1].sample()
                step = (x, lk, obs, cont, attach, _log_prob(dists, cont, attach))
                for k, v in zip(buf, step, strict=True):
                    buf[k].append(v)
                act = torch.cat([cont.clamp(-1, 1), 2 * attach[..., None] - 1], dim=-1)
                preds = [m.step(x, lk, act) for m in models]
                prev = x
                x, lk = preds[int(torch.randint(len(preds), (1,), generator=gen))]
                lk = (lk > 0.5).float()
                r, done = task_reward(x, prev, g)
                if len(preds) > 1:
                    pos = torch.stack([p[0][..., :3] for p in preds])
                    r = r - uncertainty_weight * pos.std(0).norm(dim=-1).amax(-1)
                rewards.append((r - time_penalty) * alive)
                success = torch.maximum(success, done * alive)
                alive = alive * (1 - done)
                alives.append(alive)
            values = [critic(xi, li, g) for xi, li in zip(buf["x"], buf["lk"], strict=True)]
            values.append(critic(x, lk, g))
            adv, gae = [], torch.zeros(batch_size, device=dev)
            for k in reversed(range(horizon)):  # GAE; the horizon end is a truncation
                delta = rewards[k] + gamma * alives[k] * values[k + 1] - values[k]
                gae = delta + gamma * lam * alives[k] * gae
                adv.append(gae)
            adv = torch.stack(adv[::-1])
            ret = adv + torch.stack(values[:-1])
            live = torch.stack([torch.ones(batch_size, device=dev), *alives[:-1]]) > 0
        flat = {k: torch.stack(v)[live] for k, v in buf.items()}
        flat_g = g.expand(horizon, -1, -1)[live]
        adv_f, ret_f = adv[live], ret[live]
        adv_f = (adv_f - adv_f.mean()) / (adv_f.std() + 1e-8)
        for _ in range(epochs):
            for idx in torch.randperm(adv_f.numel(), device=dev).split(minibatch):
                dists = ppo_dist(policy.net(flat["obs"][idx], policy.stats), log_std_t)
                ratio = (_log_prob(dists, flat["c"][idx], flat["a"][idx]) - flat["lp"][idx]).exp()
                surrogate = torch.minimum(
                    ratio * adv_f[idx], ratio.clamp(1 - clip, 1 + clip) * adv_f[idx]
                )
                with torch.no_grad():
                    ref = reference(flat["obs"][idx], ref_policy.stats)
                kl = torch.distributions.kl_divergence(dists[0], ppo_dist(ref, log_std_t)[0])
                kl = kl.sum((-1, -2))
                kl = kl + _bernoulli_kl(dists[1].logits, ref[..., 3]).sum(-1)
                actor_loss = -surrogate.mean() + kl_weight * kl.mean()
                actor_opt.zero_grad(set_to_none=True)
                actor_loss.backward()
                nn.utils.clip_grad_norm_(policy.net.parameters(), 0.5)
                actor_opt.step()
                value = critic(flat["x"][idx], flat["lk"][idx], flat_g[idx])
                critic_loss = ((value - ret_f[idx]) ** 2).mean()
                critic_opt.zero_grad(set_to_none=True)
                critic_loss.backward()
                critic_opt.step()
        log.append({
            "it": it,
            "return": float(torch.stack(rewards).sum(0).mean()),
            "success": float(success.mean()),
            "kl": float(kl.mean().detach()),
            "critic": float(critic_loss.detach()),
        })  # fmt: skip
    return log
