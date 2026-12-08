"""Action learning for the swarm (extra ``torch``): imitation with DAgger (``policy``),
improvement in a learned model (``imagination``) and model-free MAPPO baseline (``mappo``)."""

from modular_sphere.learning.imagination import improve_in_imagination, improve_with_ppo
from modular_sphere.learning.mappo import SwarmVecEnv, train_mappo
from modular_sphere.learning.policy import PolicyEval, SwarmPolicy, evaluate_policy

__all__ = [
    "PolicyEval",
    "SwarmPolicy",
    "SwarmVecEnv",
    "evaluate_policy",
    "improve_in_imagination",
    "improve_with_ppo",
    "train_mappo",
]
