"""World models of the single sphere (protocol, baselines, MuJoCo oracle) and of the swarm.

``mlp`` (``MLPWorldModel``) and ``graph`` (``SwarmWorldModel``) need the optional extra ``torch``
and are imported from their modules.
"""

from modular_sphere.world_models.base import (
    ConstantVelocityModel,
    LinearDeltaModel,
    MuJoCoOracleModel,
    WorldModel,
    evaluate,
)

__all__ = [
    "ConstantVelocityModel",
    "LinearDeltaModel",
    "MuJoCoOracleModel",
    "WorldModel",
    "evaluate",
]
