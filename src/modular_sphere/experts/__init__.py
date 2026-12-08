"""Scripted experts: every task is first solved by a scripted controller, then learned."""

from modular_sphere.experts.swarm_climb import SwarmClimbPolicy
from modular_sphere.experts.waypoint import WaypointPolicy

__all__ = ["SwarmClimbPolicy", "WaypointPolicy"]
