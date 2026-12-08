import importlib.util
import os

os.environ.setdefault("MUJOCO_GL", "egl")

# Modules that need the optional extra ``torch`` are not collected without it.
TORCH_TESTS = [
    "test_swarm_learning.py",
    "test_swarm_modular.py",
    "test_swarm_plan.py",
    "test_swarm_rl.py",
    "test_swarm_skills.py",
    "test_torch_world_model.py",
]
collect_ignore = [] if importlib.util.find_spec("torch") else TORCH_TESTS
