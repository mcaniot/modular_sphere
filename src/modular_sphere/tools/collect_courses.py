"""Collect data from obstacle courses for world model training."""

from __future__ import annotations

import argparse
from pathlib import Path

from modular_sphere.data.trajectories import TrajectoryDataset, explore
from modular_sphere.envs.courses import LEVELS, SphereCourseEnv


def collect_course_data(
    level: int,
    num_episodes: int,
    steps: int,
    seed: int,
    goal_seeking_ratio: float = 0.5,
) -> TrajectoryDataset:
    """Collect data from a specific course level (at most its ``max_steps`` per episode)."""
    steps = min(steps, LEVELS[level].max_steps)
    metadata = {"env": f"ModularSphere/Course-L{level}-v0", "level": level}
    return explore(SphereCourseEnv(level=level), num_episodes, steps, seed, goal_seeking_ratio,
                   metadata)  # fmt: skip


def main() -> None:
    parser = argparse.ArgumentParser(description="Collect course data for world model training")
    parser.add_argument(
        "--level", type=int, choices=list(LEVELS), help="Specific level to collect (1-5)"
    )
    parser.add_argument("--all-levels", action="store_true", help="Collect all levels 1-5")
    parser.add_argument("--episodes", type=int, default=50, help="Number of episodes per level")
    parser.add_argument(
        "--steps", type=int, default=None, help="Steps per episode (uses level default if None)"
    )
    parser.add_argument("--seed", type=int, default=0, help="Base seed")
    parser.add_argument("--out-dir", type=str, default="data/courses", help="Output directory")
    parser.add_argument(
        "--goal-seeking-ratio",
        type=float,
        default=0.5,
        help="Ratio of goal-seeking episodes",
    )

    args = parser.parse_args()

    if args.level is not None:
        levels = [args.level]
    elif args.all_levels:
        levels = list(LEVELS.keys())
    else:
        parser.error("Please specify either --level or --all-levels")

    for level in sorted(levels):
        steps = args.steps or LEVELS[level].max_steps
        dataset = collect_course_data(
            level=level,
            num_episodes=args.episodes,
            steps=steps,
            seed=args.seed + level * 1000,
            goal_seeking_ratio=args.goal_seeking_ratio,
        )
        out_path = Path(args.out_dir) / f"course_l{level}.npz"
        dataset.save(out_path)
        print(
            f"Level {level}: saved {dataset.num_episodes} x {dataset.num_steps} steps to {out_path}"
        )


if __name__ == "__main__":
    main()
