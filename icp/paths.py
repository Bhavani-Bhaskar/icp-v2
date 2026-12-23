"""Resolve ICP package resources in source and installed environments."""

from pathlib import Path


def package_share() -> Path:
    """Return the package share directory, with a source-tree fallback."""
    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory('icp'))
    except (ImportError, LookupError):
        return Path(__file__).resolve().parents[1]


def default_config() -> Path:
    """Return the packaged runtime configuration file."""
    return package_share() / 'config' / 'default.json'


def bundled_trajectory(dataset: str) -> Path:
    """Return the bundled final-release trajectory for dataset 1 or 2."""
    return package_share() / 'trajectories' / f'dataset_{dataset}' / 'trajectory.csv'


def bundled_reference(dataset: str) -> Path:
    """Return the bundled evaluation-only /odom trajectory for dataset 1 or 2."""
    return package_share() / 'trajectories' / f'dataset_{dataset}' / 'reference.csv'
