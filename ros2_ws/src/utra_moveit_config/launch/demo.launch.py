"""Offline planning and execution with GenericSystem at compact_rest."""

from utra_moveit_config import launch_description


def generate_launch_description():
    return launch_description(live=False)
