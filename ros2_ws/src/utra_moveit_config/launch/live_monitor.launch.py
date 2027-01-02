"""MoveIt planning scene driven by read-only telemetry. Execution is disabled."""

from utra_moveit_config import launch_description


def generate_launch_description():
    return launch_description(live=True)
