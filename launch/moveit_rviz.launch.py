"""Open RViz for a MoveIt instance started by another launch."""

from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_moveit_rviz_launch


def generate_launch_description():
    return generate_moveit_rviz_launch(MoveItConfigsBuilder('dexarm').to_moveit_configs())
