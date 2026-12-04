"""Launch MoveIt 2 with mock hardware or the Rotrics DexArm over USB serial."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def apply_real_velocity_limits(moveit, max_vel, max_acc):
    planning_limits = moveit.joint_limits['robot_description_planning']['joint_limits']
    for name in ('bases', 'B_Rot-In_1', 'Join-In_2'):
        planning_limits[name].update(max_velocity=max_vel, max_acceleration=max_acc)


def bringup(context):
    hardware = LaunchConfiguration('hardware').perform(context)
    real = hardware == 'real'
    motion = LaunchConfiguration('allow_motion').perform(context)
    can_move = not real or motion == 'true'
    tool = LaunchConfiguration('tool').perform(context)
    use_suction = 'true' if tool == 'suction' else 'false'
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    ns_prefix = f'/{namespace}' if namespace else ''

    config_dir = Path(get_package_share_directory('dexarm_moveit_config')) / 'config'
    description_config = Path(get_package_share_directory('dexarm_description')) / 'config'

    moveit = (
        MoveItConfigsBuilder('dexarm')
        .robot_description(
            mappings={
                'is_simulation': 'false',
                'use_fake_hardware': 'false' if real else 'true',
                'use_vacuum_suction': use_suction,
                'port': LaunchConfiguration('port').perform(context),
                'allow_motion': motion,
                'motion_mode': LaunchConfiguration('motion_mode').perform(context),
            },
        )
        .robot_description_semantic(
            file_path='config/dexarm.srdf.xacro',
            mappings={'use_vacuum_suction': use_suction},
        )
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .trajectory_execution(
            file_path='config/moveit_controllers.yaml', moveit_manage_controllers=False
        )
        .planning_scene_monitor(publish_robot_description_semantic=True)
        .to_moveit_configs()
    )

    if real:
        # Apply the same planning limits in read-only and armed modes so previews match execution.
        real_max_vel = float(LaunchConfiguration('real_max_velocity').perform(context))
        real_max_acc = float(LaunchConfiguration('real_max_acceleration').perform(context))
        apply_real_velocity_limits(moveit, real_max_vel, real_max_acc)

    controllers = ['joint_state_broadcaster'] + (['arm_controller'] if can_move else [])
    cm_name = f'{ns_prefix}/controller_manager' if ns_prefix else '/controller_manager'

    nodes = [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            namespace=ns_prefix,
            arguments=['--frame-id', 'world', '--child-frame-id', 'B_Fix'],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=ns_prefix,
            parameters=[moveit.robot_description],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            namespace=ns_prefix,
            parameters=[str(description_config / 'ros2_controller.yaml')],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=ns_prefix,
            arguments=[
                *controllers,
                '--controller-manager', cm_name,
                '--controller-manager-timeout', '10',
            ],
            output='screen',
        ),
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            namespace=ns_prefix,
            parameters=[moveit.to_dict(), {'allow_trajectory_execution': can_move}],
            output='screen',
        ),
    ]

    if LaunchConfiguration('rviz').perform(context) == 'true':
        nodes.append(Node(
            package='rviz2',
            executable='rviz2',
            namespace=ns_prefix,
            arguments=['-d', str(config_dir / 'moveit.rviz')],
            parameters=[moveit.to_dict()],
            # RViz's YAML parser needs decimal points even on a decimal-comma desktop.
            additional_env={'LC_ALL': 'C.UTF-8'},
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('hardware', default_value='mock', choices=['mock', 'real']),
        DeclareLaunchArgument('tool', default_value='none', choices=['none', 'suction']),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('allow_motion', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('motion_mode', default_value='g1', choices=['g1', 'm894']),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('real_max_velocity', default_value='1.0'),
        DeclareLaunchArgument('real_max_acceleration', default_value='1.0'),
        OpaqueFunction(function=bringup),
    ])
