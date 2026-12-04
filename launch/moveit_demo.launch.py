"""Launch MoveIt with mock hardware or the bare DexArm on USB serial."""

from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def configure_real_model(moveit, can_move):
    semantic = moveit.robot_description_semantic
    srdf = ElementTree.fromstring(semantic['robot_description_semantic'])
    for element in list(srdf):
        if (element.get('name') == 'gripper' or element.tag == 'end_effector'
                or element.tag == 'group_state'
                or 'Suction' in (element.get('link1'), element.get('link2'))):
            srdf.remove(element)
    semantic['robot_description_semantic'] = ElementTree.tostring(srdf, encoding='unicode')

    if not can_move:
        return
    description = moveit.robot_description
    urdf = ElementTree.fromstring(description['robot_description'])
    planning_limits = moveit.joint_limits['robot_description_planning']['joint_limits']
    for name in ('bases', 'B_Rot-In_1', 'Join-In_2'):
        limit = urdf.find(f"./joint[@name='{name}']/limit")
        limit.set('velocity', '0.06')
        planning_limits[name].update(max_velocity=0.06, max_acceleration=0.20)
    description['robot_description'] = ElementTree.tostring(urdf, encoding='unicode')


def bringup(context):
    hardware = LaunchConfiguration('hardware').perform(context)
    real = hardware == 'real'
    motion = LaunchConfiguration('allow_motion').perform(context)
    can_move = not real or motion == 'true'
    namespace = f'/dexarm_{hardware}'

    config_dir = Path(get_package_share_directory('dexarm_moveit_config')) / 'config'
    description_config = Path(get_package_share_directory('dexarm_description')) / 'config'
    moveit = (
        MoveItConfigsBuilder('dexarm')
        .robot_description(
            mappings={
                'is_simulation': 'false',
                'use_fake_hardware': 'false' if real else 'true',
                'use_vacuum_suction': 'false' if real else 'true',
                'port': LaunchConfiguration('port').perform(context),
                'allow_motion': motion,
            },
        )
        .planning_pipelines(pipelines=['ompl'])
        .trajectory_execution(
            file_path='config/moveit_controllers.yaml', moveit_manage_controllers=False
        )
        .planning_scene_monitor(publish_robot_description_semantic=True)
        .to_moveit_configs()
    )
    if real:
        configure_real_model(moveit, can_move)
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    controllers = ['joint_state_broadcaster'] + (['arm_controller'] if can_move else [])

    nodes = [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            namespace=namespace,
            arguments=['--frame-id', 'world', '--child-frame-id', 'B_Fix'],
            remappings=tf_remaps,
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            parameters=[moveit.robot_description],
            remappings=tf_remaps,
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            namespace=namespace,
            parameters=[str(description_config / 'ros2_controller.yaml')],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            arguments=[
                *controllers,
                '--controller-manager', f'{namespace}/controller_manager',
                '--controller-manager-timeout', '10',
            ],
            output='screen',
        ),
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            namespace=namespace,
            parameters=[moveit.to_dict(), {'allow_trajectory_execution': can_move}],
            remappings=tf_remaps,
            output='screen',
        ),
    ]
    if LaunchConfiguration('rviz').perform(context) == 'true':
        # A display namespace triggers a scene reload. Remap its absolute endpoints instead.
        moveit_endpoints = (
            'move_action', 'execute_trajectory', 'query_planner_interface',
            'get_planner_params', 'set_planner_params', 'compute_cartesian_path',
            'attached_collision_object', 'trajectory_execution_event',
        )
        marker_prefix = (
            'rviz_moveit_motion_planning_display/robot_interaction_interactive_marker_topic'
        )
        marker_endpoints = tuple(
            f'{marker_prefix}/{name}' for name in ('get_interactive_markers', 'update', 'feedback')
        )
        nodes.append(Node(
            package='rviz2',
            executable='rviz2',
            namespace=namespace,
            arguments=['-d', str(config_dir / 'moveit.rviz')],
            parameters=[moveit.to_dict()],
            remappings=[
                *tf_remaps,
                *((f'/{name}', f'{namespace}/{name}') for name in moveit_endpoints + marker_endpoints),
            ],
            # RViz's YAML parser needs decimal points even on a decimal-comma desktop.
            additional_env={'LC_ALL': 'C.UTF-8'},
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('hardware', default_value='mock', choices=['mock', 'real']),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('allow_motion', default_value='false', choices=['false', 'true']),
        OpaqueFunction(function=bringup),
    ])
