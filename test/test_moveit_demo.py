"""Exercise MoveIt with both mock hardware and the stock serial protocol."""

import os
import pty
import random
import select
import signal
import subprocess
import threading
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import GetPositionFK, GetPositionIK
import pytest
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState


JOINTS = ('bases', 'B_Rot-In_1', 'Join-In_2')
SERIAL_START = (-0.00153398, 0.57833794, 0.51603049)


@pytest.fixture
def serial_arm():
    master, slave = pty.openpty()
    stop = threading.Event()
    targets = []

    def firmware():
        buffer = b''
        ticks = [3533, 453, 3108]
        replies = {'M2011': 'Hardware V3.2', 'M2010': 'Firmware V2.4.4',
                   'M503': 'echo:  M889 X3532 Y3950 Z3813'}
        while not stop.is_set():
            if not select.select([master], [], [], 0.05)[0]:
                continue
            buffer += os.read(master, 512)
            while b'\n' in buffer:
                line, buffer = buffer.split(b'\n', 1)
                command = line.strip().decode()
                if command.startswith('M894 '):
                    ticks = [int(axis[1:]) for axis in command.split()[1:]]
                    targets.append(ticks)
                    if len(targets) == 10:
                        stop.wait(0.27)
                        continue
                    reply = ''
                elif command == 'M893':
                    reply = 'M894 X{} Y{} Z{}'.format(*ticks)
                else:
                    reply = replies[command]
                os.write(master, (reply + '\r\nok\r\n').encode())

    worker = threading.Thread(target=firmware, daemon=True)
    worker.start()
    try:
        yield os.ttyname(slave), targets
    finally:
        stop.set()
        worker.join(timeout=1)
        os.close(slave)
        os.close(master)


@pytest.mark.parametrize('hardware', ['mock', 'real'])
def test_moveit_plans_and_executes_joint_goal(hardware, tmp_path, monkeypatch, request):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(random.randrange(101, 200)))
    launch_log = tmp_path / 'moveit.log'
    options = [f'hardware:={hardware}']
    if hardware == 'real':
        port, targets = request.getfixturevalue('serial_arm')
        options += [f'port:={port}', 'allow_motion:=true']
    with launch_log.open('w') as log:
        launch = subprocess.Popen(
            ['ros2', 'launch', 'dexarm_moveit_config', 'moveit_demo.launch.py', 'rviz:=false',
             *options],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )

    def wait_for(condition, timeout=15):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and launch.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            if condition():
                return
        pytest.fail(launch_log.read_text())

    node = None
    try:
        rclpy.init()
        node = rclpy.create_node('dexarm_moveit_test', namespace=f'/dexarm_{hardware}')
        measured = {}

        def receive_positions(message):
            measured.update(zip(message.name, message.position))

        node.create_subscription(JointState, 'joint_states', receive_positions, 10)
        move_group = ActionClient(node, MoveGroup, 'move_action')
        controller = ActionClient(
            node, FollowJointTrajectory, 'arm_controller/follow_joint_trajectory'
        )
        wait_for(lambda: move_group.server_is_ready() and controller.server_is_ready()
                 and all(joint in measured for joint in JOINTS))
        if hardware == 'mock':
            assert [measured[joint] for joint in JOINTS] == pytest.approx([0.0, 0.0, 0.0])
            target = [0.20, 0.30, 0.25]
            check_cartesian_ik(node, wait_for, target)
        else:
            assert [measured[joint] for joint in JOINTS] == pytest.approx(SERIAL_START, abs=1e-8)
            assert not targets
            # Each displacement exceeds the old +/-0.065 rad window.
            target = [0.16, 0.68, 0.38]

        goal = joint_goal(target)
        if hardware == 'real':
            goal.request.max_velocity_scaling_factor = 1.0
        result = move_result(move_group, goal, wait_for)
        assert result.status == GoalStatus.STATUS_SUCCEEDED, launch_log.read_text()
        assert result.result.error_code.val == MoveItErrorCodes.SUCCESS
        assert result.result.planned_trajectory.joint_trajectory.points
        wait_for(lambda: [measured[joint] for joint in JOINTS] == pytest.approx(target, abs=0.003))
        if hardware == 'real':
            assert targets[-1] == pytest.approx([3428, 519, 3197], abs=2)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
            try:
                launch.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGKILL)
                launch.wait(timeout=2)


def joint_goal(target):
    goal = MoveGroup.Goal()
    goal.request.group_name = 'arm'
    goal.request.start_state.is_diff = True
    goal.request.allowed_planning_time = 3.0
    goal.request.max_velocity_scaling_factor = 0.4
    goal.request.max_acceleration_scaling_factor = 0.4
    goal.request.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=name, position=position, tolerance_above=0.001,
                        tolerance_below=0.001, weight=1.0)
        for name, position in zip(JOINTS, target)
    ])]
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True
    return goal


def move_result(move_group, goal, wait_for):
    request = move_group.send_goal_async(goal)
    wait_for(request.done)
    assert request.result().accepted
    result = request.result().get_result_async()
    wait_for(result.done)
    return result.result()


def check_cartesian_ik(node, wait_for, target):
    fk = node.create_client(GetPositionFK, 'compute_fk')
    ik = node.create_client(GetPositionIK, 'compute_ik')
    wait_for(lambda: fk.service_is_ready() and ik.service_is_ready())
    fk_request = GetPositionFK.Request()
    fk_request.header.frame_id = 'world'
    fk_request.fk_link_names = ['EE']
    fk_request.robot_state.joint_state.name = list(JOINTS)
    fk_request.robot_state.joint_state.position = target
    fk_result = fk.call_async(fk_request)
    wait_for(fk_result.done)
    assert fk_result.result().error_code.val == MoveItErrorCodes.SUCCESS

    ik_request = GetPositionIK.Request()
    ik_request.ik_request.group_name = 'arm'
    ik_request.ik_request.ik_link_name = 'EE'
    ik_request.ik_request.pose_stamped = fk_result.result().pose_stamped[0]
    ik_request.ik_request.pose_stamped.pose.orientation.z = 0.0
    ik_request.ik_request.pose_stamped.pose.orientation.w = 1.0
    ik_request.ik_request.robot_state.joint_state.name = list(JOINTS)
    ik_request.ik_request.robot_state.joint_state.position = [0.1, 0.2, 0.15]
    ik_result = ik.call_async(ik_request)
    wait_for(ik_result.done)
    assert ik_result.result().error_code.val == MoveItErrorCodes.SUCCESS
    solution = ik_result.result().solution.joint_state
    by_name = dict(zip(solution.name, solution.position))
    assert [by_name[joint] for joint in JOINTS] == pytest.approx(target, abs=0.01)
