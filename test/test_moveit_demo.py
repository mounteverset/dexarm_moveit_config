"""Exercise MoveIt with both mock hardware and the stock serial G1 protocol."""

import errno
import math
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

# Exact Marlin V2.4.4 kinematics constants (dexarm_position_config.h)
MARLIN_TRANS = 57.296
MARLIN_START_A = 90.0
MARLIN_START_B = 105.24
MARLIN_START_C = 99.60
MARLIN_OFFSET = 101.5 + 12.5


def marlin_ik_to_ticks(x, y, z, zero):
    """Emulate Marlin_For_DexArm inverse_kinematics() -> AS5600 encoder ticks."""
    tmps = math.hypot(x, y)
    x -= x * MARLIN_OFFSET / tmps
    y -= y * MARLIN_OFFSET / tmps
    y = max(y, 0.01)
    if x == 0.0:
        angle_rot = 90.0
    elif x < 0.0:
        angle_rot = -math.atan(y / x) * MARLIN_TRANS
    else:
        angle_rot = 180.0 - math.atan(y / x) * MARLIN_TRANS
    s = math.hypot(x, y)
    d = math.sqrt(x * x + y * y + z * z)
    thb1 = math.acos(max(-1.0, min(1.0, d / 300.0))) * MARLIN_TRANS
    thb2 = math.atan(z / s) * MARLIN_TRANS
    diff_deg = [
        angle_rot - MARLIN_START_A,
        MARLIN_START_B - (thb1 + thb2),
        (90.0 + (thb2 - thb1)) - MARLIN_START_C,
    ]
    return [int(round(z0 + deg * 4096.0 / 360.0)) % 4096 for z0, deg in zip(zero, diff_deg)]


def marlin_fk_from_ticks(ticks, zero):
    diff_deg = [(((t - z0 + 6144) % 4096) - 2048) * 360.0 / 4096.0 for t, z0 in zip(ticks, zero)]
    b_rad = (MARLIN_START_B - diff_deg[1]) / MARLIN_TRANS
    c_rad = (MARLIN_START_C + diff_deg[2]) / MARLIN_TRANS
    a_rad = diff_deg[0] / MARLIN_TRANS
    l1 = 150.0 * math.cos(b_rad) + 150.0 * math.sin(c_rad) + MARLIN_OFFSET
    return l1 * math.sin(a_rad), l1 * math.cos(a_rad), 150.0 * math.sin(b_rad) - 150.0 * math.cos(c_rad)


@pytest.fixture
def serial_arm():
    master, slave = pty.openpty()
    stop = threading.Event()
    zero = [3532, 3950, 3813]
    commands_seen = []
    targets = []

    def firmware():
        buffer = b''
        ticks = [3533, 453, 3108]
        replies = {
            'M2011': 'Hardware V3.2',
            'M2010': 'Firmware V2.4.4',
            'M503': 'echo:  M889 X3532 Y3950 Z3813\r\necho:FRONT_MODULE_OFFSET101.50',
            'G90': '',
            'M2001': 'M2001',
            'M205 B0': '',
            'M410': '',
        }
        while not stop.is_set():
            if not select.select([master], [], [], 0.05)[0]:
                continue
            try:
                buffer += os.read(master, 512)
            except OSError as error:
                if error.errno != errno.EIO:
                    raise
                stop.wait(0.01)
                continue
            while b'\n' in buffer:
                line, buffer = buffer.split(b'\n', 1)
                command = line.strip().decode()
                commands_seen.append(command)
                if command.startswith('G0 ') or command.startswith('G1 '):
                    vals = {tok[0]: float(tok[1:]) for tok in command.split()[1:]}
                    ticks = marlin_ik_to_ticks(vals['X'], vals['Y'], vals['Z'], zero)
                    targets.append(ticks)
                    reply = ''
                elif command.startswith('M204 '):
                    reply = ''
                elif command.startswith('M894 '):
                    ticks = [int(axis[1:]) for axis in command.split()[1:]]
                    targets.append(ticks)
                    reply = ''
                elif command == 'M893':
                    reply = 'M894 X{} Y{} Z{}'.format(*ticks)
                elif command == 'M114':
                    x, y, z = marlin_fk_from_ticks(ticks, zero)
                    reply = f'X:{x:.2f} Y:{y:.2f} Z:{z:.2f} E:0.00'
                else:
                    reply = replies[command]
                os.write(master, (reply + '\r\nok\r\n').encode())

    worker = threading.Thread(target=firmware, daemon=True)
    worker.start()
    try:
        yield os.ttyname(slave), targets, commands_seen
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
        port, targets, commands_seen = request.getfixturevalue('serial_arm')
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
        node = rclpy.create_node('dexarm_moveit_test')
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
            check_analytical_ik(node, wait_for, target)
        else:
            assert [measured[joint] for joint in JOINTS] == pytest.approx(SERIAL_START, abs=1e-8)
            assert not targets
            assert 'G90' in commands_seen and 'M2001' in commands_seen and 'M205 B0' in commands_seen
            assert any(cmd.startswith('M204 ') for cmd in commands_seen)
            target = [0.16, 0.68, 0.38]
            check_analytical_ik(node, wait_for, target)

        goal = joint_goal(target)
        if hardware == 'real':
            goal.request.max_velocity_scaling_factor = 1.0
        result = move_result(move_group, goal, wait_for)
        assert result.status == GoalStatus.STATUS_SUCCEEDED, launch_log.read_text()
        assert result.result.error_code.val == MoveItErrorCodes.SUCCESS
        assert result.result.planned_trajectory.joint_trajectory.points
        wait_for(lambda: [measured[joint] for joint in JOINTS] == pytest.approx(target, abs=0.005))
        if hardware == 'real':
            assert any(cmd.startswith('G0 ') for cmd in commands_seen)
            assert not any(cmd.startswith('M894 ') for cmd in commands_seen)
            assert targets[-1] == pytest.approx([3428, 519, 3197], abs=2)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        if launch.poll() is None:
            os.killpg(launch.pid, signal.SIGINT)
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


def check_analytical_ik(node, wait_for, target):
    fk = node.create_client(GetPositionFK, 'compute_fk')
    ik = node.create_client(GetPositionIK, 'compute_ik')
    wait_for(lambda: fk.service_is_ready() and ik.service_is_ready())

    def call_fk(joints, links=('EE',)):
        fk_request = GetPositionFK.Request()
        fk_request.header.frame_id = 'world'
        fk_request.fk_link_names = list(links)
        fk_request.robot_state.joint_state.name = list(JOINTS)
        fk_request.robot_state.joint_state.position = joints
        future = fk.call_async(fk_request)
        wait_for(future.done)
        assert future.result().error_code.val == MoveItErrorCodes.SUCCESS
        return future.result().pose_stamped

    def call_ik(pose_stamped, seed):
        ik_request = GetPositionIK.Request()
        ik_request.ik_request.group_name = 'arm'
        ik_request.ik_request.ik_link_name = 'EE'
        ik_request.ik_request.pose_stamped = pose_stamped
        ik_request.ik_request.robot_state.joint_state.name = list(JOINTS)
        ik_request.ik_request.robot_state.joint_state.position = seed
        future = ik.call_async(ik_request)
        wait_for(future.done)
        return future.result()

    # Verify outer parallelogram mirror links exist in RobotModel and move with mimic joints
    fk_links = call_fk(target, ('EE', 'Out_1', 'Out_2'))
    assert len(fk_links) == 3

    # Exact cold-seeded round-trip (seed at [0, 0, 0], arbitrary orientation)
    pose = fk_links[0]
    pose.pose.orientation.z = 0.0
    pose.pose.orientation.w = 1.0
    ik_res = call_ik(pose, [0.0, 0.0, 0.0])
    assert ik_res.error_code.val == MoveItErrorCodes.SUCCESS
    by_name = dict(zip(ik_res.solution.joint_state.name, ik_res.solution.joint_state.position))
    assert [by_name[joint] for joint in JOINTS] == pytest.approx(target, abs=1e-5)

    # Folded elbow (< 35 deg) must be rejected by the analytical solver
    folded_pose = call_fk([0.0, 0.0, 1.2])[0]
    assert call_ik(folded_pose, [0.0, 0.0, 0.0]).error_code.val != MoveItErrorCodes.SUCCESS

    # Below-table target (z < 0.02 m) must be rejected
    low_pose = call_fk(target)[0]
    low_pose.pose.position.z = 0.005
    assert call_ik(low_pose, [0.0, 0.0, 0.0]).error_code.val != MoveItErrorCodes.SUCCESS
