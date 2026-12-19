"""Bring up several OMX leader/follower sets in one ROS graph.

Each set runs under its own namespace:

    /<set>/...          follower (OMX-F)
    /<set>/leader/...   leader (OMX-L)

Per set the order follows open_manipulator_bringup omx_ai.launch.py:
follower -> start pose -> leader. Three things differ. The start pose leaves the
base joint where it is unless move_base:=true, the sets run their start poses
one after another, and the leader is connected to the follower only once its
pose is close to the follower pose.
With leader:=false only the followers start, as upstream omx_f_follower_ai.launch.py does.

With two or more sets the collision guard (omx_collision_guard) sits between
/<set>/leader/joint_trajectory and each follower, and checks every start pose
path before it runs. It needs configs/guard.yaml. guard:=false turns it off
(./omx start passes false unless --guard); guard:=auto is taken only with mock hardware.

joint1 of the arms is checked at three points: before any follower moves by
itself (all followers, before every start pose), before a leader is connected
(that leader and its follower) and, with leader:=false, before the followers
are reported ready. With the guard, each point also waits until the guard
reports valid joint states from every follower.

The start pose has start_pose_timeout seconds to finish. The upstream
joint_trajectory_executor never sends its next step when the arm already sits
within its tolerance of a step target as that step's goal goes out (the late
goal response takes the place of the finished goal). Past the time limit the
start pose counts as not finished: the follower stays powered and the leader
is not started.

mock_initial (mock hardware only) sets the joint positions a mock arm starts
from, for tests: "left/follower/joint1=1.75,right/leader/joint1=-1.75".
Mock followers start with gripper_joint_1 at MOCK_FOLLOWER_GRIPPER unless
mock_initial sets it, away from the start pose targets (all 0) for the reason
above.

With exactly the sets left and right, the joint name relay (scripts/dual_relay.py)
publishes both followers' joint states under per-arm names for the omx_dual
robot type and, with the leaders, their commands as the recorded action. With
leader:=false it relays the joint states only: the policy gate, started by
./omx in the Cyclo Intelligence container, takes the policy targets.

With the leaders, every set also gets scripts/policy_record_relay.py: it copies
/<set>/leader/joint_trajectory to /<set>/policy/joint_trajectory, the action
topic of the one-set robot type omx_<set>, so Cyclo records the leader commands.
With leader:=false it does not run; ./omx starts the one-set policy gate instead.
"""
import math
import os
import re
import sys
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
DEFAULT_SETS_FILE = os.path.join(REPO_ROOT, 'configs', 'sets.yaml')
SET_NAME = re.compile(r'^[a-z][a-z0-9_]*$')
REAL_PLUGIN = 'dynamixel_hardware_interface/DynamixelHardware'
CONNECT_GUARD = os.path.join(REPO_ROOT, 'scripts', 'connect_guard.py')
DUAL_RELAY = os.path.join(REPO_ROOT, 'scripts', 'dual_relay.py')
POLICY_RECORD_RELAY = os.path.join(REPO_ROOT, 'scripts', 'policy_record_relay.py')
DUAL_SETS = ('left', 'right')
GUARD_PACKAGE = os.path.join(REPO_ROOT, 'omx_collision_guard')
DEFAULT_GUARD_FILE = os.path.join(REPO_ROOT, 'configs', 'guard.yaml')
BASE_JOINT = 'joint1'
ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
ALL_JOINTS = ARM_JOINTS + ['gripper_joint_1']
STATE_WAIT = 30.0     # s the joint1 checks wait for joint states and the guard
TIMEOUT_EXIT = (124, 137)       # timeout(1): limit reached; child killed after the grace time
MOCK_FOLLOWER_GRIPPER = 0.3     # rad, mock followers' gripper_joint_1 unless mock_initial sets it
# Check points, as in omx_collision_guard.joint1
BEFORE_START_POSE, BEFORE_LEADER, BEFORE_READY = 1, 2, 3


sys.path.insert(0, os.path.join(REPO_ROOT, 'scripts'))
import gripper_map  # noqa: E402


def gripper_scale_offset(sets_file, name, entry, reversed_=True):
    """(scale, offset) from the set's leader_gripper_map, or None (scripts/gripper_map.py)."""
    try:
        return gripper_map.scale_offset(entry, reversed_)
    except ValueError as error:
        raise RuntimeError(f'{sets_file}: set "{name}": {error}') from None


def leader_gripper_reversed(bringup_config):
    """Whether upstream reverses the leader gripper before it is sent (reverse_joints)."""
    path = os.path.join(bringup_config, 'omx_l_leader_ai', 'hardware_controller_manager.yaml')
    with open(path, encoding='utf-8') as f:
        for doc in yaml.safe_load_all(f):
            params = ((doc or {}).get('/**', {}).get('joint_trajectory_command_broadcaster', {})
                      .get('ros__parameters', {}))
            if 'reverse_joints' in params:
                return 'gripper_joint_1' in params['reverse_joints']
    return False


def broadcaster_has_scales():
    """True when the installed command broadcaster knows the scales parameter (the patch)."""
    from ament_index_python.packages import get_package_prefix
    lib = os.path.join(get_package_prefix('om_joint_trajectory_command_broadcaster'),
                       'lib', 'libjoint_trajectory_command_broadcaster.so')
    try:
        with open(lib, 'rb') as f:
            return b'scales' in f.read()
    except OSError:
        return False


def leader_map_file(scale, offset):
    """Parameter file setting the leader command broadcaster gripper scale and offset."""
    n = len(ALL_JOINTS) - 1
    data = {'/**': {'joint_trajectory_command_broadcaster': {'ros__parameters': {
        'scales': [1.0] * n + [scale], 'offsets': [0.0] * n + [offset]}}}}
    f = tempfile.NamedTemporaryFile('w', prefix='omx_leader_gripper_', suffix='.yaml', delete=False)
    with f:
        yaml.safe_dump(data, f)
    return f.name


def load_sets(sets_file, selection):
    """Return {name: {leader_port, follower_port}} for the sets to start."""
    if not os.path.isfile(sets_file):
        raise RuntimeError(
            f'{sets_file} not found. Copy configs/sets.example.yaml to '
            'configs/sets.yaml and fill in the ports.'
        )
    with open(sets_file, encoding='utf-8') as f:
        sets = (yaml.safe_load(f) or {}).get('sets') or {}
    if not isinstance(sets, dict) or not sets:
        raise RuntimeError(f'{sets_file}: "sets" must list at least one set.')

    ports = []
    for name, entry in sets.items():
        if not isinstance(name, str) or not SET_NAME.match(name) or name == 'leader':
            raise RuntimeError(
                f'{sets_file}: set name "{name}" must match {SET_NAME.pattern} '
                'and must not be "leader".'
            )
        for key in ('leader_port', 'follower_port'):
            if not isinstance(entry, dict) or not entry.get(key):
                raise RuntimeError(f'{sets_file}: set "{name}" needs {key}.')
            ports.append(os.path.realpath(entry[key]))
        gripper_scale_offset(sets_file, name, entry)
    if len(set(ports)) != len(ports):
        raise RuntimeError(f'{sets_file}: the same port is used more than once.')

    names = [n for n in selection.split(',') if n] or list(sets)
    unknown = [n for n in names if n not in sets]
    if unknown or len(set(names)) != len(names):
        raise RuntimeError(
            f'sets:={selection} does not match the sets in {sets_file}: {list(sets)}'
        )
    return {name: sets[name] for name in names}


def check_devices(sets, need_leader):
    for name, entry in sets.items():
        for key in (('leader_port', 'follower_port') if need_leader else ('follower_port',)):
            if not os.path.exists(entry[key]):
                raise RuntimeError(
                    f'Set "{name}" {key} {entry[key]} does not exist. '
                    'Check the USB cable and the follower 12 V power.'
                )


def parse_mock_initial(text, names):
    """{(set, 'leader' or 'follower'): {joint: rad}} from the mock_initial argument."""
    initial = {}
    for item in [i.strip() for i in text.split(',') if i.strip()]:
        try:
            where, value = item.split('=')
            set_name, role, joint = where.strip().split('/')
            number = float(value)
        except ValueError:
            raise RuntimeError(
                f'mock_initial item "{item}" must be <set>/<leader|follower>/<joint>=<rad>.') from None
        if set_name not in names or role not in ('leader', 'follower') or joint not in ALL_JOINTS:
            raise RuntimeError(f'mock_initial item "{item}" names an unknown set, arm or joint.')
        if not math.isfinite(number):
            raise RuntimeError(f'mock_initial item "{item}": mock hardware takes finite numbers only.')
        initial.setdefault((set_name, role), {})[joint] = number
    return initial


def robot_description(model, port_name, use_mock, initial=None):
    """Render the upstream URDF of one arm (model is omx_f or omx_l).

    initial ({joint: rad}) sets where mock joints start.
    """
    path = os.path.join(
        get_package_share_directory('open_manipulator_description'),
        'urdf', model, f'{model}.urdf.xacro',
    )
    doc = xacro.process_file(path, mappings={
        'prefix': '',
        'use_sim': 'false',
        'use_mock_hardware': 'true' if use_mock else 'false',
        'mock_sensor_commands': 'false',
        'ros2_control_type': model,
        'port_name': port_name,
    })
    for joint, value in (initial or {}).items():
        found = [
            interface
            for control in doc.getElementsByTagName('ros2_control')
            for element in control.getElementsByTagName('joint')
            if element.getAttribute('name') == joint
            for interface in element.getElementsByTagName('state_interface')
            if interface.getAttribute('name') == 'position']
        if len(found) != 1:
            raise RuntimeError(f'{model}: no position state interface for {joint}.')
        param = doc.createElement('param')
        param.setAttribute('name', 'initial_value')
        param.appendChild(doc.createTextNode(repr(value)))
        found[0].appendChild(param)
    urdf = doc.toxml()
    if use_mock and REAL_PLUGIN in urdf:
        raise RuntimeError(f'{model}: mock hardware requested but {REAL_PLUGIN} is selected.')
    return ParameterValue(urdf, value_type=str)


def start_pose_parameters(name, move_base):
    """Upstream start pose of the follower, addressed to this set."""
    path = os.path.join(
        get_package_share_directory('open_manipulator_bringup'),
        'config', 'omx_f_follower_ai', 'initial_positions.yaml',
    )
    with open(path, encoding='utf-8') as f:
        params = dict(yaml.safe_load(f)['joint_trajectory_executor']['ros__parameters'])
    if not move_base and BASE_JOINT in params['joint_names']:
        base = params['joint_names'].index(BASE_JOINT)
        params['joint_names'] = [j for j in params['joint_names'] if j != BASE_JOINT]
        for step in params['step_names']:
            params[step] = [v for i, v in enumerate(params[step]) if i != base]
    params['action_topic'] = f'/{name}/arm_controller/follow_joint_trajectory'
    params['joint_states_topic'] = f'/{name}/joint_states'
    return params


class StartSequence:
    """Starts the followers' start poses once every follower is up and checked.

    Nothing moves until the controllers of every follower are up and the
    joint1 check of all followers has passed (with the guard, also its
    readiness). Then the start poses run one set at a time, in the order
    given: two followers that unfold together can meet in front of their
    bases. Once a set fails, the sets after it do not move.

    With leader:=false there are no start poses: the same check runs and the
    followers are reported ready only when it passes.
    """

    def __init__(self, names, leader, check):
        self.names = list(names)
        self.leader = leader
        self.check = check        # actions that start the check of all followers
        self.ready = {}
        self.begin = {}
        self.turn = 0
        self.running = False
        self.failed = None
        self.checked = False

    def follower_ready(self, name, ok):
        self.ready[name] = ok
        if not ok and self.failed is None:
            self.failed = name
        if len(self.ready) < len(self.names):
            if ok:
                return [LogInfo(msg=f'[{name}] follower up. Waiting for the other followers.')]
            return []
        if self.failed is not None:
            return [
                LogInfo(msg=(
                    f'[{n}] start pose not run because {self.failed} did not get ready. '
                    'Leader not started.'))
                for n in self.names if n != self.failed and self.ready[n]]
        return [LogInfo(msg='[all] followers up. Checking joint1 of every follower.')] + self.check

    def checked_all(self, ok):
        if not ok:
            self.failed = 'the joint1 check'
            if self.leader:
                return [LogInfo(msg=(
                    '[all] start check did not pass before the start pose. '
                    'No start pose sent. Leader not started.'))]
            return [LogInfo(msg='[all] start check did not pass. Followers not reported ready.')]
        self.checked = True
        if not self.leader:
            return [LogInfo(msg=f'[{n}] follower ready. Leader not started.') for n in self.names]
        return self._advance()

    def finished(self, name, ok):
        self.running = False
        if not ok and self.failed is None:
            self.failed = name
        self.turn = self.names.index(name) + 1
        return self._advance()

    def _advance(self):
        actions = []
        while self.checked and not self.running and self.turn < len(self.names):
            name = self.names[self.turn]
            if self.failed is not None:
                actions.append(LogInfo(msg=(
                    f'[{name}] start pose not run because {self.failed} did not get ready. '
                    'Leader not started.')))
                self.turn += 1
                continue
            self.running = True
            actions += self.begin[name]()
        return actions


def joint_check(point, scope, arms, options):
    """Process that checks joint1 of arms [(set, role)] at one start point."""
    cmd = [
        'python3', '-m', 'omx_collision_guard.startup_check',
        '--point', str(point), '--scope', scope,
        '--timeout', str(STATE_WAIT),
    ]
    for set_name, role in arms:
        topic = f'/{set_name}/joint_states' if role == 'follower' else f'/{set_name}/leader/joint_states'
        cmd += ['--arm', f'{set_name}:{role}:{topic}']
    if options['guard']:
        cmd += ['--guard-sets', ','.join(options['set_names'])]
    cmd += ['--ros-args', '-r', f'__node:={scope}_joint_check']
    return ExecuteProcess(
        name=f'{scope}_joint_check', cmd=cmd, additional_env=guard_env(), output='screen')


def one_set(name, ports, use_mock, options, sequence):
    """Actions that start one leader/follower set."""
    bringup_config = os.path.join(
        get_package_share_directory('open_manipulator_bringup'), 'config')
    follower_ns = name
    leader_ns = f'{name}/leader'
    guard = options['guard']

    follower_urdf = robot_description(
        'omx_f', ports['follower_port'], use_mock, options['mock_initial'].get((name, 'follower')))
    # With the guard, arm_controller keeps its own input topic and the guard
    # publishes the checked commands there.
    follower_remap = [] if guard else [(
        f'/{name}/arm_controller/joint_trajectory',
        f'/{name}/leader/joint_trajectory',
    )]
    follower_control = Node(
        package='controller_manager',
        executable='ros2_control_node',
        namespace=follower_ns,
        parameters=[
            {'robot_description': follower_urdf},
            os.path.join(
                bringup_config, 'omx_f_follower_ai', 'hardware_controller_manager.yaml'),
        ],
        remappings=follower_remap,
        output='both',
    )
    follower_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace=follower_ns,
        arguments=['arm_controller', 'joint_state_broadcaster'],
        output='both',
    )
    follower_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=follower_ns,
        parameters=[{
            'robot_description': follower_urdf,
            'frame_prefix': f'{name}_',
        }],
        output='both',
    )
    start_params = start_pose_parameters(name, options['move_base'])
    start_pose = Node(
        package='open_manipulator_bringup',
        executable='joint_trajectory_executor',
        namespace=follower_ns,
        parameters=[start_params],
        prefix=f'timeout --signal=INT --kill-after=5 {options["start_pose_timeout"]:g}',
        output='screen',
    )
    start_check = None
    if guard:
        start_check = ExecuteProcess(
            name=f'{name}_start_pose_check',
            cmd=[
                'python3', '-m', 'omx_collision_guard.start_check',
                '--guard-file', options['guard_file'],
                '--sets', ','.join(options['set_names']),
                '--set', name,
                '--joints', *start_params['joint_names'],
                *[f'--step={",".join(str(v) for v in start_params[step])}'
                  for step in start_params['step_names']],
                '--ros-args', '-r', f'__node:={name}_start_pose_check',
            ],
            additional_env=guard_env(),
            output='screen',
        )

    gripper = gripper_scale_offset(
        'configs/sets.yaml', name, ports, leader_gripper_reversed(bringup_config))
    if gripper and not use_mock and not broadcaster_has_scales():
        raise RuntimeError(
            f'set "{name}" has leader_gripper_map, but the installed command broadcaster has no '
            'scales parameter. Run ./omx setup (it applies patches/open_manipulator).')
    leader_urdf = robot_description(
        'omx_l', ports['leader_port'], use_mock, options['mock_initial'].get((name, 'leader')))
    leader_control = Node(
        package='controller_manager',
        executable='ros2_control_node',
        namespace=leader_ns,
        parameters=[
            {'robot_description': leader_urdf},
            os.path.join(
                bringup_config, 'omx_l_leader_ai', 'hardware_controller_manager.yaml'),
            *([leader_map_file(*gripper)] if gripper else []),
        ],
        output='both',
    )
    leader_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace=leader_ns,
        arguments=['joint_state_broadcaster', 'trigger_position_controller'],
        output='both',
    )
    connect_guard = ExecuteProcess(
        name=f'{name}_connect_guard',
        cmd=[
            'python3', CONNECT_GUARD,
            '--leader-states', f'/{name}/leader/joint_states',
            '--follower-states', f'/{name}/joint_states',
            '--joints', *ARM_JOINTS,
            '--max-diff', str(options['connect_max_diff']),
            '--timeout', str(options['connect_timeout']),
            '--ros-args', '-r', f'__ns:=/{name}',
        ],
        output='screen',
    )
    leader_check = joint_check(BEFORE_LEADER, name, [(name, 'leader'), (name, 'follower')], options)
    connect_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace=leader_ns,
        arguments=['joint_trajectory_command_broadcaster'],
        output='both',
    )
    leader_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=leader_ns,
        parameters=[{
            'robot_description': leader_urdf,
            'frame_prefix': f'{name}_leader_',
        }],
        output='both',
    )
    trigger_command = ExecuteProcess(
        name=f'{name}_trigger_position_command',
        cmd=[
            'ros2', 'topic', 'pub',
            '-r', '50',
            '-t', '50',
            '-p', '50',
            f'/{name}/leader/trigger_position_controller/commands',
            'std_msgs/msg/Float64MultiArray',
            'data: [-0.7]',
        ],
    )

    def begin_start_pose():
        if guard:
            return [
                LogInfo(msg=f'[{name}] follower ready. Checking the start pose path.'),
                start_check,
            ]
        return [
            LogInfo(msg=f'[{name}] follower ready. Moving to the start pose.'),
            start_pose,
        ]

    sequence.begin[name] = begin_start_pose

    def after_follower_spawner(event, context):
        if event.returncode != 0:
            failed = [LogInfo(msg=f'[{name}] follower controllers failed. Start pose skipped.')]
            return failed + sequence.follower_ready(name, False)
        return sequence.follower_ready(name, True)

    def after_start_check(event, context):
        if event.returncode != 0:
            return [LogInfo(msg=(
                f'[{name}] start pose refused by the collision guard. Leader not started.'
            ))] + sequence.finished(name, False)
        return [
            LogInfo(msg=f'[{name}] start pose path is clear. Moving to the start pose.'),
            start_pose,
        ]

    def after_start_pose(event, context):
        if event.returncode in TIMEOUT_EXIT:
            return [LogInfo(msg=(
                f'[{name}] start pose did not finish within {options["start_pose_timeout"]:g} s. '
                'Leader not started.'
            ))] + sequence.finished(name, False)
        if event.returncode != 0:
            return [LogInfo(msg=(
                f'[{name}] start pose did not finish. Leader not started.'
            ))] + sequence.finished(name, False)
        return [
            LogInfo(msg=f'[{name}] start pose reached. Starting the leader.'),
            leader_control,
            leader_spawner,
            leader_state_publisher,
        ] + sequence.finished(name, True)

    def after_leader_spawner(event, context):
        if event.returncode != 0:
            return [LogInfo(msg=f'[{name}] leader controllers failed.')]
        return [
            LogInfo(msg=(
                f'[{name}] leader ready. Move the leader to the follower pose. '
                'It connects when they match.')),
            trigger_command,
            connect_guard,
        ]

    def after_connect_guard(event, context):
        if event.returncode != 0:
            return [LogInfo(msg=f'[{name}] leader and follower did not match. Not connected.')]
        return [
            LogInfo(msg=f'[{name}] leader matches the follower. Checking joint1 before connecting.'),
            leader_check,
        ]

    def after_leader_check(event, context):
        if event.returncode != 0:
            return [LogInfo(msg=(
                f'[{name}] start check did not pass before connecting the leader. '
                'Leader not connected. Support the follower by hand and run ./omx stop.'))]
        return [
            LogInfo(msg=f'[{name}] connecting the leader to the follower.'),
            connect_spawner,
        ]

    actions = [
        LogInfo(msg=f'[{name}] starting the follower.'),
        follower_control,
        follower_spawner,
        follower_state_publisher,
        RegisterEventHandler(OnProcessExit(
            target_action=follower_spawner, on_exit=after_follower_spawner)),
        RegisterEventHandler(OnProcessExit(
            target_action=start_pose, on_exit=after_start_pose)),
        RegisterEventHandler(OnProcessExit(
            target_action=leader_spawner, on_exit=after_leader_spawner)),
        RegisterEventHandler(OnProcessExit(
            target_action=connect_guard, on_exit=after_connect_guard)),
        RegisterEventHandler(OnProcessExit(
            target_action=leader_check, on_exit=after_leader_check)),
    ]
    if start_check is not None:
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=start_check, on_exit=after_start_check)))
    return actions


def launch_setup(context):
    use_mock = LaunchConfiguration('use_mock_hardware').perform(context).lower() == 'true'
    leader = LaunchConfiguration('leader').perform(context).lower() == 'true'
    sets = load_sets(
        LaunchConfiguration('sets_file').perform(context),
        LaunchConfiguration('sets').perform(context).replace(' ', ''),
    )
    options = {
        'leader': leader,
        'move_base': LaunchConfiguration('move_base').perform(context).lower() == 'true',
        'connect_max_diff': float(LaunchConfiguration('connect_max_diff').perform(context)),
        'connect_timeout': float(LaunchConfiguration('connect_timeout').perform(context)),
        'start_pose_timeout': float(LaunchConfiguration('start_pose_timeout').perform(context)),
        'set_names': list(sets),
        'guard_file': LaunchConfiguration('guard_file').perform(context),
    }
    # The guard settings are checked before any device is looked for or any node starts.
    mode = LaunchConfiguration('guard').perform(context).lower()
    if mode not in ('auto', 'true', 'false'):
        raise RuntimeError(f'guard:={mode} must be true, false or (with mock hardware) auto.')
    if mode == 'auto' and not use_mock:
        raise RuntimeError(
            'guard:=auto is taken only with mock hardware. With the arms give guard:=true, '
            'or guard:=false to run without the collision guard (./omx start without --guard).')
    options['guard'] = use_guard(mode, options['guard_file'], list(sets))
    initial = LaunchConfiguration('mock_initial').perform(context).strip()
    if initial and not use_mock:
        raise RuntimeError('mock_initial is taken only with mock hardware.')
    options['mock_initial'] = parse_mock_initial(initial, list(sets))
    if use_mock:
        for name in sets:
            options['mock_initial'].setdefault((name, 'follower'), {}).setdefault(
                'gripper_joint_1', MOCK_FOLLOWER_GRIPPER)
    if not (math.isfinite(options['start_pose_timeout']) and options['start_pose_timeout'] > 0):
        raise RuntimeError('start_pose_timeout must be a positive number of seconds.')
    if not use_mock:
        check_devices(sets, leader)

    state = {'shutting_down': False}
    actions = [RegisterEventHandler(OnShutdown(
        on_shutdown=lambda event, context: state.update(shutting_down=True)))]
    if options['guard']:
        guard = ExecuteProcess(
            name='collision_guard',
            cmd=[
                'python3', '-m', 'omx_collision_guard.node',
                '--guard-file', options['guard_file'],
                '--sets', ','.join(sets),
                '--rejoin-max-diff', str(options['connect_max_diff']),
                '--ros-args', '-r', '__node:=collision_guard',
            ],
            additional_env=guard_env(),
            output='screen',
        )
        halt = ExecuteProcess(
            name='stop_followers',
            cmd=[
                'python3', '-m', 'omx_collision_guard.halt',
                '--sets', ','.join(sets),
                '--ros-args', '-r', '__node:=stop_followers',
            ],
            additional_env=guard_env(),
            output='screen',
        )

        def after_guard(event, context):
            if state['shutting_down']:
                return []
            return [
                LogInfo(msg=(
                    '[guard] Collision guard exited. Followers no longer take commands. '
                    'Stopping the followers.')),
                halt,
            ]

        def after_halt(event, context):
            if event.returncode == 0:
                return [LogInfo(msg='[guard] stop confirmed. The followers hold their pose.')]
            return [LogInfo(msg=(
                '[guard] stop not confirmed. Support the followers by hand and run ./omx stop.'))]

        actions += [
            LogInfo(msg=f'[guard] collision guard on for {", ".join(sets)}.'),
            guard,
            RegisterEventHandler(OnProcessExit(target_action=guard, on_exit=after_guard)),
            RegisterEventHandler(OnProcessExit(target_action=halt, on_exit=after_halt)),
        ]
    elif len(sets) > 1:
        actions.append(LogInfo(msg='[guard] collision guard off (mock hardware).' if use_mock else
                               '[guard] collision guard OFF. Nothing keeps the arms apart.'))

    if sorted(sets) == sorted(DUAL_SETS):
        actions.append(ExecuteProcess(
            name='dual_relay',
            cmd=['python3', DUAL_RELAY, '--mode', 'record' if leader else 'state',
                 '--ros-args', '-r', '__node:=dual_relay'],
            output='screen',
        ))
    if leader:
        actions += policy_record_relays(sets)

    check_all = joint_check(
        BEFORE_START_POSE if leader else BEFORE_READY, 'all',
        [(name, 'follower') for name in sets], options)
    sequence = StartSequence(sets, leader, [check_all])
    actions.append(RegisterEventHandler(OnProcessExit(
        target_action=check_all,
        on_exit=lambda event, context: sequence.checked_all(event.returncode == 0))))
    for name, ports in sets.items():
        actions += one_set(name, ports, use_mock, options, sequence)
    return actions


def policy_record_relays(names):
    """One relay per set, leader commands -> policy topic, for recording (policy_record_relay.py)."""
    return [
        ExecuteProcess(
            name=f'policy_record_relay_{name}',
            cmd=['python3', POLICY_RECORD_RELAY, '--set', name,
                 '--ros-args', '-r', f'__node:=policy_record_relay_{name}'],
            output='screen',
        )
        for name in names
    ]


def guard_env():
    return {'PYTHONPATH': os.pathsep.join(
        p for p in (GUARD_PACKAGE, os.environ.get('PYTHONPATH', '')) if p)}


def use_guard(mode, guard_file, names):
    """Whether to run the collision guard. Raises when guard.yaml does not fit the sets."""
    if mode == 'false' or len(names) < 2:
        return False
    if not os.path.isfile(guard_file):
        if mode == 'true':
            raise RuntimeError(
                f'{guard_file} not found. Copy configs/guard.example.yaml to '
                'configs/guard.yaml and fill in where each follower stands.')
        return False
    if GUARD_PACKAGE not in sys.path:
        sys.path.insert(0, GUARD_PACKAGE)
    from omx_collision_guard.layout import load
    try:
        load(guard_file, names)
    except ValueError as error:
        raise RuntimeError(str(error)) from None
    return True


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'sets_file',
            default_value=DEFAULT_SETS_FILE,
            description='YAML file with the ports of each set.',
        ),
        DeclareLaunchArgument(
            'sets',
            default_value='',
            description='Comma separated set names to start. Empty starts all.',
        ),
        DeclareLaunchArgument(
            'use_mock_hardware',
            default_value='false',
            description='Use mock hardware instead of the arms.',
        ),
        DeclareLaunchArgument(
            'leader',
            default_value='true',
            description='false starts the followers only, with no start pose, for a model to move them.',
        ),
        DeclareLaunchArgument(
            'move_base',
            default_value='false',
            description='Move the base joint to 0 in the start pose, as upstream does.',
        ),
        DeclareLaunchArgument(
            'connect_max_diff',
            default_value='0.5',
            description='Largest leader/follower joint difference (rad) at which they connect.',
        ),
        DeclareLaunchArgument(
            'connect_timeout',
            default_value='600',
            description='Seconds to wait for the leader to match the follower.',
        ),
        DeclareLaunchArgument(
            'start_pose_timeout',
            default_value='30',
            description=(
                'Seconds the start pose of one follower may take. Past it the start pose '
                'counts as not finished and the leader is not started.'),
        ),
        DeclareLaunchArgument(
            'guard',
            default_value='true',
            description=(
                'Collision guard between the followers, needed when two or more sets start. '
                'With mock hardware only: false turns it off, auto runs it when guard_file exists.'),
        ),
        DeclareLaunchArgument(
            'guard_file',
            default_value=DEFAULT_GUARD_FILE,
            description='YAML file with where each follower stands and what it holds.',
        ),
        DeclareLaunchArgument(
            'mock_initial',
            default_value='',
            description=(
                'Mock hardware only, for tests: where mock joints start, as '
                '"<set>/<leader|follower>/<joint>=<rad>,...".'),
        ),
        OpaqueFunction(function=launch_setup),
    ])
