"""UR RTDE controller.

    ros2 launch ur_rtde_controller rtde_controller.launch.py robot:=<name>     # robot profile (IP, dynamic model, ...)
    ros2 launch ur_rtde_controller rtde_controller.launch.py ROBOT_IP:=<ip>   # no profile: UR model only

A robot profile is the folder <robots_dir>/<name> (robots_dir: launch argument, else $UR_ROBOTS_DIR, else config/robots
of this package):
    robot.yaml       driver parameters of the robot (ROBOT_IP, ft_sensor, ...), ROS 2 parameter file
    dynamics.yaml    identified dynamic parameters (optional)   -> dynamics_model / friction_model: identified
    ur_gravity.yaml  UR controller gravity model (optional)     -> gravity_correction: true
Precedence: node defaults < files found in the profile < robot.yaml < launch arguments given explicitly.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Driver parameters settable from the command line; an empty value means "not given" (profile or node default)
NODE_ARGUMENTS = [
    'ROBOT_IP', 'enable_gripper', 'asynchronous', 'limit_acc', 'ft_sensor', 'rate',
    'trajectory_start_tolerance', 'trajectory_goal_tolerance',
    'dynamics_parameters_file', 'ur_gravity_parameters_file', 'dynamics_model', 'friction_model', 'gravity_correction',
]


def default_robots_dir():
    return os.environ.get('UR_ROBOTS_DIR') or os.path.join(get_package_share_directory('ur_rtde_controller'), 'config', 'robots')


def available_robots(robots_dir):
    if not os.path.isdir(robots_dir):
        return []
    return sorted(d for d in os.listdir(robots_dir) if os.path.isfile(os.path.join(robots_dir, d, 'robot.yaml')))


def launch_setup(context):

    robot = LaunchConfiguration('robot').perform(context)
    robots_dir = LaunchConfiguration('robots_dir').perform(context) or default_robots_dir()
    explicit = {name: LaunchConfiguration(name).perform(context) for name in NODE_ARGUMENTS}
    explicit = {name: value for name, value in explicit.items() if value != ''}

    parameters, messages = [], []

    if robot:
        profile = os.path.join(robots_dir, robot)
        robot_file = os.path.join(profile, 'robot.yaml')
        if not os.path.isfile(robot_file):
            raise RuntimeError(f'Robot profile "{robot}" not found ({robot_file}). '
                               f'Available in {robots_dir}: {", ".join(available_robots(robots_dir)) or "none"}')

        # Identified model files of the profile, when present
        found = {}
        dynamics_file = os.path.join(profile, 'dynamics.yaml')
        ur_gravity_file = os.path.join(profile, 'ur_gravity.yaml')
        if os.path.isfile(dynamics_file):
            found.update(dynamics_parameters_file=dynamics_file, dynamics_model='identified', friction_model='identified')
            if os.path.isfile(ur_gravity_file):
                found.update(ur_gravity_parameters_file=ur_gravity_file, gravity_correction=True)
        parameters += [found, robot_file]

        messages.append(f'Robot profile "{robot}": {profile}')
        messages.append('  identified model: ' + ('dynamics.yaml' if 'dynamics_model' in found else 'none (UR model)') +
                        (', gravity correction: ur_gravity.yaml' if 'gravity_correction' in found else ''))

    elif 'ROBOT_IP' not in explicit:
        raise RuntimeError('Give robot:=<name> (available in ' + robots_dir + ': ' +
                           (', '.join(available_robots(robots_dir)) or 'none') + ') or ROBOT_IP:=<ip>')

    # Explicit launch arguments win (typed as YAML, the IP stays a string)
    parameters.append({name: value if name == 'ROBOT_IP' else yaml.safe_load(value) for name, value in explicit.items()})
    if explicit:
        messages.append('  launch arguments: ' + ', '.join(f'{k}={v}' for k, v in explicit.items()))

    node = Node(
        package='ur_rtde_controller', executable='rtde_controller', name='ur_rtde_controller',
        output='screen', emulate_tty=True, output_format='{line}', arguments=[('__log_level:=info')],
        parameters=parameters,
        remappings=[('/joint_states', LaunchConfiguration('joint_state_topic'))],
    )

    return [LogInfo(msg=m) for m in messages] + [node]


def generate_launch_description():

    launch_description = LaunchDescription()

    launch_description.add_action(DeclareLaunchArgument('robot', default_value='', description='Robot profile name'))
    launch_description.add_action(DeclareLaunchArgument('robots_dir', default_value='',
                                  description='Folder of the robot profiles (default: $UR_ROBOTS_DIR, else config/robots of this package)'))
    launch_description.add_action(DeclareLaunchArgument('joint_state_topic', default_value='/joint_states'))
    for name in NODE_ARGUMENTS:
        launch_description.add_action(DeclareLaunchArgument(name, default_value='',
                                      description='Driver parameter (empty: robot profile or node default)'))

    launch_description.add_action(OpaqueFunction(function=launch_setup))

    return launch_description
