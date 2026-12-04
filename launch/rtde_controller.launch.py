from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def create_example_node():

    # Python Node - Parameters
    robot_parameters = {
        'ROBOT_IP':       LaunchConfiguration('ROBOT_IP'),
        'enable_gripper': LaunchConfiguration('enable_gripper'),
        'asynchronous':   LaunchConfiguration('asynchronous'),
        'limit_acc':      LaunchConfiguration('limit_acc'),
        'ft_sensor':      LaunchConfiguration('ft_sensor'),
        'rate':           LaunchConfiguration('rate'),
        'trajectory_start_tolerance': LaunchConfiguration('trajectory_start_tolerance'),
        'trajectory_goal_tolerance':  LaunchConfiguration('trajectory_goal_tolerance'),
        'dynamics_parameters_file':   LaunchConfiguration('dynamics_parameters_file'),
        'ur_gravity_parameters_file': LaunchConfiguration('ur_gravity_parameters_file'),
        'dynamics_model':             LaunchConfiguration('dynamics_model'),
        'friction_model':             LaunchConfiguration('friction_model'),
        'gravity_correction':         LaunchConfiguration('gravity_correction'),
    }

    # Python Node + Parameters + YAML Config File
    example_node = Node(
        package='ur_rtde_controller', executable='rtde_controller', name='ur_rtde_controller',
        output='screen', emulate_tty=True, output_format='{line}', arguments=[('__log_level:=info')],
        parameters=[robot_parameters],
        remappings=[
            ('/joint_states', LaunchConfiguration('joint_state_topic'))
        ],
    )

    return example_node

def generate_launch_description():

    # Launch Description
    launch_description = LaunchDescription()

    # Robot Arguments
    ROBOT_IP_arg       = DeclareLaunchArgument('ROBOT_IP',       default_value='192.168.137.102')   # UR5e DAL
    # ROBOT_IP_arg       = DeclareLaunchArgument('ROBOT_IP',       default_value='192.168.2.40')    # UR5e ArsControl
    # ROBOT_IP_arg       = DeclareLaunchArgument('ROBOT_IP',       default_value='192.168.2.30')    # UR10e ArsControl
    enable_gripper_arg = DeclareLaunchArgument('enable_gripper', default_value='false')
    asynchronous_arg   = DeclareLaunchArgument('asynchronous',   default_value='false')
    limit_acc_arg      = DeclareLaunchArgument('limit_acc',      default_value='true')
    ft_sensor_arg      = DeclareLaunchArgument('ft_sensor',      default_value='true')
    rate_arg           = DeclareLaunchArgument('rate',           default_value='500.0')
    joint_state_topic_arg = DeclareLaunchArgument('joint_state_topic', default_value='/joint_states')
    trajectory_start_tolerance_arg = DeclareLaunchArgument('trajectory_start_tolerance', default_value='0.001')
    trajectory_goal_tolerance_arg  = DeclareLaunchArgument('trajectory_goal_tolerance',  default_value='0.001')
    dynamics_parameters_file_arg   = DeclareLaunchArgument('dynamics_parameters_file',   default_value='')
    ur_gravity_parameters_file_arg = DeclareLaunchArgument('ur_gravity_parameters_file', default_value='')
    dynamics_model_arg             = DeclareLaunchArgument('dynamics_model',             default_value='ur')
    friction_model_arg             = DeclareLaunchArgument('friction_model',             default_value='ur')
    gravity_correction_arg         = DeclareLaunchArgument('gravity_correction',         default_value='false')

    # Launch Description - Add Arguments
    launch_description.add_action(ROBOT_IP_arg)
    launch_description.add_action(enable_gripper_arg)
    launch_description.add_action(asynchronous_arg)
    launch_description.add_action(limit_acc_arg)
    launch_description.add_action(ft_sensor_arg)
    launch_description.add_action(rate_arg)
    launch_description.add_action(joint_state_topic_arg)
    launch_description.add_action(trajectory_start_tolerance_arg)
    launch_description.add_action(trajectory_goal_tolerance_arg)
    launch_description.add_action(dynamics_parameters_file_arg)
    launch_description.add_action(ur_gravity_parameters_file_arg)
    launch_description.add_action(dynamics_model_arg)
    launch_description.add_action(friction_model_arg)
    launch_description.add_action(gravity_correction_arg)

    # Launch Description - Add Nodes
    launch_description.add_action(create_example_node())

    # Return Launch Description
    return launch_description
