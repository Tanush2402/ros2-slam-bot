from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    lc = LaunchConfiguration
    args = [DeclareLaunchArgument(n) for n in
            ('lidar_port', 'lidar_x', 'lidar_y', 'lidar_z', 'lidar_yaw')]
    args += [DeclareLaunchArgument('mapping', default_value='true'),
             DeclareLaunchArgument('teleop', default_value='false'),
             DeclareLaunchArgument('cpr_left', default_value='3510.0'),
             DeclareLaunchArgument('cpr_right', default_value='3510.0')]
    odom = Node(package='slam_bot', executable='wheel_odom', output='screen',
                parameters=[{'cpr_left': ParameterValue(lc('cpr_left'), value_type=float),
                             'cpr_right': ParameterValue(lc('cpr_right'), value_type=float)}])
    lidar = Node(package='ldlidar_stl_ros2', executable='ldlidar_stl_ros2_node',
                 name='LD19', output='screen', parameters=[{
                     'product_name': 'LDLiDAR_LD19', 'topic_name': '/scan',
                     'frame_id': 'base_laser', 'port_name': lc('lidar_port'),
                     'port_baudrate': 230400, 'laser_scan_dir': True,
                     'enable_angle_crop_func': False, 'angle_crop_min': 0.0,
                     'angle_crop_max': 0.0}])
    laser_tf = Node(package='tf2_ros', executable='static_transform_publisher',
                    arguments=['--x', lc('lidar_x'), '--y', lc('lidar_y'),
                               '--z', lc('lidar_z'), '--yaw', lc('lidar_yaw'),
                               '--pitch', '0', '--roll', '0',
                               '--frame-id', 'base_link', '--child-frame-id', 'base_laser'])
    joy = Node(package='joy', executable='game_controller_node',
               condition=IfCondition(lc('teleop')), output='screen',
               remappings=[('joy', '/joy1')], parameters=[{
                   'device_id': 0, 'autorepeat_rate': 50.0, 'sticky_buttons': False}])
    teleop = Node(package='slam_bot', executable='ps4_node',
                  condition=IfCondition(lc('teleop')), output='screen')
    slam = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        PathJoinSubstitution([FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'])),
        condition=IfCondition(lc('mapping')), launch_arguments={
            'use_sim_time': 'false', 'autostart': 'true',
            'slam_params_file': PathJoinSubstitution([
                FindPackageShare('slam_bot'), 'config', 'slam.yaml'])}.items())
    return LaunchDescription(args + [odom, lidar, laser_tf, joy, teleop, slam])
