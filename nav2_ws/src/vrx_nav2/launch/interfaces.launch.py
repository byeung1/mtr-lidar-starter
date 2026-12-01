import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable,
                            OpaqueFunction, SetLaunchConfiguration, RegisterEventHandler)
from launch.event_handlers import OnShutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from vrx_nav2.robot_profile import prepare_robot, navigation_sensor_specs


def prepare_profile(context):
    directory = TemporaryDirectory(prefix='vrx-nav2-model-')
    try:
        robot = prepare_robot(directory.name, float(LaunchConfiguration('camera_rate').perform(context)))
        converted = subprocess.run(['gz', 'sdf', '-p', robot], check=True, capture_output=True, text=True)
        specs = navigation_sensor_specs(converted.stdout)
    except Exception:
        directory.cleanup()
        raise
    def cleanup(context):
        directory.cleanup()
        return []
    arguments = ['/world/sydney_regatta/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                 '/world/sydney_regatta/model/wamv/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model']
    remappings = [('/world/sydney_regatta/clock', '/clock'),
                  ('/world/sydney_regatta/model/wamv/joint_state', '/wamv/joint_states')]
    for kind, suffix, ros_type, gz_type, output in [
        ('imu', '/imu', 'sensor_msgs/msg/Imu', 'gz.msgs.IMU', '/wamv/sensors/imu/imu/data'),
        ('gps', '/navsat', 'sensor_msgs/msg/NavSatFix', 'gz.msgs.NavSat', '/wamv/sensors/gps/gps/fix'),
        ('lidar', '/scan/points', 'sensor_msgs/msg/PointCloud2', 'gz.msgs.PointCloudPacked', '/lidar/points')]:
        topic = specs[kind]['topic']+suffix
        arguments.append(topic+'@'+ros_type+'['+gz_type)
        remappings.append((topic, output))
    for side in ('left', 'right'):
        for command in ('thrust', 'pos'):
            arguments.append('/wamv/thrusters/'+side+'/'+command+'@std_msgs/msg/Float64]gz.msgs.Double')
    actions = [SetLaunchConfiguration('navigation_robot', robot),
               RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
               Node(package='ros_gz_bridge', executable='parameter_bridge', name='nav_lidar_bridge',
                    arguments=arguments, remappings=remappings, parameters=[{'use_sim_time': True}], output='screen'),
               Node(package='robot_state_publisher', executable='robot_state_publisher', namespace='wamv',
                    parameters=[{'use_sim_time': True, 'frame_prefix': 'wamv/',
                                 'robot_description': Path(robot).read_text()}],
                    remappings=[('/joint_states', '/wamv/joint_states')], output='screen')]
    for kind, spec in specs.items():
        xyzrpy = spec['pose']
        args = [item for flag, value in zip(('--x', '--y', '--z', '--roll', '--pitch', '--yaw'), xyzrpy)
                for item in (flag, str(value))]
        args += ['--frame-id', spec['parent'], '--child-frame-id', spec['child']]
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher', name=kind+'_mount_tf',
                            arguments=args, parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('start_sim', default_value='true'),
        DeclareLaunchArgument('initially_armed', default_value='false'),
        DeclareLaunchArgument('simulate_pwm', default_value='true',
                             description='Enable the Gazebo PWM actuator driver'),
        DeclareLaunchArgument('localization', default_value='gps_imu', choices=['gps_imu'],
                             description='Sensor-only localization; no ground-truth fallback'),
        DeclareLaunchArgument('camera_rate', default_value='2.0',
                             description='Camera Hz for this local Nav2 model (LiDAR unchanged); use 30 for stock rate'),
        SetEnvironmentVariable('GALLIUM_DRIVER', 'd3d12'),
        SetEnvironmentVariable('MESA_D3D12_DEFAULT_ADAPTER_NAME', 'NVIDIA'),
        OpaqueFunction(function=prepare_profile),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('vrx_gz'), 'launch', 'competition.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_sim')),
            launch_arguments={'world': 'sydney_regatta', 'headless': 'true',
                              'sim_mode': 'sim',
                              'bridge_competition_topics': 'false',
                              'urdf': LaunchConfiguration('navigation_robot', default='')}.items()),
        Node(package='vrx_nav2', executable='sensor_localization', parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='robot_localization', executable='ekf_node', name='sensor_ekf',
             output='screen',
             parameters=[os.path.join(get_package_share_directory('vrx_nav2'), 'config', 'localization.yaml')],
             remappings=[('odometry/filtered', '/nav/localization/filtered')]),
        Node(package='vrx_nav2', executable='cloud_filter', parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='vrx_nav2', executable='thrust_adapter', output='screen', parameters=[{
            'use_sim_time': True, 'initially_armed': LaunchConfiguration('initially_armed')}]),
        Node(package='vrx_nav2', executable='pwm_simulator', output='screen',
             condition=IfCondition(LaunchConfiguration('simulate_pwm'))),
    ])
