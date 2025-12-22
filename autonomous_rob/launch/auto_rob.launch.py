import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, SetEnvironmentVariable, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution  
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_name = 'autonomous_rob'
    pkg_share = get_package_share_directory(pkg_name)
    world_file_name = LaunchConfiguration('world')

    xacro_file = os.path.join(pkg_share, 'urdf', 'autonomous_rob.urdf.xacro')
    rviz_config_file = os.path.join(pkg_share, 'rviz', 'view_robot.rviz')
    ros2_control_yaml = os.path.join(pkg_share, 'config', 'ros2_control.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    install_dir = os.path.dirname(pkg_share)
    

    # Process xacro to get robot_description
    doc = xacro.process_file(xacro_file)
    robot_xml = doc.toxml()

    # Set GZ resource path so models/meshes are found
    gazebo_resource_path = SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=install_dir)
    world_path = PathJoinSubstitution([pkg_share,'worlds',world_file_name])
    declare_use_sim_time_cmd = DeclareLaunchArgument(name='use_sim_time', default_value='true')
    declare_world_cmd = DeclareLaunchArgument(name='world', default_value='project_world.sdf')

    # Launch gz-sim (ros_gz_sim) 
    gazebo_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ]),
        launch_arguments={'gz_args': [LaunchConfiguration('gz_args_prefix', default='-r '), world_path]}.items()
    )

    # bridge clock
    clock_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'
    )

    # robot_state_publisher
    node_robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_xml, 'use_sim_time': use_sim_time}]
    )

    # spawn entity into gz-sim
    spawn_entity = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'autonomous_rob', '-z', '0.5'],
        output='screen'
    )

    jsb_spawner = Node(
    package='controller_manager',
    executable='spawner',
    arguments=['joint_state_broadcaster', '--param-file', ros2_control_yaml],
    output='screen'
    )

    diff_spawner = Node(
    package='controller_manager',
    executable='spawner',
    arguments=['diff_drive_controller', '--param-file', ros2_control_yaml],
    output='screen'
    )

    # wait a short amount before spawning the spawners so controller_manager has time to start
    spawn_broadcasters_after_delay = TimerAction(
        period=4.0,
        actions=[jsb_spawner, diff_spawner]
    )

    gz_bridge = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        os.path.join(
            get_package_share_directory('ros_gz_bridge'),
            'launch',
            'ros_gz_bridge.launch.py'
        )
    ),
    launch_arguments={
        'bridge_name': 'ros_gz_bridge',
        'config_file': os.path.join(pkg_share, 'config', 'bridge.yaml'),
        'use_composition': 'False'
    }.items()
   )

    rviz_node = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    return LaunchDescription([
        declare_use_sim_time_cmd,
        gazebo_resource_path,
        gazebo_server,
        clock_bridge,
        node_robot_state_publisher,
        spawn_entity, 
        spawn_broadcasters_after_delay, 
        gz_bridge,
        rviz_node
    ])
