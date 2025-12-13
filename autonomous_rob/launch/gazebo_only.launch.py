from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    pkg_share = FindPackageShare("autonomous_rob").find("autonomous_rob")
    urdf_file = PathJoinSubstitution([pkg_share, "urdf", "autonomous_ros_gazebo_safe.urdf.xacro"])

    return LaunchDescription([
        # Launch Gazebo
        ExecuteProcess(
            cmd=["gz", "sim", "-r"],  # run Gazebo in GUI mode
            output="screen"
        ),

        # Publish robot description
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{
                "robot_description": Command(["xacro ", urdf_file])
            }]
        ),
    ])
