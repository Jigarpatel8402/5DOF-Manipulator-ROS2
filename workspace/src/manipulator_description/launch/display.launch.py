"""View the model in RViz with joint sliders (no physics).  ros2 launch manipulator_description display.launch.py"""
import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('manipulator_description')
    xacro_file = os.path.join(pkg, 'urdf', 'manipulator.urdf.xacro')
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file, ' sim:=false']), value_type=str)

    # Dynamic TCP (wall-clock time). Run with python3 explicitly so the file needs no executable bit.
    tcp_script = os.path.join(get_package_prefix('manipulator_description'),
                              'lib', 'manipulator_description', 'tcp_calculator.py')
    tcp_calculator = ExecuteProcess(
        cmd=['python3', tcp_script, '--ros-args', '-p', 'use_sim_time:=false'], output='screen')

    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        tcp_calculator,
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(pkg, 'rviz', 'manipulator.rviz')]),
    ])
