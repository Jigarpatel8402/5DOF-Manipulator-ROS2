"""Simulate in Gazebo Harmonic with ros2_control.
  ros2 launch manipulator_description gazebo.launch.py
  ros2 launch manipulator_description gazebo.launch.py headless:=true rviz:=true   (weak GPU / VirtualBox)
"""
import os
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('manipulator_description')
    share_parent = os.path.join(get_package_prefix('manipulator_description'), 'share')
    xacro_file = os.path.join(pkg, 'urdf', 'manipulator.urdf.xacro')

    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file, ' sim:=true']), value_type=str)

    # lets Gazebo resolve package://manipulator_description/meshes/...
    set_resource_path = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', share_parent)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': PythonExpression(["'-r -s empty.sdf' if '", headless, "' == 'true' else '-r empty.sdf'"])
        }.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'manipulator', '-z', '0.0'],
                 output='screen')

    clock = Node(package='ros_gz_bridge', executable='parameter_bridge',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])

    def spawner(name):
        return Node(package='controller_manager', executable='spawner',
                    arguments=[name, '--controller-manager', '/controller_manager'])

    jsb, arm, grip = spawner('joint_state_broadcaster'), spawner('arm_controller'), spawner('gripper_controller')

    gripper_cmd = Node(package='manipulator_description', executable='gripper_command.py',
                       output='screen', parameters=[{'use_sim_time': True}])

    # Dynamic TCP (simulation time, driven by the measured joint states). python3 is called explicitly
    # so the file needs no executable bit.
    tcp_script = os.path.join(get_package_prefix('manipulator_description'),
                              'lib', 'manipulator_description', 'tcp_calculator.py')
    tcp_calculator = ExecuteProcess(
        cmd=['python3', tcp_script, '--ros-args', '-p', 'use_sim_time:=true'], output='screen')

    rviz_node = Node(package='rviz2', executable='rviz2', condition=IfCondition(rviz),
                     arguments=['-d', os.path.join(pkg, 'rviz', 'manipulator.rviz')],
                     parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='true = Gazebo server only (no GUI)'),
        DeclareLaunchArgument('rviz', default_value='false', description='also start RViz'),
        set_resource_path, gz, rsp, clock, spawn, gripper_cmd, tcp_calculator, rviz_node,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, grip])),
    ])
