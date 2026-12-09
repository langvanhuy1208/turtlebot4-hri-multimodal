"""Simulation world generated from a saved occupancy grid, isolated from hardware."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,SetLaunchConfiguration,TimerAction,ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration,PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    share=get_package_share_directory('tb4_cuoiky')
    return LaunchDescription([
        DeclareLaunchArgument('world_file'),DeclareLaunchArgument('x'),DeclareLaunchArgument('y'),DeclareLaunchArgument('yaw'),
        SetLaunchConfiguration('gesture_sensors','true'),SetLaunchConfiguration('sensor_render_engine','ogre2'),
        SetLaunchConfiguration('sim_camera_mode','rgb'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([share,'launch','turtlebot4_ignition_fast.launch.py'])),
            launch_arguments={'world':'saved_lab','headless':'true','rviz':'false',
                              'x':LaunchConfiguration('x'),'y':LaunchConfiguration('y'),'z':'0.01','yaw':LaunchConfiguration('yaw')}.items()),
        Node(package='tb4_cuoiky',executable='odom_tf_broadcaster.py',parameters=[{'use_sim_time':True}],output='screen'),
        Node(package='tb4_cuoiky',executable='scan_retimestamp.py',parameters=[{'use_sim_time':True,'restamp':False}],output='screen'),
        Node(package='tb4_cuoiky',executable='safety_node.py',parameters=[{'use_sim_time':True}],output='screen'),
        Node(package='tb4_cuoiky',executable='sim_people.py',output='screen'),
        Node(package='ros_gz_bridge',executable='parameter_bridge',
             arguments=['/world/saved_lab/pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V'],
             remappings=[('/world/saved_lab/pose/info','/simulation/model_poses')],output='screen'),
        TimerAction(period=20.,actions=[ExecuteProcess(cmd=['ign','service','-s','/world/saved_lab/remove',
            '--reqtype','ignition.msgs.Entity','--reptype','ignition.msgs.Boolean','--timeout','3000',
            '--req','name: "standard_dock" type: MODEL'],output='screen')]),
    ])
