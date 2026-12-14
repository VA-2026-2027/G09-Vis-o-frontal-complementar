from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    scenario=LaunchConfiguration("scenario");manoeuvre=LaunchConfiguration("manoeuvre")
    return LaunchDescription([
        DeclareLaunchArgument("scenario",default_value="follow"),
        DeclareLaunchArgument("manoeuvre",default_value="follow"),
        DeclareLaunchArgument("lane_topic",default_value="/perception/camera_front/lane_path"),
        Node(package="g9_camera",executable="simulator",parameters=[{"scenario":scenario}],output="screen"),
        Node(package="g9_camera",executable="perception",output="screen"),
        Node(package="g9_camera",executable="behaviour",parameters=[{"manoeuvre":manoeuvre}],
             remappings=[("/perception/camera_front/lane_path",LaunchConfiguration("lane_topic"))],output="screen")])
