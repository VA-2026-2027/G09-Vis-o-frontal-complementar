"""Recorded images -> perception -> visualiser, all as ROS 2 nodes."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as C
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue as V


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("folder",default_value="/images"),
        DeclareLaunchArgument("speed",default_value="1.0"),
        DeclareLaunchArgument("loop",default_value="false"),
        DeclareLaunchArgument("detection_every_n",default_value="1"),
        DeclareLaunchArgument("save_dir",default_value=""),
        Node(package="g9_camera",executable="image_folder",output="screen",
             parameters=[{"folder":V(C("folder"),value_type=str),"speed":C("speed"),"loop":C("loop")}]),
        Node(package="g9_camera",executable="perception",output="screen",
             parameters=[{"detection_every_n":C("detection_every_n")}]),
        Node(package="g9_camera",executable="visualiser",output="screen",
             parameters=[{"save_dir":V(C("save_dir"),value_type=str)}])])
