from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, LaunchConfiguration
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    descriptionDir  = get_package_share_directory("arm_description")  
    
    model = DeclareLaunchArgument("model", default_value=os.path.join(descriptionDir, "urdf", "arm.urdf.xacro"))

    description = ParameterValue(Command(["xacro ", LaunchConfiguration("model")]), value_type=str)

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": description}]
    )

    joint_state_publisher = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui" 
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
    )

    return LaunchDescription([
        model,
        state_publisher,
        joint_state_publisher,
        rviz
    ])
    
    