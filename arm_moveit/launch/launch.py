import os
os.environ["LC_NUMERIC"] = "en_US.UTF-8"
os.environ["LC_ALL"] = "en_US.UTF-8"

from launch import LaunchDescription
from moveit_configs_utils import MoveItConfigsBuilder
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch.conditions import IfCondition, UnlessCondition

def generate_launch_description():

    is_sim = LaunchConfiguration('is_sim')
    use_rviz = LaunchConfiguration('use_rviz')
    
    is_sim_arg = DeclareLaunchArgument(
        'is_sim',
        default_value='False'
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true'
    )
    moveit_config = (
        MoveItConfigsBuilder("arm", package_name="arm_moveit")
        .robot_description(file_path=os.path.join(
            get_package_share_directory("arm_description"),
            "urdf",
            "arm.urdf.xacro"
            )
        )
        .robot_description_semantic(file_path="config/arm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[
            moveit_config.robot_description,
            {"use_sim_time": is_sim}
        ],
        condition=UnlessCondition(is_sim),
    )

    joint_state_publisher = Node(
    package="joint_state_publisher",
    executable="joint_state_publisher",
    name="joint_state_publisher",
    output="screen",
    parameters=[
        moveit_config.robot_description,
        {"use_sim_time": is_sim}
    ],
    condition=UnlessCondition(is_sim)
)

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(), 
            {'use_sim_time': is_sim},
            {'publish_robot_description_semantic': True},
            {'trajectory_execution.allowed_execution_duration_scaling': 4.0},
            {'trajectory_execution.allowed_goal_duration_margin': 5.0},
        ],
    )

    # RViz
    rviz_config = os.path.join(
        get_package_share_directory("arm_moveit"),
        "config",
        "moveit.rviz",
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
            {"use_sim_time": is_sim}
        ],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(
        [   
            SetEnvironmentVariable(name='LC_NUMERIC', value='en_US.UTF-8'),
            SetEnvironmentVariable(name='LC_ALL', value='en_US.UTF-8'),
            is_sim_arg,
            use_rviz_arg,
            robot_state_publisher,
            joint_state_publisher,
            move_group_node, 
            rviz_node
        ]
    )