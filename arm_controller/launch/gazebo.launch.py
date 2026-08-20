import os
os.environ["LC_NUMERIC"] = "en_US.UTF-8"
os.environ["LC_ALL"] = "en_US.UTF-8"

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Package Directories
    arm_controller_dir = get_package_share_directory("arm_controller")
    arm_description_dir = get_package_share_directory("arm_description")
    object_descriptions_dir = get_package_share_directory("object_descriptions")
    rover_description_dir = get_package_share_directory("rover_description")
    ros_gz_sim_dir = get_package_share_directory("ros_gz_sim")

    # Launch Configurations
    use_sim_time = LaunchConfiguration("use_sim_time")
    world = LaunchConfiguration("world")

    # Launch Arguments
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation (Gazebo) clock if true"
    )

    default_world_path = os.path.join(
        object_descriptions_dir, "world", "landing_platform.world"
    )
    world_arg = DeclareLaunchArgument(
        "world",
        default_value=default_world_path,
        description="Path to the Gazebo world file"
    )

    # Robot Descriptions (XACRO command evaluations)
    arm_urdf_path = os.path.join(arm_description_dir, "urdf", "arm.urdf.xacro")
    arm_description_xml = ParameterValue(
        Command(["xacro ", arm_urdf_path]), value_type=str
    )

    platform_urdf_path = os.path.join(object_descriptions_dir, "urdf", "landing_platform.urdf")
    platform_description_command = Command(["xacro ", platform_urdf_path])

    rover_urdf_path = os.path.join(rover_description_dir, "urdf", "rover.urdf")
    rover_description_command = Command(["xacro ", rover_urdf_path])

    # Robot State Publisher Node for Arm
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {"robot_description": arm_description_xml},
            {"use_sim_time": use_sim_time},
            {"publish_robot_description": True}
        ],
    )

    # Gazebo Sim Launch
    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": PathJoinSubstitution(["-r ", world])
        }.items(),
    )

    # Spawn Arm Robot in Gazebo
    spawn_arm_node = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_arm",
        output="screen",
        arguments=[
            "-topic", "robot_description",
            "-name", "arm",
            "-x", "0.16",
            "-y", "1.03",
            "-z", "0.45"
        ],
    )

    # Spawn Landing Platform in Gazebo
    spawn_landing_platform_node = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_landing_platform",
        output="screen",
        arguments=[
            "-string", platform_description_command,
            "-name", "landing_platform",
            "-x", "0.5",
            "-y", "0.0",
            "-z", "0.0"
        ],
    )

    # Spawn Rover in Gazebo
    spawn_rover_node = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_rover",
        output="screen",
        arguments=[
            "-string", rover_description_command,
            "-name", "rover",
            "-x", "0.0",
            "-y", "0.0",
            "-z", "0.0"
        ],
    )

    # ROS 2 Controller Spawners
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    # ROS-Gazebo Clock Bridge
    clock_bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    return LaunchDescription([
        SetEnvironmentVariable(name="LC_NUMERIC", value="en_US.UTF-8"),
        SetEnvironmentVariable(name="LC_ALL", value="en_US.UTF-8"),
        use_sim_time_arg,
        world_arg,
        robot_state_publisher_node,
        gz_sim_launch,
        spawn_arm_node,
        spawn_landing_platform_node,
        spawn_rover_node,
        joint_state_broadcaster_spawner,
        arm_controller_spawner,
        gripper_controller_spawner,
        clock_bridge_node,
    ])
