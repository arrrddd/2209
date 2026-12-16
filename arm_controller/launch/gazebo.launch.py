import os
os.environ["LC_NUMERIC"] = "en_US.UTF-8"
os.environ["LC_ALL"] = "en_US.UTF-8"

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Package Directories
    arm_controller_dir = get_package_share_directory("arm_controller")
    arm_description_dir = get_package_share_directory("arm_description")
    arm_moveit_dir = get_package_share_directory("arm_moveit")
    object_descriptions_dir = get_package_share_directory("object_descriptions")
    rover_description_dir = get_package_share_directory("rover_description")
    ros_gz_sim_dir = get_package_share_directory("ros_gz_sim")

    # Launch Configurations
    use_sim_time = LaunchConfiguration("use_sim_time")
    world = LaunchConfiguration("world")
    gui = LaunchConfiguration("gui")
    headless = LaunchConfiguration("headless")
    use_moveit = LaunchConfiguration("use_moveit")
    use_rviz = LaunchConfiguration("use_rviz")
    payload_x = LaunchConfiguration("payload_x")
    payload_y = LaunchConfiguration("payload_y")
    payload_z = LaunchConfiguration("payload_z")
    cam_payload_x = LaunchConfiguration("cam_payload_x")
    cam_payload_y = LaunchConfiguration("cam_payload_y")
    cam_payload_z = LaunchConfiguration("cam_payload_z")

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

    gui_arg = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Launch joint_state_publisher_gui sliders if true"
    )

    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run Ignition Gazebo headless server with --headless-rendering if true"
    )

    use_moveit_arg = DeclareLaunchArgument(
        "use_moveit",
        default_value="false",
        description="Launch MoveIt 2 move_group (sharing Gazebo robot_state_publisher) if true"
    )

    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="false",
        description="Launch RViz2 alongside MoveIt 2 if true"
    )

    payload_x_arg = DeclareLaunchArgument("payload_x", default_value="-0.22")
    payload_y_arg = DeclareLaunchArgument("payload_y", default_value="0.37")
    payload_z_arg = DeclareLaunchArgument("payload_z", default_value="0.46")
    cam_payload_x_arg = DeclareLaunchArgument("cam_payload_x", default_value="-0.04")
    cam_payload_y_arg = DeclareLaunchArgument("cam_payload_y", default_value="0.42")
    cam_payload_z_arg = DeclareLaunchArgument("cam_payload_z", default_value="0.46")

    gui_config_path = os.path.join(arm_controller_dir, "config", "gazebo_gui.config")

    # Robot Descriptions (XACRO command evaluations)
    arm_urdf_path = os.path.join(arm_description_dir, "urdf", "arm.urdf.xacro")
    arm_description_command = Command(["xacro ", arm_urdf_path])

    platform_urdf_path = os.path.join(object_descriptions_dir, "urdf", "landing_platform.urdf")
    platform_description_command = Command(["xacro ", platform_urdf_path])

    rover_urdf_path = os.path.join(rover_description_dir, "urdf", "rover.urdf.xacro")
    rover_description_command = Command(["xacro ", rover_urdf_path])

    payload_urdf_path = os.path.join(object_descriptions_dir, "urdf", "test_payload_usb_c.urdf")
    payload_description_command = Command(["xacro ", payload_urdf_path])

    sensor_payload_urdf_path = os.path.join(object_descriptions_dir, "urdf", "payload_sensor_cam.urdf")
    sensor_payload_description_command = Command(["xacro ", sensor_payload_urdf_path])

    # Robot State Publisher Node for Arm (Standard base_link tree)
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {"robot_description": ParameterValue(arm_description_command, value_type=str)},
            {"use_sim_time": use_sim_time},
            {"publish_robot_description": True}
        ],
    )

    # Robot State Publisher Node for Rover (Namespaced under /rover/robot_state_publisher for gz_ros2_control)
    rover_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        namespace="rover",
        output="screen",
        parameters=[
            {"robot_description": ParameterValue(rover_description_command, value_type=str)},
            {"use_sim_time": use_sim_time},
            {"frame_prefix": "rover/"}
        ],
    )

    # Static Transforms connecting world frame to arm base_link and rover rover/base_footprint
    arm_base_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="arm_base_tf_publisher",
        arguments=["0.16", "1.03", "0.45", "0", "0", "0", "world", "base_link"],
    )

    rover_base_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="rover_base_tf_publisher",
        arguments=["0.60", "0.00", "0.45", "0", "0", "0", "world", "rover/base_footprint"],
    )

    # Gazebo Sim Launch (GUI mode with custom screenshot config, or headless rendering mode)
    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": [world, " -r --gui-config ", gui_config_path]
        }.items(),
        condition=UnlessCondition(headless),
    )

    gz_sim_headless_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": [world, " -r -s --headless-rendering"]
        }.items(),
        condition=IfCondition(headless),
    )

    # Spawn Arm Robot in Gazebo
    spawn_arm_node = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_arm",
        output="screen",
        arguments=[
            "-string", arm_description_command,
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
            "-x", "0.60",
            "-y", "0.00",
            "-z", "0.45"
        ],
    )

    # Spawn Test Payload USB-C in Gazebo
    spawn_payload_node = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_test_payload_usb_c",
        output="screen",
        arguments=[
            "-string", payload_description_command,
            "-name", "test_payload_usb_c",
            "-x", payload_x,
            "-y", payload_y,
            "-z", payload_z
        ],
    )

    # Spawn Second Interchangeable Sensor Camera Payload on Landing Platform
    spawn_sensor_payload_node = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_payload_sensor_cam",
        output="screen",
        arguments=[
            "-string", sensor_payload_description_command,
            "-name", "payload_sensor_cam",
            "-x", cam_payload_x,
            "-y", cam_payload_y,
            "-z", cam_payload_z
        ],
    )

    # ROS 2 Controller Spawners with extended timeout
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager", "--controller-manager-timeout", "30"],
        output="screen",
    )

    arm_controllers_path = os.path.join(arm_controller_dir, "config", "robot_controllers.yaml")

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller", "--param-file", arm_controllers_path, "--controller-manager", "/controller_manager", "--controller-manager-timeout", "30"],
        output="screen",
    )

    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller", "--param-file", arm_controllers_path, "--controller-manager", "/controller_manager", "--controller-manager-timeout", "30"],
        output="screen",
    )

    # Rover Joint State Broadcaster Spawner (under /rover/controller_manager)
    rover_jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/rover/controller_manager", "--controller-manager-timeout", "30"],
        output="screen",
    )

    # Event Handlers to sequence controller loading after robot spawning
    load_jsb_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_arm_node,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    load_controllers_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[
                arm_controller_spawner,
            ],
        )
    )

    load_rover_jsb_event = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_rover_node,
            on_exit=[rover_jsb_spawner],
        )
    )

    # ROS-Gazebo Parameter Bridge (Clock, World Poses, Cameras, and Left/Right Latch Cmds)
    gz_bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
            "/world/landing_platform_world/pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V",
            "/inspection_camera/image@sensor_msgs/msg/Image[ignition.msgs.Image",
            "/payload_sensor_cam/image@sensor_msgs/msg/Image[ignition.msgs.Image",
            "/rover/latch_left_cmd@std_msgs/msg/Float64]ignition.msgs.Double",
            "/rover/latch_right_cmd@std_msgs/msg/Float64]ignition.msgs.Double",
            "/rover/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",
            "/rover/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry",
            "/arm/gripper_left_cmd@std_msgs/msg/Float64]ignition.msgs.Double",
            "/arm/gripper_right_cmd@std_msgs/msg/Float64]ignition.msgs.Double",
        ],
        output="screen",
    )

    # Joint State Publisher GUI Node (Remapped to publish to /gui_joint_states)
    joint_state_publisher_gui_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="screen",
        parameters=[
            {"robot_description": ParameterValue(arm_description_command, value_type=str)},
            {"use_sim_time": use_sim_time}
        ],
        remappings=[
            ("/joint_states", "/gui_joint_states")
        ],
        condition=IfCondition(gui)
    )

    # GUI Trajectory Bridge Node (Translates GUI sliders to JointTrajectory controller commands for Gazebo)
    gui_trajectory_bridge_node = Node(
        package="arm_controller",
        executable="gui_trajectory_bridge",
        name="gui_trajectory_bridge",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time}
        ],
        condition=IfCondition(gui)
    )

    # Hall-Effect Magnetic Proximity Simulator Node
    hall_sensor_simulator_node = Node(
        package="arm_controller",
        executable="hall_sensor_simulator_node",
        name="hall_sensor_simulator",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "tracked_payloads": ["test_payload_usb_c", "payload_sensor_cam"],
            }
        ],
    )

    # Dedicated USB-C Connector & Tip-Clearance Simulator Node
    usb_connector_simulator_node = Node(
        package="arm_controller",
        executable="usb_connector_simulator_node",
        name="usb_connector_simulator",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "tracked_payloads": ["test_payload_usb_c", "payload_sensor_cam"],
            }
        ],
    )

    # UMPI Docking Action Server Node
    umpi_control_node = Node(
        package="umpi_control",
        executable="umpi_control_node",
        name="umpi_control_node",
        output="screen",
        parameters=[
            {"use_sim_time": use_sim_time}
        ],
    )

    # Optional MoveIt 2 Launch (shares the single robot_state_publisher via is_sim=true)
    arm_moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(arm_moveit_dir, "launch", "launch.py")
        ),
        launch_arguments={
            "is_sim": "true",
            "use_rviz": use_rviz,
        }.items(),
        condition=IfCondition(use_moveit),
    )

    return LaunchDescription([
        SetEnvironmentVariable(name="LC_NUMERIC", value="en_US.UTF-8"),
        SetEnvironmentVariable(name="LC_ALL", value="en_US.UTF-8"),
        use_sim_time_arg,
        world_arg,
        gui_arg,
        headless_arg,
        use_moveit_arg,
        use_rviz_arg,
        payload_x_arg,
        payload_y_arg,
        payload_z_arg,
        cam_payload_x_arg,
        cam_payload_y_arg,
        cam_payload_z_arg,
        robot_state_publisher_node,
        rover_state_publisher_node,
        arm_base_tf_node,
        rover_base_tf_node,
        gz_sim_launch,
        gz_sim_headless_launch,
        spawn_arm_node,
        spawn_landing_platform_node,
        spawn_rover_node,
        spawn_payload_node,
        spawn_sensor_payload_node,
        load_jsb_event,
        load_controllers_event,
        load_rover_jsb_event,
        gz_bridge_node,
        joint_state_publisher_gui_node,
        gui_trajectory_bridge_node,
        hall_sensor_simulator_node,
        usb_connector_simulator_node,
        umpi_control_node,
        arm_moveit_launch,
    ])
