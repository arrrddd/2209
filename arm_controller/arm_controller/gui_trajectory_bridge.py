import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class GuiTrajectoryBridge(Node):
    def __init__(self):
        super().__init__('gui_trajectory_bridge')

        self.arm_joints = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']

        self.arm_pub = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10,
        )
        self.gripper_left_pub = self.create_publisher(
            Float64,
            '/arm/gripper_left_cmd',
            10,
        )
        self.gripper_right_pub = self.create_publisher(
            Float64,
            '/arm/gripper_right_cmd',
            10,
        )

        self.sub = self.create_subscription(
            JointState,
            '/gui_joint_states',
            self.joint_state_callback,
            10,
        )

        self.get_logger().info(
            'GUI Trajectory Bridge initialized. Forwarding arm trajectory and Ignition gripper commands.'
        )

    def joint_state_callback(self, msg: JointState):
        name_to_pos = dict(zip(msg.name, msg.position))

        # 1. Forward Arm Trajectory
        arm_positions = [name_to_pos.get(j, 0.0) for j in self.arm_joints]
        arm_traj = JointTrajectory()
        arm_traj.joint_names = self.arm_joints

        arm_point = JointTrajectoryPoint()
        arm_point.positions = arm_positions
        arm_point.time_from_start = Duration(sec=0, nanosec=150000000)
        arm_traj.points = [arm_point]
        self.arm_pub.publish(arm_traj)

        # 2. Forward Symmetric Ignition Gripper Commands
        if 'left_gripper_joint' in name_to_pos:
            left_cmd = Float64()
            left_cmd.data = float(name_to_pos['left_gripper_joint'])
            right_cmd = Float64()
            right_cmd.data = float(name_to_pos.get('right_gripper_joint', left_cmd.data))
            self.gripper_left_pub.publish(left_cmd)
            self.gripper_right_pub.publish(right_cmd)


def main(args=None):
    rclpy.init(args=args)
    node = GuiTrajectoryBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
