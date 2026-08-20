#include <memory>
#include <thread>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

class ArmMotionExecutor
{
public:
    ArmMotionExecutor(const std::shared_ptr<rclcpp::Node>& node)
        : node_(node),
          arm_group_(node_, "arm"),
          gripper_group_(node_, "gripper")
    {
        // Configure planner settings
        arm_group_.setPlanningTime(5.0);
        arm_group_.setNumPlanningAttempts(10);
        arm_group_.setMaxVelocityScalingFactor(0.5);
        arm_group_.setMaxAccelerationScalingFactor(0.5);

        RCLCPP_INFO(node_->get_logger(), "MoveGroupInterface initialized successfully.");
    }

    bool moveToNamedTarget(const std::string& target_name)
    {
        RCLCPP_INFO(node_->get_logger(), "Moving arm to named target: %s", target_name.c_str());
        arm_group_.setNamedTarget(target_name);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        bool success = (arm_group_.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

        if (success) {
            return (arm_group_.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS);
        }
        RCLCPP_ERROR(node_->get_logger(), "Failed to plan motion to target: %s", target_name.c_str());
        return false;
    }

    bool setGripperState(const std::string& state_name)
    {
        RCLCPP_INFO(node_->get_logger(), "Setting gripper to state: %s", state_name.c_str());
        gripper_group_.setNamedTarget(state_name);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        bool success = (gripper_group_.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

        if (success) {
            return (gripper_group_.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS);
        }
        RCLCPP_ERROR(node_->get_logger(), "Failed to plan gripper state: %s", state_name.c_str());
        return false;
    }

    bool executeCartesianRelative(double dx, double dy, double dz)
    {
        RCLCPP_INFO(node_->get_logger(), "Executing Cartesian shift: dx=%.3f, dy=%.3f, dz=%.3f", dx, dy, dz);

        geometry_msgs::msg::Pose start_pose = arm_group_.getCurrentPose().pose;
        std::vector<geometry_msgs::msg::Pose> waypoints;
        waypoints.push_back(start_pose);

        geometry_msgs::msg::Pose target_pose = start_pose;
        target_pose.position.x += dx;
        target_pose.position.y += dy;
        target_pose.position.z += dz;
        waypoints.push_back(target_pose);

        moveit_msgs::msg::RobotTrajectory trajectory;
        const double jump_threshold = 0.0;
        const double eef_step = 0.005;

        double fraction = arm_group_.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);
        RCLCPP_INFO(node_->get_logger(), "Cartesian path coverage: %.2f%%", fraction * 100.0);

        if (fraction > 0.90) {
            return (arm_group_.execute(trajectory) == moveit::core::MoveItErrorCode::SUCCESS);
        }

        RCLCPP_ERROR(node_->get_logger(), "Cartesian trajectory planning failed or blocked.");
        return false;
    }

private:
    std::shared_ptr<rclcpp::Node> node_;
    moveit::planning_interface::MoveGroupInterface arm_group_;
    moveit::planning_interface::MoveGroupInterface gripper_group_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);

    auto node = std::make_shared<rclcpp::Node>("arm_motion_executor", node_options);

    // Spinner thread required for MoveGroupInterface to receive state topics
    std::thread spinner([node]() {
        rclcpp::spin(node);
    });

    ArmMotionExecutor executor(node);

    // Initial sequence: Open Gripper -> Ready Pose -> Linear Cartesian Descent
    rclcpp::sleep_for(std::chrono::seconds(2));
    executor.setGripperState("open");
    executor.moveToNamedTarget("ready");

    // Example approach vector (linear descent along Z)
    rclcpp::sleep_for(std::chrono::seconds(1));
    executor.executeCartesianRelative(0.0, 0.0, -0.08);

    // Close gripper around payload handle
    executor.setGripperState("closed");

    // Linear retract along Z
    executor.executeCartesianRelative(0.0, 0.0, 0.08);

    // Return to Ready posture
    executor.moveToNamedTarget("ready");

    spinner.join();
    rclcpp::shutdown();
    return 0;
}
