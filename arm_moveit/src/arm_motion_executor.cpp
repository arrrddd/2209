#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <future>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

class ArmMotionExecutor
{
public:
    explicit ArmMotionExecutor(const std::shared_ptr<rclcpp::Node>& node)
        : node_(node),
          arm_group_(node_, "arm")
    {
        arm_group_.setPlanningTime(5.0);
        arm_group_.setNumPlanningAttempts(10);
        arm_group_.setMaxVelocityScalingFactor(0.4);
        arm_group_.setMaxAccelerationScalingFactor(0.4);
        arm_group_.startStateMonitor(5.0);

        gripper_left_pub_ = node_->create_publisher<std_msgs::msg::Float64>("/arm/gripper_left_cmd", 10);
        gripper_right_pub_ = node_->create_publisher<std_msgs::msg::Float64>("/arm/gripper_right_cmd", 10);

        joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(telemetry_mutex_);
                bool found_l = false;
                bool found_r = false;
                for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
                    if (msg->name[i] == "left_gripper_joint") {
                        gripper_left_pos_ = msg->position[i];
                        found_l = true;
                    } else if (msg->name[i] == "right_gripper_joint") {
                        gripper_right_pos_ = msg->position[i];
                        found_r = true;
                    }
                }
                if (found_l && found_r) {
                    gripper_states_seen_ = true;
                }
            });

        power_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
            "/rover/payload/power_status", 10,
            [this](const std_msgs::msg::Bool::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(telemetry_mutex_);
                power_status_ = msg->data;
            });

        module_sub_ = node_->create_subscription<std_msgs::msg::String>(
            "/rover/payload/active_module", 10,
            [this](const std_msgs::msg::String::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(telemetry_mutex_);
                active_module_ = msg->data;
            });

        data_sub_ = node_->create_subscription<std_msgs::msg::String>(
            "/rover/payload/data", 10,
            [this](const std_msgs::msg::String::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(telemetry_mutex_);
                data_count_++;
                last_data_ = msg->data;
            });

        image_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
            "/rover/payload/image", 10,
            [this](const sensor_msgs::msg::Image::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(telemetry_mutex_);
                image_count_++;
                last_img_w_ = msg->width;
                last_img_h_ = msg->height;
                last_img_enc_ = msg->encoding;
            });

        RCLCPP_INFO(node_->get_logger(), "ArmMotionExecutor initialized (MoveIt 2 + UMPI telemetry).");
    }

    bool moveToNamedTarget(const std::string& target_name, double vel_scale = 0.40)
    {
        RCLCPP_INFO(node_->get_logger(), "Moving arm to named target: %s", target_name.c_str());
        arm_group_.setMaxVelocityScalingFactor(vel_scale);
        arm_group_.setMaxAccelerationScalingFactor(vel_scale);
        arm_group_.setStartStateToCurrentState();
        arm_group_.setNamedTarget(target_name);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        if (arm_group_.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
            return (arm_group_.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS);
        }
        RCLCPP_ERROR(node_->get_logger(), "Failed to plan motion to named target: %s", target_name.c_str());
        return false;
    }

    bool solveTopDownIK(double world_x, double world_y, double world_z_ee, std::vector<double>& q_out) const
    {
        // Arm base_link spawned at (0.16, 1.03, 0.45) in world frame
        constexpr double ARM_BASE_X = 0.16;
        constexpr double ARM_BASE_Y = 1.03;
        constexpr double ARM_BASE_Z = 0.45;
        constexpr double SHOULDER_Z = 0.21;  // j1 (0.06) + j2 (0.15)
        constexpr double L2 = 0.60;
        constexpr double L3 = 0.61;          // 0.56 (l3->l4) + 0.05 (l4->l5)
        constexpr double EE_OFFSET = 0.04;   // l5->end_effector

        const double px = world_x - ARM_BASE_X;
        const double py = world_y - ARM_BASE_Y;
        const double pz = world_z_ee - ARM_BASE_Z;

        // With R_ee = R_y(+pi/2), +X_ee points -Z_world, so wrist center j5 is +0.04 m above end_effector
        const double pw_z = pz + EE_OFFSET;
        const double r = std::hypot(px, py);
        const double z = pw_z - SHOULDER_Z;
        const double d = std::hypot(r, z);

        const double cos_q3 = (d * d - L2 * L2 - L3 * L3) / (2.0 * L2 * L3);
        if (std::abs(cos_q3) > 1.0) {
            RCLCPP_ERROR(
                node_->get_logger(),
                "TopDownIK unreachable for world=(%.3f, %.3f, %.3f), d=%.4f > %.4f",
                world_x, world_y, world_z_ee, d, L2 + L3);
            return false;
        }

        const double q1 = std::atan2(py, px);
        const double q3 = std::acos(cos_q3);  // elbow-up branch (q3 > 0)
        const double alpha = std::atan2(-z, r);
        const double beta = std::atan2(L3 * std::sin(q3), L2 + L3 * std::cos(q3));
        const double q2 = alpha - beta;
        const double q4 = 0.0;
        const double q5 = M_PI / 2.0 - (q2 + q3);
        const double q6 = q1;

        // Validate URDF joint limits
        if (std::abs(q1) > M_PI || std::abs(q2) > 2.35 || std::abs(q3) > 2.60 ||
            std::abs(q5) > 2.00 || std::abs(q6) > 2.0 * M_PI) {
            RCLCPP_ERROR(
                node_->get_logger(),
                "TopDownIK exceeded joint limits for world=(%.3f, %.3f, %.3f): q=[%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]",
                world_x, world_y, world_z_ee, q1, q2, q3, q4, q5, q6);
            return false;
        }

        q_out = {q1, q2, q3, q4, q5, q6};
        return true;
    }

    static std::array<double, 3> computeTopDownXAxisWorld(double droll_deg, double dpitch_deg, double dyaw_deg)
    {
        const double dr = droll_deg * M_PI / 180.0;
        const double dp = dpitch_deg * M_PI / 180.0;
        const double dy = dyaw_deg * M_PI / 180.0;
        // Rx(dr)*Ry(pi/2) col 0 is (0, sin(dr), -cos(dr))
        const double x1 = 0.0;
        const double y1 = std::sin(dr);
        const double z1 = -std::cos(dr);
        // Ry(dp) * (x1, y1, z1)
        const double x2 = std::cos(dp) * x1 + std::sin(dp) * z1;
        const double y2 = y1;
        const double z2 = -std::sin(dp) * x1 + std::cos(dp) * z1;
        // Rz(dy) * (x2, y2, z2)
        return {
            std::cos(dy) * x2 - std::sin(dy) * y2,
            std::sin(dy) * x2 + std::cos(dy) * y2,
            z2,
        };
    }

    bool solve6DofIK(
        double wx, double wy, double wz_ee,
        double droll_deg, double dpitch_deg, double dyaw_deg,
        std::vector<double>& q_out) const
    {
        constexpr double ARM_BASE_X = 0.16;
        constexpr double ARM_BASE_Y = 1.03;
        constexpr double ARM_BASE_Z = 0.45;
        constexpr double SHOULDER_Z = 0.21;
        constexpr double L2 = 0.60;
        constexpr double L3 = 0.61;
        constexpr double EE_OFFSET = 0.04;

        using Mat3 = std::array<std::array<double, 3>, 3>;
        auto mul = [](const Mat3& a, const Mat3& b) -> Mat3 {
            Mat3 c{};
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) {
                    c[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
                }
            }
            return c;
        };
        auto rx = [](double a) -> Mat3 {
            const double c = std::cos(a), s = std::sin(a);
            return {{{1, 0, 0}, {0, c, -s}, {0, s, c}}};
        };
        auto ry = [](double a) -> Mat3 {
            const double c = std::cos(a), s = std::sin(a);
            return {{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}};
        };
        auto rz = [](double a) -> Mat3 {
            const double c = std::cos(a), s = std::sin(a);
            return {{{c, -s, 0}, {s, c, 0}, {0, 0, 1}}};
        };

        const Mat3 r_des = mul(
            rz(dyaw_deg * M_PI / 180.0),
            mul(ry(dpitch_deg * M_PI / 180.0), mul(rx(droll_deg * M_PI / 180.0), ry(M_PI / 2.0))));

        const double px = wx - ARM_BASE_X;
        const double py = wy - ARM_BASE_Y;
        const double pz = wz_ee - ARM_BASE_Z;

        const double pw_x = px - EE_OFFSET * r_des[0][0];
        const double pw_y = py - EE_OFFSET * r_des[1][0];
        const double pw_z = pz - EE_OFFSET * r_des[2][0];

        const double r = std::hypot(pw_x, pw_y);
        const double z = pw_z - SHOULDER_Z;
        const double d = std::hypot(r, z);

        const double cos_q3 = (d * d - L2 * L2 - L3 * L3) / (2.0 * L2 * L3);
        if (std::abs(cos_q3) > 1.0) {
            RCLCPP_ERROR(
                node_->get_logger(),
                "6DofIK unreachable for world=(%.3f, %.3f, %.3f), d=%.4f > %.4f",
                wx, wy, wz_ee, d, L2 + L3);
            return false;
        }

        const double q1 = std::atan2(pw_y, pw_x);
        const double q3 = std::acos(cos_q3);
        const double alpha = std::atan2(-z, r);
        const double beta = std::atan2(L3 * std::sin(q3), L2 + L3 * std::cos(q3));
        const double q2 = alpha - beta;

        const Mat3 r_0_3 = mul(rz(q1), ry(q2 + q3));
        Mat3 r_0_3_t{};
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                r_0_3_t[i][j] = r_0_3[j][i];
            }
        }
        const Mat3 r_w = mul(r_0_3_t, r_des);
        const double c5 = std::max(-1.0, std::min(1.0, r_w[0][0]));
        const double q5 = std::acos(c5);
        double q4 = 0.0;
        double q6 = 0.0;
        if (std::abs(std::sin(q5)) < 1e-6) {
            q6 = std::atan2(r_w[2][1], r_w[1][1]);
        } else {
            q4 = std::atan2(r_w[1][0], -r_w[2][0]);
            q6 = std::atan2(r_w[0][1], r_w[0][2]);
        }

        if (std::abs(q1) > M_PI || std::abs(q2) > 2.35 || std::abs(q3) > 2.60 ||
            std::abs(q4) > M_PI || std::abs(q5) > 2.00 || std::abs(q6) > 2.0 * M_PI) {
            RCLCPP_ERROR(
                node_->get_logger(),
                "6DofIK joint limits exceeded: q=[%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]",
                q1, q2, q3, q4, q5, q6);
            return false;
        }

        q_out = {q1, q2, q3, q4, q5, q6};
        return true;
    }

    bool moveToWorldPose6Dof(
        double wx, double wy, double wz_ee,
        double droll_deg, double dpitch_deg, double dyaw_deg,
        double vel_scale = 0.25)
    {
        std::vector<double> q;
        if (!solve6DofIK(wx, wy, wz_ee, droll_deg, dpitch_deg, dyaw_deg, q)) {
            return false;
        }
        RCLCPP_INFO(
            node_->get_logger(),
            "Moving 6-DOF to world=(%.3f, %.3f, %.3f) rpy=(%.1f, %.1f, %.1f) deg | vel=%.2f",
            wx, wy, wz_ee, droll_deg, dpitch_deg, dyaw_deg, vel_scale);
        arm_group_.setMaxVelocityScalingFactor(vel_scale);
        arm_group_.setMaxAccelerationScalingFactor(vel_scale);
        arm_group_.setStartStateToCurrentState();
        arm_group_.setJointValueTarget(q);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        if (arm_group_.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
            if (arm_group_.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
                return waitForArmSettled(q, 0.004, 5000);
            }
        }
        RCLCPP_ERROR(node_->get_logger(), "Failed 6-DOF move to (%.3f, %.3f, %.3f).", wx, wy, wz_ee);
        return false;
    }

    bool waitForArmSettled(const std::vector<double>& q_target, double tol_rad = 0.004, int timeout_ms = 5000)
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        double max_err = 999.0;
        while (std::chrono::steady_clock::now() < deadline && rclcpp::ok()) {
            const auto current = arm_group_.getCurrentJointValues();
            if (current.size() == q_target.size()) {
                max_err = 0.0;
                for (size_t i = 0; i < q_target.size(); ++i) {
                    max_err = std::max(max_err, std::abs(current[i] - q_target[i]));
                }
                if (max_err <= tol_rad) {
                    return true;
                }
            }
            rclcpp::sleep_for(std::chrono::milliseconds(50));
        }
        RCLCPP_WARN(
            node_->get_logger(),
            "Arm joint settling timeout (max_err=%.4f rad > %.4f rad).",
            max_err, tol_rad);
        return (max_err <= 0.015);
    }

    bool moveToWorldTopDown(double wx, double wy, double wz_ee, double vel_scale = 0.35)
    {
        std::vector<double> q;
        if (!solveTopDownIK(wx, wy, wz_ee, q)) {
            return false;
        }

        RCLCPP_INFO(
            node_->get_logger(),
            "Moving top-down to world=(%.3f, %.3f, %.3f) | vel=%.2f | q=[%.3f, %.3f, %.3f, 0.000, %.3f, %.3f]",
            wx, wy, wz_ee, vel_scale, q[0], q[1], q[2], q[4], q[5]);

        arm_group_.setMaxVelocityScalingFactor(vel_scale);
        arm_group_.setMaxAccelerationScalingFactor(vel_scale);
        arm_group_.setStartStateToCurrentState();
        arm_group_.setJointValueTarget(q);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        if (arm_group_.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
            if (arm_group_.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
                return waitForArmSettled(q, 0.004, 5000);
            }
            return false;
        }
        RCLCPP_ERROR(
            node_->get_logger(),
            "Failed to plan top-down move to world=(%.3f, %.3f, %.3f)", wx, wy, wz_ee);
        return false;
    }

    bool executeCartesianToWorldTopDown(double wx, double wy, double wz_ee, double vel_scale = 0.20)
    {
        RCLCPP_INFO(
            node_->get_logger(),
            "Executing Cartesian move to world=(%.3f, %.3f, %.3f) (vel=%.2f)",
            wx, wy, wz_ee, vel_scale);
        arm_group_.setMaxVelocityScalingFactor(vel_scale);
        arm_group_.setMaxAccelerationScalingFactor(vel_scale);
        arm_group_.setStartStateToCurrentState();

        geometry_msgs::msg::Pose start_pose = arm_group_.getCurrentPose().pose;
        geometry_msgs::msg::Pose target_pose;
        target_pose.position.x = wx - 0.16;
        target_pose.position.y = wy - 1.03;
        target_pose.position.z = wz_ee - 0.45;
        target_pose.orientation.x = 0.0;
        target_pose.orientation.y = std::sin(M_PI / 4.0);
        target_pose.orientation.z = 0.0;
        target_pose.orientation.w = std::cos(M_PI / 4.0);

        std::vector<geometry_msgs::msg::Pose> waypoints{start_pose, target_pose};
        moveit_msgs::msg::RobotTrajectory trajectory;
        const double jump_threshold = 0.0;
        const double eef_step = 0.005;

        double fraction = arm_group_.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);
        RCLCPP_INFO(node_->get_logger(), "Cartesian path coverage: %.2f%%", fraction * 100.0);

        if (fraction > 0.95) {
            if (arm_group_.execute(trajectory) != moveit::core::MoveItErrorCode::SUCCESS) {
                return false;
            }
            std::vector<double> q_target;
            if (solveTopDownIK(wx, wy, wz_ee, q_target)) {
                return waitForArmSettled(q_target, 0.004, 4000);
            }
            return true;
        }

        RCLCPP_ERROR(node_->get_logger(), "Cartesian trajectory planning failed (coverage %.2f%%).", fraction * 100.0);
        return false;
    }

    bool setGripperPosition(double target_pos, int timeout_ms = 3000)
    {
        RCLCPP_INFO(
            node_->get_logger(),
            "Commanding symmetric Ignition gripper left/right=%.4f m",
            target_pos);
        std_msgs::msg::Float64 cmd;
        cmd.data = target_pos;

        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        double l_pos = 0.0;
        double r_pos = 0.0;
        bool seen = false;

        while (std::chrono::steady_clock::now() < deadline && rclcpp::ok()) {
            gripper_left_pub_->publish(cmd);
            gripper_right_pub_->publish(cmd);
            {
                std::lock_guard<std::mutex> lock(telemetry_mutex_);
                l_pos = gripper_left_pos_;
                r_pos = gripper_right_pos_;
                seen = gripper_states_seen_;
            }
            if (seen &&
                std::abs(l_pos - target_pos) <= 0.0008 &&
                std::abs(r_pos - target_pos) <= 0.0008) {
                RCLCPP_INFO(
                    node_->get_logger(),
                    "Gripper settled symmetrically: L=%.4f m, R=%.4f m",
                    l_pos, r_pos);
                return true;
            }
            rclcpp::sleep_for(std::chrono::milliseconds(50));
        }

        const double max_err = seen ? std::max(std::abs(l_pos - target_pos), std::abs(r_pos - target_pos)) : 999.0;
        if (max_err <= 0.002) {
            RCLCPP_WARN(
                node_->get_logger(),
                "Gripper settled near tolerance: L=%.4f m, R=%.4f m (target=%.4f m)",
                l_pos, r_pos, target_pos);
            return true;
        }
        RCLCPP_ERROR(
            node_->get_logger(),
            "Gripper failed to converge (seen=%s, L=%.4f m, R=%.4f m, target=%.4f m)",
            seen ? "true" : "false", l_pos, r_pos, target_pos);
        return false;
    }

    bool setGripperState(const std::string& state_name)
    {
        RCLCPP_INFO(node_->get_logger(), "Setting gripper to named state: %s", state_name.c_str());
        if (state_name == "open") {
            return setGripperPosition(-0.010);
        }
        return setGripperPosition(0.0124);
    }

    bool executeCartesianRelative(double dx, double dy, double dz, double vel_scale = 0.20)
    {
        RCLCPP_INFO(
            node_->get_logger(),
            "Executing Cartesian shift: dx=%.3f, dy=%.3f, dz=%.3f (vel=%.2f)",
            dx, dy, dz, vel_scale);
        arm_group_.setMaxVelocityScalingFactor(vel_scale);
        arm_group_.setMaxAccelerationScalingFactor(vel_scale);
        arm_group_.setStartStateToCurrentState();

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

        if (fraction > 0.95) {
            return (arm_group_.execute(trajectory) == moveit::core::MoveItErrorCode::SUCCESS);
        }

        RCLCPP_ERROR(node_->get_logger(), "Cartesian trajectory planning failed (coverage %.2f%%).", fraction * 100.0);
        return false;
    }

    bool callUmpiService(const std::string& service_name, int timeout_sec = 20, std::string* out_message = nullptr)
    {
        auto client = node_->create_client<std_srvs::srv::Trigger>(service_name);
        if (!client->wait_for_service(std::chrono::seconds(10))) {
            RCLCPP_ERROR(node_->get_logger(), "UMPI service %s unavailable after 10s.", service_name.c_str());
            if (out_message) {
                *out_message = "Service unavailable after 10s.";
            }
            return false;
        }

        auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
        auto future = client->async_send_request(request);

        if (future.wait_for(std::chrono::seconds(timeout_sec)) != std::future_status::ready) {
            RCLCPP_ERROR(node_->get_logger(), "UMPI service %s timed out after %ds.", service_name.c_str(), timeout_sec);
            if (out_message) {
                *out_message = "Service timed out.";
            }
            return false;
        }

        auto res = future.get();
        if (out_message) {
            *out_message = res->message;
        }
        RCLCPP_INFO(
            node_->get_logger(),
            "UMPI service %s -> success=%s | message=%s",
            service_name.c_str(),
            res->success ? "true" : "false",
            res->message.c_str());
        return res->success;
    }

    std::pair<bool, std::string> getPayloadStatusSnapshot()
    {
        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        return {power_status_, active_module_};
    }

    bool waitForPayloadState(
        bool expected_power,
        const std::string& expected_module,
        bool require_image,
        int timeout_sec = 10)
    {
        {
            std::lock_guard<std::mutex> lock(telemetry_mutex_);
            if (expected_power || require_image) {
                data_count_ = 0;
                image_count_ = 0;
            }
        }

        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(timeout_sec);
        while (std::chrono::steady_clock::now() < deadline && rclcpp::ok()) {
            {
                std::lock_guard<std::mutex> lock(telemetry_mutex_);
                const bool power_ok = (power_status_ == expected_power);
                const bool module_ok = expected_module.empty() || (active_module_ == expected_module);
                const bool data_ok = (!expected_power) || (data_count_ >= 2);
                const bool image_ok = (!require_image) || (image_count_ >= 3);
                if (power_ok && module_ok && data_ok && image_ok) {
                    RCLCPP_INFO(
                        node_->get_logger(),
                        "Payload telemetry verified: power=%s, active_module='%s', data_msgs=%zu, img_frames=%zu (%ux%u %s)",
                        power_status_ ? "true" : "false",
                        active_module_.c_str(),
                        data_count_,
                        image_count_,
                        last_img_w_,
                        last_img_h_,
                        last_img_enc_.c_str());
                    return true;
                }
            }
            rclcpp::sleep_for(std::chrono::milliseconds(100));
        }

        std::lock_guard<std::mutex> lock(telemetry_mutex_);
        RCLCPP_ERROR(
            node_->get_logger(),
            "Timeout waiting for payload state (expected power=%s, module='%s', require_img=%s). "
            "Observed power=%s, module='%s', data_msgs=%zu, img_frames=%zu",
            expected_power ? "true" : "false",
            expected_module.c_str(),
            require_image ? "true" : "false",
            power_status_ ? "true" : "false",
            active_module_.c_str(),
            data_count_,
            image_count_);
        return false;
    }

private:
    std::shared_ptr<rclcpp::Node> node_;
    moveit::planning_interface::MoveGroupInterface arm_group_;

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr gripper_left_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr gripper_right_pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr power_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr module_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr data_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;

    std::mutex telemetry_mutex_;
    double gripper_left_pos_{0.0};
    double gripper_right_pos_{0.0};
    bool gripper_states_seen_{false};
    bool power_status_{false};
    std::string active_module_;
    size_t data_count_{0};
    std::string last_data_;
    size_t image_count_{0};
    uint32_t last_img_w_{0};
    uint32_t last_img_h_{0};
    std::string last_img_enc_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<rclcpp::Node>("arm_motion_executor", node_options);

    std::string mode = "swap";
    double gripper_close_pos = 0.0124;
    double carry_vel_scale = 0.20;
    double free_vel_scale = 0.40;
    double err_x_mm = 0.0;
    double err_y_mm = 0.0;
    double err_roll_deg = 0.0;
    double err_pitch_deg = 0.0;
    double err_yaw_deg = 0.0;
    node->get_parameter_or("mode", mode, std::string("swap"));
    node->get_parameter_or("gripper_close_pos", gripper_close_pos, 0.0124);
    node->get_parameter_or("carry_vel_scale", carry_vel_scale, 0.20);
    node->get_parameter_or("free_vel_scale", free_vel_scale, 0.40);
    node->get_parameter_or("err_x_mm", err_x_mm, 0.0);
    node->get_parameter_or("err_y_mm", err_y_mm, 0.0);
    node->get_parameter_or("err_roll_deg", err_roll_deg, 0.0);
    node->get_parameter_or("err_pitch_deg", err_pitch_deg, 0.0);
    node->get_parameter_or("err_yaw_deg", err_yaw_deg, 0.0);

    std::thread spinner([node]() {
        rclcpp::spin(node);
    });

    ArmMotionExecutor executor(node);
    rclcpp::sleep_for(std::chrono::seconds(2));

    if (mode == "tolerance_trial") {
        const double trial_carry_vel = carry_vel_scale;
        const double trial_free_vel = free_vel_scale;

        RCLCPP_INFO(
            node->get_logger(),
            "=== TOLERANCE TRIAL: err=(%.1fmm, %.1fmm, R=%.1fdeg, P=%.1fdeg, Y=%.1fdeg) ===",
            err_x_mm, err_y_mm, err_roll_deg, err_pitch_deg, err_yaw_deg);

        bool prep_ok = executor.setGripperState("open");
        prep_ok = prep_ok && executor.moveToNamedTarget("ready", trial_free_vel);
        prep_ok = prep_ok && executor.moveToWorldTopDown(-0.04, 0.42, 0.776, trial_free_vel);
        prep_ok = prep_ok && executor.executeCartesianToWorldTopDown(-0.04, 0.42, 0.621, 0.20);
        prep_ok = prep_ok && executor.setGripperPosition(gripper_close_pos);
        rclcpp::sleep_for(std::chrono::milliseconds(400));
        prep_ok = prep_ok && executor.executeCartesianToWorldTopDown(-0.04, 0.42, 0.776, trial_carry_vel);
        prep_ok = prep_ok && executor.moveToWorldTopDown(-0.04, 0.42, 0.987, trial_carry_vel);

        const double tx = 0.60 + err_x_mm / 1000.0;
        const double ty = 0.00 + err_y_mm / 1000.0;
        const double max_tilt_rad = std::max(std::abs(err_roll_deg), std::abs(err_pitch_deg)) * M_PI / 180.0;
        const double z_payload_release = 0.716 + 0.011 + 0.030 * std::sin(max_tilt_rad);
        const auto x_ee = ArmMotionExecutor::computeTopDownXAxisWorld(err_roll_deg, err_pitch_deg, err_yaw_deg);
        const double ee_x = tx - 0.173 * x_ee[0];
        const double ee_y = ty - 0.173 * x_ee[1];
        const double ee_z = z_payload_release - 0.173 * x_ee[2];

        prep_ok = prep_ok && executor.moveToWorldPose6Dof(tx, ty, 0.987, 0.0, 0.0, err_yaw_deg, trial_carry_vel);
        prep_ok = prep_ok && executor.moveToWorldPose6Dof(ee_x, ee_y, ee_z, err_roll_deg, err_pitch_deg, err_yaw_deg, 0.15);
        rclcpp::sleep_for(std::chrono::milliseconds(300));
        std::cout << "[PRE_RELEASE]" << std::endl;

        const auto t_release = std::chrono::steady_clock::now();
        prep_ok = prep_ok && executor.setGripperState("open");
        rclcpp::sleep_for(std::chrono::milliseconds(1200));
        prep_ok = prep_ok && executor.moveToWorldTopDown(tx, ty, 0.987, trial_free_vel);

        if (!prep_ok) {
            executor.setGripperState("open");
            executor.moveToNamedTarget("ready", trial_free_vel);
        }

        std::string umpi_msg;
        const auto t_dock_start = std::chrono::steady_clock::now();
        const bool dock_ok = prep_ok && executor.callUmpiService("/umpi/dock", 20, &umpi_msg);
        const auto t_dock_end = std::chrono::steady_clock::now();
        const double umpi_dur_s = std::chrono::duration<double>(t_dock_end - t_dock_start).count();
        const double total_dur_s = std::chrono::duration<double>(t_dock_end - t_release).count();

        rclcpp::sleep_for(std::chrono::milliseconds(300));
        const auto [pwr, mod] = executor.getPayloadStatusSnapshot();
        std::string safe_msg;
        for (char ch : umpi_msg) {
            if (ch == '"' || ch == '\\') {
                safe_msg.push_back('\'');
            } else if (ch != '\n' && ch != '\r') {
                safe_msg.push_back(ch);
            }
        }
        std::cout << "[TRIAL_JSON] {\"prep_ok\": " << (prep_ok ? "true" : "false")
                  << ", \"dock_success\": " << (dock_ok ? "true" : "false")
                  << ", \"umpi_duration_s\": " << umpi_dur_s
                  << ", \"release_to_lock_s\": " << total_dur_s
                  << ", \"power_status\": " << (pwr ? "true" : "false")
                  << ", \"active_module\": \"" << mod << "\""
                  << ", \"message\": \"" << safe_msg << "\"}" << std::endl;

        rclcpp::shutdown();
        spinner.join();
        return prep_ok ? 0 : 1;
    }

    bool ok = true;

    // Phase 0: Confirm initial docked payload (test_payload_usb_c) is locked & powered
    RCLCPP_INFO(node->get_logger(), "=== PHASE 0: Initial Lock Verification ===");
    ok = ok && executor.setGripperState("open");
    ok = ok && executor.moveToNamedTarget("ready", free_vel_scale);
    ok = ok && executor.callUmpiService("/umpi/dock", 20);
    ok = ok && executor.waitForPayloadState(true, "test_payload_usb_c", false, 8);

    // Phase 1: Undock & extract test_payload_usb_c to free Depot Slot 1 (-0.22, 0.37, 0.450)
    if (ok) {
        RCLCPP_INFO(node->get_logger(), "=== PHASE 1: Undock & Extract test_payload_usb_c to Depot Slot 1 ===");
        ok = ok && executor.callUmpiService("/umpi/undock", 15);
        ok = ok && executor.waitForPayloadState(false, "", false, 6);
        ok = ok && executor.moveToWorldTopDown(0.60, 0.00, 0.987, free_vel_scale);
        ok = ok && executor.executeCartesianToWorldTopDown(0.60, 0.00, 0.887, 0.20);
        ok = ok && executor.setGripperPosition(gripper_close_pos);
        rclcpp::sleep_for(std::chrono::milliseconds(600));
        ok = ok && executor.executeCartesianToWorldTopDown(0.60, 0.00, 0.987, carry_vel_scale);
        ok = ok && executor.moveToWorldTopDown(-0.22, 0.37, 0.987, carry_vel_scale);
        ok = ok && executor.moveToWorldTopDown(-0.22, 0.37, 0.776, carry_vel_scale);
        ok = ok && executor.executeCartesianToWorldTopDown(-0.22, 0.37, 0.618, carry_vel_scale);
        ok = ok && executor.setGripperState("open");
        rclcpp::sleep_for(std::chrono::milliseconds(800));
        ok = ok && executor.executeCartesianToWorldTopDown(-0.22, 0.37, 0.776, free_vel_scale);
    }

    // Phase 2: Pick payload_sensor_cam from Depot Slot 2 (-0.04, 0.42, 0.450) & insert into rover UMPI dock
    if (ok) {
        RCLCPP_INFO(node->get_logger(), "=== PHASE 2: Pick payload_sensor_cam & Insert into Rover Dock ===");
        ok = ok && executor.moveToWorldTopDown(-0.04, 0.42, 0.776, free_vel_scale);
        ok = ok && executor.executeCartesianToWorldTopDown(-0.04, 0.42, 0.621, 0.20);
        ok = ok && executor.setGripperPosition(gripper_close_pos);
        rclcpp::sleep_for(std::chrono::milliseconds(600));
        ok = ok && executor.executeCartesianToWorldTopDown(-0.04, 0.42, 0.776, carry_vel_scale);
        ok = ok && executor.moveToWorldTopDown(-0.04, 0.42, 0.987, carry_vel_scale);
        ok = ok && executor.moveToWorldTopDown(0.60, 0.00, 0.987, carry_vel_scale);
        ok = ok && executor.executeCartesianToWorldTopDown(0.60, 0.00, 0.884, 0.15);
        ok = ok && executor.setGripperState("open");
        rclcpp::sleep_for(std::chrono::milliseconds(1000));
        ok = ok && executor.executeCartesianToWorldTopDown(0.60, 0.00, 0.987, free_vel_scale);
        ok = ok && executor.moveToNamedTarget("ready", free_vel_scale);
    }

    // Phase 3: Lock payload_sensor_cam & confirm plug-and-play power + camera data stream transfer
    if (ok) {
        RCLCPP_INFO(node->get_logger(), "=== PHASE 3: Dock Lock & Plug-and-Play Data Stream Verification ===");
        ok = ok && executor.callUmpiService("/umpi/dock", 20);
        ok = ok && executor.waitForPayloadState(true, "payload_sensor_cam", true, 10);
    }

    RCLCPP_INFO(
        node->get_logger(),
        "Autonomous two-payload UMPI swap finished: %s",
        ok ? "ALL PASSED" : "FAILED");

    rclcpp::shutdown();
    spinner.join();
    return ok ? 0 : 1;
}
