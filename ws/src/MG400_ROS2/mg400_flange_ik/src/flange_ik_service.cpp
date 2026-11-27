// Copyright 2026
//
// One-shot flange xyzr IK service for the MG400 display.
//
// Input  : x, y, z, r in `arm_frame_link_offset` (metres, radians).
//          r is the flange yaw (the 4-DOF pose), NOT roll.
// Output : error_id 0 and j1..j4 in radians, or a refusal.
//
// The solver is the existing mg400_common::MG400IKUtil (ideal MG400
// kinematics).  It solves the FLANGE, so no 80 mm probe offset is applied.
// The ideal model frame is `mg400_origin_link`; the service converts the
// display-frame target into that frame and uses TF only to calibrate the
// small ideal-model/URDF fixed offset at the current pose.  It does not
// implement new kinematics.
//
// On success the service publishes the eight URDF joint positions on
// /joint_states at 10 Hz; robot_state_publisher then updates TF and the
// existing RViz/camera/telemetry windows follow.

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <vector>

#include <Eigen/Core>

#include <mg400_common/kinematics.hpp>
#include <mg400_common/mg400_ik_util.hpp>
#include <mg400_interface/joint_handler.hpp>
#include <mg400_msgs/srv/inverse_solution.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace
{

// mg400_origin_link is a fixed child of arm_frame_link_offset in the URDF:
//   xyz = (-0.005, 0.0, 0.224)
// A point expressed in the origin frame is therefore
//   p_origin = p_base + (0.005, 0.0, -0.224)
constexpr double ORIGIN_OFFSET_X = 0.005;
constexpr double ORIGIN_OFFSET_Z = -0.224;

constexpr int ERROR_NONE = 0;
constexpr int ERROR_NOT_READY = 1;
constexpr int ERROR_OUTSIDE_WORKSPACE = 18;

}  // namespace

class FlangeIkService : public rclcpp::Node
{
public:
  FlangeIkService()
  : rclcpp::Node("mg400_flange_ik"),
    ik_(),
    current_(Eigen::Vector4d::Zero()),
    joint_state_(*mg400_interface::JointHandler::getJointState(
        0.0, 0.0, 0.0, 0.0, ""))
  {
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::QoS(10));

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    service_ = create_service<mg400_msgs::srv::InverseSolution>(
      "solve_flange_ik",
      std::bind(
        &FlangeIkService::on_solve, this,
        std::placeholders::_1, std::placeholders::_2));

    joint_state_.header.stamp = now();
    joint_pub_->publish(joint_state_);
    timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      [this]() {
        joint_state_.header.stamp = now();
        joint_pub_->publish(joint_state_);
      });

    RCLCPP_INFO(
      get_logger(),
      "flange IK service ready on /solve_flange_ik; publishing the initial "
      "zero pose on /joint_states");
  }

private:
  void on_solve(
    const std::shared_ptr<mg400_msgs::srv::InverseSolution::Request> request,
    std::shared_ptr<mg400_msgs::srv::InverseSolution::Response> response)
  {
    response->error_id = ERROR_NOT_READY;

    if (!std::isfinite(request->x) || !std::isfinite(request->y) ||
      !std::isfinite(request->z) || !std::isfinite(request->r))
    {
      RCLCPP_WARN(get_logger(), "Refusing non-finite xyzr target");
      return;
    }

    Eigen::Vector3d model_offset = Eigen::Vector3d::Zero();
    double model_yaw_offset = 0.0;
    try {
      const auto transform = tf_buffer_->lookupTransform(
        "arm_frame_link_offset", "mg400_end_effector_flange",
        tf2::TimePointZero);

      const Eigen::Vector4d model_pose =
        mg400_common::kinematics::fk_for_flange_from_origin(current_);
      const Eigen::Vector3d actual_origin(
        transform.transform.translation.x + ORIGIN_OFFSET_X,
        transform.transform.translation.y,
        transform.transform.translation.z + ORIGIN_OFFSET_Z);

      model_offset = model_pose.head<3>() - actual_origin;
      model_yaw_offset = mg400_common::kinematics::normalize_angle(
        model_pose(3) - tf2::getYaw(transform.transform.rotation));
    } catch (const tf2::TransformException & exception) {
      RCLCPP_WARN(
        get_logger(), "Cannot read the current flange TF, refusing: %s",
        exception.what());
      return;
    }

    // Target is the flange in the display/base frame.  Convert it to the
    // ideal-model origin frame and apply the measured model/URDF calibration.
    const std::vector<double> pose = {
      request->x + ORIGIN_OFFSET_X + model_offset.x(),
      request->y + model_offset.y(),
      request->z + ORIGIN_OFFSET_Z + model_offset.z(),
      mg400_common::kinematics::normalize_angle(
        request->r + model_yaw_offset),
    };

    std::vector<double> joints;
    try {
      joints = ik_.InverseKinematics(pose);
    } catch (const std::exception & exception) {
      RCLCPP_WARN(
        get_logger(), "Refusing flange xyzr target: %s", exception.what());
      response->error_id = ERROR_OUTSIDE_WORKSPACE;
      return;
    }

    current_ << joints[0], joints[1], joints[2], joints[3];
    joint_state_ = *mg400_interface::JointHandler::getJointState(
      joints[0], joints[1], joints[2], joints[3], "");
    joint_state_.header.stamp = now();
    joint_pub_->publish(joint_state_);

    response->j1 = joints[0];
    response->j2 = joints[1];
    response->j3 = joints[2];
    response->j4 = joints[3];
    response->error_id = ERROR_NONE;

    RCLCPP_INFO(
      get_logger(),
      "Solved flange xyzr %.4f %.4f %.4f %.4f -> joints %.3f %.3f %.3f %.3f rad",
      request->x, request->y, request->z, request->r,
      joints[0], joints[1], joints[2], joints[3]);
  }

  mg400_common::MG400IKUtil ik_;
  Eigen::Vector4d current_;
  sensor_msgs::msg::JointState joint_state_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Service<mg400_msgs::srv::InverseSolution>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FlangeIkService>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
