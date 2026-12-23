#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

#include "touch_click.hpp"
#include "demo_msgs/msg/pose_goal.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "vision_test_msgs/msg/movement.hpp"

namespace
{
constexpr double kQuaternionEpsilon = 1e-9;

bool isFinite(const Eigen::Isometry3d & transform)
{
  return transform.matrix().allFinite();
}

Eigen::Matrix3d rpyToRotation(double roll, double pitch, double yaw)
{
  return (
    Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
}

std::string vectorText(const Eigen::Vector3d & value)
{
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(4)
         << "(" << value.x() << ", " << value.y() << ", " << value.z() << ")";
  return stream.str();
}
}  // namespace

class CameraTargetTransformNode : public rclcpp::Node
{
public:
  CameraTargetTransformNode()
  : Node("camera_target_transform_node")
  {
    movement_topic_ = declare_parameter<std::string>(
      "movement_topic", "/vision_srv/movement_info");
    end_pose_topic_ = declare_parameter<std::string>("end_pose_topic", "/end_pose");
    end_pose_stamped_topic_ = declare_parameter<std::string>(
      "end_pose_stamped_topic", "/end_pose_stamped");
    target_pose_topic_ = declare_parameter<std::string>("target_pose_topic", "/target_pose");
    computed_pose_topic_ = declare_parameter<std::string>(
      "computed_pose_topic", "/grasp/computed_flange_pose");
    status_topic_ = declare_parameter<std::string>(
      "status_topic", "/grasp/camera_target_status");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    hand_eye_file_ = declare_parameter<std::string>(
      "hand_eye_file", std::string(GRASP_SOURCE_DIR) + "/config/hand_eye_transformer.yaml");

    accepted_op_type_ = declare_parameter<int>("accepted_op_type", 0);
    planner_mode_ = declare_parameter<int>("planner_mode", 0);
    auto_execute_ = declare_parameter<bool>("auto_execute", false);
    reload_hand_eye_for_each_target_ = declare_parameter<bool>(
      "reload_hand_eye_for_each_target", true);
    max_end_pose_age_s_ = declare_parameter<double>("max_end_pose_age_s", 1.0);
    max_target_age_s_ = declare_parameter<double>("max_target_age_s", 10.0);
    min_camera_target_distance_m_ = declare_parameter<double>(
      "min_camera_target_distance_m", 0.03);
    max_camera_target_distance_m_ = declare_parameter<double>(
      "max_camera_target_distance_m", 2.0);
    max_flange_step_m_ = declare_parameter<double>("max_flange_step_m", 0.25);

    touch_tool_offset_xyz_ = getVectorParameter("touch_tool_offset_xyz", {0.0, 0.0, 0.0});
    touch_tool_offset_rpy_ = getVectorParameter("touch_tool_offset_rpy", {0.0, 0.0, 0.0});
    gripper_tool_offset_xyz_ = getVectorParameter("gripper_tool_offset_xyz", {0.0, 0.0, 0.0});
    gripper_tool_offset_rpy_ = getVectorParameter("gripper_tool_offset_rpy", {0.0, 0.0, 0.0});

    click_snapshot_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(
      "/grasp/click_transform_snapshot", rclcpp::QoS(1).transient_local());
    computed_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      computed_pose_topic_, rclcpp::QoS(10).transient_local());
    target_pose_pub_ = create_publisher<demo_msgs::msg::PoseGoal>(target_pose_topic_, 10);
    status_pub_ = create_publisher<std_msgs::msg::String>(
      status_topic_, rclcpp::QoS(10).transient_local());

    movement_sub_ = create_subscription<vision_test_msgs::msg::Movement>(
      movement_topic_, 10,
      std::bind(&CameraTargetTransformNode::movementCallback, this, std::placeholders::_1));

    if (!end_pose_topic_.empty()) {
      end_pose_sub_ = create_subscription<geometry_msgs::msg::Pose>(
        end_pose_topic_, 10,
        [this](const geometry_msgs::msg::Pose::SharedPtr msg) {updateEndPose(*msg);});
    }
    if (!end_pose_stamped_topic_.empty()) {
      end_pose_stamped_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        end_pose_stamped_topic_, 10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {updateEndPose(msg->pose);});
    }

    execute_service_ = create_service<std_srvs::srv::Trigger>(
      "~/execute_latest_target",
      std::bind(
        &CameraTargetTransformNode::executeService, this,
        std::placeholders::_1, std::placeholders::_2));
    reload_service_ = create_service<std_srvs::srv::Trigger>(
      "~/reload_hand_eye",
      std::bind(
        &CameraTargetTransformNode::reloadService, this,
        std::placeholders::_1, std::placeholders::_2));

    const bool loaded = loadHandEye();
    std::ostringstream startup;
    startup << "相机目标转换节点已启动 | movement=" << movement_topic_
            << " | end_pose=" << end_pose_topic_
            << " | hand_eye=" << (loaded ? "loaded" : "FAILED")
            << " | auto_execute=" << (auto_execute_ ? "true" : "false");
    publishStatus(
      startup.str(), loaded ? RCLCPP_LOG_MIN_SEVERITY_INFO : RCLCPP_LOG_MIN_SEVERITY_ERROR);
  }

private:
  std::array<double, 3> getVectorParameter(
    const std::string & name, const std::vector<double> & default_value)
  {
    const auto values = declare_parameter<std::vector<double>>(name, default_value);
    if (values.size() != 3U) {
      throw std::runtime_error("Parameter '" + name + "' must contain exactly 3 values");
    }
    return {values[0], values[1], values[2]};
  }

  void publishStatus(const std::string & text, int severity = RCLCPP_LOG_MIN_SEVERITY_INFO)
  {
    std_msgs::msg::String message;
    message.data = text;
    status_pub_->publish(message);
    if (severity >= RCLCPP_LOG_MIN_SEVERITY_ERROR) {
      RCLCPP_ERROR(get_logger(), "%s", text.c_str());
    } else if (severity >= RCLCPP_LOG_MIN_SEVERITY_WARN) {
      RCLCPP_WARN(get_logger(), "%s", text.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "%s", text.c_str());
    }
  }

  bool loadHandEye()
  {
    try {
      if (!std::filesystem::exists(hand_eye_file_)) {
        throw std::runtime_error("file does not exist");
      }
      const YAML::Node root = YAML::LoadFile(hand_eye_file_);
      const YAML::Node rotation = root["rotation"];
      const YAML::Node translation = root["translation"];
      if (!rotation || rotation.size() != 3U || !translation || translation.size() != 3U) {
        throw std::runtime_error("rotation/translation dimensions are invalid");
      }

      Eigen::Matrix3d rotation_matrix;
      for (int row = 0; row < 3; ++row) {
        if (!rotation[row] || rotation[row].size() != 3U) {
          throw std::runtime_error("rotation must be a 3x3 matrix");
        }
        for (int col = 0; col < 3; ++col) {
          rotation_matrix(row, col) = rotation[row][col].as<double>();
        }
      }
      Eigen::Vector3d translation_vector(
        translation[0].as<double>(),
        translation[1].as<double>(),
        translation[2].as<double>());

      if (!rotation_matrix.allFinite() || !translation_vector.allFinite()) {
        throw std::runtime_error("transform contains NaN or Inf");
      }
      const double determinant = rotation_matrix.determinant();
      const double orthogonality_error =
        (rotation_matrix.transpose() * rotation_matrix - Eigen::Matrix3d::Identity()).norm();
      if (std::abs(determinant - 1.0) > 0.05 || orthogonality_error > 0.05) {
        throw std::runtime_error("rotation matrix is not a valid rigid rotation");
      }
      if (root["metadata"] && root["metadata"]["transform"]) {
        const auto transform_name = root["metadata"]["transform"].as<std::string>();
        if (transform_name != "camera_to_gripper") {
          throw std::runtime_error(
                  "metadata.transform must be 'camera_to_gripper', got '" + transform_name + "'");
        }
      }

      flange_from_camera_ = Eigen::Isometry3d::Identity();
      flange_from_camera_.linear() = rotation_matrix;
      flange_from_camera_.translation() = translation_vector;
      hand_eye_loaded_ = true;
      RCLCPP_INFO(
        get_logger(), "已加载手眼矩阵 %s | camera->flange translation=%s",
        hand_eye_file_.c_str(), vectorText(translation_vector).c_str());
      return true;
    } catch (const std::exception & error) {
      hand_eye_loaded_ = false;
      RCLCPP_ERROR(
        get_logger(), "加载手眼矩阵失败 %s: %s", hand_eye_file_.c_str(), error.what());
      return false;
    }
  }

  bool poseToTransform(const geometry_msgs::msg::Pose & pose, Eigen::Isometry3d & transform) const
  {
    const Eigen::Quaterniond quaternion(
      pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    if (!quaternion.coeffs().allFinite() || quaternion.norm() < kQuaternionEpsilon ||
      !std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
      !std::isfinite(pose.position.z))
    {
      return false;
    }
    transform = Eigen::Isometry3d::Identity();
    transform.linear() = quaternion.normalized().toRotationMatrix();
    transform.translation() = Eigen::Vector3d(
      pose.position.x, pose.position.y, pose.position.z);
    return isFinite(transform);
  }

  geometry_msgs::msg::Pose transformToPose(const Eigen::Isometry3d & transform) const
  {
    geometry_msgs::msg::Pose pose;
    pose.position.x = transform.translation().x();
    pose.position.y = transform.translation().y();
    pose.position.z = transform.translation().z();
    Eigen::Quaterniond quaternion(transform.rotation());
    quaternion.normalize();
    pose.orientation.x = quaternion.x();
    pose.orientation.y = quaternion.y();
    pose.orientation.z = quaternion.z();
    pose.orientation.w = quaternion.w();
    return pose;
  }

  Eigen::Isometry3d toolTransform(int tool_type) const
  {
    const auto & xyz = tool_type == 1 ? gripper_tool_offset_xyz_ : touch_tool_offset_xyz_;
    const auto & rpy = tool_type == 1 ? gripper_tool_offset_rpy_ : touch_tool_offset_rpy_;
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.translation() = Eigen::Vector3d(xyz[0], xyz[1], xyz[2]);
    transform.linear() = rpyToRotation(rpy[0], rpy[1], rpy[2]);
    return transform;
  }

  void updateEndPose(const geometry_msgs::msg::Pose & pose)
  {
    Eigen::Isometry3d transform;
    if (!poseToTransform(pose, transform)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "忽略无效的末端法兰位姿");
      return;
    }
    base_from_flange_ = transform;
    has_end_pose_ = true;
    last_end_pose_received_ = now();
  }

  void movementCallback(const vision_test_msgs::msg::Movement::SharedPtr message)
  {
    if (accepted_op_type_ >= 0 && message->op_type != accepted_op_type_) {
      RCLCPP_INFO(
        get_logger(), "忽略 op_type=%d，当前只接受 op_type=%d",
        message->op_type, accepted_op_type_);
      return;
    }
    if (message->tool_type != 0 && message->tool_type != 1) {
      publishStatus(
        "拒绝相机目标：tool_type 必须是 0(触控笔)或 1(夹爪)",
        RCLCPP_LOG_MIN_SEVERITY_ERROR);
      return;
    }
    if (reload_hand_eye_for_each_target_ && !loadHandEye()) {
      publishStatus(
        "拒绝相机目标：无法加载有效手眼矩阵",
        RCLCPP_LOG_MIN_SEVERITY_ERROR);
      return;
    }
    if (!hand_eye_loaded_) {
      publishStatus(
        "拒绝相机目标：手眼矩阵尚未加载",
        RCLCPP_LOG_MIN_SEVERITY_ERROR);
      return;
    }
    if (!has_end_pose_) {
      publishStatus(
        "拒绝相机目标：尚未收到当前末端法兰 /end_pose",
        RCLCPP_LOG_MIN_SEVERITY_ERROR);
      return;
    }
    const double end_pose_age = (now() - last_end_pose_received_).seconds();
    if (end_pose_age < 0.0 || end_pose_age > max_end_pose_age_s_) {
      publishStatus(
        "拒绝相机目标：末端法兰位姿已过期，age=" + std::to_string(end_pose_age) + "s",
        RCLCPP_LOG_MIN_SEVERITY_ERROR);
      return;
    }

    const Eigen::Vector3d camera_position(message->pos.x, message->pos.y, message->pos.z);
    const Eigen::Vector3d camera_rpy(
      message->orient.x, message->orient.y, message->orient.z);
    if (!camera_position.allFinite() || !camera_rpy.allFinite()) {
      publishStatus(
        "拒绝相机目标：位置或姿态包含 NaN/Inf",
        RCLCPP_LOG_MIN_SEVERITY_ERROR);
      return;
    }
    const double camera_distance = camera_position.norm();
    if (camera_distance < min_camera_target_distance_m_ ||
      camera_distance > max_camera_target_distance_m_)
    {
      publishStatus(
        "拒绝相机目标：相机目标距离越界 distance=" + std::to_string(camera_distance) + "m",
        RCLCPP_LOG_MIN_SEVERITY_ERROR);
      return;
    }

    Eigen::Isometry3d camera_from_target = Eigen::Isometry3d::Identity();
    camera_from_target.translation() = camera_position;
    camera_from_target.linear() = rpyToRotation(
      camera_rpy.x(), camera_rpy.y(), camera_rpy.z());

    // Eye-in-hand chain:
    // base<-target = base<-flange(current) * flange<-camera * camera<-target
    const Eigen::Isometry3d base_from_target =
      base_from_flange_ * flange_from_camera_ * camera_from_target;

    const Eigen::Isometry3d flange_from_tool = toolTransform(message->tool_type);
    const bool pen_click = message->op_type == 0 && message->tool_type == 0;
    Eigen::Isometry3d base_from_tool_goal = base_from_target;
    if (pen_click) {
      // A touch constrains the TCP origin and its +Z direction. Start at the
      // current TCP attitude to avoid imposing the camera's in-plane roll.
      const Eigen::Matrix3d current_tcp_rotation =
        base_from_flange_.rotation() * flange_from_tool.rotation();
      const auto alignment = Eigen::Quaterniond::FromTwoVectors(
        current_tcp_rotation.col(2), base_from_target.linear().col(2));
      base_from_tool_goal.linear() = alignment.toRotationMatrix() * current_tcp_rotation;
    }
    const Eigen::Isometry3d base_from_flange_command =
      base_from_tool_goal * flange_from_tool.inverse();
    if (!isFinite(base_from_flange_command)) {
      publishStatus(
        "拒绝相机目标：坐标变换结果包含 NaN/Inf",
        RCLCPP_LOG_MIN_SEVERITY_ERROR);
      return;
    }

    const double flange_step =
      (base_from_flange_command.translation() - base_from_flange_.translation()).norm();
    bool step_safe = flange_step <= max_flange_step_m_;

    geometry_msgs::msg::PoseStamped computed_pose;
    computed_pose.header.stamp = now();
    computed_pose.header.frame_id = base_frame_;
    computed_pose.pose = transformToPose(base_from_flange_command);
    computed_pose_pub_->publish(computed_pose);

    latest_goal_ = demo_msgs::msg::PoseGoal();
    latest_goal_.pose = computed_pose;
    latest_goal_.planner_mode = static_cast<uint8_t>(std::clamp(planner_mode_, 0, 2));
    if (pen_click) {
      // fitPlaneRPY gives target +Z pointing into the screen. Translate along
      // target -Z in base coordinates; keep the TCP-to-flange compensation.
      Eigen::Isometry3d approach = base_from_flange_command;
      approach.translation() -= touch_click::kStandOffMeters * base_from_target.linear().col(2);
      step_safe = step_safe &&
        (approach.translation() - base_from_flange_.translation()).norm() <= max_flange_step_m_;
      latest_goal_.planner_mode = touch_click::kPlannerMode;
      latest_goal_.waypoints.push_back(transformToPose(approach));

      // All five poses share the controller's base frame and conversion instant.
      // The snapshot describes geometry even when submission is disabled or rejected.
      geometry_msgs::msg::PoseArray trace;
      trace.header = computed_pose.header;
      trace.poses = {transformToPose(base_from_flange_),
        transformToPose(base_from_flange_ * flange_from_camera_), transformToPose(base_from_target),
        computed_pose.pose, latest_goal_.waypoints.back()};
      click_snapshot_pub_->publish(trace);
      RCLCPP_INFO(get_logger(), "触笔点击 | 屏前法兰=%s | 接触法兰=%s",
        vectorText(approach.translation()).c_str(),
        vectorText(base_from_flange_command.translation()).c_str());
    }
    latest_target_received_ = now();
    has_pending_target_ = true;
    pending_target_valid_ = step_safe;

    std::ostringstream result;
    result << "已计算相机目标 | camera_pos=" << vectorText(camera_position)
           << " | flange_cmd=" << vectorText(base_from_flange_command.translation())
           << " | flange_step=" << std::fixed << std::setprecision(4) << flange_step << "m"
           << " | tool=" << (message->tool_type == 1 ? "gripper" : "touch")
           << " | target_valid=" << (pending_target_valid_ ? "yes" : "no");
    if (!step_safe) {
      result << " (exceeds max_flange_step_m)";
    }
    publishStatus(
      result.str(), pending_target_valid_ ? RCLCPP_LOG_MIN_SEVERITY_INFO :
      RCLCPP_LOG_MIN_SEVERITY_WARN);

    if (auto_execute_) {
      publishLatestTarget("auto_execute");
    }
  }

  bool publishLatestTarget(const std::string & source)
  {
    if (!has_pending_target_) {
      publishStatus("没有待执行的相机目标", RCLCPP_LOG_MIN_SEVERITY_WARN);
      return false;
    }
    const double target_age = (now() - latest_target_received_).seconds();
    if (target_age < 0.0 || target_age > max_target_age_s_) {
      has_pending_target_ = false;
      publishStatus(
        "拒绝执行：待执行目标已过期，age=" + std::to_string(target_age) + "s",
        RCLCPP_LOG_MIN_SEVERITY_ERROR);
      return false;
    }
    if (!pending_target_valid_) {
      publishStatus(
        "拒绝执行：相邻目标位移超过安全阈值",
        RCLCPP_LOG_MIN_SEVERITY_ERROR);
      return false;
    }

    target_pose_pub_->publish(latest_goal_);
    has_pending_target_ = false;  // one-shot: prevent an accidental repeated service call
    publishStatus(
      "已将计算后的法兰目标提交到 " + target_pose_topic_ + "，触发来源=" + source,
      RCLCPP_LOG_MIN_SEVERITY_WARN);
    return true;
  }

  void executeService(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    response->success = publishLatestTarget("execute_latest_target service");
    response->message = response->success ?
      "Target submitted to MoveIt; this confirms submission, not motion completion." :
      "Target was not submitted; inspect /grasp/camera_target_status.";
  }

  void reloadService(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    response->success = loadHandEye();
    response->message = response->success ?
      "Hand-eye transform reloaded." : "Failed to reload hand-eye transform.";
  }

  std::string movement_topic_;
  std::string end_pose_topic_;
  std::string end_pose_stamped_topic_;
  std::string target_pose_topic_;
  std::string computed_pose_topic_;
  std::string status_topic_;
  std::string base_frame_;
  std::string hand_eye_file_;
  int accepted_op_type_{0};
  int planner_mode_{0};
  bool auto_execute_{false};
  bool reload_hand_eye_for_each_target_{true};
  double max_end_pose_age_s_{1.0};
  double max_target_age_s_{10.0};
  double min_camera_target_distance_m_{0.03};
  double max_camera_target_distance_m_{2.0};
  double max_flange_step_m_{0.25};
  std::array<double, 3> touch_tool_offset_xyz_{};
  std::array<double, 3> touch_tool_offset_rpy_{};
  std::array<double, 3> gripper_tool_offset_xyz_{};
  std::array<double, 3> gripper_tool_offset_rpy_{};

  Eigen::Isometry3d flange_from_camera_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d base_from_flange_{Eigen::Isometry3d::Identity()};
  bool hand_eye_loaded_{false};
  bool has_end_pose_{false};
  bool has_pending_target_{false};
  bool pending_target_valid_{false};
  rclcpp::Time last_end_pose_received_{0, 0, RCL_ROS_TIME};
  rclcpp::Time latest_target_received_{0, 0, RCL_ROS_TIME};
  demo_msgs::msg::PoseGoal latest_goal_;

  rclcpp::Subscription<vision_test_msgs::msg::Movement>::SharedPtr movement_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr end_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr end_pose_stamped_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr computed_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr click_snapshot_pub_;
  rclcpp::Publisher<demo_msgs::msg::PoseGoal>::SharedPtr target_pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr execute_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reload_service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CameraTargetTransformNode>());
  rclcpp::shutdown();
  return 0;
}
