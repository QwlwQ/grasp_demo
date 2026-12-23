#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>

namespace fs = std::filesystem;
using namespace std::chrono_literals;

class HandEyeCalibrationNode : public rclcpp::Node
{
public:
  HandEyeCalibrationNode()
  : Node("piper_hand_eye_calibration"),
    board_size_(11, 8)
  {
    board_size_.width = declare_parameter<int>("board_columns", 11);
    board_size_.height = declare_parameter<int>("board_rows", 8);
    square_size_ = declare_parameter<double>("square_size", 0.030);
    minimum_samples_ = declare_parameter<int>("minimum_samples", 5);
    freshness_timeout_ = declare_parameter<double>("freshness_timeout", 2.0);
    auto_save_on_finish_ = declare_parameter<bool>("auto_save_on_finish", true);

    const auto camera_info_topic = declare_parameter<std::string>(
      "camera_info_topic", "/vision_srv/camera/rgbd_intrinsics");
    const auto image_topic = declare_parameter<std::string>(
      "image_topic", "/vision_srv/camera/rgbd_cam_raw");
    const auto robot_pose_topic = declare_parameter<std::string>(
      "robot_pose_topic", "/end_pose");
    const auto robot_pose_stamped_topic = declare_parameter<std::string>(
      "robot_pose_stamped_topic", "/end_pose_stamped");
    output_directory_ = declare_parameter<std::string>(
      "output_directory", std::string(GRASP_SOURCE_DIR) + "/config");

    initialiseBoardPoints();
    fs::create_directories(output_directory_);

    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic, rclcpp::SensorDataQoS(),
      std::bind(&HandEyeCalibrationNode::cameraInfoCallback, this, std::placeholders::_1));
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic, rclcpp::SensorDataQoS(),
      std::bind(&HandEyeCalibrationNode::imageCallback, this, std::placeholders::_1));
    robot_pose_sub_ = create_subscription<geometry_msgs::msg::Pose>(
      robot_pose_topic, 10,
      std::bind(&HandEyeCalibrationNode::robotPoseCallback, this, std::placeholders::_1));
    robot_pose_stamped_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      robot_pose_stamped_topic, 10,
      std::bind(&HandEyeCalibrationNode::robotPoseStampedCallback, this, std::placeholders::_1));

    calibration_mode_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/aivt/client_calibration_mode", 10,
      std::bind(&HandEyeCalibrationNode::calibrationModeCallback, this, std::placeholders::_1));
    calibration_operate_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/aivt/client_calibration_operate", 10,
      std::bind(&HandEyeCalibrationNode::calibrationOperateCallback, this, std::placeholders::_1));
    result_save_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/aivt/calibration/hand_eye_transform_save", 10,
      std::bind(&HandEyeCalibrationNode::resultSaveCallback, this, std::placeholders::_1));
    result_reset_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/aivt/client_cali_result_reset", 10,
      std::bind(&HandEyeCalibrationNode::resultResetCallback, this, std::placeholders::_1));

    calibration_info_pub_ = create_publisher<std_msgs::msg::String>(
      "/aivt/client_calibration_info", 10);
    display_image_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "/aivt/calibration/display_image", 10);

    publishInfo("Piper手眼标定已就绪：实体按钮控制示教，点击记录保存样本");
    RCLCPP_INFO(
      get_logger(),
      "Manual Piper hand-eye calibration ready | board=%dx%d square=%.4fm output=%s",
      board_size_.width, board_size_.height, square_size_, output_directory_.c_str());
  }

private:
  struct CalibrationSample
  {
    cv::Mat gripper_to_base;
    cv::Mat target_to_camera;
  };

  void initialiseBoardPoints()
  {
    board_points_.clear();
    for (int row = 0; row < board_size_.height; ++row) {
      for (int col = 0; col < board_size_.width; ++col) {
        board_points_.emplace_back(
          static_cast<float>(col * square_size_),
          static_cast<float>(row * square_size_), 0.0F);
      }
    }
  }

  void publishInfo(const std::string & text)
  {
    std_msgs::msg::String msg;
    msg.data = text;
    calibration_info_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "%s", text.c_str());
  }

  void publishError(const std::string & text)
  {
    std_msgs::msg::String msg;
    msg.data = text;
    calibration_info_pub_->publish(msg);
    RCLCPP_ERROR(get_logger(), "%s", text.c_str());
  }

  std::string timestampString() const
  {
    const std::time_t now_time = std::time(nullptr);
    std::tm local_time{};
    localtime_r(&now_time, &local_time);
    std::ostringstream stream;
    stream << std::put_time(&local_time, "%Y%m%d_%H%M%S");
    return stream.str();
  }

  void beginSession()
  {
    samples_.clear();
    result_valid_ = false;
    session_directory_ = fs::path(output_directory_) / ("session_" + timestampString());
    fs::create_directories(session_directory_);
    session_started_ = true;
    publishInfo("已开始新的手眼标定，移动机械臂后点击“记录”保存样本");
  }

  void ensureSession()
  {
    if (!session_started_) {
      beginSession();
    }
  }

  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    if (msg->k[0] <= 0.0 || msg->k[4] <= 0.0) {
      publishError("相机内参无效：fx或fy小于等于0");
      return;
    }

    camera_matrix_ = (cv::Mat_<double>(3, 3) <<
      msg->k[0], msg->k[1], msg->k[2],
      msg->k[3], msg->k[4], msg->k[5],
      msg->k[6], msg->k[7], msg->k[8]);
    distortion_ = cv::Mat::zeros(1, std::max<std::size_t>(msg->d.size(), 5U), CV_64F);
    for (std::size_t i = 0; i < msg->d.size(); ++i) {
      distortion_.at<double>(0, static_cast<int>(i)) = msg->d[i];
    }
    camera_info_received_ = true;

    if (!camera_info_announced_) {
      publishInfo("相机内参已接收");
      camera_info_announced_ = true;
    }
  }

  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    try {
      auto cv_image = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
      latest_image_ = cv_image->image.clone();
      latest_image_header_ = msg->header;
      latest_image_time_ = now();
      image_received_ = true;

      const auto current_time = now();
      if ((current_time - last_preview_time_).seconds() >= 0.1) {
        publishPreview(latest_image_, msg->header);
        last_preview_time_ = current_time;
      }
    } catch (const cv_bridge::Exception & error) {
      publishError(std::string("图像格式转换失败：") + error.what());
    }
  }

  void robotPoseCallback(const geometry_msgs::msg::Pose::SharedPtr msg)
  {
    latest_robot_pose_ = *msg;
    latest_robot_pose_time_ = now();
    robot_pose_received_ = true;
  }

  void robotPoseStampedCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    latest_robot_pose_ = msg->pose;
    latest_robot_pose_time_ = now();
    robot_pose_received_ = true;
  }

  bool detectTargetToCamera(
    const cv::Mat & image, cv::Mat & target_to_camera,
    std::vector<cv::Point2f> * detected_corners = nullptr) const
  {
    if (!camera_info_received_ || image.empty()) {
      return false;
    }

    cv::Mat gray;
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    std::vector<cv::Point2f> corners;
    const bool found = cv::findChessboardCorners(
      gray, board_size_, corners,
      cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE);
    if (!found) {
      return false;
    }

    cv::cornerSubPix(
      gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
      cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 40, 0.01));

    cv::Mat rotation_vector;
    cv::Mat translation_vector;
    if (!cv::solvePnP(
        board_points_, corners, camera_matrix_, distortion_,
        rotation_vector, translation_vector, false, cv::SOLVEPNP_ITERATIVE))
    {
      return false;
    }

    cv::Mat rotation;
    cv::Rodrigues(rotation_vector, rotation);
    target_to_camera = cv::Mat::eye(4, 4, CV_64F);
    rotation.copyTo(target_to_camera(cv::Rect(0, 0, 3, 3)));
    translation_vector.copyTo(target_to_camera(cv::Rect(3, 0, 1, 3)));

    if (detected_corners != nullptr) {
      *detected_corners = std::move(corners);
    }
    return true;
  }

  bool poseToTransform(const geometry_msgs::msg::Pose & pose, cv::Mat & transform) const
  {
    double x = pose.orientation.x;
    double y = pose.orientation.y;
    double z = pose.orientation.z;
    double w = pose.orientation.w;
    const double norm = std::sqrt(x * x + y * y + z * z + w * w);
    if (norm < 1.0e-8) {
      return false;
    }
    x /= norm;
    y /= norm;
    z /= norm;
    w /= norm;

    transform = cv::Mat::eye(4, 4, CV_64F);
    transform.at<double>(0, 0) = 1.0 - 2.0 * (y * y + z * z);
    transform.at<double>(0, 1) = 2.0 * (x * y - z * w);
    transform.at<double>(0, 2) = 2.0 * (x * z + y * w);
    transform.at<double>(1, 0) = 2.0 * (x * y + z * w);
    transform.at<double>(1, 1) = 1.0 - 2.0 * (x * x + z * z);
    transform.at<double>(1, 2) = 2.0 * (y * z - x * w);
    transform.at<double>(2, 0) = 2.0 * (x * z - y * w);
    transform.at<double>(2, 1) = 2.0 * (y * z + x * w);
    transform.at<double>(2, 2) = 1.0 - 2.0 * (x * x + y * y);
    transform.at<double>(0, 3) = pose.position.x;
    transform.at<double>(1, 3) = pose.position.y;
    transform.at<double>(2, 3) = pose.position.z;
    return cv::checkRange(transform);
  }

  void publishPreview(const cv::Mat & image, const std_msgs::msg::Header & header)
  {
    cv::Mat display = image.clone();
    std::vector<cv::Point2f> corners;
    cv::Mat unused_transform;
    const bool found = detectTargetToCamera(display, unused_transform, &corners);
    if (found) {
      cv::drawChessboardCorners(display, board_size_, corners, true);
    }

    const cv::Scalar status_colour = found ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 255, 255);
    cv::putText(
      display, found ? "CHESSBOARD DETECTED" : "CHESSBOARD NOT DETECTED",
      cv::Point(15, 30), cv::FONT_HERSHEY_SIMPLEX, 0.7, status_colour, 2);
    cv::putText(
      display, "Saved samples: " + std::to_string(samples_.size()),
      cv::Point(15, 60), cv::FONT_HERSHEY_SIMPLEX, 0.65, cv::Scalar(255, 255, 255), 2);
    cv::putText(
      display, "Teach mode: use the physical robot button",
      cv::Point(15, 90), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 255, 255), 1);

    const auto display_msg = cv_bridge::CvImage(
      header, sensor_msgs::image_encodings::BGR8, display).toImageMsg();
    display_image_pub_->publish(*display_msg);
  }

  YAML::Node matrixNode(const cv::Mat & matrix) const
  {
    YAML::Node result(YAML::NodeType::Sequence);
    for (int row = 0; row < matrix.rows; ++row) {
      YAML::Node row_node(YAML::NodeType::Sequence);
      for (int col = 0; col < matrix.cols; ++col) {
        row_node.push_back(matrix.at<double>(row, col));
      }
      result.push_back(row_node);
    }
    return result;
  }

  bool writeYaml(const fs::path & path, const YAML::Node & root)
  {
    std::ofstream output(path);
    if (!output.is_open()) {
      publishError("无法写入文件：" + path.string());
      return false;
    }
    YAML::Emitter emitter;
    emitter.SetIndent(2);
    emitter << root;
    output << emitter.c_str() << '\n';
    return output.good();
  }

  void persistSamples()
  {
    YAML::Node root;
    root["board"]["columns"] = board_size_.width;
    root["board"]["rows"] = board_size_.height;
    root["board"]["square_size_m"] = square_size_;
    root["samples"] = YAML::Node(YAML::NodeType::Sequence);
    for (const auto & sample : samples_) {
      YAML::Node sample_node;
      sample_node["gripper_to_base"] = matrixNode(sample.gripper_to_base);
      sample_node["target_to_camera"] = matrixNode(sample.target_to_camera);
      root["samples"].push_back(sample_node);
    }
    writeYaml(session_directory_ / "hand_eye_samples.yaml", root);
  }

  void saveSample()
  {
    ensureSession();
    if (!camera_info_received_) {
      publishError("记录失败：尚未收到相机内参");
      return;
    }
    if (!image_received_) {
      publishError("记录失败：尚未收到相机图像");
      return;
    }
    if (!robot_pose_received_) {
      publishError("记录失败：尚未收到Piper末端位姿 /end_pose_stamped");
      return;
    }

    const auto current_time = now();
    if ((current_time - latest_image_time_).seconds() > freshness_timeout_) {
      publishError("记录失败：相机图像已超时");
      return;
    }
    if ((current_time - latest_robot_pose_time_).seconds() > freshness_timeout_) {
      publishError("记录失败：Piper末端位姿已超时");
      return;
    }

    CalibrationSample sample;
    std::vector<cv::Point2f> corners;
    if (!detectTargetToCamera(latest_image_, sample.target_to_camera, &corners)) {
      publishError(
        "记录失败：未检测到" + std::to_string(board_size_.width) + "x" +
        std::to_string(board_size_.height) + "棋盘格内角点");
      return;
    }
    if (!poseToTransform(latest_robot_pose_, sample.gripper_to_base)) {
      publishError("记录失败：Piper末端位姿中的四元数无效");
      return;
    }

    samples_.push_back(sample);
    result_valid_ = false;
    persistSamples();

    cv::Mat annotated = latest_image_.clone();
    cv::drawChessboardCorners(annotated, board_size_, corners, true);
    const auto image_path = session_directory_ /
      ("sample_" + std::to_string(samples_.size()) + ".jpg");
    cv::imwrite(image_path.string(), annotated);

    publishInfo(
      "已保存第" + std::to_string(samples_.size()) +
      "组样本（Piper末端位姿 + 棋盘格位姿）");
  }

  bool calculateHandEye()
  {
    if (static_cast<int>(samples_.size()) < minimum_samples_) {
      publishError(
        "计算失败：至少需要" + std::to_string(minimum_samples_) +
        "组有效样本，当前只有" + std::to_string(samples_.size()) + "组");
      return false;
    }

    std::vector<cv::Mat> rotations_gripper_to_base;
    std::vector<cv::Mat> translations_gripper_to_base;
    std::vector<cv::Mat> rotations_target_to_camera;
    std::vector<cv::Mat> translations_target_to_camera;
    for (const auto & sample : samples_) {
      rotations_gripper_to_base.push_back(
        sample.gripper_to_base(cv::Rect(0, 0, 3, 3)).clone());
      translations_gripper_to_base.push_back(
        sample.gripper_to_base(cv::Rect(3, 0, 1, 3)).clone());
      rotations_target_to_camera.push_back(
        sample.target_to_camera(cv::Rect(0, 0, 3, 3)).clone());
      translations_target_to_camera.push_back(
        sample.target_to_camera(cv::Rect(3, 0, 1, 3)).clone());
    }

    cv::Mat rotation_camera_to_gripper;
    cv::Mat translation_camera_to_gripper;
    try {
      cv::calibrateHandEye(
        rotations_gripper_to_base, translations_gripper_to_base,
        rotations_target_to_camera, translations_target_to_camera,
        rotation_camera_to_gripper, translation_camera_to_gripper,
        cv::CALIB_HAND_EYE_PARK);
    } catch (const cv::Exception & error) {
      publishError(std::string("手眼标定计算失败：") + error.what());
      return false;
    }

    if (rotation_camera_to_gripper.empty() || translation_camera_to_gripper.empty() ||
      !cv::checkRange(rotation_camera_to_gripper) ||
      !cv::checkRange(translation_camera_to_gripper))
    {
      publishError("手眼标定计算失败：结果包含无效数值，请增加姿态变化后重新采样");
      return false;
    }

    const double determinant = cv::determinant(rotation_camera_to_gripper);
    if (std::abs(determinant - 1.0) > 0.05) {
      publishError("手眼标定计算失败：旋转矩阵不合法，请重新采样");
      return false;
    }

    hand_eye_transform_ = cv::Mat::eye(4, 4, CV_64F);
    rotation_camera_to_gripper.copyTo(hand_eye_transform_(cv::Rect(0, 0, 3, 3)));
    translation_camera_to_gripper.copyTo(hand_eye_transform_(cv::Rect(3, 0, 1, 3)));
    result_valid_ = true;

    publishInfo("手眼标定计算完成（camera_to_gripper），共使用" +
      std::to_string(samples_.size()) + "组样本");
    for (int row = 0; row < 4; ++row) {
      std::ostringstream line;
      line << std::fixed << std::setprecision(9);
      for (int col = 0; col < 4; ++col) {
        if (col > 0) {
          line << ", ";
        }
        line << hand_eye_transform_.at<double>(row, col);
      }
      publishInfo("第" + std::to_string(row + 1) + "行：" + line.str());
    }

    if (auto_save_on_finish_) {
      saveResult();
    } else {
      publishInfo("点击“保存”写入 hand_eye_transformer.yaml");
    }
    return true;
  }

  bool saveResult()
  {
    if (!result_valid_) {
      publishError("保存失败：当前没有有效的手眼标定结果");
      return false;
    }

    YAML::Node root;
    YAML::Node rotation(YAML::NodeType::Sequence);
    YAML::Node translation(YAML::NodeType::Sequence);
    for (int row = 0; row < 3; ++row) {
      YAML::Node rotation_row(YAML::NodeType::Sequence);
      for (int col = 0; col < 3; ++col) {
        rotation_row.push_back(hand_eye_transform_.at<double>(row, col));
      }
      rotation.push_back(rotation_row);
      translation.push_back(hand_eye_transform_.at<double>(row, 3));
    }
    root["rotation"] = rotation;
    root["translation"] = translation;
    root["metadata"]["transform"] = "camera_to_gripper";
    root["metadata"]["method"] = "PARK";
    root["metadata"]["sample_count"] = samples_.size();
    root["metadata"]["board_columns"] = board_size_.width;
    root["metadata"]["board_rows"] = board_size_.height;
    root["metadata"]["square_size_m"] = square_size_;

    const fs::path canonical_path = fs::path(output_directory_) / "hand_eye_transformer.yaml";
    if (!writeYaml(canonical_path, root)) {
      return false;
    }
    if (session_started_) {
      writeYaml(session_directory_ / "hand_eye_transformer.yaml", root);
    }
    publishInfo("标定结果已保存：" + canonical_path.string());
    return true;
  }

  void calibrationModeCallback(const std_msgs::msg::Int32::SharedPtr msg)
  {
    if (msg->data == 1) {
      beginSession();
    } else if (msg->data == 2) {
      publishInfo("Piper采用手动采样流程，无需自动回放；请点击“标定结束”或“计算”");
    } else if (msg->data == 0) {
      publishInfo("手眼标定已置为等待状态");
    }
  }

  void calibrationOperateCallback(const std_msgs::msg::Int32::SharedPtr msg)
  {
    switch (msg->data) {
      case 1:
        saveSample();
        break;
      case 2:
      case 3:
        publishInfo("示教模式请使用Piper机械臂实体按钮切换");
        break;
      case 4:
      case 5:
      case 6:
        calculateHandEye();
        break;
      default:
        break;
    }
  }

  void resultSaveCallback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    if (msg->data) {
      saveResult();
    }
  }

  void resultResetCallback(const std_msgs::msg::Int32::SharedPtr msg)
  {
    if (msg->data == 0) {
      result_valid_ = false;
      publishInfo("当前手眼标定结果已重置；历史文件和样本未删除");
    }
  }

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr robot_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr robot_pose_stamped_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr calibration_mode_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr calibration_operate_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr result_save_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr result_reset_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr calibration_info_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr display_image_pub_;

  cv::Size board_size_;
  double square_size_{0.030};
  int minimum_samples_{5};
  double freshness_timeout_{2.0};
  bool auto_save_on_finish_{true};
  std::vector<cv::Point3f> board_points_;
  cv::Mat camera_matrix_;
  cv::Mat distortion_;
  bool camera_info_received_{false};
  bool camera_info_announced_{false};

  cv::Mat latest_image_;
  std_msgs::msg::Header latest_image_header_;
  geometry_msgs::msg::Pose latest_robot_pose_;
  rclcpp::Time latest_image_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time latest_robot_pose_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_preview_time_{0, 0, RCL_ROS_TIME};
  bool image_received_{false};
  bool robot_pose_received_{false};

  std::vector<CalibrationSample> samples_;
  cv::Mat hand_eye_transform_;
  bool result_valid_{false};
  bool session_started_{false};
  std::string output_directory_;
  fs::path session_directory_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HandEyeCalibrationNode>());
  rclcpp::shutdown();
  return 0;
}
