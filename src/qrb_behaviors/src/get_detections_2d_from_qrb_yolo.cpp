#include <qrb_behaviors/get_detections_2d_from_qrb_yolo.hpp>

#include "arm_runtime_guard.hpp"

#include <functional>
#include <mutex>
#include <string>
#include <utility>

#include <spdlog/spdlog.h>

namespace get_detections_2d_from_qrb_yolo
{

GetDetections2DFromQrbYolo::GetDetections2DFromQrbYolo(
  const std::string& name,
  const BT::NodeConfiguration& config,
  const std::shared_ptr<moveit_pro::behaviors::BehaviorContext>& shared_resources)
  : moveit_pro::behaviors::SharedResourcesNode<BT::StatefulActionNode>(
      name,
      config,
      shared_resources)
{
  if (!shared_resources)
  {
    throw BT::RuntimeError(
      "GetDetections2DFromQrbYolo: BehaviorContext is null");
  }

  node_ = shared_resources->node;

  if (!node_)
  {
    throw BT::RuntimeError(
      "GetDetections2DFromQrbYolo: ROS node in BehaviorContext is null");
  }

  const std::string image_topic =
    getInput<std::string>("image_topic").value_or("/image_raw");

  const std::string result_topic =
    getInput<std::string>("result_topic").value_or(
      "/yolo_detect_result");

  image_pub_ =
    node_->create_publisher<sensor_msgs::msg::Image>(
      image_topic,
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable());  
  //    rclcpp::SensorDataQoS());

  result_sub_ =
    node_->create_subscription<
      vision_msgs::msg::Detection2DArray>(
      result_topic,
      rclcpp::QoS(10),
      std::bind(
        &GetDetections2DFromQrbYolo::resultCallback,
        this,
        std::placeholders::_1));

  RCLCPP_INFO(
    node_->get_logger(),
    "GetDetections2DFromQrbYolo initialized. image_topic='%s', result_topic='%s'",
    image_topic.c_str(),
    result_topic.c_str());

  spdlog::info(
    "{} initialized. image_topic='{}', result_topic='{}'",
    name,
    image_topic,
    result_topic);
}

BT::PortsList GetDetections2DFromQrbYolo::providedPorts()
{
  return {
    BT::InputPort<sensor_msgs::msg::Image>(
      "image",
      "Input image"),

    BT::InputPort<std::string>(
      "image_topic",
      "/image_raw",
      "Image topic published to the QRB YOLO node"),

    BT::InputPort<std::string>(
      "result_topic",
      "/yolo_detect_result",
      "Detection result topic from the QRB YOLO node"),

    BT::InputPort<double>(
      "timeout_sec",
      5.0,
      "Maximum time to wait for a YOLO result"),

    BT::OutputPort<vision_msgs::msg::Detection2DArray>(
      "yolo_detect_result",
      "YOLO detection result")
  };
}

BT::KeyValueVector GetDetections2DFromQrbYolo::metadata()
{
  return {
    {
      "description",
      "Object detection behavior running on a Qualcomm IQ device"
    },
    {
      "subcategory",
      "User Created Behaviors"
    }
  };
}

BT::NodeStatus GetDetections2DFromQrbYolo::onStart()
{
  qrb_behaviors::detail::requireArmRuntime(
    node_ ? node_->get_logger() : rclcpp::get_logger("qrb_behaviors"));

  if (!node_)
  {
    const std::string error_message =
      "GetDetections2DFromQrbYolo cannot start because the ROS node is null";

    spdlog::error(
      "{}: {}",
      name(),
      error_message);

    getBehaviorContext()->logger->publishFailureMessage(
      name(),
      error_message);

    return BT::NodeStatus::FAILURE;
  }

  if (!image_pub_)
  {
    const std::string error_message =
      "GetDetections2DFromQrbYolo cannot start because the image publisher is null";

    RCLCPP_ERROR(
      node_->get_logger(),
      "%s",
      error_message.c_str());

    spdlog::error(
      "{}: {}",
      name(),
      error_message);

    getBehaviorContext()->logger->publishFailureMessage(
      name(),
      error_message);

    return BT::NodeStatus::FAILURE;
  }

  if (!result_sub_)
  {
    const std::string error_message =
      "GetDetections2DFromQrbYolo cannot start because the result subscription is null";

    RCLCPP_ERROR(
      node_->get_logger(),
      "%s",
      error_message.c_str());

    spdlog::error(
      "{}: {}",
      name(),
      error_message);

    getBehaviorContext()->logger->publishFailureMessage(
      name(),
      error_message);

    return BT::NodeStatus::FAILURE;
  }

  const auto image =
    getInput<sensor_msgs::msg::Image>("image");

  if (!image)
  {
    const std::string error_message =
      "GetDetections2DFromQrbYolo failed to read required input port 'image': " +
      image.error();

    RCLCPP_ERROR(
      node_->get_logger(),
      "%s",
      error_message.c_str());

    spdlog::error(
      "{}: {}",
      name(),
      error_message);

    getBehaviorContext()->logger->publishFailureMessage(
      name(),
      error_message);

    return BT::NodeStatus::FAILURE;
  }

  timeout_sec_ =
    getInput<double>("timeout_sec").value_or(5.0);

  if (timeout_sec_ <= 0.0)
  {
    const std::string error_message =
      "GetDetections2DFromQrbYolo received an invalid timeout_sec value: " +
      std::to_string(timeout_sec_);

    RCLCPP_ERROR(
      node_->get_logger(),
      "%s",
      error_message.c_str());

    spdlog::error(
      "{}: {}",
      name(),
      error_message);

    getBehaviorContext()->logger->publishFailureMessage(
      name(),
      error_message);

    return BT::NodeStatus::FAILURE;
  }

  {
    std::scoped_lock lock(mutex_);
    latest_result_.reset();
  }

  started_at_ = node_->now();

  image_pub_->publish(image.value());

  RCLCPP_INFO(
    node_->get_logger(),
    "GetDetections2DFromQrbYolo published one image. Waiting up to %.3f seconds "
    "for the YOLO result",
    timeout_sec_);

  spdlog::info(
    "{}: published one image and started waiting for a YOLO result",
    name());

  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus GetDetections2DFromQrbYolo::onRunning()
{
  vision_msgs::msg::Detection2DArray::ConstSharedPtr result;

  {
    std::scoped_lock lock(mutex_);
    result = latest_result_;
  }

  if (result)
  {
    setOutput(
      "yolo_detect_result",
      *result);

    RCLCPP_INFO(
      node_->get_logger(),
      "GetDetections2DFromQrbYolo received a YOLO result containing %zu detections",
      result->detections.size());

    spdlog::info(
      "{}: received a YOLO result containing {} detections",
      name(),
      result->detections.size());

    return BT::NodeStatus::SUCCESS;
  }

  const double elapsed_sec =
    (node_->now() - started_at_).seconds();

  if (elapsed_sec <= timeout_sec_)
  {
    return BT::NodeStatus::RUNNING;
  }

  const std::string warning_message =
    "GetDetections2DFromQrbYolo timed out after " +
    std::to_string(timeout_sec_) +
    " seconds while waiting for a YOLO detection result. "
    "Returning FAILURE so the Behavior Tree can request the next camera frame.";

  RCLCPP_WARN(
    node_->get_logger(),
    "%s",
    warning_message.c_str());

  spdlog::warn(
    "{}: {}",
    name(),
    warning_message);

  getBehaviorContext()->logger->publishWarnMessage(
    name(),
    warning_message);

  {
    std::scoped_lock lock(mutex_);
    latest_result_.reset();
  }

  return BT::NodeStatus::FAILURE;
}

void GetDetections2DFromQrbYolo::onHalted()
{
  {
    std::scoped_lock lock(mutex_);
    latest_result_.reset();
  }

  if (node_)
  {
    RCLCPP_INFO(
      node_->get_logger(),
      "GetDetections2DFromQrbYolo was halted and cleared the cached result");
  }

  spdlog::info(
    "{}: behavior was halted",
    name());
}

void GetDetections2DFromQrbYolo::resultCallback(
  vision_msgs::msg::Detection2DArray::ConstSharedPtr msg)
{
  if (!msg)
  {
    if (node_)
    {
      RCLCPP_WARN(
        node_->get_logger(),
        "GetDetections2DFromQrbYolo received a null YOLO result message");
    }

    spdlog::warn(
      "{}: received a null YOLO result message",
      name());

    return;
  }

  if (status() != BT::NodeStatus::RUNNING)
  {
    if (node_)
    {
      RCLCPP_DEBUG(
        node_->get_logger(),
        "GetDetections2DFromQrbYolo ignored a YOLO result because the Behavior "
        "is not currently running");
    }

    return;
  }

  const std::size_t detection_count =
    msg->detections.size();

  {
    std::scoped_lock lock(mutex_);
    latest_result_ = std::move(msg);
  }

  if (node_)
  {
    RCLCPP_DEBUG(
      node_->get_logger(),
      "GetDetections2DFromQrbYolo stored a YOLO result containing %zu detections",
      detection_count);
  }
}

}  // namespace GetDetections2DFromQrbYolo
