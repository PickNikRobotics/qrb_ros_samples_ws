#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <moveit_studio_internal_msgs/srv/set_mujoco_free_body_poses.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

using namespace std::chrono_literals;

class FollowMePeopleController : public rclcpp::Node
{
public:
  using SetFreeBodyPoses =
    moveit_studio_internal_msgs::srv::SetMujocoFreeBodyPoses;

  struct Waypoint
  {
    double x;
    double y;
  };

  enum class ControlMode
  {
    STOP,
    AUTO,
    MANUAL
  };

  FollowMePeopleController()
  : Node("followme_people_controller")
  {
    body_name_ =
      this->declare_parameter<std::string>(
        "body_name",
        "followme_target");

    service_name_ =
      this->declare_parameter<std::string>(
        "service_name",
        "/mujoco_system/set_free_body_poses");

    control_mode_topic_ =
      this->declare_parameter<std::string>(
        "control_mode_topic",
        "/followme_person/control_mode");

    cmd_vel_topic_ =
      this->declare_parameter<std::string>(
        "cmd_vel_topic",
        "/followme_person/cmd_vel");

    update_rate_hz_ =
      this->declare_parameter<double>(
        "update_rate_hz",
        20.0);

    linear_speed_ =
      this->declare_parameter<double>(
        "linear_speed",
        0.1);

    angular_speed_ =
      this->declare_parameter<double>(
        "angular_speed",
        0.5);
    
    model_yaw_offset_ =
      this->declare_parameter<double>(
        "model_yaw_offset",
        1.5707963267948966);

    waypoint_tolerance_ =
      this->declare_parameter<double>(
        "waypoint_tolerance",
        0.08);

    person_z_ =
      this->declare_parameter<double>(
        "person_z",
        0.0);

    loop_route_ =
      this->declare_parameter<bool>(
        "loop_route",
        true);

    manual_command_timeout_ =
      this->declare_parameter<double>(
        "manual_command_timeout",
        0.5);

    maximum_manual_linear_speed_ =
      this->declare_parameter<double>(
        "maximum_manual_linear_speed",
        0.1);

    maximum_manual_angular_speed_ =
      this->declare_parameter<double>(
        "maximum_manual_angular_speed",
        1.5);

    initial_mode_ =
      this->declare_parameter<std::string>(
        "initial_mode",
        "stop");

    if (update_rate_hz_ <= 0.0) {
      RCLCPP_WARN(
        this->get_logger(),
        "Invalid update_rate_hz=%.3f, using 20 Hz",
        update_rate_hz_);

      update_rate_hz_ = 20.0;
    }

    if (linear_speed_ < 0.0) {
      RCLCPP_WARN(
        this->get_logger(),
        "linear_speed cannot be negative, using 0.5 m/s");

      linear_speed_ = 0.1;
    }

    if (angular_speed_ < 0.0) {
      RCLCPP_WARN(
        this->get_logger(),
        "angular_speed cannot be negative, using 1.0 rad/s");

      angular_speed_ = 0.5;
    }

    /*
     * MuJoCo mj_world 中的固定路线：
     *
     * (1,5) ───────────── (5,5)
     *   │                    │
     *   │                    │
     *   │                    │
     * (2,2) ───────────── (5,2)
     */
/*    waypoints_ = {
      {1.0, 6.0},
      {2.0, 6.0},
      {3.0, 6.0},
      {4.0, 6.0},
      {5.0, 6.0}
    };*/

    waypoints_ = {
  {8.0, 6.0},
  {7.5, 6.0},
  {7.0, 6.0},
  {6.5, 6.0},
  {6.0, 6.0},
  {5.5, 6.0},
  {5.0, 6.0},
  {4.5, 6.0},
  {4.0, 6.0},
  {3.5, 6.0},
  {3.0, 6.0},
  {2.5, 6.0},
  {2.0, 6.0}
};

    /*
     * 初始人物位置。
     */
    current_x_ = waypoints_.front().x;
    current_y_ = waypoints_.front().y;
    current_yaw_ =  0.0;

    target_waypoint_index_ = 1;

    /*
     * 默认使用停止模式。
     * 后面会根据 initial_mode 参数进行设置。
     */
    control_mode_ = ControlMode::STOP;

    client_ =
      this->create_client<SetFreeBodyPoses>(
        service_name_);

    /*
     * 用户显式选择运行模式：
     *
     * auto
     * manual
     * stop
     * reset
     */
    control_mode_subscription_ =
      this->create_subscription<std_msgs::msg::String>(
        control_mode_topic_,
        rclcpp::QoS(10),
        std::bind(
          &FollowMePeopleController::controlModeCallback,
          this,
          std::placeholders::_1));

    /*
     * 手动速度控制。
     *
     * 注意：
     * 收到 cmd_vel 不会自动进入 MANUAL 模式。
     * 必须先显式发送：
     *
     * /followme_person/control_mode = manual
     */
    cmd_vel_subscription_ =
      this->create_subscription<geometry_msgs::msg::Twist>(
        cmd_vel_topic_,
        rclcpp::QoS(10),
        std::bind(
          &FollowMePeopleController::cmdVelCallback,
          this,
          std::placeholders::_1));

    const auto timer_period =
      std::chrono::duration<double>(
        1.0 / update_rate_hz_);

    timer_ =
      this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          timer_period),
        std::bind(
          &FollowMePeopleController::timerCallback,
          this));

    last_update_time_ = this->now();
    last_manual_command_time_ = this->now();

    setInitialMode(initial_mode_);

    RCLCPP_INFO(
      this->get_logger(),
      "Follow-me person controller started");

    RCLCPP_INFO(
      this->get_logger(),
      "Body: '%s'",
      body_name_.c_str());

    RCLCPP_INFO(
      this->get_logger(),
      "MuJoCo service: '%s'",
      service_name_.c_str());

    RCLCPP_INFO(
      this->get_logger(),
      "Control mode topic: '%s'",
      control_mode_topic_.c_str());

    RCLCPP_INFO(
      this->get_logger(),
      "Manual velocity topic: '%s'",
      cmd_vel_topic_.c_str());

    RCLCPP_INFO(
      this->get_logger(),
      "Initial mode: %s",
      controlModeToString(control_mode_).c_str());

    RCLCPP_INFO(
      this->get_logger(),
      "Available mode commands: auto, manual, stop, reset");
  }

private:
  static double normalizeAngle(double angle)
  {
    return std::atan2(
      std::sin(angle),
      std::cos(angle));
  }

  static std::string toLower(std::string value)
  {
    std::transform(
      value.begin(),
      value.end(),
      value.begin(),
      [](unsigned char character) {
        return static_cast<char>(
          std::tolower(character));
      });

    return value;
  }

  static std::string controlModeToString(ControlMode mode)
  {
    switch (mode) {
      case ControlMode::AUTO:
        return "auto";

      case ControlMode::MANUAL:
        return "manual";

      case ControlMode::STOP:
      default:
        return "stop";
    }
  }

  void setInitialMode(const std::string & initial_mode)
  {
    const std::string mode = toLower(initial_mode);

    if (mode == "auto") {
      control_mode_ = ControlMode::AUTO;
      selectNearestWaypoint();

      return;
    }

    if (mode == "manual") {
      control_mode_ = ControlMode::MANUAL;
      clearManualVelocity();

      return;
    }

    control_mode_ = ControlMode::STOP;
    clearManualVelocity();
  }

  void controlModeCallback(
    const std_msgs::msg::String::SharedPtr msg)
  {
    const std::string command =
      toLower(msg->data);

    if (command == "auto") {
      switchToAutoMode();
      return;
    }

    if (command == "manual") {
      switchToManualMode();
      return;
    }

    if (command == "stop") {
      switchToStopMode();
      return;
    }

    if (command == "reset") {
      resetPerson();
      return;
    }

    RCLCPP_WARN(
      this->get_logger(),
      "Unknown control mode command '%s'. "
      "Available commands: auto, manual, stop, reset",
      msg->data.c_str());
  }

  void switchToAutoMode()
  {
    control_mode_ = ControlMode::AUTO;

    /*
     * 离开手动模式时，清除旧的速度指令。
     */
    clearManualVelocity();

    /*
     * 从人物当前位置选择最近的 waypoint。
     * 不直接将人物拉回固定路线的起点。
     */
    selectNearestWaypoint();

    route_finished_ = false;

    RCLCPP_INFO(
      this->get_logger(),
      "Control mode changed to AUTO");

    RCLCPP_INFO(
      this->get_logger(),
      "Nearest target waypoint: %zu, position=(%.2f, %.2f)",
      target_waypoint_index_,
      waypoints_[target_waypoint_index_].x,
      waypoints_[target_waypoint_index_].y);
  }

  void switchToManualMode()
  {
    control_mode_ = ControlMode::MANUAL;

    /*
     * 切换到手动模式时不沿用之前保存的 cmd_vel，
     * 防止人物突然按照旧指令运动。
     */
    clearManualVelocity();

    last_manual_command_time_ = this->now();

    RCLCPP_INFO(
      this->get_logger(),
      "Control mode changed to MANUAL");

    RCLCPP_INFO(
      this->get_logger(),
      "Waiting for velocity commands on '%s'",
      cmd_vel_topic_.c_str());
  }

  void switchToStopMode()
  {
    control_mode_ = ControlMode::STOP;

    clearManualVelocity();

    RCLCPP_INFO(
      this->get_logger(),
      "Control mode changed to STOP");

    RCLCPP_INFO(
      this->get_logger(),
      "Person will remain at x=%.3f, y=%.3f, yaw=%.3f",
      current_x_,
      current_y_,
      current_yaw_);
  }

  void resetPerson()
  {
    control_mode_ = ControlMode::STOP;

    clearManualVelocity();

    current_x_ = waypoints_.front().x;
    current_y_ = waypoints_.front().y;
    current_yaw_ = 0.0;

    target_waypoint_index_ =
      waypoints_.size() > 1 ? 1 : 0;

    route_finished_ = false;

    /*
     * reset 指令立即发送一次 pose。
     */
    pending_pose_update_ = true;

    RCLCPP_INFO(
      this->get_logger(),
      "Person reset to initial pose: x=%.3f, y=%.3f, z=%.3f, yaw=%.3f",
      current_x_,
      current_y_,
      person_z_,
      current_yaw_);

    RCLCPP_INFO(
      this->get_logger(),
      "Control mode changed to STOP after reset");
  }

  void cmdVelCallback(
    const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (control_mode_ != ControlMode::MANUAL) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        3000,
        "Ignoring cmd_vel because current mode is '%s'. "
        "Send 'manual' to '%s' first.",
        controlModeToString(control_mode_).c_str(),
        control_mode_topic_.c_str());

      return;
    }

    /*
     * 对手动速度进行限制，避免输入错误导致人物瞬间移动过快。
     */
    manual_linear_x_ =
      std::clamp(
        msg->linear.x,
        -maximum_manual_linear_speed_,
        maximum_manual_linear_speed_);

    manual_linear_y_ =
      std::clamp(
        msg->linear.y,
        -maximum_manual_linear_speed_,
        maximum_manual_linear_speed_);

    manual_angular_z_ =
      std::clamp(
        msg->angular.z,
        -maximum_manual_angular_speed_,
        maximum_manual_angular_speed_);

    last_manual_command_time_ = this->now();

    RCLCPP_DEBUG(
      this->get_logger(),
      "Manual velocity command: "
      "linear.x=%.3f, linear.y=%.3f, angular.z=%.3f",
      manual_linear_x_,
      manual_linear_y_,
      manual_angular_z_);
  }

  void clearManualVelocity()
  {
    manual_linear_x_ = 0.0;
    manual_linear_y_= 0.0;
    manual_angular_z_ = 0.0;
  }

  void timerCallback()
  {
    const auto current_time = this->now();

    double dt =
      (current_time - last_update_time_).seconds();

    last_update_time_ = current_time;

    if (dt <= 0.0 || dt > 0.5) {
      dt = 1.0 / update_rate_hz_;
    }

    /*
     * 上一个 service 请求未完成时，不并发发送新请求。
     */
    if (request_in_progress_) {
      return;
    }

    if (!client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        3000,
        "Waiting for service '%s'",
        service_name_.c_str());

      return;
    }

    bool pose_changed = false;

    switch (control_mode_) {
      case ControlMode::AUTO:
        pose_changed = updateAutomaticRoute(dt);
        break;

      case ControlMode::MANUAL:
        pose_changed =
          updateManualMotion(
            dt,
            current_time);
        break;

      case ControlMode::STOP:
      default:
        /*
         * STOP 模式不更新位置。
         */
        break;
    }

    /*
     * 只有位置发生变化或 reset 请求待处理时才调用 service。
     * STOP 模式不会每 20 Hz 重复调用 service。
     */
    if (pose_changed || pending_pose_update_) {
      pending_pose_update_ = false;
      sendPoseRequest();
    }
  }

  bool updateAutomaticRoute(double dt)
  {
    if (waypoints_.size() < 2 || route_finished_) {
      return false;
    }

    const auto & target =
      waypoints_[target_waypoint_index_];

    const double dx =
      target.x - current_x_;

    const double dy =
      target.y - current_y_;

    const double distance =
      std::hypot(dx, dy);

    if (distance <= waypoint_tolerance_) {
      current_x_ = target.x;
      current_y_ = target.y;

      RCLCPP_INFO(
        this->get_logger(),
        "Reached waypoint %zu: x=%.2f, y=%.2f",
        target_waypoint_index_,
        current_x_,
        current_y_);

      if (target_waypoint_index_ + 1 < waypoints_.size()) {
        ++target_waypoint_index_;
      } else if (loop_route_) {
        target_waypoint_index_ = 0;
      } else {
        route_finished_ = true;

        RCLCPP_INFO(
          this->get_logger(),
          "Automatic route finished; person remains at final waypoint");
      }

      return true;
    }

    const double desired_yaw =
      std::atan2(dy, dx);

    const double yaw_error =
      normalizeAngle(
        desired_yaw - current_yaw_);

    const double maximum_yaw_change =
      angular_speed_ * dt;

    current_yaw_ =
      normalizeAngle(
        current_yaw_ +
        std::clamp(
          yaw_error,
          -maximum_yaw_change,
          maximum_yaw_change));

    const double maximum_move_distance =
      linear_speed_ * dt;

    const double move_distance =
      std::min(
        maximum_move_distance,
        distance);

    /*
     * 人物沿当前位置到 waypoint 的直线移动。
     */
    current_x_ +=
      move_distance * dx / distance;

    current_y_ +=
      move_distance * dy / distance;

    return true;
  }

  bool updateManualMotion(
    double dt,
    const rclcpp::Time & current_time)
  {
    const double time_since_last_command =
      (current_time - last_manual_command_time_).seconds();

    /*
     * 手动控制超时：
     *
     * 1. 速度清零。
     * 2. 人物保持当前位置。
     * 3. 仍然保持 MANUAL 模式。
     * 4. 不会自动切换到 AUTO。
     */
    if (
      manual_command_timeout_ > 0.0 &&
      time_since_last_command > manual_command_timeout_)
    {
      const bool had_nonzero_velocity =
        std::abs(manual_linear_x_) > 1.0e-6 ||
        std::abs(manual_linear_y_) > 1.0e-6 ||
        std::abs(manual_angular_z_) > 1.0e-6;

      if (had_nonzero_velocity) {
        clearManualVelocity();

        RCLCPP_WARN(
          this->get_logger(),
          "Manual cmd_vel timed out after %.3f seconds. "
          "Person stopped, but control mode remains MANUAL.",
          manual_command_timeout_);
      }

      return false;
    }

    if (
      std::abs(manual_linear_x_) <= 1.0e-6 &&
      std::abs(manual_linear_y_) <= 1.0e-6 &&
      std::abs(manual_angular_z_) <= 1.0e-6)
    {
      return false;
    }

    /*
     * 先更新人物朝向。
     */
    current_yaw_ =
      normalizeAngle(
        current_yaw_ +
        manual_angular_z_ * dt);

    const double cos_yaw =
      std::cos(current_yaw_);

    const double sin_yaw =
      std::sin(current_yaw_);

    /*
     * cmd_vel 使用人物自身坐标：
     *
     * linear.x > 0：向人物正前方运动
     * linear.y > 0：向人物左侧运动
     * angular.z > 0：逆时针旋转
     */
    const double world_velocity_x =
      manual_linear_x_ * cos_yaw -
      manual_linear_y_ * sin_yaw;

    const double world_velocity_y =
      manual_linear_x_ * sin_yaw +
      manual_linear_y_ * cos_yaw;

    current_x_ +=
      world_velocity_x * dt;

    current_y_ +=
      world_velocity_y * dt;

    return true;
  }

  void selectNearestWaypoint()
  {
    if (waypoints_.empty()) {
      target_waypoint_index_ = 0;
      return;
    }

    double minimum_distance =
      std::numeric_limits<double>::max();

    std::size_t nearest_index = 0;

    for (std::size_t index = 0;
      index < waypoints_.size();
      ++index)
    {
      const double dx =
        waypoints_[index].x - current_x_;

      const double dy =
        waypoints_[index].y - current_y_;

      const double distance =
        std::hypot(dx, dy);

      if (distance < minimum_distance) {
        minimum_distance = distance;
        nearest_index = index;
      }
    }

    target_waypoint_index_ = nearest_index;

    /*
     * 如果人物正好已经位于最近 waypoint，
     * 则选择下一个 waypoint，避免 AUTO 启动后停顿一个周期。
     */
    if (minimum_distance <= waypoint_tolerance_) {
      if (nearest_index + 1 < waypoints_.size()) {
        target_waypoint_index_ = nearest_index + 1;
      } else if (loop_route_) {
        target_waypoint_index_ = 0;
      }
    }
  }

  void sendPoseRequest()
{
  if (request_in_progress_) {
    return;
  }

  if (!client_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      3000,
      "Service '%s' is not ready",
      service_name_.c_str());

    return;
  }

  auto request =
    std::make_shared<SetFreeBodyPoses::Request>();

  request->body_names.push_back(body_name_);

  geometry_msgs::msg::Pose pose;

  pose.position.x = current_x_;
  pose.position.y = current_y_;
  pose.position.z = person_z_;

  /*
   * geometry_msgs::msg::Quaternion 的字段顺序：
   * x, y, z, w
   *
   * 这里只设置绕 Z 轴的 yaw。
   */
  const double output_yaw =
  normalizeAngle(
    current_yaw_ + model_yaw_offset_);
  
  pose.orientation.x = 0.0;
  pose.orientation.y = 0.0;
  pose.orientation.z =
    std::sin(current_yaw_ * 0.5);
  pose.orientation.w =
    std::cos(current_yaw_ * 0.5);

  request->poses.push_back(pose);

  request_in_progress_ = true;

  client_->async_send_request(
    request,
    [this](
      rclcpp::Client<SetFreeBodyPoses>::SharedFuture future)
    {
      request_in_progress_ = false;

      try {
        const auto response = future.get();

        if (!response->success) {
          RCLCPP_ERROR(
            this->get_logger(),
            "Failed to move body '%s': %s",
            body_name_.c_str(),
            response->message.c_str());

          return;
        }

        RCLCPP_DEBUG(
          this->get_logger(),
          "Person pose updated: "
          "mode=%s, x=%.3f, y=%.3f, z=%.3f, yaw=%.3f",
          controlModeToString(control_mode_).c_str(),
          current_x_,
          current_y_,
          person_z_,
          current_yaw_);
      } catch (const std::exception & exception) {
        RCLCPP_ERROR(
          this->get_logger(),
          "Set free body pose service exception: %s",
          exception.what());
      }
    });
}
  std::string body_name_;
  std::string service_name_;
  std::string control_mode_topic_;
  std::string cmd_vel_topic_;
  std::string initial_mode_;

  double update_rate_hz_{20.0};

  double linear_speed_{0.1};
  double angular_speed_{1.0};
  double model_yaw_offset_{1.5707963267948966};


  double waypoint_tolerance_{0.08};
  double person_z_{0.0};

  double manual_command_timeout_{0.5};

  double maximum_manual_linear_speed_{0.1};
  double maximum_manual_angular_speed_{1.5};

  bool loop_route_{true};
  bool route_finished_{false};
  bool request_in_progress_{false};
  bool pending_pose_update_{true};

  ControlMode control_mode_{ControlMode::STOP};

  double current_x_{2.0};
  double current_y_{5.0};
  double current_yaw_{0.0};

  double manual_linear_x_{0.0};
  double manual_linear_y_{0.0};
  double manual_angular_z_{0.0};

  std::size_t target_waypoint_index_{1};

  std::vector<Waypoint> waypoints_;

  rclcpp::Time last_update_time_;
  rclcpp::Time last_manual_command_time_;

  rclcpp::Client<SetFreeBodyPoses>::SharedPtr client_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr
    control_mode_subscription_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr
    cmd_vel_subscription_;

  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node =
    std::make_shared<FollowMePeopleController>();

  rclcpp::spin(node);

  rclcpp::shutdown();

  return 0;
}
