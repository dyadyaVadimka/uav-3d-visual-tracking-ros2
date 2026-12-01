#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_odometry.hpp"
#include "drone_interfaces/msg/target_detection.hpp"

using namespace std::chrono_literals;

enum class FlightState {
  TAKEOFF,
  SEARCH,
  TRACKING,
  HOLD
};

class TrackerController : public rclcpp::Node {
public:
  TrackerController() : Node("tracker_controller"), state_(FlightState::TAKEOFF) {
    this->declare_parameter("takeoff_altitude", 3.5);
    this->declare_parameter("target_distance_m", 6.0);
    this->declare_parameter("kp_yaw", 0.50);
    this->declare_parameter("ki_yaw", 0.08);
    this->declare_parameter("kd_yaw", 0.06);
    this->declare_parameter("kp_dist", 0.45);
    this->declare_parameter("ki_dist", 0.12);
    this->declare_parameter("kd_dist", 0.08);
    this->declare_parameter("filter_alpha", 0.45);
    this->declare_parameter("search_yaw_rate", 0.25);
    this->declare_parameter("max_forward_speed", 2.2);
    this->declare_parameter("target_lost_timeout_sec", 4.0);

    load_parameters();

    param_cb_handle_ = this->add_on_set_parameters_callback(
        std::bind(&TrackerController::on_parameter_change, this, std::placeholders::_1));

    rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
    auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);

    pub_offboard_mode_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>(
        "/fmu/in/offboard_control_mode", 10);
    pub_trajectory_ = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
        "/fmu/in/trajectory_setpoint", 10);
    pub_command_ = this->create_publisher<px4_msgs::msg::VehicleCommand>(
        "/fmu/in/vehicle_command_v1", 10);

    sub_odometry_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
        "/fmu/out/vehicle_odometry", qos,
        std::bind(&TrackerController::odometry_callback, this, std::placeholders::_1));

    sub_detection_ = this->create_subscription<drone_interfaces::msg::TargetDetection>(
        "/perception/target_detection", 10,
        std::bind(&TrackerController::detection_callback, this, std::placeholders::_1));

    last_detection_time_ = this->now();
    timer_ = this->create_wall_timer(50ms, std::bind(&TrackerController::control_loop, this));

    RCLCPP_INFO(this->get_logger(), "3D RGB-D PID TrackerController started. Target distance: %.2f m", target_dist_);
  }

private:
  void load_parameters() {
    takeoff_alt_ = this->get_parameter("takeoff_altitude").as_double();
    target_dist_ = this->get_parameter("target_distance_m").as_double();
    kp_yaw_ = this->get_parameter("kp_yaw").as_double();
    ki_yaw_ = this->get_parameter("ki_yaw").as_double();
    kd_yaw_ = this->get_parameter("kd_yaw").as_double();
    kp_dist_ = this->get_parameter("kp_dist").as_double();
    ki_dist_ = this->get_parameter("ki_dist").as_double();
    kd_dist_ = this->get_parameter("kd_dist").as_double();
    filter_alpha_ = this->get_parameter("filter_alpha").as_double();
    search_yaw_rate_ = this->get_parameter("search_yaw_rate").as_double();
    max_fwd_speed_ = this->get_parameter("max_forward_speed").as_double();
    lost_timeout_ = this->get_parameter("target_lost_timeout_sec").as_double();
  }

  rcl_interfaces::msg::SetParametersResult on_parameter_change(
      const std::vector<rclcpp::Parameter> &params) {
    for (const auto &p : params) {
      if (p.get_name() == "target_distance_m") target_dist_ = p.as_double();
      else if (p.get_name() == "kp_yaw") kp_yaw_ = p.as_double();
      else if (p.get_name() == "ki_yaw") ki_yaw_ = p.as_double();
      else if (p.get_name() == "kd_yaw") kd_yaw_ = p.as_double();
      else if (p.get_name() == "kp_dist") kp_dist_ = p.as_double();
      else if (p.get_name() == "ki_dist") ki_dist_ = p.as_double();
      else if (p.get_name() == "kd_dist") kd_dist_ = p.as_double();
    }
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    return res;
  }

  void odometry_callback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg) {
    current_z_ = msg->position.at(2);
    float w = msg->q.at(0), x = msg->q.at(1), y = msg->q.at(2), z = msg->q.at(3);
    current_yaw_ = std::atan2(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
  }

  void detection_callback(const drone_interfaces::msg::TargetDetection::SharedPtr msg) {
    if (msg->detected) {
      last_det_ = *msg;
      last_detection_time_ = this->now();

      float meas_dist = msg->has_depth ? msg->distance_m
                                       : static_cast<float>(target_dist_);

      if (!has_valid_target_) {
        filt_err_x_ = msg->error_x;
        filt_dist_ = meas_dist;
        prev_err_yaw_ = 0.0f;
        prev_err_dist_ = 0.0f;
      } else {
        float a = static_cast<float>(filter_alpha_);
        filt_err_x_ = a * msg->error_x + (1.0f - a) * filt_err_x_;
        filt_dist_ = a * meas_dist + (1.0f - a) * filt_dist_;
      }
      has_valid_target_ = true;
    }
  }
  void publish_vehicle_command(uint16_t command, float param1 = 0.0, float param2 = 0.0) {
    px4_msgs::msg::VehicleCommand msg{};
    msg.param1 = param1;
    msg.param2 = param2;
    msg.command = command;
    msg.target_system = 1;
    msg.target_component = 1;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;
    msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    pub_command_->publish(msg);
  }

  void control_loop() {
    const float dt = 0.05f;
    uint64_t timestamp_us = this->get_clock()->now().nanoseconds() / 1000;

    px4_msgs::msg::OffboardControlMode mode_msg{};
    mode_msg.timestamp = timestamp_us;
    mode_msg.position = (state_ == FlightState::TAKEOFF);
    mode_msg.velocity = (state_ != FlightState::TAKEOFF);
    mode_msg.acceleration = false;
    mode_msg.attitude = false;
    mode_msg.body_rate = false;
    pub_offboard_mode_->publish(mode_msg);

    // В режиме TAKEOFF отправляем Offboard + Arm каждые 20 тиков (1 сек), пока дрон не оторвется от земли
    if (state_ == FlightState::TAKEOFF && offboard_counter_ >= 20 && (offboard_counter_ % 20 == 0)) {
      publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
      publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
      RCLCPP_INFO(this->get_logger(), "Requesting Offboard mode & Arming...");
    }
    offboard_counter_++;

    double time_since_det = (this->now() - last_detection_time_).seconds();
    if (has_valid_target_ && time_since_det > lost_timeout_) {
      has_valid_target_ = false;
      integral_yaw_ = 0.0f;
      if (state_ == FlightState::TRACKING) {
        state_ = FlightState::HOLD;
        RCLCPP_WARN(this->get_logger(), "Track ID:%d lost! Switching to HOLD/SEARCH.", last_det_.track_id);
      }
    }

    px4_msgs::msg::TrajectorySetpoint sp{};
    sp.timestamp = timestamp_us;

    switch (state_) {
      case FlightState::TAKEOFF: {
        sp.position = {0.0f, 0.0f, static_cast<float>(-takeoff_alt_)};
        sp.yaw = current_yaw_;

        if (std::abs(current_z_ + takeoff_alt_) < 0.35) {
          state_ = FlightState::SEARCH;
          RCLCPP_INFO(this->get_logger(), "Takeoff complete. Entering SEARCH state.");
        }
        break;
      }

      case FlightState::SEARCH: {
        integral_fwd_ *= 0.99f;
        sp.position = {NAN, NAN, NAN};
        sp.velocity = {0.0f, 0.0f, 0.0f};
        sp.yaw = NAN;
        sp.yawspeed = static_cast<float>(search_yaw_rate_);

        if (has_valid_target_) {
          state_ = FlightState::TRACKING;
          RCLCPP_INFO(this->get_logger(), "Locked ID:%d [%s] at %.2f m -> TRACKING.",
                      last_det_.track_id, last_det_.class_name.c_str(), filt_dist_);
        }
        break;
      }

      case FlightState::TRACKING: {
        float err_yaw = filt_err_x_;
        if (std::abs(err_yaw) < 0.03f) err_yaw = 0.0f;
        integral_yaw_ = std::clamp(integral_yaw_ + err_yaw * dt, -1.5f, 1.5f);
        float deriv_yaw = (err_yaw - prev_err_yaw_) / dt;
        prev_err_yaw_ = err_yaw;

        float yaw_rate = std::clamp(
            static_cast<float>(kp_yaw_ * err_yaw + ki_yaw_ * integral_yaw_ + kd_yaw_ * deriv_yaw),
            -0.65f, 0.65f);

        float fwd_speed = 0.0f;
        if (last_det_.error_y > 0.50f || (last_det_.has_depth && filt_dist_ < 2.2f)) {
          fwd_speed = -0.3f;
        } else if (std::abs(err_yaw) < 0.40f) {
          float err_dist = filt_dist_ - static_cast<float>(target_dist_);
          if (std::abs(err_dist) < 0.25f) err_dist = 0.0f;
          integral_fwd_ = std::clamp(integral_fwd_ + err_dist * dt, -4.0f, 4.0f);
          float deriv_dist = (err_dist - prev_err_dist_) / dt;
          prev_err_dist_ = err_dist;

          fwd_speed = std::clamp(
              static_cast<float>(kp_dist_ * err_dist + ki_dist_ * integral_fwd_ + kd_dist_ * deriv_dist),
              -1.0f, static_cast<float>(max_fwd_speed_));
        }

        float vx = fwd_speed * std::cos(current_yaw_);
        float vy = fwd_speed * std::sin(current_yaw_);
        float vz = static_cast<float>(1.2 * (-takeoff_alt_ - current_z_));

        sp.position = {NAN, NAN, NAN};
        sp.velocity = {vx, vy, vz};
        sp.yaw = NAN;
        sp.yawspeed = yaw_rate;
        break;
      }

      case FlightState::HOLD: {
        sp.position = {NAN, NAN, NAN};
        sp.velocity = {0.0f, 0.0f, 0.0f};
        sp.yaw = NAN;
        sp.yawspeed = 0.0f;
        state_ = FlightState::SEARCH;
        break;
      }
    }

    pub_trajectory_->publish(sp);
  }

  FlightState state_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr pub_offboard_mode_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr pub_trajectory_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr pub_command_;
  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr sub_odometry_;
  rclcpp::Subscription<drone_interfaces::msg::TargetDetection>::SharedPtr sub_detection_;

  drone_interfaces::msg::TargetDetection last_det_;
  rclcpp::Time last_detection_time_;
  bool has_valid_target_{false};
  int offboard_counter_{0};

  float current_z_{0.0f};
  float current_yaw_{0.0f};

  float filt_err_x_{0.0f};
  float filt_dist_{6.0f};
  float integral_yaw_{0.0f};
  float prev_err_yaw_{0.0f};
  float integral_fwd_{0.0f};
  float prev_err_dist_{0.0f};

  double takeoff_alt_{3.5};
  double target_dist_{6.0};
  double kp_yaw_{0.50};
  double ki_yaw_{0.08};
  double kd_yaw_{0.06};
  double kp_dist_{0.45};
  double ki_dist_{0.12};
  double kd_dist_{0.08};
  double filter_alpha_{0.45};
  double search_yaw_rate_{0.25};
  double max_fwd_speed_{2.2};
  double lost_timeout_{4.0};
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrackerController>());
  rclcpp::shutdown();
  return 0;
}