#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/int16.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>

#include "fcu_server_connection.h"

class FcuServer001 : public rclcpp::Node
{
public:
  FcuServer001()
  : Node("fcu_server_001"),
    connection_(server_port(), heartbeat_timeout())
  {
    mission_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("~/mission_001", 100);
    command_pub_ = create_publisher<std_msgs::msg::Int16>("~/command", 100);
    origin_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>(
      "/fcu_bridge_001/gnss_origin", 100);
    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/goal_001", 100);
    command_sub_ = create_subscription<std_msgs::msg::Int16>(
      "~/command", 100,
      std::bind(&FcuServer001::on_command, this, std::placeholders::_1));
    const auto telemetry_qos = rclcpp::QoS(100).best_effort();
    battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
      "/fcu_bridge_001/battery_state", telemetry_qos,
      std::bind(&FcuServer001::on_battery, this, std::placeholders::_1));
    odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "~/odom_global_001", telemetry_qos,
      std::bind(&FcuServer001::on_odometry, this, std::placeholders::_1));
    gnss_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      "/gnss_global_001", telemetry_qos,
      std::bind(&FcuServer001::on_gnss, this, std::placeholders::_1));
    poll_timer_ = create_wall_timer(std::chrono::milliseconds(5), [this]() {
      const bool was_connected = connection_.connected();
      connection_.poll([this](const mavlink_message_t & message) {on_message(message);});
      if (!was_connected && connection_.connected()) {
        RCLCPP_INFO(get_logger(), "Remote client connected");
        send_heartbeat();
      }
      const auto reason = connection_.take_disconnect_reason();
      if (!reason.empty()) {
        have_requested_origin_ = false;
        RCLCPP_WARN(get_logger(), "%s", reason.c_str());
      }
    });
    heartbeat_timer_ = create_wall_timer(
      std::chrono::seconds(1), std::bind(&FcuServer001::send_heartbeat, this));
    RCLCPP_INFO(get_logger(), "MAVLink TCP server listening on 0.0.0.0:%d", connection_.port());
  }

private:
  int server_port()
  {
    const int port = declare_parameter<int>("DRONE_PORT", 10001);
    if (port < 1 || port > 65535) {
      throw std::invalid_argument("DRONE_PORT must be between 1 and 65535");
    }
    return port;
  }

  double heartbeat_timeout()
  {
    const double timeout = declare_parameter<double>("HEARTBEAT_TIMEOUT", 5.0);
    if (!std::isfinite(timeout) || timeout <= 0.0 || timeout > 3600.0) {
      throw std::invalid_argument("HEARTBEAT_TIMEOUT must be in (0, 3600] seconds");
    }
    return timeout;
  }

  void publish_command(int16_t value)
  {
    std_msgs::msg::Int16 command;
    command.data = value;
    command_pub_->publish(command);
  }

  void on_message(const mavlink_message_t & message)
  {
    switch (message.msgid) {
      case MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED: {
        mavlink_set_position_target_local_ned_t target{};
        mavlink_msg_set_position_target_local_ned_decode(&message, &target);
        if (target.coordinate_frame == MAV_FRAME_MISSION) {
          geometry_msgs::msg::PoseStamped goal;
          goal.header.frame_id = "map";
          goal.header.stamp = now();
          goal.pose.position.x = target.x;
          goal.pose.position.y = -target.y;
          goal.pose.position.z = target.z;
          goal.pose.orientation.w = 1.0;
          goal_pub_->publish(goal);
        } else {
          std_msgs::msg::Float32MultiArray mission;
          mission.layout.dim.resize(1);
          mission.layout.dim[0].label = "mission_001";
          mission.layout.dim[0].size = 11;
          mission.layout.dim[0].stride = 1;
          mission.data = {target.yaw, target.yaw_rate, target.x, target.y, target.z,
            target.vx, target.vy, target.vz, target.afx, target.afy, target.afz};
          mission_pub_->publish(mission);
          publish_command(102);
        }
        break;
      }
      case MAVLINK_MSG_ID_SET_GPS_GLOBAL_ORIGIN: {
        mavlink_msg_set_gps_global_origin_decode(&message, &requested_origin_);
        have_requested_origin_ = true;
        sensor_msgs::msg::NavSatFix origin;
        origin.header.stamp = now();
        origin.header.frame_id = "gnss_global";
        origin.latitude = requested_origin_.latitude * 1e-7;
        origin.longitude = requested_origin_.longitude * 1e-7;
        // Legacy FCU protocol uses centimetres here, not standard MAVLink millimetres.
        origin.altitude = requested_origin_.altitude * 1e-2;
        origin_pub_->publish(origin);
        break;
      }
      case MAVLINK_MSG_ID_COMMAND_LONG: {
        mavlink_command_long_t command{};
        mavlink_msg_command_long_decode(&message, &command);
        if (command.command == MAV_CMD_NAV_TAKEOFF) {publish_command(3);}
        if (command.command == MAV_CMD_NAV_LAND) {publish_command(4);}
        if (command.command == MAV_CMD_DO_FOLLOW) {
          if (command.param1 == 1.0f) {publish_command(1011);}
          if (command.param1 == 2.0f) {publish_command(1012);}
          if (command.param1 == 3.0f) {publish_command(1013);}
          if (command.param1 == 5.0f) {publish_command(1005);}
        }
        break;
      }
      case MAVLINK_MSG_ID_SET_MODE: {
        mavlink_set_mode_t mode{};
        mavlink_msg_set_mode_decode(&message, &mode);
        if (mode.base_mode == MAV_MODE_AUTO_ARMED) {publish_command(1);}
        if (mode.base_mode == MAV_MODE_AUTO_DISARMED) {publish_command(2);}
        break;
      }
      default:
        break;
    }
  }

  void on_command(const std_msgs::msg::Int16::SharedPtr command)
  {
    if (command->data == 2001) {armed_ = false;}
    if (command->data == 2002) {armed_ = true;}
    if (command->data == 2003 && have_requested_origin_) {
      mavlink_message_t message{};
      mavlink_msg_set_gps_global_origin_encode(
        kSystemId, kComponentId, &message, &requested_origin_);
      connection_.enqueue(message);
    }
  }

  void send_heartbeat()
  {
    if (!connection_.connected()) {return;}
    mavlink_heartbeat_t heartbeat{};
    heartbeat.type = MAV_TYPE_QUADROTOR;
    heartbeat.autopilot = MAV_AUTOPILOT_GENERIC;
    heartbeat.base_mode = armed_ ? MAV_MODE_FLAG_SAFETY_ARMED : 0;
    heartbeat.system_status = MAV_STATE_ACTIVE;
    mavlink_message_t message{};
    mavlink_msg_heartbeat_encode(kSystemId, kComponentId, &message, &heartbeat);
    connection_.enqueue(message);
  }

  void on_gnss(const sensor_msgs::msg::NavSatFix::SharedPtr gnss)
  {
    if (!connection_.ready()) {return;}
    if (!std::isfinite(gnss->latitude) || std::abs(gnss->latitude) > 90.0 ||
      !std::isfinite(gnss->longitude) || std::abs(gnss->longitude) > 180.0 ||
      !std::isfinite(gnss->altitude) || gnss->altitude * 1e3 < INT32_MIN ||
      gnss->altitude * 1e3 > INT32_MAX)
    {
      return;
    }
    mavlink_global_position_int_t position{};
    position.lat = static_cast<int32_t>(gnss->latitude * 1e7);
    position.lon = static_cast<int32_t>(gnss->longitude * 1e7);
    position.alt = static_cast<int32_t>(gnss->altitude * 1e3);
    position.hdg = gnss->status.service;  // FCU packs GNSS status into this field.
    mavlink_message_t message{};
    mavlink_msg_global_position_int_encode(kSystemId, kComponentId, &message, &position);
    connection_.enqueue(message);
  }

  void on_battery(const sensor_msgs::msg::BatteryState::SharedPtr battery)
  {
    if (!connection_.ready()) {return;}
    mavlink_battery_status_t status{};
    status.temperature = INT16_MAX;
    for (size_t i = 0; i < MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_LEN; ++i) {
      status.voltages[i] = UINT16_MAX;
    }
    // Keep the legacy client's voltages[1] convention (pack voltage, mV).
    status.voltages[1] = std::isfinite(battery->voltage) ?
      static_cast<uint16_t>(std::max(0.0f, std::min(65534.0f, battery->voltage * 1000))) :
      UINT16_MAX;
    status.current_battery = std::isfinite(battery->current) ?
      static_cast<int16_t>(std::max(-32768.0f, std::min(32767.0f, battery->current * 100))) : -1;
    status.current_consumed = -1;
    status.energy_consumed = -1;
    status.battery_remaining = -1;
    mavlink_message_t message{};
    mavlink_msg_battery_status_encode(kSystemId, kComponentId, &message, &status);
    connection_.enqueue(message);
  }

  void on_odometry(const nav_msgs::msg::Odometry::SharedPtr odometry)
  {
    if (!connection_.ready()) {return;}
    const auto & pose = odometry->pose.pose;
    float quaternion[4] = {static_cast<float>(pose.orientation.w),
      static_cast<float>(pose.orientation.x), static_cast<float>(pose.orientation.y),
      static_cast<float>(pose.orientation.z)};
    mavlink_global_vision_position_estimate_t position{};
    float roll, pitch, yaw;
    mavlink_quaternion_to_euler(quaternion, &roll, &pitch, &yaw);
    position.roll = roll;
    position.pitch = -pitch;
    position.yaw = -yaw;
    position.x = static_cast<float>(pose.position.x * 100);
    position.y = static_cast<float>(-pose.position.y * 100);
    position.z = static_cast<float>(pose.position.z * 100);
    position.usec = static_cast<uint64_t>(now().nanoseconds() / 1000);
    mavlink_message_t message{};
    mavlink_msg_global_vision_position_estimate_encode(kSystemId, kComponentId, &message, &position);
    connection_.enqueue(message);
  }

  static constexpr uint8_t kSystemId = 254;
  static constexpr uint8_t kComponentId = MAV_COMP_ID_MISSIONPLANNER;
  FcuServerConnection connection_;
  bool armed_ = false;
  bool have_requested_origin_ = false;
  mavlink_set_gps_global_origin_t requested_origin_{};
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr mission_pub_;
  rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr command_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr origin_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Subscription<std_msgs::msg::Int16>::SharedPtr command_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_sub_;
  rclcpp::TimerBase::SharedPtr poll_timer_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<FcuServer001>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("fcu_server_001"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
