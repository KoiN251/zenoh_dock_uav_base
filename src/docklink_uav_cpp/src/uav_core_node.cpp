#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "px4_msgs/msg/vehicle_global_position.hpp"
#include "px4_msgs/msg/vehicle_local_position.hpp"
#include "px4_msgs/msg/input_rc.hpp"

#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"

#include "docklink_interfaces/msg/link_gps.hpp"
#include "docklink_interfaces/msg/link_status.hpp"
#include "docklink_interfaces/srv/set_link_status.hpp"

namespace
{
float nanFloat()
{
  // NaN value used when a float field has no valid data.
  return std::numeric_limits<float>::quiet_NaN();
}
}  // namespace

class UavCoreNode : public rclcpp::Node
{
public:
  using VehicleGlobalPosition = px4_msgs::msg::VehicleGlobalPosition;
  using VehicleLocalPosition = px4_msgs::msg::VehicleLocalPosition;
  using InputRc = px4_msgs::msg::InputRc;

  using LinkGps = docklink_interfaces::msg::LinkGps;
  using LinkStatus = docklink_interfaces::msg::LinkStatus;
  using SetLinkStatus = docklink_interfaces::srv::SetLinkStatus;
  using NavSatFix = sensor_msgs::msg::NavSatFix;
  using NavSatStatus = sensor_msgs::msg::NavSatStatus;

  UavCoreNode()
  : Node("uav_core_node")
  {
    // Read configuration from YAML/launch. The following values are defaults.
    uav_id_ = this->declare_parameter<std::string>("uav_id", "uav_01");
    dock_id_ = this->declare_parameter<std::string>("dock_id", "dock_01");

    gps_topic_ = this->declare_parameter<std::string>("gps_topic", "/uav/uav_01/gps");
    status_topic_ = this->declare_parameter<std::string>("status_topic", "/uav/uav_01/status");

    dock_gps_topic_ = this->declare_parameter<std::string>("dock_gps_topic", "/dock/dock_01/gps");
    dock_status_topic_ = this->declare_parameter<std::string>("dock_status_topic", "/dock/dock_01/status");
    target_gps_topic_ = this->declare_parameter<std::string>("target_gps_topic", "/target/gps");

    status_period_s_ = this->declare_parameter<double>("status_period_s", 1.0);
    gps_timeout_s_ = this->declare_parameter<double>("gps_timeout_s", 3.0);
    peer_timeout_s_ = this->declare_parameter<double>("peer_timeout_s", 3.0);

    px4_global_position_topic_ =
      this->declare_parameter<std::string>("px4_global_position_topic", "/fmu/out/vehicle_global_position");

    px4_local_position_topic_ =
      this->declare_parameter<std::string>("px4_local_position_topic", "/fmu/out/vehicle_local_position_v1");

    px4_input_rc_topic_ =
      this->declare_parameter<std::string>("px4_input_rc_topic", "/fmu/out/input_rc");

    wanna_takeoff_rc_enabled_ =
      this->declare_parameter<bool>("wanna_takeoff_rc_enabled", true);

    wanna_takeoff_channel_index_ =
      this->declare_parameter<int>("wanna_takeoff_channel_index", 6);

    wanna_takeoff_pwm_threshold_ =
      this->declare_parameter<int>("wanna_takeoff_pwm_threshold", 1700);

    wanna_takeoff_require_rc_ok_ =
      this->declare_parameter<bool>("wanna_takeoff_require_rc_ok", true);

    // Main UAV publishers: standardized DockLink GPS and UAV status.
    gps_pub_ = this->create_publisher<LinkGps>(gps_topic_, rclcpp::SensorDataQoS());
    status_pub_ = this->create_publisher<LinkStatus>(status_topic_, 10);
    // Convert Dock GPS to NavSatFix for other workspaces/modules.
    target_gps_pub_ = this->create_publisher<NavSatFix>(target_gps_topic_, 10);

    // Receive global position from PX4 and publish /uav/uav_01/gps.
    px4_global_sub_ = this->create_subscription<VehicleGlobalPosition>(
      px4_global_position_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&UavCoreNode::onVehicleGlobalPosition, this, std::placeholders::_1));

    // Receive local velocity from PX4 and combine it with global position.
    px4_local_sub_ = this->create_subscription<VehicleLocalPosition>(
      px4_local_position_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&UavCoreNode::onVehicleLocalPosition, this, std::placeholders::_1));

    // Receive PX4 RC input to detect WANNA_TAKEOFF.
    px4_rc_sub_ = this->create_subscription<InputRc>(
      px4_input_rc_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&UavCoreNode::onInputRc, this, std::placeholders::_1));

    // Track Dock GPS and status to report peer_seen/peer_gps_ok.
    dock_gps_sub_ = this->create_subscription<LinkGps>(
      dock_gps_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&UavCoreNode::onDockGps, this, std::placeholders::_1));

    dock_status_sub_ = this->create_subscription<LinkStatus>(
      dock_status_topic_,
      10,
      std::bind(&UavCoreNode::onDockStatus, this, std::placeholders::_1));

    // Local service for other modules to set the UAV status.
    set_status_srv_ = this->create_service<SetLinkStatus>(
      "/uav/" + uav_id_ + "/set_status",
      std::bind(
        &UavCoreNode::onSetStatus,
        this,
        std::placeholders::_1,
        std::placeholders::_2));

    // Publish status periodically according to status_period_s.
    status_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(status_period_s_ * 1000.0)),
      std::bind(&UavCoreNode::publishStatus, this));

    // Default status when the node boots.
    status_ = LinkStatus::UAV_DISARMED;
    reason_ = "boot_disarmed";

    RCLCPP_INFO(
      this->get_logger(),
      "UavCoreNode started uav_id=%s dock_id=%s",
      uav_id_.c_str(),
      dock_id_.c_str());
  }

private:
  std::string uav_id_;
  std::string dock_id_;

  std::string gps_topic_;
  std::string status_topic_;
  std::string dock_gps_topic_;
  std::string dock_status_topic_;
  std::string target_gps_topic_;

  std::string px4_global_position_topic_;
  std::string px4_local_position_topic_;
  std::string px4_input_rc_topic_;

  double status_period_s_{1.0};
  double gps_timeout_s_{3.0};
  double peer_timeout_s_{3.0};

  bool wanna_takeoff_rc_enabled_{true};
  int wanna_takeoff_channel_index_{8};
  int wanna_takeoff_pwm_threshold_{1700};
  bool wanna_takeoff_require_rc_ok_{true};

  uint32_t gps_seq_{0};
  uint32_t status_seq_{0};

  uint8_t status_{LinkStatus::UAV_DISARMED};
  uint8_t manual_status_{LinkStatus::UAV_DISARMED};
  std::string reason_{"boot_disarmed"};

  bool px4_global_seen_{false};
  bool px4_global_ok_{false};
  rclcpp::Time last_px4_global_rx_time_;

  bool velocity_seen_{false};
  bool velocity_valid_{false};
  float vel_n_m_s_{nanFloat()};
  float vel_e_m_s_{nanFloat()};
  float vel_d_m_s_{nanFloat()};

  bool dock_gps_seen_{false};
  bool dock_gps_ok_{false};
  rclcpp::Time last_dock_gps_rx_time_;

  bool dock_status_seen_{false};
  bool dock_status_ok_{false};
  rclcpp::Time last_dock_status_rx_time_;

  bool wanna_takeoff_rc_active_{false};

  rclcpp::Publisher<LinkGps>::SharedPtr gps_pub_;
  rclcpp::Publisher<LinkStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<NavSatFix>::SharedPtr target_gps_pub_;

  rclcpp::Subscription<VehicleGlobalPosition>::SharedPtr px4_global_sub_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr px4_local_sub_;
  rclcpp::Subscription<InputRc>::SharedPtr px4_rc_sub_;

  rclcpp::Subscription<LinkGps>::SharedPtr dock_gps_sub_;
  rclcpp::Subscription<LinkStatus>::SharedPtr dock_status_sub_;

  rclcpp::Service<SetLinkStatus>::SharedPtr set_status_srv_;
  rclcpp::TimerBase::SharedPtr status_timer_;

private:
  void onVehicleGlobalPosition(const VehicleGlobalPosition::SharedPtr msg)
  {
    // Mark global position as received and update its timestamp for freshness checks.
    px4_global_seen_ = true;
    last_px4_global_rx_time_ = this->now();

    // Use GPS only when PX4 reports valid lat/lon and altitude without dead reckoning.
    px4_global_ok_ = msg->lat_lon_valid && msg->alt_valid && !msg->dead_reckoning;

    if (!px4_global_ok_) {
      return;
    }

    // Convert PX4 global position into the shared DockLink GPS message.
    LinkGps out;
    out.interface_version = LinkGps::INTERFACE_VERSION;
    out.self_id = uav_id_;
    out.frame_id = "wgs84";
    out.source = "px4_vehicle_global_position";
    out.stamp = this->now();
    out.seq = gps_seq_++;
    out.gps_ok = true;
    out.fix_type = LinkGps::FIX_3D;

    out.latitude_deg = msg->lat;
    out.longitude_deg = msg->lon;
    out.altitude_amsl_m = static_cast<double>(msg->alt);

    // Use the most recent valid VehicleLocalPosition velocity.
    out.velocity_valid = velocity_valid_;
    out.vel_n_m_s = velocity_valid_ ? vel_n_m_s_ : nanFloat();
    out.vel_e_m_s = velocity_valid_ ? vel_e_m_s_ : nanFloat();
    out.vel_d_m_s = velocity_valid_ ? vel_d_m_s_ : nanFloat();
    // NED uses positive Down, so upward climb = -vel_d.
    out.climb_m_s = velocity_valid_ ? -vel_d_m_s_ : nanFloat();

    // This MVP does not currently read heading from PX4.
    out.heading_valid = false;
    out.heading_deg = nanFloat();

    // PX4 provides horizontal/vertical accuracy values eph/epv.
    out.eph_m = msg->eph;
    out.epv_m = msg->epv;
    out.reason = velocity_valid_ ? "px4_global_with_local_velocity" : "px4_global_no_velocity";

    // Publish UAV GPS on the configured topic, defaulting to /uav/uav_01/gps.
    gps_pub_->publish(out);
  }

  void onVehicleLocalPosition(const VehicleLocalPosition::SharedPtr msg)
  {
    // This callback stores the latest velocity; GPS is published by onVehicleGlobalPosition().
    velocity_seen_ = true;
    velocity_valid_ = msg->v_xy_valid && msg->v_z_valid;

    // Reset velocity fields to NaN when PX4 reports invalid velocity.
    if (!velocity_valid_) {
      vel_n_m_s_ = nanFloat();
      vel_e_m_s_ = nanFloat();
      vel_d_m_s_ = nanFloat();
      return;
    }

    // PX4 local velocity uses the NED frame: vx North, vy East, vz Down.
    vel_n_m_s_ = msg->vx;
    vel_e_m_s_ = msg->vy;
    vel_d_m_s_ = msg->vz;
  }

  // void onInputRc(const InputRc::SharedPtr msg)
  // {
  //   // Ignore all RC input when RC wanna takeoff detection is disabled.
  //   if (!wanna_takeoff_rc_enabled_) {
  //     return;
  //   }

  //   // RC must not be lost or in failsafe when required by configuration.
  //   const bool rc_ok = !msg->rc_lost && !msg->rc_failsafe;

  //   if (wanna_takeoff_require_rc_ok_ && !rc_ok) {
  //     wanna_takeoff_rc_active_ = false;
  //     return;
  //   }

  //   // Check that channel_index is within the PX4 InputRc values array.
  //   if (wanna_takeoff_channel_index_ < 0 ||
  //     wanna_takeoff_channel_index_ >= static_cast<int>(msg->values.size()))
  //   {
  //     wanna_takeoff_rc_active_ = false;
  //     return;
  //   }

  //   // channel_count indicates how many RC channels contain data.
  //   if (wanna_takeoff_channel_index_ >= static_cast<int>(msg->channel_count)) {
  //     wanna_takeoff_rc_active_ = false;
  //     return;
  //   }

  //   // The UAV requests takeoff when the configured channel exceeds the threshold.
  //   const uint16_t pwm = msg->values[static_cast<size_t>(wanna_takeoff_channel_index_)];
  //   wanna_takeoff_rc_active_ = pwm >= static_cast<uint16_t>(wanna_takeoff_pwm_threshold_);
  // }
  void onInputRc(const InputRc::SharedPtr msg)
  {
    if (!wanna_takeoff_rc_enabled_) {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "InputRc received but wanna_takeoff_rc_enabled=false");
      return;
    }

    // RCLCPP_INFO_THROTTLE(
    //   this->get_logger(), *this->get_clock(), 1000,
    //   "InputRc rx: lost=%d failsafe=%d channel_count=%u input_source=%u ch_index=%d ch1=%u ch2=%u ch3=%u ch4=%u ch5=%u ch6=%u ch7=%u",
    //   msg->rc_lost,
    //   msg->rc_failsafe,
    //   static_cast<unsigned>(msg->channel_count),
    //   static_cast<unsigned>(msg->input_source),
    //   wanna_takeoff_channel_index_,
    //   static_cast<unsigned>(msg->values[0]),
    //   static_cast<unsigned>(msg->values[1]),
    //   static_cast<unsigned>(msg->values[2]),
    //   static_cast<unsigned>(msg->values[3]),
    //   static_cast<unsigned>(msg->values[4]),
    //   static_cast<unsigned>(msg->values[5]),
    //   static_cast<unsigned>(msg->values[6]));

    const bool rc_ok = !msg->rc_lost && !msg->rc_failsafe;

    if (wanna_takeoff_require_rc_ok_ && !rc_ok) {
      wanna_takeoff_rc_active_ = false;
      return;
    }

    if (wanna_takeoff_channel_index_ < 0 ||
      wanna_takeoff_channel_index_ >= static_cast<int>(msg->values.size()))
    {
      wanna_takeoff_rc_active_ = false;
      return;
    }

    if (wanna_takeoff_channel_index_ >= static_cast<int>(msg->channel_count)) {
      // RCLCPP_WARN_THROTTLE(
      //   this->get_logger(), *this->get_clock(), 2000,
      //   "RC channel index %d out of real channel_count=%u. Note: CH6=index 5, CH7=index 6.",
      //   wanna_takeoff_channel_index_,
      //   static_cast<unsigned>(msg->channel_count));

      wanna_takeoff_rc_active_ = false;
      return;
    }

    const uint16_t pwm = msg->values[static_cast<size_t>(wanna_takeoff_channel_index_)];
    wanna_takeoff_rc_active_ = pwm >= static_cast<uint16_t>(wanna_takeoff_pwm_threshold_);

    // RCLCPP_INFO_THROTTLE(
    //   this->get_logger(), *this->get_clock(), 1000,
    //   "RC wanna_takeoff: index=%d pwm=%u threshold=%d active=%d",
    //   wanna_takeoff_channel_index_,
    //   static_cast<unsigned>(pwm),
    //   wanna_takeoff_pwm_threshold_,
    //   wanna_takeoff_rc_active_);
  }
  void onDockGps(const LinkGps::SharedPtr msg)
  {
    // Accept GPS only from the configured Dock.
    if (msg->self_id != dock_id_) {
      return;
    }

    // Store Dock GPS state for peer_gps_ok in the UAV status.
    dock_gps_seen_ = true;
    dock_gps_ok_ = msg->gps_ok && msg->fix_type >= LinkGps::FIX_2D;
    last_dock_gps_rx_time_ = this->now();

    // Publish Dock GPS as NavSatFix so other workspaces can subscribe to /target/gps.
    publishTargetGpsFromDock(*msg);
  }

  void publishTargetGpsFromDock(const LinkGps & gps)
  {
    NavSatFix out;
    out.header.stamp = gps.stamp;
    out.header.frame_id = gps.frame_id.empty() ? "wgs84" : gps.frame_id;

    const bool gps_ok = gps.gps_ok && gps.fix_type >= LinkGps::FIX_2D;
    out.status.status = gps_ok ? NavSatStatus::STATUS_FIX : NavSatStatus::STATUS_NO_FIX;
    out.status.service = NavSatStatus::SERVICE_GPS;

    out.latitude = gps.latitude_deg;
    out.longitude = gps.longitude_deg;
    out.altitude = gps.altitude_amsl_m;

    // This MVP does not bridge covariance; report covariance as unknown.
    out.position_covariance_type = NavSatFix::COVARIANCE_TYPE_UNKNOWN;

    target_gps_pub_->publish(out);
  }

  void onDockStatus(const LinkStatus::SharedPtr msg)
  {
    // Accept status only from the configured Dock.
    if (msg->self_id != dock_id_) {
      return;
    }

    // Store Dock online state for peer_status_ok.
    dock_status_seen_ = true;
    dock_status_ok_ = msg->online;
    last_dock_status_rx_time_ = this->now();
  }

  void onSetStatus(
    const std::shared_ptr<SetLinkStatus::Request> request,
    std::shared_ptr<SetLinkStatus::Response> response)
  {
    // This service accepts only valid UAV statuses.
    if (
      request->status != LinkStatus::UAV_APPROACHING &&
      request->status != LinkStatus::UAV_DISARMED &&
      request->status != LinkStatus::UAV_WANNA_TAKEOFF)
    {
      response->accepted = false;
      response->reason = "invalid_uav_status";
      return;
    }

    // manual_status_ is the base status; RC wanna takeoff can temporarily override it.
    manual_status_ = request->status;
    status_ = request->status;
    reason_ = request->reason.empty() ? "set_status" : request->reason;

    response->accepted = true;
    response->reason = "accepted";
  }

  bool px4GlobalFresh() const
  {
    // UAV GPS is fresh when PX4 global position was received within the timeout.
    if (!px4_global_seen_) {
      return false;
    }
    return (this->now() - last_px4_global_rx_time_).seconds() <= gps_timeout_s_;
  }

  bool dockGpsFresh() const
  {
    // Dock GPS is fresh when /dock/.../gps was received within peer_timeout_s.
    if (!dock_gps_seen_) {
      return false;
    }
    return (this->now() - last_dock_gps_rx_time_).seconds() <= peer_timeout_s_;
  }

  bool dockStatusFresh() const
  {
    // Dock status is fresh when /dock/.../status was received within peer_timeout_s.
    if (!dock_status_seen_) {
      return false;
    }
    return (this->now() - last_dock_status_rx_time_).seconds() <= peer_timeout_s_;
  }

  void publishStatus()
  {
    // Active RC input takes priority over manual status for an immediate takeoff request.
    if (wanna_takeoff_rc_active_) {
      status_ = LinkStatus::UAV_WANNA_TAKEOFF;
      reason_ = "rc_wanna_takeoff";
    } else {
      status_ = manual_status_;
      if (reason_ == "rc_wanna_takeoff") {
        reason_ = "manual_status";
      }
    }

    // Package UAV status and Dock peer health.
    LinkStatus msg;
    msg.interface_version = LinkStatus::INTERFACE_VERSION;
    msg.self_id = uav_id_;
    msg.peer_id = dock_id_;
    msg.stamp = this->now();
    msg.seq = status_seq_++;
    msg.role = LinkStatus::ROLE_UAV;
    msg.status = status_;
    msg.online = true;
    msg.gps_ok = px4GlobalFresh() && px4_global_ok_;
    msg.peer_seen = dockStatusFresh() || dockGpsFresh();
    msg.peer_gps_ok = dockGpsFresh() && dock_gps_ok_;
    msg.peer_status_ok = dockStatusFresh() && dock_status_ok_;
    msg.reason = reason_;

    // Publish status periodically, defaulting to /uav/uav_01/status.
    status_pub_->publish(msg);
  }
};

int main(int argc, char ** argv)
{
  // Standard ROS 2 C++ node lifecycle.
  rclcpp::init(argc, argv);
  auto node = std::make_shared<UavCoreNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
