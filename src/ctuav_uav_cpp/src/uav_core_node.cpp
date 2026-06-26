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

#include "ctuav_link_interfaces/msg/link_gps.hpp"
#include "ctuav_link_interfaces/msg/link_status.hpp"
#include "ctuav_link_interfaces/srv/set_link_status.hpp"

namespace
{
float nanFloat()
{
  return std::numeric_limits<float>::quiet_NaN();
}
}  // namespace

class UavCoreNode : public rclcpp::Node
{
public:
  using VehicleGlobalPosition = px4_msgs::msg::VehicleGlobalPosition;
  using VehicleLocalPosition = px4_msgs::msg::VehicleLocalPosition;
  using InputRc = px4_msgs::msg::InputRc;

  using LinkGps = ctuav_link_interfaces::msg::LinkGps;
  using LinkStatus = ctuav_link_interfaces::msg::LinkStatus;
  using SetLinkStatus = ctuav_link_interfaces::srv::SetLinkStatus;

  UavCoreNode()
  : Node("uav_core_node")
  {
    uav_id_ = this->declare_parameter<std::string>("uav_id", "uav_01");
    dock_id_ = this->declare_parameter<std::string>("dock_id", "dock_01");

    gps_topic_ = this->declare_parameter<std::string>("gps_topic", "/uav/uav_01/gps");
    status_topic_ = this->declare_parameter<std::string>("status_topic", "/uav/uav_01/status");

    dock_gps_topic_ = this->declare_parameter<std::string>("dock_gps_topic", "/dock/dock_01/gps");
    dock_status_topic_ = this->declare_parameter<std::string>("dock_status_topic", "/dock/dock_01/status");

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

    gps_pub_ = this->create_publisher<LinkGps>(gps_topic_, rclcpp::SensorDataQoS());
    status_pub_ = this->create_publisher<LinkStatus>(status_topic_, 10);

    px4_global_sub_ = this->create_subscription<VehicleGlobalPosition>(
      px4_global_position_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&UavCoreNode::onVehicleGlobalPosition, this, std::placeholders::_1));

    px4_local_sub_ = this->create_subscription<VehicleLocalPosition>(
      px4_local_position_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&UavCoreNode::onVehicleLocalPosition, this, std::placeholders::_1));

    px4_rc_sub_ = this->create_subscription<InputRc>(
      px4_input_rc_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&UavCoreNode::onInputRc, this, std::placeholders::_1));

    dock_gps_sub_ = this->create_subscription<LinkGps>(
      dock_gps_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&UavCoreNode::onDockGps, this, std::placeholders::_1));

    dock_status_sub_ = this->create_subscription<LinkStatus>(
      dock_status_topic_,
      10,
      std::bind(&UavCoreNode::onDockStatus, this, std::placeholders::_1));

    set_status_srv_ = this->create_service<SetLinkStatus>(
      "/uav/" + uav_id_ + "/set_status",
      std::bind(
        &UavCoreNode::onSetStatus,
        this,
        std::placeholders::_1,
        std::placeholders::_2));

    status_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(status_period_s_ * 1000.0)),
      std::bind(&UavCoreNode::publishStatus, this));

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

  std::string px4_global_position_topic_;
  std::string px4_local_position_topic_;
  std::string px4_input_rc_topic_;

  double status_period_s_{1.0};
  double gps_timeout_s_{3.0};
  double peer_timeout_s_{3.0};

  bool wanna_takeoff_rc_enabled_{true};
  int wanna_takeoff_channel_index_{6};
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
    px4_global_seen_ = true;
    last_px4_global_rx_time_ = this->now();

    px4_global_ok_ = msg->lat_lon_valid && msg->alt_valid && !msg->dead_reckoning;

    if (!px4_global_ok_) {
      return;
    }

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

    out.velocity_valid = velocity_valid_;
    out.vel_n_m_s = velocity_valid_ ? vel_n_m_s_ : nanFloat();
    out.vel_e_m_s = velocity_valid_ ? vel_e_m_s_ : nanFloat();
    out.vel_d_m_s = velocity_valid_ ? vel_d_m_s_ : nanFloat();
    out.climb_m_s = velocity_valid_ ? -vel_d_m_s_ : nanFloat();

    out.heading_valid = false;
    out.heading_deg = nanFloat();

    out.eph_m = msg->eph;
    out.epv_m = msg->epv;
    out.reason = velocity_valid_ ? "px4_global_with_local_velocity" : "px4_global_no_velocity";

    gps_pub_->publish(out);
  }

  void onVehicleLocalPosition(const VehicleLocalPosition::SharedPtr msg)
  {
    velocity_seen_ = true;
    velocity_valid_ = msg->v_xy_valid && msg->v_z_valid;

    if (!velocity_valid_) {
      vel_n_m_s_ = nanFloat();
      vel_e_m_s_ = nanFloat();
      vel_d_m_s_ = nanFloat();
      return;
    }

    vel_n_m_s_ = msg->vx;
    vel_e_m_s_ = msg->vy;
    vel_d_m_s_ = msg->vz;
  }

  void onInputRc(const InputRc::SharedPtr msg)
  {
    if (!wanna_takeoff_rc_enabled_) {
      return;
    }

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
      wanna_takeoff_rc_active_ = false;
      return;
    }

    const uint16_t pwm = msg->values[static_cast<size_t>(wanna_takeoff_channel_index_)];
    wanna_takeoff_rc_active_ = pwm >= static_cast<uint16_t>(wanna_takeoff_pwm_threshold_);
  }

  void onDockGps(const LinkGps::SharedPtr msg)
  {
    if (msg->self_id != dock_id_) {
      return;
    }

    dock_gps_seen_ = true;
    dock_gps_ok_ = msg->gps_ok && msg->fix_type >= LinkGps::FIX_2D;
    last_dock_gps_rx_time_ = this->now();

    // TODO:
    // Nếu muốn module preland dùng trực tiếp, tạo node bridge riêng:
    // /dock/dock_01/gps -> /target/gps hoặc target custom message.
  }

  void onDockStatus(const LinkStatus::SharedPtr msg)
  {
    if (msg->self_id != dock_id_) {
      return;
    }

    dock_status_seen_ = true;
    dock_status_ok_ = msg->online;
    last_dock_status_rx_time_ = this->now();
  }

  void onSetStatus(
    const std::shared_ptr<SetLinkStatus::Request> request,
    std::shared_ptr<SetLinkStatus::Response> response)
  {
    if (
      request->status != LinkStatus::UAV_APPROACHING &&
      request->status != LinkStatus::UAV_DISARMED &&
      request->status != LinkStatus::UAV_WANNA_TAKEOFF)
    {
      response->accepted = false;
      response->reason = "invalid_uav_status";
      return;
    }

    manual_status_ = request->status;
    status_ = request->status;
    reason_ = request->reason.empty() ? "set_status" : request->reason;

    response->accepted = true;
    response->reason = "accepted";
  }

  bool px4GlobalFresh() const
  {
    if (!px4_global_seen_) {
      return false;
    }
    return (this->now() - last_px4_global_rx_time_).seconds() <= gps_timeout_s_;
  }

  bool dockGpsFresh() const
  {
    if (!dock_gps_seen_) {
      return false;
    }
    return (this->now() - last_dock_gps_rx_time_).seconds() <= peer_timeout_s_;
  }

  bool dockStatusFresh() const
  {
    if (!dock_status_seen_) {
      return false;
    }
    return (this->now() - last_dock_status_rx_time_).seconds() <= peer_timeout_s_;
  }

  void publishStatus()
  {
    if (wanna_takeoff_rc_active_) {
      status_ = LinkStatus::UAV_WANNA_TAKEOFF;
      reason_ = "rc_wanna_takeoff";
    } else {
      status_ = manual_status_;
      if (reason_ == "rc_wanna_takeoff") {
        reason_ = "manual_status";
      }
    }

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

    status_pub_->publish(msg);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<UavCoreNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
