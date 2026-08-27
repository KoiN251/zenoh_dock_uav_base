#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "docklink_interfaces/msg/link_gps.hpp"
#include "docklink_interfaces/msg/link_status.hpp"
#include "docklink_interfaces/srv/set_link_status.hpp"

class DockCoreNode : public rclcpp::Node
{
public:
  using LinkGps = docklink_interfaces::msg::LinkGps;
  using LinkStatus = docklink_interfaces::msg::LinkStatus;
  using SetLinkStatus = docklink_interfaces::srv::SetLinkStatus;

  DockCoreNode()
  : Node("dock_core_node")
  {
    // Read configuration from YAML/launch. The following values are defaults.
    dock_id_ = this->declare_parameter<std::string>("dock_id", "dock_01");
    uav_id_ = this->declare_parameter<std::string>("uav_id", "uav_01");

    gps_raw_topic_ = this->declare_parameter<std::string>("gps_raw_topic", "/dock/dock_01/gps_raw");
    gps_out_topic_ = this->declare_parameter<std::string>("gps_out_topic", "/dock/dock_01/gps");
    status_topic_ = this->declare_parameter<std::string>("status_topic", "/dock/dock_01/status");

    status_period_s_ = this->declare_parameter<double>("status_period_s", 1.0);
    gps_timeout_s_ = this->declare_parameter<double>("gps_timeout_s", 3.0);
    auto_ready_from_gps_ = this->declare_parameter<bool>("auto_ready_from_gps", true);

    // Main Dock publishers: filtered GPS and Dock status.
    gps_pub_ = this->create_publisher<LinkGps>(gps_out_topic_, rclcpp::SensorDataQoS());
    status_pub_ = this->create_publisher<LinkStatus>(status_topic_, 10);

    // Receive raw GPS from dock_gpsd_bridge_node.
    gps_sub_ = this->create_subscription<LinkGps>(
      gps_raw_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&DockCoreNode::onGpsRaw, this, std::placeholders::_1));

    // Local service for other modules to set the Dock status.
    set_status_srv_ = this->create_service<SetLinkStatus>(
      "/dock/" + dock_id_ + "/set_status",
      std::bind(
        &DockCoreNode::onSetStatus,
        this,
        std::placeholders::_1,
        std::placeholders::_2));

    // Publish status periodically according to status_period_s.
    status_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(status_period_s_ * 1000.0)),
      std::bind(&DockCoreNode::publishStatus, this));

    // Default status when the node boots.
    status_ = LinkStatus::DOCK_NOT_READY;
    reason_ = "boot_not_ready";

    RCLCPP_INFO(this->get_logger(), "DockCoreNode started dock_id=%s", dock_id_.c_str());
  }

private:
  std::string dock_id_;
  std::string uav_id_;
  std::string gps_raw_topic_;
  std::string gps_out_topic_;
  std::string status_topic_;

  double status_period_s_{1.0};
  double gps_timeout_s_{3.0};
  bool auto_ready_from_gps_{true};

  uint32_t status_seq_{0};
  uint8_t status_{LinkStatus::DOCK_NOT_READY};
  std::string reason_{"boot_not_ready"};

  bool gps_seen_{false};
  bool gps_ok_{false};
  rclcpp::Time last_gps_rx_time_;

  rclcpp::Publisher<LinkGps>::SharedPtr gps_pub_;
  rclcpp::Publisher<LinkStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<LinkGps>::SharedPtr gps_sub_;
  rclcpp::Service<SetLinkStatus>::SharedPtr set_status_srv_;
  rclcpp::TimerBase::SharedPtr status_timer_;

private:
  void onGpsRaw(const LinkGps::SharedPtr msg)
  {
    // Accept raw GPS only from the configured Dock.
    if (msg->self_id != dock_id_) {
      return;
    }
    // Ignore invalid GPS or fixes below 2D.
    if (!msg->gps_ok || msg->fix_type < LinkGps::FIX_2D) {
      gps_ok_ = false;
      return;
    }

    // Store the GPS receive time so publishStatus() can check freshness.
    gps_seen_ = true;
    gps_ok_ = true;
    last_gps_rx_time_ = this->now();

    // Republish valid GPS on the main Dock GPS topic.
    gps_pub_->publish(*msg);
  }

  void onSetStatus(
    const std::shared_ptr<SetLinkStatus::Request> request,
    std::shared_ptr<SetLinkStatus::Response> response)
  {
    // This service accepts only valid Dock statuses.
    if (
      request->status != LinkStatus::DOCK_READY &&
      request->status != LinkStatus::DOCK_NOT_READY &&
      request->status != LinkStatus::DOCK_CONTACTED)
    {
      response->accepted = false;
      response->reason = "invalid_dock_status";
      return;
    }

    // Update the status manually from another module.
    status_ = request->status;
    reason_ = request->reason.empty() ? "set_status" : request->reason;

    response->accepted = true;
    response->reason = "accepted";
  }

  bool gpsFresh() const
  {
    // GPS is fresh if it has been received and the last update is within gps_timeout_s.
    if (!gps_seen_) {
      return false;
    }

    return (this->now() - last_gps_rx_time_).seconds() <= gps_timeout_s_;
  }

  void publishStatus()
  {
    // Check GPS freshness before deciding the Dock status.
    const bool fresh = gpsFresh();

    // If auto-ready is enabled: good GPS means READY; lost GPS means NOT_READY.
    // Keep DOCK_CONTACTED to avoid an automatic override during UAV contact.
    if (auto_ready_from_gps_ && status_ != LinkStatus::DOCK_CONTACTED) {
      if (fresh && gps_ok_) {
        status_ = LinkStatus::DOCK_READY;
        reason_ = "gps_ready";
      } else {
        status_ = LinkStatus::DOCK_NOT_READY;
        reason_ = "gps_not_ready";
      }
    }

    // Package Dock status for the UAV or other modules to monitor.
    LinkStatus msg;
    msg.interface_version = LinkStatus::INTERFACE_VERSION;
    msg.self_id = dock_id_;
    msg.peer_id = uav_id_;
    msg.stamp = this->now();
    msg.seq = status_seq_++;
    msg.role = LinkStatus::ROLE_DOCK;
    msg.status = status_;
    msg.online = true;
    msg.gps_ok = fresh && gps_ok_;
    // This MVP does not yet track the UAV peer status on the Dock.
    msg.peer_seen = false;
    msg.peer_gps_ok = false;
    msg.peer_status_ok = false;
    msg.reason = reason_;

    // Publish status periodically, defaulting to /dock/dock_01/status.
    status_pub_->publish(msg);
  }
};

int main(int argc, char ** argv)
{
  // Standard ROS 2 C++ node lifecycle.
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DockCoreNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
