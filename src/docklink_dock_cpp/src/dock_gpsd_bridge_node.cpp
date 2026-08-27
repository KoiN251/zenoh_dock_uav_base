#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <regex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "docklink_interfaces/msg/link_gps.hpp"

namespace
{
using LinkGps = docklink_interfaces::msg::LinkGps;

std::chrono::milliseconds ms(int value)
{
  // Helper for concise millisecond timer declarations.
  return std::chrono::milliseconds(value);
}

double nanDouble()
{
  // NaN value used when gpsd does not provide a double field.
  return std::numeric_limits<double>::quiet_NaN();
}

float nanFloat()
{
  // NaN value used when a float field is invalid or unavailable.
  return std::numeric_limits<float>::quiet_NaN();
}

bool extractNumber(const std::string & line, const std::string & key, double & value)
{
  // Find a numeric field in gpsd JSON text, for example "lat":10.762622.
  const std::regex re("\"" + key + "\"\\s*:\\s*(-?\\d+(?:\\.\\d+)?(?:[eE][+-]?\\d+)?)");
  std::smatch match;
  if (!std::regex_search(line, match, re)) {
    return false;
  }

  try {
    value = std::stod(match[1].str());
    return true;
  } catch (...) {
    return false;
  }
}

bool extractInt(const std::string & line, const std::string & key, int & value)
{
  // gpsd mode is an integer, but reuse the numeric parser and cast to int.
  double tmp = 0.0;
  if (!extractNumber(line, key, tmp)) {
    return false;
  }
  value = static_cast<int>(tmp);
  return true;
}

bool hasTpvClass(const std::string & line)
{
  // Only gpsd TPV messages contain the position/velocity data to publish.
  return line.find("\"class\":\"TPV\"") != std::string::npos ||
         line.find("\"class\": \"TPV\"") != std::string::npos;
}

}  // namespace

class DockGpsdBridgeNode : public rclcpp::Node
{
public:
  DockGpsdBridgeNode() 
  : Node("dock_gpsd_bridge_node")
  {
    // Read configuration from YAML/launch. The following values are defaults.
    dock_id_ = this->declare_parameter<std::string>("dock_id", "dock_01");
    gpsd_host_ = this->declare_parameter<std::string>("gpsd_host", "127.0.0.1");
    gpsd_port_ = this->declare_parameter<int>("gpsd_port", 2947);
    gps_raw_topic_ = this->declare_parameter<std::string>("gps_raw_topic", "/dock/dock_01/gps_raw");
    min_fix_type_ = this->declare_parameter<int>("min_fix_type", 2);
    allow_alt_hae_fallback_ = this->declare_parameter<bool>("allow_alt_hae_fallback", true);

    gps_pub_ = this->create_publisher<LinkGps>(gps_raw_topic_, rclcpp::SensorDataQoS());

    // Check the gpsd connection or read new data every 100 ms.
    timer_ = this->create_wall_timer(ms(100), std::bind(&DockGpsdBridgeNode::tick, this));

    RCLCPP_INFO(
      this->get_logger(),
      "DockGpsdBridgeNode started host=%s port=%d topic=%s",
      gpsd_host_.c_str(),
      gpsd_port_,
      gps_raw_topic_.c_str());
  }

  ~DockGpsdBridgeNode() override
  {
    // Ensure the TCP socket to gpsd is closed when the node exits.
    closeSocket();
  }

private:
  std::string dock_id_;
  std::string gpsd_host_;
  int gpsd_port_{2947};
  std::string gps_raw_topic_;
  int min_fix_type_{2};
  bool allow_alt_hae_fallback_{true};

  int sock_{-1};
  std::string rx_buffer_;
  uint32_t seq_{0};

  rclcpp::Publisher<LinkGps>::SharedPtr gps_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

private:
  void tick()
  {
    // If no valid socket exists, try to reconnect to gpsd.
    if (sock_ < 0) {
      connectGpsd();
      return;
    }

    // If connected, read the gpsd data currently available on the socket.
    readGpsd();
  }

  void connectGpsd()
  {
    // Clean up the old socket before creating a new connection.
    closeSocket();

    sock_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (sock_ < 0) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "socket() failed");
      return;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(gpsd_port_));

    // This MVP currently accepts only an IPv4 gpsd_host, such as 127.0.0.1.
    if (::inet_pton(AF_INET, gpsd_host_.c_str(), &addr.sin_addr) != 1) {
      RCLCPP_WARN(this->get_logger(), "Only IPv4 gpsd_host is supported in this MVP");
      closeSocket();
      return;
    }

    if (::connect(sock_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        3000,
        "connect gpsd failed: %s",
        std::strerror(errno));
      closeSocket();
      return;
    }

    // Use non-blocking mode so the ROS timer does not stall when gpsd has no data.
    const int flags = ::fcntl(sock_, F_GETFL, 0);
    if (flags >= 0) {
      ::fcntl(sock_, F_SETFL, flags | O_NONBLOCK);
    }

    // Enable gpsd JSON streaming mode.
    const char * watch = "?WATCH={\"enable\":true,\"json\":true};\n";
    ::send(sock_, watch, std::strlen(watch), 0);

    RCLCPP_INFO(this->get_logger(), "Connected to gpsd");
  }

  void readGpsd()
  {
    // Read chunks until the non-blocking socket reports that data is temporarily exhausted.
    char buffer[4096];

    while (true) {
      const ssize_t n = ::recv(sock_, buffer, sizeof(buffer), 0);

      if (n > 0) {
        // gpsd data may not contain a complete line, so append it to rx_buffer_.
        rx_buffer_.append(buffer, static_cast<size_t>(n));
      } else if (n == 0) {
        RCLCPP_WARN(this->get_logger(), "gpsd closed connection");
        closeSocket();
        return;
      } else {
        if (errno == EWOULDBLOCK || errno == EAGAIN) {
          break;
        }

        RCLCPP_WARN(this->get_logger(), "gpsd recv error: %s", std::strerror(errno));
        closeSocket();
        return;
      }
    }

    processLines();
  }

  void processLines()
  {
    // gpsd sends one JSON object per line, separated by '\n'.
    size_t pos = 0;
    while ((pos = rx_buffer_.find('\n')) != std::string::npos) {
      const std::string line = rx_buffer_.substr(0, pos);
      rx_buffer_.erase(0, pos + 1);

      // Parse only TPV; ignore VERSION/DEVICES/SKY/... if gpsd sends them.
      if (hasTpvClass(line)) {
        parseTpv(line);
      }
    }

    // Protect against an invalid stream without newlines growing the buffer indefinitely.
    if (rx_buffer_.size() > 16384) {
      rx_buffer_.clear();
    }
  }

  void parseTpv(const std::string & line)
  {
    // A valid TPV needs at least mode, lat, and lon.
    int mode = 0;
    double lat = nanDouble();
    double lon = nanDouble();

    if (!extractInt(line, "mode", mode)) {
      return;
    }

    // Ignore GPS fixes below the configured requirement. Mode 2 is 2D; mode 3 is 3D.
    if (mode < min_fix_type_) {
      return;
    }

    if (!extractNumber(line, "lat", lat) || !extractNumber(line, "lon", lon)) {
      return;
    }

    double alt_msl = nanDouble();
    double alt_hae = nanDouble();

    bool has_alt_msl = extractNumber(line, "altMSL", alt_msl);
    bool has_alt_hae = extractNumber(line, "altHAE", alt_hae);

    // Prefer altitude above mean sea level, falling back to HAE when enabled.
    double altitude = nanDouble();
    if (has_alt_msl) {
      altitude = alt_msl;
    } else if (allow_alt_hae_fallback_ && has_alt_hae) {
      altitude = alt_hae;
    }

    double speed = nanDouble();
    double track = nanDouble();
    double climb = nanDouble();

    const bool has_speed = extractNumber(line, "speed", speed);
    const bool has_track = extractNumber(line, "track", track);
    const bool has_climb = extractNumber(line, "climb", climb);

    // Convert gpsd data into the shared DockLink GPS message.
    LinkGps msg;
    msg.interface_version = LinkGps::INTERFACE_VERSION;
    msg.self_id = dock_id_;
    msg.frame_id = "wgs84";
    msg.source = "gpsd";
    msg.stamp = this->now();
    msg.seq = seq_++;
    msg.gps_ok = true;
    msg.fix_type = (mode >= 3) ? LinkGps::FIX_3D : LinkGps::FIX_2D;
    msg.latitude_deg = lat;
    msg.longitude_deg = lon;
    msg.altitude_amsl_m = altitude;

    msg.velocity_valid = false;
    msg.vel_n_m_s = nanFloat();
    msg.vel_e_m_s = nanFloat();
    msg.vel_d_m_s = nanFloat();
    msg.climb_m_s = nanFloat();

    // gpsd track is the direction of travel in degrees: 0 north, 90 east.
    // Convert speed + track into N/E velocity in the NED frame.
    if (has_speed && has_track && std::isfinite(speed) && std::isfinite(track)) {
      const double rad = track * M_PI / 180.0;
      msg.velocity_valid = true;
      msg.vel_n_m_s = static_cast<float>(speed * std::cos(rad));
      msg.vel_e_m_s = static_cast<float>(speed * std::sin(rad));
    }

    // climb > 0 means upward movement; the D axis in NED is positive downward.
    if (has_climb && std::isfinite(climb)) {
      msg.velocity_valid = true;
      msg.climb_m_s = static_cast<float>(climb);
      msg.vel_d_m_s = static_cast<float>(-climb);
    }

    msg.heading_valid = false;
    msg.heading_deg = nanFloat();
    // For Dock gpsd data, temporarily use track as heading when available.
    if (has_track && std::isfinite(track)) {
      msg.heading_valid = true;
      msg.heading_deg = static_cast<float>(track);
    }

    double eph = nanDouble();
    double epv = nanDouble();

    // gpsd usually provides epx/epy/epv. This MVP uses max(epx, epy) as horizontal eph.
    double epx = nanDouble();
    double epy = nanDouble();
    const bool has_epx = extractNumber(line, "epx", epx);
    const bool has_epy = extractNumber(line, "epy", epy);
    const bool has_epv = extractNumber(line, "epv", epv);

    if (has_epx && has_epy) {
      eph = std::max(epx, epy);
    }

    msg.eph_m = std::isfinite(eph) ? static_cast<float>(eph) : nanFloat();
    msg.epv_m = has_epv ? static_cast<float>(epv) : nanFloat();
    msg.reason = "gpsd_tpv";

    // Publish raw GPS for dock_core_node to check freshness and republish on the main topic.
    gps_pub_->publish(msg);
  }

  void closeSocket()
  {
    // sock_ = -1 means disconnected; tick() will try to reconnect on the next cycle.
    if (sock_ >= 0) {
      ::close(sock_);
      sock_ = -1;
    }
  }
};

int main(int argc, char ** argv)
{
  // Standard ROS 2 C++ node lifecycle.
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DockGpsdBridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
