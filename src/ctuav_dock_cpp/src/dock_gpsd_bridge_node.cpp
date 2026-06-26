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
#include "ctuav_link_interfaces/msg/link_gps.hpp"

namespace
{
using LinkGps = ctuav_link_interfaces::msg::LinkGps;

std::chrono::milliseconds ms(int value)
{
  return std::chrono::milliseconds(value);
}

double nanDouble()
{
  return std::numeric_limits<double>::quiet_NaN();
}

float nanFloat()
{
  return std::numeric_limits<float>::quiet_NaN();
}

bool extractNumber(const std::string & line, const std::string & key, double & value)
{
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
  double tmp = 0.0;
  if (!extractNumber(line, key, tmp)) {
    return false;
  }
  value = static_cast<int>(tmp);
  return true;
}

bool hasTpvClass(const std::string & line)
{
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
    dock_id_ = this->declare_parameter<std::string>("dock_id", "dock_01");
    gpsd_host_ = this->declare_parameter<std::string>("gpsd_host", "127.0.0.1");
    gpsd_port_ = this->declare_parameter<int>("gpsd_port", 2947);
    gps_raw_topic_ = this->declare_parameter<std::string>("gps_raw_topic", "/dock/dock_01/gps_raw");
    min_fix_type_ = this->declare_parameter<int>("min_fix_type", 2);
    allow_alt_hae_fallback_ = this->declare_parameter<bool>("allow_alt_hae_fallback", true);

    gps_pub_ = this->create_publisher<LinkGps>(gps_raw_topic_, rclcpp::SensorDataQoS());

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
    if (sock_ < 0) {
      connectGpsd();
      return;
    }

    readGpsd();
  }

  void connectGpsd()
  {
    closeSocket();

    sock_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (sock_ < 0) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "socket() failed");
      return;
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(gpsd_port_));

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

    const int flags = ::fcntl(sock_, F_GETFL, 0);
    if (flags >= 0) {
      ::fcntl(sock_, F_SETFL, flags | O_NONBLOCK);
    }

    const char * watch = "?WATCH={\"enable\":true,\"json\":true};\n";
    ::send(sock_, watch, std::strlen(watch), 0);

    RCLCPP_INFO(this->get_logger(), "Connected to gpsd");
  }

  void readGpsd()
  {
    char buffer[4096];

    while (true) {
      const ssize_t n = ::recv(sock_, buffer, sizeof(buffer), 0);

      if (n > 0) {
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
    size_t pos = 0;
    while ((pos = rx_buffer_.find('\n')) != std::string::npos) {
      const std::string line = rx_buffer_.substr(0, pos);
      rx_buffer_.erase(0, pos + 1);

      if (hasTpvClass(line)) {
        parseTpv(line);
      }
    }

    if (rx_buffer_.size() > 16384) {
      rx_buffer_.clear();
    }
  }

  void parseTpv(const std::string & line)
  {
    int mode = 0;
    double lat = nanDouble();
    double lon = nanDouble();

    if (!extractInt(line, "mode", mode)) {
      return;
    }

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

    if (has_speed && has_track && std::isfinite(speed) && std::isfinite(track)) {
      const double rad = track * M_PI / 180.0;
      msg.velocity_valid = true;
      msg.vel_n_m_s = static_cast<float>(speed * std::cos(rad));
      msg.vel_e_m_s = static_cast<float>(speed * std::sin(rad));
    }

    if (has_climb && std::isfinite(climb)) {
      msg.velocity_valid = true;
      msg.climb_m_s = static_cast<float>(climb);
      msg.vel_d_m_s = static_cast<float>(-climb);
    }

    msg.heading_valid = false;
    msg.heading_deg = nanFloat();
    if (has_track && std::isfinite(track)) {
      msg.heading_valid = true;
      msg.heading_deg = static_cast<float>(track);
    }

    double eph = nanDouble();
    double epv = nanDouble();

    // gpsd thường có epx/epy/epv. MVP dùng max(epx, epy) làm eph.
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

    gps_pub_->publish(msg);
  }

  void closeSocket()
  {
    if (sock_ >= 0) {
      ::close(sock_);
      sock_ = -1;
    }
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DockGpsdBridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
