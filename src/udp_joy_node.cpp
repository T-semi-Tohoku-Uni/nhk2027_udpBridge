#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/u_int8.hpp"

class UdpJoyNode : public rclcpp::Node {
public:
  UdpJoyNode() : Node("udp_joy_node"), sock_(-1) {
    this->declare_parameter<int>("listen_port", 5005);
    this->declare_parameter<int>("button_bits", 7);

    listen_port_ = this->get_parameter("listen_port").as_int();
    button_bits_ = this->get_parameter("button_bits").as_int();

    joy_pub_ = this->create_publisher<sensor_msgs::msg::Joy>("joy", 10);
    mode_pub_ = this->create_publisher<std_msgs::msg::UInt8>("controller_mode", 10);

    if (!init_socket()) {
      throw std::runtime_error("Failed to initialize UDP socket");
    }

    recv_thread_ = std::thread(&UdpJoyNode::receive_loop, this);
  }

  ~UdpJoyNode() override {
    if (recv_thread_.joinable()) {
      recv_thread_.join();
    }
    if (sock_ >= 0) {
      close(sock_);
    }
  }

private:
  static constexpr uint8_t MAGIC_BYTE = 0x4B;
  static constexpr size_t BUF_SIZE = 1024;

  int sock_;
  int listen_port_;
  int button_bits_;
  std::thread recv_thread_;

  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr mode_pub_;

  bool init_socket() {
    sock_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_ < 0) {
      RCLCPP_ERROR(this->get_logger(), "socket() failed: %s", std::strerror(errno));
      return false;
    }

    struct timeval tv {};
    tv.tv_sec = 0;
    tv.tv_usec = 200000;
    if (setsockopt(sock_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) < 0) {
      RCLCPP_ERROR(this->get_logger(), "setsockopt() failed: %s", std::strerror(errno));
      close(sock_);
      sock_ = -1;
      return false;
    }

    struct sockaddr_in addr {};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<uint16_t>(listen_port_));

    if (bind(sock_, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
      RCLCPP_ERROR(this->get_logger(), "bind() failed on port %d: %s",
                   listen_port_, std::strerror(errno));
      close(sock_);
      sock_ = -1;
      return false;
    }

    RCLCPP_INFO(this->get_logger(), "Listening UDP on 0.0.0.0:%d ...", listen_port_);
    return true;
  }

  void receive_loop() {
    uint8_t buf[BUF_SIZE];
    struct sockaddr_in src_addr {};

    while (rclcpp::ok()) {
      socklen_t src_len = sizeof(src_addr);
      ssize_t len = recvfrom(sock_, buf, sizeof(buf), 0,
                             reinterpret_cast<struct sockaddr *>(&src_addr), &src_len);

      if (len < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
          RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                               "Waiting for UDP packets on port %d...", listen_port_);
          continue;
        }
        if (errno == EINTR) {
          break;
        }
        RCLCPP_ERROR(this->get_logger(), "recvfrom() error: %s", std::strerror(errno));
        break;
      }

      if (len < 19 || buf[0] != MAGIC_BYTE) {
        char ip_str[INET_ADDRSTRLEN];
        inet_ntop(AF_INET, &src_addr.sin_addr, ip_str, sizeof(ip_str));
        RCLCPP_WARN(this->get_logger(), "[INVALID] from %s:%d len=%zd",
                    ip_str, ntohs(src_addr.sin_port), len);
        continue;
      }

      uint8_t mode = buf[1];
      float lx = 0.0f, ly = 0.0f, rx = 0.0f, ry = 0.0f;
      std::memcpy(&lx, &buf[2], sizeof(float));
      std::memcpy(&ly, &buf[6], sizeof(float));
      std::memcpy(&rx, &buf[10], sizeof(float));
      std::memcpy(&ry, &buf[14], sizeof(float));

      uint16_t raw_buttons = 0;
      if (len >= 20) {
        std::memcpy(&raw_buttons, &buf[18], sizeof(uint16_t));
      } else if (len == 19) {
        raw_buttons = buf[18];
      }

      auto joy_msg = sensor_msgs::msg::Joy();
      joy_msg.header.stamp = this->now();
      joy_msg.header.frame_id = "joy";
      joy_msg.axes = {lx, ly, rx, ry};

      joy_msg.buttons.resize(button_bits_);
      for (int i = 0; i < button_bits_; ++i) {
        joy_msg.buttons[i] = (raw_buttons & (1U << i)) ? 1 : 0;
      }
      joy_pub_->publish(joy_msg);

      auto mode_msg = std_msgs::msg::UInt8();
      mode_msg.data = mode;
      mode_pub_->publish(mode_msg);
    }
  }
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<UdpJoyNode>();
    rclcpp::spin(node);
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("udp_joy_node"), "Exception: %s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
