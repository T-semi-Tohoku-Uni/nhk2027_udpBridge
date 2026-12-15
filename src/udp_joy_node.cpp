#include <array>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <thread>

// ★変更：Twistメッセージ用のヘッダを追加（Joyは不要になったので削除）
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "udp_joy_bridge/udp_receiver.hpp"

class UdpJoyNode : public rclcpp::Node {
public:
  UdpJoyNode() : Node("udp_joy_node") {
    // 1. パラメータ・デフォルト設定
    this->declare_parameter<int>("listen_port", 5005);
    this->declare_parameter<int>("button_bits", 8);

    listen_port_ = this->get_parameter("listen_port").as_int();
    button_bits_ = this->get_parameter("button_bits").as_int();

    // 2. 送信先トピックの設定
    // ★変更：型を Twist に、トピック名をカメ用の "turtle1/cmd_vel" に変更
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("turtle1/cmd_vel", 10);
    mode_pub_ = this->create_publisher<std_msgs::msg::UInt8>("controller_mode", 10);

    // 3. UDP受信開始
    receiver_ = std::make_unique<UdpReceiver>(listen_port_, 200);
    RCLCPP_INFO(this->get_logger(), "Listening UDP on 0.0.0.0:%d ...", listen_port_);

    recv_thread_ = std::thread(&UdpJoyNode::receive_loop, this);
  }

  ~UdpJoyNode() override {
    if (recv_thread_.joinable()) {
      recv_thread_.join();
    }
  }

private:
  // プロトコル定義
  static constexpr uint8_t MAGIC_BYTE = 0x4B;
  static constexpr size_t MIN_FRAME_SIZE = 19;
  static constexpr size_t BUF_SIZE = 30;

  void receive_loop() {
    std::array<uint8_t, BUF_SIZE> buf{};
    PacketInfo info{};

    while (rclcpp::ok()) {
      RecvStatus status = receiver_->receive_latest(buf.data(), buf.size(), info);

      if (status == RecvStatus::kTimeout) {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                             "Waiting for UDP packets on port %d...", listen_port_);
        continue;
      }
      if (status == RecvStatus::kInterrupted) {
        break;
      }
      if (status == RecvStatus::kError) {
        RCLCPP_ERROR(this->get_logger(), "recvfrom() error: %s", receiver_->last_error().c_str());
        break;
      }

      // パケット検証
      if (info.length < MIN_FRAME_SIZE || buf[0] != MAGIC_BYTE) {
        RCLCPP_WARN(this->get_logger(), "[INVALID] from %s:%u len=%zu",
                    info.src_ip.c_str(), info.src_port, info.length);
        continue;
      }

      publish_packet(buf.data(), info.length);
    }
  }

  // バイト列の展開とROS 2トピックへのPublish
  void publish_packet(const uint8_t *buf, size_t len) {
    (void)len;  // ★変更：今回はボタン（19バイト目以降）を使わないため未使用警告を抑制

    uint8_t mode = buf[1];
    float lx = 0.0f, ly = 0.0f, rx = 0.0f, ry = 0.0f;
    std::memcpy(&lx, &buf[2], sizeof(float));
    std::memcpy(&ly, &buf[6], sizeof(float));
    std::memcpy(&rx, &buf[10], sizeof(float));
    std::memcpy(&ry, &buf[14], sizeof(float));
    (void)rx;  // 未使用警告の抑制
    (void)ry;

    // ★変更：Joy の代わりに Twist メッセージを組み立てて送信
    auto twist_msg = geometry_msgs::msg::Twist();
    twist_msg.linear.x = ly * 2.0;   // 左スティック上下 → 前後速度（m/s）
    twist_msg.angular.z = lx * 2.0;  // 左スティック左右 → 旋回速度（rad/s）
    cmd_vel_pub_->publish(twist_msg);

    auto mode_msg = std_msgs::msg::UInt8();
    mode_msg.data = mode;
    mode_pub_->publish(mode_msg);
  }

  int listen_port_;
  int button_bits_;
  // ★変更：Publisher の型と変数名を Twist 用に変更
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr mode_pub_;
  std::unique_ptr<UdpReceiver> receiver_;
  std::thread recv_thread_;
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