  #include <algorithm>
  #include <array>
  #include <chrono>
  #include <cstdint>
  #include <cstring>
  #include <memory>
  #include <stdexcept>
  #include <string>
  #include <thread>

  #include "rclcpp/rclcpp.hpp"
  #include "sensor_msgs/msg/joy.hpp"
  #include "std_msgs/msg/string.hpp"
  #include "std_msgs/msg/u_int8.hpp"
  #include "udp_joy_bridge/udp_receiver.hpp"
  #include "udp_joy_bridge/sequence_tracker.hpp"

  class UdpJoyNode : public rclcpp::Node {
  public:
    UdpJoyNode() : Node("udp_joy_node") {
      // 1. パラメータ・デフォルト設定
      this->declare_parameter<int>("listen_port", 5005);
      this->declare_parameter<int>("button_bits", 8);

      listen_port_ = this->get_parameter("listen_port").as_int();
      button_bits_ = this->get_parameter("button_bits").as_int();

      // 2. 送信先トピックの設定
      joy_pub_ = this->create_publisher<sensor_msgs::msg::Joy>("joy", 10);
      mode_pub_ = this->create_publisher<std_msgs::msg::UInt8>("controller_mode", 10);
      client_ip_pub_ = this->create_publisher<std_msgs::msg::String>("/unity_client_ip", 10);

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
    // プロトコル定義（フレーム仕様を変えたいときはここを編集）
    static constexpr uint8_t MAGIC_BYTE = 0x4B;
    static constexpr size_t MIN_FRAME_SIZE = 20;
    static constexpr size_t BUF_SIZE = 30;
    static constexpr size_t MAX_PACKETS_PER_BATCH = 64;

    void receive_loop() {
      std::array<uint8_t, BUF_SIZE> buf{};
      std::array<uint8_t, BUF_SIZE> selected_buf{};
      PacketInfo info{};
      PacketInfo selected_info{};

      while (rclcpp::ok()) {
        RecvStatus status = receiver_->receive(buf.data(), buf.size(), info);

        if (status == RecvStatus::kTimeout) {
          sequence_tracker_.reset();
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

        sequence_tracker_.begin_batch();
        size_t packets_read = 0;
        bool have_selected_packet = false;
        while (packets_read < MAX_PACKETS_PER_BATCH) {
          if (packets_read > 0) {
            status = receiver_->receive_nonblocking(buf.data(), buf.size(), info);
            if (status == RecvStatus::kTimeout || status == RecvStatus::kInterrupted) {
              break;
            }
            if (status == RecvStatus::kError) {
              RCLCPP_ERROR(this->get_logger(), "recvfrom() error: %s",
                           receiver_->last_error().c_str());
              return;
            }
          }

          ++packets_read;
          if (info.length < MIN_FRAME_SIZE || buf[0] != MAGIC_BYTE) {
            RCLCPP_WARN(this->get_logger(), "[INVALID] from %s:%u len=%zu",
                        info.src_ip.c_str(), info.src_port, info.length);
            continue;
          }

          const uint16_t seq = static_cast<uint16_t>(buf[1]) |
                               (static_cast<uint16_t>(buf[2]) << 8);
          if (sequence_tracker_.consider(seq)) {
            std::copy_n(buf.data(), info.length, selected_buf.data());
            selected_info = info;
            have_selected_packet = true;
          }
        }

        if (have_selected_packet) {
          sequence_tracker_.commit();
          publish_packet(selected_buf.data(), selected_info.length);

          if (!selected_info.src_ip.empty()) {
            const auto now = std::chrono::steady_clock::now();
            const bool ip_changed = (selected_info.src_ip != last_client_ip_);
            const bool interval_elapsed =
                !has_sent_ip_ ||
                std::chrono::duration_cast<std::chrono::seconds>(now - last_ip_pub_time_).count() >= 1;

            if (ip_changed || interval_elapsed) {
              std_msgs::msg::String ip_msg;
              ip_msg.data = selected_info.src_ip;
              client_ip_pub_->publish(ip_msg);
              last_client_ip_ = selected_info.src_ip;
              last_ip_pub_time_ = now;
              has_sent_ip_ = true;
            }
          }
        }
      }
    }

    // バイト列の展開とROS 2トピックへのPublish
    void publish_packet(const uint8_t *buf, size_t len) {
      uint8_t mode = buf[3];
      float lx = 0.0f, ly = 0.0f, rx = 0.0f, ry = 0.0f;
      std::memcpy(&lx, &buf[4], sizeof(float));
      std::memcpy(&ly, &buf[8], sizeof(float));
      std::memcpy(&rx, &buf[12], sizeof(float));
      std::memcpy(&ry, &buf[16], sizeof(float));

      uint8_t raw_buttons = 0;
      if (len > 20) {
        raw_buttons = buf[20];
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

    int listen_port_;
    int button_bits_;
    rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr mode_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr client_ip_pub_;
    std::string last_client_ip_;
    std::chrono::steady_clock::time_point last_ip_pub_time_{};
    bool has_sent_ip_ = false;
    SequenceTracker sequence_tracker_;
    std::unique_ptr<UdpReceiver> receiver_;
    std::thread recv_thread_;  // 破棄時に先にjoinされるよう最後に宣言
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