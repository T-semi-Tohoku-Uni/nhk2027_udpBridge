#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

enum class RecvStatus {
  kSuccess,
  kTimeout,
  kInterrupted,
  kError
};

struct PacketInfo {
  std::string src_ip;
  uint16_t src_port = 0;
  size_t length = 0;
};

class UdpReceiver {
public:
  // 初期化に失敗した場合は std::runtime_error を送出
  explicit UdpReceiver(int port, int timeout_ms = 200);
  ~UdpReceiver();

  UdpReceiver(const UdpReceiver &) = delete;
  UdpReceiver &operator=(const UdpReceiver &) = delete;

  RecvStatus receive(uint8_t *buf, size_t max_len, PacketInfo &info);
  const std::string &last_error() const { return last_error_; }

private:
  int sock_ = -1;
  std::string last_error_;
};