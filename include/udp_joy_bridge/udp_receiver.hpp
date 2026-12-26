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
  UdpReceiver(int port, int timeout_ms);
  ~UdpReceiver();

  UdpReceiver(const UdpReceiver &) = delete;
  UdpReceiver &operator=(const UdpReceiver &) = delete;

  RecvStatus receive(uint8_t *buf, size_t max_len, PacketInfo &info);
  RecvStatus receive_nonblocking(uint8_t *buf, size_t max_len, PacketInfo &info);

  const std::string &last_error() const { return last_error_; }

private:
  RecvStatus receive_impl(uint8_t *buf, size_t max_len, PacketInfo &info, int flags);

  int sock_ = -1;
  std::string last_error_;
};