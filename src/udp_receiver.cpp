#include "udp_joy_bridge/udp_receiver.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <vector>

UdpReceiver::UdpReceiver(int port, int timeout_ms) {
  sock_ = socket(AF_INET, SOCK_DGRAM, 0);
  if (sock_ < 0) {
    throw std::runtime_error("socket() failed: " + std::string(std::strerror(errno)));
  }

  struct timeval tv {};
  tv.tv_sec = timeout_ms / 1000;
  tv.tv_usec = (timeout_ms % 1000) * 1000;
  if (setsockopt(sock_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) < 0) {
    close(sock_);
    throw std::runtime_error("setsockopt() failed: " + std::string(std::strerror(errno)));
  }

  struct sockaddr_in addr {};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(static_cast<uint16_t>(port));

  if (bind(sock_, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
    close(sock_);
    throw std::runtime_error("bind() failed on port " + std::to_string(port) + ": " + std::strerror(errno));
  }
}

UdpReceiver::~UdpReceiver() {
  if (sock_ >= 0) {
    close(sock_);
  }
}

RecvStatus UdpReceiver::receive(uint8_t *buf, size_t max_len, PacketInfo &info) {
  struct sockaddr_in src_addr {};
  socklen_t src_len = sizeof(src_addr);

  ssize_t len = recvfrom(sock_, buf, max_len, 0,
                         reinterpret_cast<struct sockaddr *>(&src_addr), &src_len);

  if (len < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      return RecvStatus::kTimeout;
    }
    if (errno == EINTR) {
      return RecvStatus::kInterrupted;
    }
    last_error_ = std::strerror(errno);
    return RecvStatus::kError;
  }

  char ip_str[INET_ADDRSTRLEN]{};
  inet_ntop(AF_INET, &src_addr.sin_addr, ip_str, sizeof(ip_str));
  info.src_ip = ip_str;
  info.src_port = ntohs(src_addr.sin_port);
  info.length = static_cast<size_t>(len);
  return RecvStatus::kSuccess;
}

// ★追加：最新パケット取得関数
RecvStatus UdpReceiver::receive_latest(uint8_t *buf, size_t max_len, PacketInfo &info) {
  struct sockaddr_in src_addr {};
  socklen_t src_len = sizeof(src_addr);

  // 1. まずは通常のタイムアウト付き待機で1つ受信する
  ssize_t len = recvfrom(sock_, buf, max_len, 0,
                         reinterpret_cast<struct sockaddr *>(&src_addr), &src_len);

  if (len < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      return RecvStatus::kTimeout;
    }
    if (errno == EINTR) {
      return RecvStatus::kInterrupted;
    }
    last_error_ = std::strerror(errno);
    return RecvStatus::kError;
  }

  bool have_valid_packet = len >= 20 && buf[0] == 0x4B;
  size_t selected_len = static_cast<size_t>(len);

  // 2. 後続パケットを読み出し、有効なものだけ buf と送信元情報に反映する
  std::vector<uint8_t> next_buf(max_len);
  while (true) {
    struct sockaddr_in next_addr {};
    socklen_t next_len_addr = sizeof(next_addr);

    ssize_t next_len = recvfrom(sock_, next_buf.data(), max_len, MSG_DONTWAIT,
                                reinterpret_cast<struct sockaddr *>(&next_addr), &next_len_addr);

    if (next_len < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        // バッファが空になった＝現在の buf が最新パケットなのでループ終了
        break;
      }
      if (errno == EINTR) {
        continue;
      }
      last_error_ = std::strerror(errno);
      return RecvStatus::kError;
    }

    const bool next_is_valid = next_len >= 20 && next_buf[0] == 0x4B;
    if (next_is_valid || !have_valid_packet) {
      std::memcpy(buf, next_buf.data(), static_cast<size_t>(next_len));
      selected_len = static_cast<size_t>(next_len);
      src_addr = next_addr;
      have_valid_packet = next_is_valid;
    }
  }

  // 3. 最終的に残った最新パケットの情報を格納して返す
  char ip_str[INET_ADDRSTRLEN]{};
  inet_ntop(AF_INET, &src_addr.sin_addr, ip_str, sizeof(ip_str));
  info.src_ip = ip_str;
  info.src_port = ntohs(src_addr.sin_port);
  info.length = selected_len;
  return RecvStatus::kSuccess;
}