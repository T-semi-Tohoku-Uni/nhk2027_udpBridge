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
  return receive_impl(buf, max_len, info, 0);
}

RecvStatus UdpReceiver::receive_nonblocking(uint8_t *buf, size_t max_len, PacketInfo &info) {
  return receive_impl(buf, max_len, info, MSG_DONTWAIT);
}

RecvStatus UdpReceiver::receive_impl(uint8_t *buf, size_t max_len, PacketInfo &info, int flags) {
  struct sockaddr_in src_addr {};
  socklen_t src_len = sizeof(src_addr);

  ssize_t len = recvfrom(sock_, buf, max_len, flags,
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