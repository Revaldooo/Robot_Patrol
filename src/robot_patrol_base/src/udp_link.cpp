#include "robot_patrol_base/udp_link.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>

namespace robot_patrol_base
{

UdpLink::UdpLink(
  int local_port, const std::string & local_ip,
  const std::string & remote_ip, int remote_port)
{
  socket_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
  if (socket_fd_ < 0) {
    std::perror("UdpLink socket");
    return;
  }

  int opt = 1;
  setsockopt(socket_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

  sockaddr_in local_addr{};
  local_addr.sin_family = AF_INET;
  local_addr.sin_port = htons(static_cast<uint16_t>(local_port));
  local_addr.sin_addr.s_addr =
    local_ip.empty() ? htonl(INADDR_ANY) : inet_addr(local_ip.c_str());

  if (bind(socket_fd_, reinterpret_cast<sockaddr *>(&local_addr), sizeof(local_addr)) < 0) {
    std::perror("UdpLink bind");
    close(socket_fd_);
    socket_fd_ = -1;
    return;
  }

  remote_addr_.sin_family = AF_INET;
  remote_addr_.sin_port = htons(static_cast<uint16_t>(remote_port));
  remote_addr_.sin_addr.s_addr = inet_addr(remote_ip.c_str());

  expected_remote_ip_ = remote_addr_.sin_addr.s_addr;
  expected_remote_port_be_ = remote_addr_.sin_port;
}

UdpLink::~UdpLink()
{
  stopReceiver();
}

bool UdpLink::sendPacket(const PCtoSTM32 & pkt) const
{
  if (socket_fd_ < 0) {
    return false;
  }
  ssize_t sent = sendto(
    socket_fd_, &pkt, sizeof(pkt), 0,
    reinterpret_cast<const sockaddr *>(&remote_addr_), sizeof(remote_addr_));
  return sent == static_cast<ssize_t>(sizeof(pkt));
}

void UdpLink::startReceiver(RxCallback cb)
{
  if (running_.load() || socket_fd_ < 0) {
    return;
  }
  {
    std::lock_guard<std::mutex> lk(cb_mtx_);
    rx_cb_ = std::move(cb);
  }
  running_.store(true);
  rx_thread_ = std::thread(&UdpLink::receiverLoop, this);
}

void UdpLink::stopReceiver()
{
  running_.store(false);
  if (socket_fd_ >= 0) {
    shutdown(socket_fd_, SHUT_RDWR);
    close(socket_fd_);
    socket_fd_ = -1;
  }
  if (rx_thread_.joinable()) {
    rx_thread_.join();
  }
}

void UdpLink::receiverLoop()
{
  uint8_t buf[512];
  while (running_.load()) {
    sockaddr_in src{};
    socklen_t slen = sizeof(src);
    ssize_t n = recvfrom(
      socket_fd_, buf, sizeof(buf), 0,
      reinterpret_cast<sockaddr *>(&src), &slen);
    if (n <= 0) {
      if (!running_.load()) {
        break;
      }
      continue;
    }

    if (static_cast<size_t>(n) != sizeof(STM32toPC)) {
      continue;
    }
    if (expected_remote_ip_ != INADDR_NONE && src.sin_addr.s_addr != expected_remote_ip_) {
      continue;
    }

    STM32toPC pkt{};
    std::memcpy(&pkt, buf, sizeof(STM32toPC));
    if (pkt.header != kStmToPcHeader) {
      continue;
    }

    std::lock_guard<std::mutex> lk(cb_mtx_);
    if (rx_cb_) {
      rx_cb_(pkt);
    }
  }
}

}  // namespace robot_patrol_base
