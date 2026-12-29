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
  if (local_ip.empty()) {
    local_addr.sin_addr.s_addr = htonl(INADDR_ANY);
  } else if (inet_pton(AF_INET, local_ip.c_str(), &local_addr.sin_addr) != 1) {
    std::fprintf(stderr, "UdpLink: invalid local_ip '%s'\n", local_ip.c_str());
    close(socket_fd_);
    socket_fd_ = -1;
    return;
  }

  if (bind(socket_fd_, reinterpret_cast<sockaddr *>(&local_addr), sizeof(local_addr)) < 0) {
    std::perror("UdpLink bind");
    close(socket_fd_);
    socket_fd_ = -1;
    return;
  }

  remote_addr_.sin_family = AF_INET;
  remote_addr_.sin_port = htons(static_cast<uint16_t>(remote_port));
  if (inet_pton(AF_INET, remote_ip.c_str(), &remote_addr_.sin_addr) != 1) {
    std::fprintf(stderr, "UdpLink: invalid remote_ip '%s'\n", remote_ip.c_str());
    close(socket_fd_);
    socket_fd_ = -1;
    return;
  }

  expected_remote_ip_ = remote_addr_.sin_addr.s_addr;
  expected_remote_port_be_ = remote_addr_.sin_port;
}

UdpLink::~UdpLink()
{
  stopReceiver();
}

bool UdpLink::sendPacket(CmdPacket pkt) const
{
  if (socket_fd_ < 0) {
    return false;
  }
  pkt.magic0 = kCmdMagic0;
  pkt.magic1 = kCmdMagic1;
  pkt.chk = computeXorChecksum(
    reinterpret_cast<const uint8_t *>(&pkt), sizeof(CmdPacket) - 1);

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

    if (static_cast<size_t>(n) != sizeof(TelemPacket)) {
      continue;
    }
    if (
      expected_remote_ip_ != INADDR_NONE &&
      expected_remote_ip_ != htonl(INADDR_ANY) &&
      src.sin_addr.s_addr != expected_remote_ip_)
    {
      continue;
    }

    TelemPacket pkt{};
    std::memcpy(&pkt, buf, sizeof(TelemPacket));
    if (pkt.magic0 != kTelemMagic0 || pkt.magic1 != kTelemMagic1) {
      continue;
    }
    if (pkt.chk != computeXorChecksum(buf, sizeof(TelemPacket) - 1)) {
      bad_checksum_count_.fetch_add(1, std::memory_order_relaxed);
      continue;
    }

    std::lock_guard<std::mutex> lk(cb_mtx_);
    if (rx_cb_) {
      rx_cb_(pkt);
    }
  }
}

}  // namespace robot_patrol_base
