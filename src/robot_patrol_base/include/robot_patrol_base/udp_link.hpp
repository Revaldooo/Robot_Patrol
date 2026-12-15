#ifndef ROBOT_PATROL_BASE_UDP_LINK_HPP
#define ROBOT_PATROL_BASE_UDP_LINK_HPP

#include <netinet/in.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace robot_patrol_base
{

#pragma pack(push, 1)

constexpr uint16_t kPcToStmHeader = 0xAA55;
constexpr uint16_t kStmToPcHeader = 0x55AA;

struct PCtoSTM32
{
  uint16_t header{kPcToStmHeader};
  int16_t pwm_fl{0};
  int16_t pwm_fr{0};
  int16_t pwm_rl{0};
  int16_t pwm_rr{0};
  uint8_t reset_odom{0};
  uint8_t estop_cmd{0};
};

static_assert(sizeof(PCtoSTM32) == 12, "PCtoSTM32 must be 12 bytes");

struct STM32toPC
{
  uint16_t header{0};
  uint8_t estop_state{0};
  uint8_t reserved{0};
  float battery_pc{0.0f};
  float battery_motor{0.0f};
  float yaw_deg{0.0f};
  float accel_x{0.0f};
  float accel_y{0.0f};
  int32_t enc_fl{0};
  int32_t enc_fr{0};
  int32_t enc_rl{0};
  int32_t enc_rr{0};
};

static_assert(sizeof(STM32toPC) == 40, "STM32toPC must be 40 bytes");

#pragma pack(pop)

class UdpLink
{
public:
  using RxCallback = std::function<void(const STM32toPC &)>;

  UdpLink(int local_port, const std::string & local_ip,
          const std::string & remote_ip, int remote_port);
  ~UdpLink();

  UdpLink(const UdpLink &) = delete;
  UdpLink & operator=(const UdpLink &) = delete;

  bool isOpen() const { return socket_fd_ >= 0; }
  bool sendPacket(const PCtoSTM32 & pkt) const;
  void startReceiver(RxCallback cb);
  void stopReceiver();

private:
  void receiverLoop();

  int socket_fd_{-1};
  sockaddr_in remote_addr_{};
  in_addr_t expected_remote_ip_{0};
  uint16_t expected_remote_port_be_{0};

  std::atomic<bool> running_{false};
  std::thread rx_thread_;
  std::mutex cb_mtx_;
  RxCallback rx_cb_;
};

}  // namespace robot_patrol_base

#endif  // ROBOT_PATROL_BASE_UDP_LINK_HPP
