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

constexpr uint8_t kCmdMagic0 = 0xAA;
constexpr uint8_t kCmdMagic1 = 0x55;
constexpr uint8_t kTelemMagic0 = 0xBB;
constexpr uint8_t kTelemMagic1 = 0x66;

constexpr uint8_t kTelemFlagImuOk = 0x01;
constexpr uint8_t kTelemFlagCmdActive = 0x02;
constexpr uint8_t kTelemFlagLinkUp = 0x04;
constexpr uint8_t kTelemFlagDiag = 0x08;
constexpr uint8_t kTelemFlagAcsOk = 0x10;
constexpr uint8_t kTelemFlagTilt = 0x20;
constexpr uint8_t kTelemFlagImpact = 0x40;
constexpr uint8_t kTelemFlagHold = 0x80;

constexpr uint8_t kTelemFlag2GpsOk = 0x01;
constexpr uint8_t kTelemFlag2HdopValid = 0x02;

constexpr double kImuAccelLsbPerG = 16384.0;
constexpr double kImuGyroLsbPerDps = 65.5;

/// PC -> STM32 command packet matching firmware/stm32/Core/Inc/protocol.h
struct CmdPacket
{
  uint8_t magic0{kCmdMagic0};
  uint8_t magic1{kCmdMagic1};
  uint8_t seq{0};
  int16_t v{0};       // linear normalized -1000..+1000 (+ = forward)
  int16_t w{0};       // angular normalized -1000..+1000 (+ = CCW left)
  uint8_t diag{0};    // 0 = normal, 1..8 = single PWM channel test
  uint8_t chk{0};     // XOR of all preceding bytes
};

static_assert(sizeof(CmdPacket) == 9, "CmdPacket must be 9 bytes");

/// STM32 -> PC telemetry packet matching firmware/stm32/Core/Inc/protocol.h
struct TelemPacket
{
  uint8_t magic0{0};
  uint8_t magic1{0};
  uint8_t seq{0};
  uint8_t flags{0};
  uint32_t tick_ms{0};
  int16_t pwmL{0};
  int16_t pwmR{0};
  int32_t enc[4]{0, 0, 0, 0};      // order: FL, RL, FR, RR
  int16_t rpm10[4]{0, 0, 0, 0};    // wheel RPM x10: FL, RL, FR, RR
  int16_t imu[7]{0, 0, 0, 0, 0, 0, 0};  // ax, ay, az, temp, gx, gy, gz
  int16_t acs_cA[2]{0, 0};         // ACS758 centi-amps (OUT1=PC2, OUT2=PC3)
  int16_t att[3]{0, 0, 0};         // roll, pitch, yaw (deg x100 from BNO08x)
  int32_t lat_e7{0};
  int32_t lon_e7{0};
  uint16_t hdop100{0};
  uint16_t hacc_dm{0};
  uint8_t fix{0};
  uint8_t nsv{0};
  uint8_t flags2{0};
  uint8_t gps_seq{0};
  uint8_t chk{0};
};

static_assert(sizeof(TelemPacket) == 77, "TelemPacket must be 77 bytes");

#pragma pack(pop)

inline uint8_t computeXorChecksum(const uint8_t * data, std::size_t len)
{
  uint8_t chk = 0;
  for (std::size_t i = 0; i < len; ++i) {
    chk ^= data[i];
  }
  return chk;
}

class UdpLink
{
public:
  using RxCallback = std::function<void(const TelemPacket &)>;

  UdpLink(int local_port, const std::string & local_ip,
          const std::string & remote_ip, int remote_port);
  ~UdpLink();

  UdpLink(const UdpLink &) = delete;
  UdpLink & operator=(const UdpLink &) = delete;

  bool isOpen() const { return socket_fd_ >= 0; }
  bool sendPacket(CmdPacket pkt) const;
  void startReceiver(RxCallback cb);
  void stopReceiver();
  uint64_t badChecksumCount() const { return bad_checksum_count_.load(); }

private:
  void receiverLoop();

  int socket_fd_{-1};
  sockaddr_in remote_addr_{};
  in_addr_t expected_remote_ip_{INADDR_NONE};
  uint16_t expected_remote_port_be_{0};

  std::atomic<bool> running_{false};
  std::atomic<uint64_t> bad_checksum_count_{0};
  std::thread rx_thread_;
  std::mutex cb_mtx_;
  RxCallback rx_cb_;
};

}  // namespace robot_patrol_base

#endif  // ROBOT_PATROL_BASE_UDP_LINK_HPP
