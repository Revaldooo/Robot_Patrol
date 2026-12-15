#ifndef UDP_PATROL_REF_H
#define UDP_PATROL_REF_H

#include <stdint.h>

/*
 * Referensi Struct Protokol UDP Ethernet antara PC/Jetson (port 2023) dan STM32 (192.168.0.4:2002)
 * Salin file ini ke project STM32CubeIDE kamu.
 */

#define PATROL_PC_IP_0   192
#define PATROL_PC_IP_1   168
#define PATROL_PC_IP_2   0
#define PATROL_PC_IP_3   10    /* Ganti dengan IP static Jetson/PC kamu */
#define PATROL_PC_PORT   2023
#define PATROL_STM_PORT  2002

#define HDR_PC_TO_STM    0xAA55U
#define HDR_STM_TO_PC    0x55AAU

#pragma pack(push, 1)

/* 12 byte: diterima STM32 dari ROS 2 */
typedef struct {
  uint16_t header;      /* harus 0xAA55 */
  int16_t pwm_fl;       /* PWM motor depan kiri */
  int16_t pwm_fr;       /* PWM motor depan kanan */
  int16_t pwm_rl;       /* PWM motor belakang kiri */
  int16_t pwm_rr;       /* PWM motor belakang kanan */
  uint8_t reset_odom;   /* 1 = reset counter encoder di STM32 */
  uint8_t estop_cmd;    /* 1 = stop paksa dari PC */
} PCtoSTM32_t;

/* 40 byte: dikirim STM32 ke ROS 2 setiap ~30 ms (33 Hz) */
typedef struct {
  uint16_t header;      /* isi 0x55AA */
  uint8_t estop_state;  /* 1 = tombol E-Stop fisik aktif, 0 = normal */
  uint8_t reserved;     /* isi 0 */
  float battery_pc;     /* Volt baterai PC/Jetson */
  float battery_motor;  /* Volt baterai motor PG45 */
  float yaw_deg;        /* Sudut yaw dari Razor IMU (derajat) */
  float accel_x;        /* Akselerasi X Razor IMU (m/s^2) */
  float accel_y;        /* Akselerasi Y Razor IMU (m/s^2) */
  int32_t enc_fl;       /* Encoder depan kiri */
  int32_t enc_fr;       /* Encoder depan kanan */
  int32_t enc_rl;       /* Encoder belakang kiri */
  int32_t enc_rr;       /* Encoder belakang kanan */
} STM32toPC_t;

#pragma pack(pop)

#endif /* UDP_PATROL_REF_H */
