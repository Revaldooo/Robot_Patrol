/*
 * Contoh integrasi LwIP UDP untuk STM32 (STM32CubeIDE).
 * Pastikan STM32 diset IP static 192.168.0.4 (subnet 255.255.255.0).
 */

#include <string.h>
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "udp_patrol_ref.h"

static struct udp_pcb *g_upcb = NULL;
static ip_addr_t g_pc_ip;
static PCtoSTM32_t g_rx_cmd;
static volatile uint32_t g_last_rx_tick = 0;

static void patrol_udp_recv_cb(
  void *arg, struct udp_pcb *pcb, struct pbuf *p,
  const ip_addr_t *addr, u16_t port)
{
  (void)arg;
  (void)pcb;
  if (p != NULL) {
    if (p->tot_len == sizeof(PCtoSTM32_t)) {
      PCtoSTM32_t tmp;
      pbuf_copy_partial(p, &tmp, sizeof(PCtoSTM32_t), 0);
      if (tmp.header == HDR_PC_TO_STM) {
        g_rx_cmd = tmp;
        g_pc_ip = *addr;          /* Otomatis simpan IP pengirim ROS 2 */
        g_last_rx_tick = HAL_GetTick();
        (void)port;
      }
    }
    pbuf_free(p);
  }
}

void patrol_udp_init(void)
{
  IP4_ADDR(&g_pc_ip, PATROL_PC_IP_0, PATROL_PC_IP_1, PATROL_PC_IP_2, PATROL_PC_IP_3);
  g_upcb = udp_new();
  if (g_upcb != NULL) {
    if (udp_bind(g_upcb, IP_ADDR_ANY, PATROL_STM_PORT) == ERR_OK) {
      udp_recv(g_upcb, patrol_udp_recv_cb, NULL);
    }
  }
}

/* Panggil di loop 33 Hz / timer 30 ms */
void patrol_udp_send_telemetry(
  float bat_pc, float bat_motor,
  float yaw_deg, float ax, float ay,
  int32_t enc_fl, int32_t enc_fr, int32_t enc_rl, int32_t enc_rr,
  uint8_t estop_hw)
{
  if (g_upcb == NULL) return;

  STM32toPC_t pkt;
  pkt.header = HDR_STM_TO_PC;
  pkt.estop_state = estop_hw;
  pkt.reserved = 0;
  pkt.battery_pc = bat_pc;
  pkt.battery_motor = bat_motor;
  pkt.yaw_deg = yaw_deg;
  pkt.accel_x = ax;
  pkt.accel_y = ay;
  pkt.enc_fl = enc_fl;
  pkt.enc_fr = enc_fr;
  pkt.enc_rl = enc_rl;
  pkt.enc_rr = enc_rr;

  struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, sizeof(STM32toPC_t), PBUF_RAM);
  if (p != NULL) {
    memcpy(p->payload, &pkt, sizeof(STM32toPC_t));
    udp_sendto(g_upcb, p, &g_pc_ip, PATROL_PC_PORT);
    pbuf_free(p);
  }
}

/* Cek watchdog di loop kontrol motor (500 ms tanpa paket = stop motor) */
uint8_t patrol_get_safe_pwm(int16_t *fl, int16_t *fr, int16_t *rl, int16_t *rr)
{
  if ((HAL_GetTick() - g_last_rx_tick) > 500U || g_rx_cmd.estop_cmd != 0) {
    *fl = 0; *fr = 0; *rl = 0; *rr = 0;
    return 0;
  }
  *fl = g_rx_cmd.pwm_fl;
  *fr = g_rx_cmd.pwm_fr;
  *rl = g_rx_cmd.pwm_rl;
  *rr = g_rx_cmd.pwm_rr;
  return 1;
}
