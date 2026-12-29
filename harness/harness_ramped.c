// Host harness for the ramped Ram HD WP firmware.
// Compiles the exact board/safety/safety_defaults.h and models bus-0 -> EPS (bus 2)
// forwarding and 0x4FF status emission from board/drivers/can.h.
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct { uint32_t RIR; uint32_t RDTR; uint32_t RDLR; uint32_t RDHR; } CAN_FIFOMailBox_TypeDef;
#define GET_BUS(msg) (((msg)->RDTR >> 4) & 0xFF)
#define GET_LEN(msg) ((msg)->RDTR & 0xF)
#define GET_ADDR(msg) ((((msg)->RIR & 4) != 0) ? ((msg)->RIR >> 3) : ((msg)->RIR >> 21))
#define GET_BYTE(msg, b) (((int)(b) > 3) ? (((msg)->RDHR >> (8U * ((unsigned int)(b) % 4U))) & 0xFFU) : (((msg)->RDLR >> (8U * (unsigned int)(b))) & 0xFFU))
#define UNUSED(x) (void)(x)

// Stubs for safety_declarations.h / safety_defaults.h
struct sample_t { int values[6]; int min; int max; };
typedef void (*safety_hook_init)(int16_t param);
typedef int (*rx_hook)(CAN_FIFOMailBox_TypeDef *to_push);
typedef int (*tx_hook)(CAN_FIFOMailBox_TypeDef *to_send);
typedef int (*tx_lin_hook)(int lin_num, uint8_t *data, int len);
typedef int (*fwd_hook)(int bus_num, CAN_FIFOMailBox_TypeDef *to_fwd);
typedef struct {
  safety_hook_init init;
  rx_hook rx;
  tx_hook tx;
  tx_lin_hook tx_lin;
  fwd_hook fwd;
} safety_hooks;
static void relay_malfunction_reset(void) {}

// Include the exact declarations & implementation from this repository
#define WP_STATE_IDLE 0U
#define WP_STATE_RAMPING_UP 1U
#define WP_STATE_READY 2U
#define WP_STATE_RAMPING_DOWN 3U
#define WP_TARGET_SPEED_RAW 8320U
#define WP_RAMP_STEP_RAW 330U
#define WP_276_TIMEOUT_FRAMES 25U

bool controls_allowed = false;
bool is_op_active = false;
int lkas_torq = 1024;
int steer_type = 3;
uint8_t wp_state = WP_STATE_IDLE;
bool wp_req_active = false;
bool wp_lkas_ctrl_active = false;
bool wp_have_real_speed = false;
uint16_t wp_real_speed_raw = 0U;
uint16_t wp_fwd_speed_raw = 0U;
uint16_t wp_276_miss_cnt = 0U;

bool is_oplong_enabled = false;
int acc_set_speed_kph = 255, acc_set_speed_mph = 255, cruise_state = 0, cruise_icon = 0, lead_dist = 255, acc_text_msg = 0;
bool acc_text_req = false, acc_stop = false, acc_go = false, acc_available = false, acc_enabled = false, acc_brk_prep = false;
int acc_decel_cmd = 4094, command_type = 0, acc_torq = 7767;
bool acc_eng_req = 0;
bool org_acc_available = false; int org_cmd_type = 0; bool org_brk_pul = false; bool org_collision_active = false;
int counter_284_502 = 0, counter_284 = 0, counter_284_658 = 0, counter_658 = 0, counter_502 = 0;

#include "../board/safety/safety_defaults.h"

static void mk(CAN_FIFOMailBox_TypeDef *m, int addr, int bus, const uint8_t *d, int len) {
  m->RIR = (uint32_t)addr << 21;
  m->RDTR = (uint32_t)len | ((uint32_t)bus << 4);
  m->RDLR = (uint32_t)d[0] | (uint32_t)d[1] << 8 | (uint32_t)d[2] << 16 | (uint32_t)d[3] << 24;
  m->RDHR = len > 4 ? ((uint32_t)d[4] | (uint32_t)d[5] << 8 | (uint32_t)d[6] << 16 | (uint32_t)d[7] << 24) : 0;
}
static void unmk(const CAN_FIFOMailBox_TypeDef *m, uint8_t *d) {
  for (int i = 0; i < 4; i++) { d[i] = (m->RDLR >> (8 * i)) & 0xFF; d[i + 4] = (m->RDHR >> (8 * i)) & 0xFF; }
}
static int hex2bytes(const char *h, uint8_t *d) {
  int n = (int)strlen(h) / 2;
  for (int i = 0; i < n; i++) { unsigned v; sscanf(h + 2 * i, "%2x", &v); d[i] = v; }
  return n;
}
static void puthex(const uint8_t *d, int len) {
  for (int i = 0; i < len; i++) printf("%02x", d[i]);
  if (len == 0) printf("-");
}

// Output line: t addr len wp_state in_hex out_hex_or_DROP crc_ok wp4ff_hex_or_dash
int main(void) {
  char line[256];
  while (fgets(line, sizeof line, stdin)) {
    double t; int bus, addr; char hex[64];
    if (sscanf(line, "%lf %d %d %63s", &t, &bus, &addr, hex) != 4) continue;
    uint8_t d[8] = {0}; int len = hex2bytes(hex, d);
    CAN_FIFOMailBox_TypeDef m; mk(&m, addr, bus, d, len);
    if (bus == 0) {
      CAN_FIFOMailBox_TypeDef mod = m;
      int drop = 0, crc_ok = -1, sent_4ff = 0;
      CAN_FIFOMailBox_TypeDef wp_msg = {0};
      int special = (addr == 284) || (addr == 292) || (addr == 324) || (addr == 344) || (addr == 368) || (addr == 514) || (addr == 630) || (addr == 671) || (addr == 820);
      if (!special) {
        if ((addr == 502) || (addr == 503) || (addr == 626)) drop = 1;
      } else {
        if (addr == 284) {
          send_steer_enable_speed(&mod);
          crc_ok = (fca_compute_checksum(&mod) == ((mod.RDHR >> 24) & 0xFF));
          chrysler_wp_fill(&wp_msg);
          sent_4ff = 1;
        }
        if (addr == 630) {
          bool changed = send_lkas_command_msg(&mod);
          crc_ok = (fca_compute_checksum(&mod) == ((mod.RDHR >> 24) & 0xFF));
          if (changed) {
            chrysler_wp_fill(&wp_msg);
            sent_4ff = 1;
          }
        }
        if (addr == 292) send_xxx_apa_signature(&mod);
        if (addr == 324) send_trans_apa_signature(&mod);
        if (addr == 344) send_count_apa_signature(&mod);
        if (addr == 368) send_shifter_apa_signature(&mod);
        if (addr == 514) send_wspd_apa_signature(&mod);
        if (addr == 671) send_apa_signature(&mod);
        if (addr == 820) send_rev_apa_signature(&mod);
      }
      uint8_t o[8]; unmk(&mod, o);
      printf("%.6f %d %d %u ", t, addr, len, (unsigned)wp_state);
      puthex(d, len); printf(" ");
      if (drop) printf("DROP"); else puthex(o, len);
      printf(" %d ", crc_ok);
      if (sent_4ff) {
        uint8_t w[8]; unmk(&wp_msg, w);
        puthex(w, (int)(wp_msg.RDTR & 0xF));
      } else {
        printf("-");
      }
      printf("\n");
    }
    default_rx_hook(&m);
  }
  return 0;
}
