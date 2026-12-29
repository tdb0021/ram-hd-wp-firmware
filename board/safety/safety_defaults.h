static uint8_t fca_compute_checksum(CAN_FIFOMailBox_TypeDef *to_push) {
  /* This function does not want the checksum byte in the input data.
  jeep chrysler canbus checksum from http://illmatics.com/Remote%20Car%20Hacking.pdf */
  uint8_t checksum = 0xFF;
  int len = GET_LEN(to_push);
  for (int j = 0; j < (len - 1); j++) {
    uint8_t shift = 0x80;
    uint8_t curr = (uint8_t)GET_BYTE(to_push, j);
    for (int i=0; i<8; i++) {
      uint8_t bit_sum = curr & shift;
      uint8_t temp_chk = checksum & 0x80U;
      if (bit_sum != 0U) {
        bit_sum = 0x1C;
        if (temp_chk != 0U) {
          bit_sum = 1;
        }
        checksum = checksum << 1;
        temp_chk = checksum | 1U;
        bit_sum ^= temp_chk;
      } else {
        if (temp_chk != 0U) {
          bit_sum = 0x1D;
        }
        checksum = checksum << 1;
        bit_sum ^= checksum;
      }
      checksum = bit_sum;
      shift = shift >> 1;
    }
  }
  return ~checksum;
}

static void send_steer_enable_speed(CAN_FIFOMailBox_TypeDef *to_fwd) {
  uint16_t real_speed = (uint16_t)(((uint16_t)GET_BYTE(to_fwd, 4) << 8) | (uint16_t)GET_BYTE(to_fwd, 5));
  wp_real_speed_raw = real_speed;
  wp_have_real_speed = true;

  // 0x276 request-alive timeout (~0.50 s at 50 Hz 0x11C)
  if (wp_276_miss_cnt < WP_276_TIMEOUT_FRAMES) {
    wp_276_miss_cnt += 1U;
  }
  if (wp_276_miss_cnt >= WP_276_TIMEOUT_FRAMES) {
    wp_req_active = false;
    wp_lkas_ctrl_active = false;
    is_op_active = false;
    if ((wp_state == WP_STATE_READY) || (wp_state == WP_STATE_RAMPING_UP)) {
      if (wp_fwd_speed_raw <= real_speed) {
        wp_fwd_speed_raw = real_speed;
        wp_state = WP_STATE_IDLE;
      } else {
        wp_state = WP_STATE_RAMPING_DOWN;
      }
    }
  }

  if (wp_state == WP_STATE_IDLE) {
    wp_fwd_speed_raw = real_speed;
  } else if (wp_state == WP_STATE_RAMPING_UP) {
    uint32_t next_spd = (uint32_t)wp_fwd_speed_raw + WP_RAMP_STEP_RAW;
    if (next_spd < (uint32_t)real_speed) {
      next_spd = (uint32_t)real_speed;
    }
    if (next_spd >= WP_TARGET_SPEED_RAW) {
      wp_fwd_speed_raw = (real_speed > WP_TARGET_SPEED_RAW) ? real_speed : (uint16_t)WP_TARGET_SPEED_RAW;
      wp_state = WP_STATE_READY;
    } else {
      wp_fwd_speed_raw = (uint16_t)next_spd;
    }
  } else if (wp_state == WP_STATE_READY) {
    wp_fwd_speed_raw = (real_speed > WP_TARGET_SPEED_RAW) ? real_speed : (uint16_t)WP_TARGET_SPEED_RAW;
  } else {
    // WP_STATE_RAMPING_DOWN
    if ((uint32_t)wp_fwd_speed_raw <= ((uint32_t)real_speed + WP_RAMP_STEP_RAW)) {
      wp_fwd_speed_raw = real_speed;
      wp_state = WP_STATE_IDLE;
    } else {
      wp_fwd_speed_raw = (uint16_t)(wp_fwd_speed_raw - WP_RAMP_STEP_RAW);
    }
  }

  uint32_t spd_rdhr = (((uint32_t)wp_fwd_speed_raw >> 8) & 0xFFU) | (((uint32_t)wp_fwd_speed_raw & 0xFFU) << 8);
  to_fwd->RDHR &= 0x00FF0000U;  // keep counter (byte 6), clear speed (bytes 4-5) and checksum (byte 7)
  to_fwd->RDHR |= spd_rdhr;
  uint8_t crc = fca_compute_checksum(to_fwd);
  to_fwd->RDHR |= ((uint32_t)crc << 24);
}

// Ram HD LKAS_COMMAND 0x276 (630): read & clear request bit (byte 4 bit 0), enforce ramp backup guard
static bool send_lkas_command_msg(CAN_FIFOMailBox_TypeDef *to_fwd) {
  uint8_t prev_state = wp_state;
  bool req = (GET_BYTE(to_fwd, 4) & 0x01U) != 0U;
  bool lkas_ctrl = (GET_BYTE(to_fwd, 3) & 0x07U) != 0U;

  wp_276_miss_cnt = 0U;
  wp_req_active = req;
  wp_lkas_ctrl_active = lkas_ctrl;
  is_op_active = lkas_ctrl;

  if (req) {
    if (wp_state == WP_STATE_IDLE) {
      if (wp_have_real_speed && (wp_real_speed_raw >= WP_TARGET_SPEED_RAW)) {
        wp_fwd_speed_raw = wp_real_speed_raw;
        wp_state = WP_STATE_READY;
      } else {
        wp_fwd_speed_raw = wp_real_speed_raw;
        wp_state = WP_STATE_RAMPING_UP;
      }
    } else if (wp_state == WP_STATE_RAMPING_DOWN) {
      if (wp_fwd_speed_raw < wp_real_speed_raw) {
        wp_fwd_speed_raw = wp_real_speed_raw;
      }
      if (wp_fwd_speed_raw >= WP_TARGET_SPEED_RAW) {
        wp_state = WP_STATE_READY;
      } else {
        wp_state = WP_STATE_RAMPING_UP;
      }
    } else {
      // WP_STATE_RAMPING_UP or WP_STATE_READY: continue
    }
  } else {
    if (wp_state == WP_STATE_READY) {
      // Hold until LKAS_CONTROL_BIT is 0 before ramping down
      if (!lkas_ctrl) {
        if (wp_fwd_speed_raw <= wp_real_speed_raw) {
          wp_fwd_speed_raw = wp_real_speed_raw;
          wp_state = WP_STATE_IDLE;
        } else {
          wp_state = WP_STATE_RAMPING_DOWN;
        }
      }
    } else if (wp_state == WP_STATE_RAMPING_UP) {
      if (wp_fwd_speed_raw <= wp_real_speed_raw) {
        wp_fwd_speed_raw = wp_real_speed_raw;
        wp_state = WP_STATE_IDLE;
      } else {
        wp_state = WP_STATE_RAMPING_DOWN;
      }
    } else {
      // WP_STATE_IDLE or WP_STATE_RAMPING_DOWN: continue
    }
  }

  bool modified = false;
  if (req) {
    to_fwd->RDHR &= ~0x00000001U;  // clear request bit (byte 4 bit 0)
    modified = true;
  }
  // Backup guard: while ramping (not ready and not idle), neutralize any active steer command
  if ((wp_state != WP_STATE_READY) && (wp_state != WP_STATE_IDLE) && lkas_ctrl) {
    // STEERING_TORQUE = 1024 (0x400 -> byte1[2:0]=4, byte2=0), LKAS_CONTROL_BIT = 0 (byte3[2:0]=0)
    to_fwd->RDLR &= 0xF800F8FFU;
    to_fwd->RDLR |= 0x00000400U;
    modified = true;
  }
  if (modified) {
    to_fwd->RDHR &= 0x00FFFFFFU;  // clear checksum (byte 7)
    uint8_t crc = fca_compute_checksum(to_fwd);
    to_fwd->RDHR |= ((uint32_t)crc << 24);
  }
  return (wp_state != prev_state);
}

static void send_trans_apa_signature(CAN_FIFOMailBox_TypeDef *to_fwd){
  int gear_R = 0xB;
  if (steer_type == 2) {
    to_fwd->RDLR &= 0xFFFFF0FF;  //clear speed and Checksum
    to_fwd->RDLR |= gear_R << 8;  //replace gear
  }
}
static void send_shifter_apa_signature(CAN_FIFOMailBox_TypeDef *to_fwd){
  int shifter_R = 0x1;
  if (steer_type == 2) {
    to_fwd->RDLR &= 0xFFFFFFE0;  //clear speed and Checksum
    to_fwd->RDLR |= shifter_R << 2;  //replace shifter
  }
}

static void send_rev_apa_signature(CAN_FIFOMailBox_TypeDef *to_fwd){
  if (steer_type == 2) {
    to_fwd->RDLR &= 0xFFFFFFEF;  //clear REV and Checksum
  }
}

static void send_wspd_apa_signature(CAN_FIFOMailBox_TypeDef *to_fwd){
  if (steer_type == 2) {
    to_fwd->RDLR &= 0x00000000;  //clear speed and Checksum
  }
}

static void send_count_apa_signature(CAN_FIFOMailBox_TypeDef *to_fwd){
  if (steer_type == 2) {
    to_fwd->RDLR &= 0x00000000;  //clear speed and Checksum
    to_fwd->RDHR &= 0x00000000;  //clear speed and Checksum
  }
}

static void send_xxx_apa_signature(CAN_FIFOMailBox_TypeDef *to_fwd){
  // Ram HD: 0x124 is a real 50 Hz truck message (wheel pulse counters), not a Pacifica APA frame.
  // Only blank it in APA mode (steer_type 2, never selected on Ram HD); otherwise pass through.
  if (steer_type == 2) {
    to_fwd->RDLR &= 0x00000000;  //clear speed and Checksum
  }
}

static void send_apa_signature(CAN_FIFOMailBox_TypeDef *to_fwd){
  int crc;
  int multi = 4; // steering torq multiplier
  int apa_torq = ((lkas_torq - 1024) * multi/4) + 1024;  //LKAS torq 768 to 1280 +-0.5NM  512  //APA torq 896 to 1152 +-1NM 128 0x80

  if ((steer_type == 2) && is_op_active) {
    to_fwd->RDLR &= 0x00000000;  //clear everything for new apa
    to_fwd->RDLR |= 0x50;  //replace apa req to true
    to_fwd->RDLR |= 0x20 << 8 << 8;  //replace apa type = 1
    to_fwd->RDLR |= apa_torq >> 8;  //replace torq
    to_fwd->RDLR |= (apa_torq & 0xFF) << 8;  //replace torq
  }
  to_fwd->RDHR &= 0x00FF0000;  //clear everything except counter
  crc = fca_compute_checksum(to_fwd);
  to_fwd->RDHR |= (((crc << 8) << 8) << 8);   //replace Checksum
};

static void send_acc_decel_msg(CAN_FIFOMailBox_TypeDef *to_fwd){
  int crc;

  if (is_oplong_enabled && !org_collision_active) {
    to_fwd->RDLR &= 0x00000000;
    to_fwd->RDHR &= 0x00FD0080; // keep the counter

    to_fwd->RDLR |= acc_stop << 5;
    to_fwd->RDLR |= acc_go << 6;
    to_fwd->RDLR |= ((acc_decel_cmd >> 8) << 8) << 8;
    to_fwd->RDLR |= ((acc_available << 8) << 8) << 4;
    to_fwd->RDLR |= ((acc_enabled << 8) << 8) << 5;
    to_fwd->RDLR |= ((acc_decel_cmd << 8) << 8) << 8;

    to_fwd->RDHR |= command_type << 4;
    to_fwd->RDHR |= ((acc_brk_prep << 8) << 8) << 1;

    crc = fca_compute_checksum(to_fwd);
    to_fwd->RDHR |= (((crc << 8) << 8) << 8);   //replace Checksum
  }
  else { //pass through
    to_fwd->RDLR |= 0x00000000;
    to_fwd->RDHR |= 0x00000000;
  }
}

static void send_acc_dash_msg(CAN_FIFOMailBox_TypeDef *to_fwd){

  if (is_oplong_enabled && !org_collision_active) {
    to_fwd->RDLR &= 0x7C000000;
    to_fwd->RDHR &= 0x00C8C000;
    to_fwd->RDLR |= acc_text_msg;
    to_fwd->RDLR |= acc_set_speed_kph << 8;
    to_fwd->RDLR |= (acc_set_speed_mph << 8) << 8;
    to_fwd->RDLR |= (((acc_text_req << 8) << 8) << 8) << 7;

    to_fwd->RDHR |= cruise_state << 4;
    to_fwd->RDHR |= cruise_icon << 8;
    to_fwd->RDHR |= ((lead_dist << 8) << 8) << 8;
  }
  else { //pass through
    to_fwd->RDLR |= 0x00000000;
    to_fwd->RDHR |= 0x00000000;
  }
}

static void send_acc_accel_msg(CAN_FIFOMailBox_TypeDef *to_fwd){
  int crc;

  if (is_oplong_enabled && !org_collision_active) {
    to_fwd->RDHR &= 0x00FF0000; // keep the counter
    to_fwd->RDHR |= (acc_eng_req << 7);
    to_fwd->RDHR |= (acc_torq >> 8) | ((acc_torq << 8) & 0xFFFF);
    crc = fca_compute_checksum(to_fwd);
    to_fwd->RDHR |= (((crc << 8) << 8) << 8);   //replace Checksum
  }
  else { //pass through
    to_fwd->RDLR |= 0x00000000;
    to_fwd->RDHR |= 0x00000000;
  }
}

static void send_wheel_button_msg(CAN_FIFOMailBox_TypeDef *to_fwd){
  int crc;
  if (is_oplong_enabled) {
    to_fwd->RDLR &= 0x00F000; // keep the counter
    if (org_acc_available) {
        to_fwd->RDLR |= 0x80; // send acc button to remove acc available status
    }
  crc = fca_compute_checksum(to_fwd);
  to_fwd->RDLR |= ((crc << 8) << 8);   //replace Checksum
  }
  else { //pass through
    to_fwd->RDLR |= 0x00000000;
    to_fwd->RDHR |= 0x00000000;
  }
}

static void chrysler_wp_fill(CAN_FIFOMailBox_TypeDef *to_send) {
  to_send->RIR = (0x4FFU << 21) | 1U;
  to_send->RDTR = 4U;
  to_send->RDLR = 0xA5U |
                  ((uint32_t)wp_state << 8) |
                  ((((uint32_t)wp_fwd_speed_raw >> 8) & 0xFFU) << 16) |
                  (((uint32_t)wp_fwd_speed_raw & 0xFFU) << 24);
  to_send->RDHR = 0U;
}

int default_rx_hook(CAN_FIFOMailBox_TypeDef *to_push) {
  int addr = GET_ADDR(to_push);
  int bus_num = GET_BUS(to_push);

  // Ram HD: 0x276 (630) and 0x11C (284) state/timeout are handled in send_lkas_command_msg / send_steer_enable_speed.
  if ((addr == 284) && (bus_num == 0)) {
    if (counter_502 > 0) {
        counter_284_502 += 1;
        if (counter_284_502 - counter_502 > 25) {
            is_oplong_enabled = false;
            acc_enabled = false;
            counter_502 = 0;
            counter_284_502 = 0;
        }
    }
  }

  if ((addr == 502) && (bus_num == 0)) {
    acc_stop = (GET_BYTE(to_push, 0) >> 5) & 0x1;
    acc_go = (GET_BYTE(to_push, 0) >> 6) & 0x1;
    acc_available = (GET_BYTE(to_push, 2) >> 4) & 0x1;
    acc_enabled = (GET_BYTE(to_push, 2) >> 5) & 0x1;
    acc_decel_cmd = ((GET_BYTE(to_push, 2) & 0xF) << 8) | GET_BYTE(to_push, 3);
    command_type = (GET_BYTE(to_push, 4) >> 4) & 0x7;
    acc_brk_prep = (GET_BYTE(to_push, 6) >> 1) & 0x1;
    counter_502 += 1;
  }

  if ((addr == 503) && (bus_num == 0)) {
    is_oplong_enabled = GET_BYTE(to_push, 3) & 0x1;
    acc_text_msg = GET_BYTE(to_push, 0);
    acc_set_speed_kph = GET_BYTE(to_push, 1);
    acc_set_speed_mph = GET_BYTE(to_push, 2);
    cruise_state = (GET_BYTE(to_push, 4) >> 4) & 0x7;
    cruise_icon = GET_BYTE(to_push, 5) & 0x3F;
    lead_dist = GET_BYTE(to_push, 7);
    acc_text_req = GET_BYTE(to_push, 3) >> 7;
  }

  if ((addr == 626) && (bus_num == 0)) {
    acc_eng_req = (GET_BYTE(to_push, 4) >> 7) & 0x1;
    acc_torq = (GET_BYTE(to_push, 4) & 0x7F) << 8 | GET_BYTE(to_push, 5);
  }

  if ((addr == 500) && (bus_num == 1)) {
    if (is_oplong_enabled) {
       org_acc_available = (GET_BYTE(to_push, 2) >> 4) & 0x1;
       org_cmd_type = (GET_BYTE(to_push, 4) >> 4) & 0x7;
       org_brk_pul = GET_BYTE(to_push, 6) & 0x1;
       if (org_brk_pul || (org_cmd_type > 1)) {
         org_collision_active = true;
       }
       else {
         org_collision_active = false;
       }
    }
    else{
       org_acc_available = false;
    }
  }
  return true;
}

// *** no output safety mode ***

static void nooutput_init(int16_t param) {
  UNUSED(param);
  controls_allowed = false;
  relay_malfunction_reset();
}

static int nooutput_tx_hook(CAN_FIFOMailBox_TypeDef *to_send) {
  UNUSED(to_send);
  return false;
}

static int nooutput_tx_lin_hook(int lin_num, uint8_t *data, int len) {
  UNUSED(lin_num);
  UNUSED(data);
  UNUSED(len);
  return false;
}

static int default_fwd_hook(int bus_num, CAN_FIFOMailBox_TypeDef *to_fwd) {
  UNUSED(to_fwd);
  UNUSED(bus_num);

  return -1;
}

const safety_hooks nooutput_hooks = {
  .init = nooutput_init,
  .rx = default_rx_hook,
  .tx = nooutput_tx_hook,
  .tx_lin = nooutput_tx_lin_hook,
  .fwd = default_fwd_hook,
};

// *** all output safety mode ***

static void alloutput_init(int16_t param) {
  UNUSED(param);
  controls_allowed = true;
  relay_malfunction_reset();
}

static int alloutput_tx_hook(CAN_FIFOMailBox_TypeDef *to_send) {
  UNUSED(to_send);
  return true;
}

static int alloutput_tx_lin_hook(int lin_num, uint8_t *data, int len) {
  UNUSED(lin_num);
  UNUSED(data);
  UNUSED(len);
  return true;
}

const safety_hooks alloutput_hooks = {
  .init = alloutput_init,
  .rx = default_rx_hook,
  .tx = alloutput_tx_hook,
  .tx_lin = alloutput_tx_lin_hook,
  .fwd = default_fwd_hook,
};
