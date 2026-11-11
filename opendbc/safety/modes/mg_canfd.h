#ifndef SAFETY_MODES_MG_CANFD_H
#define SAFETY_MODES_MG_CANFD_H

#include "opendbc/safety/declarations.h"

// Messages are containers of 12-byte PDUs. A PDU has a 4-byte header and can be protected by a checksum and a counter.
// The counters are not checked, a PDU can be repeated or skipped in consecutive messages.
#define MG_CANFD_COMMON_RX_CHECKS                                                                                                              \
  {.msg = {{0xAB, 0, 48, 100U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* STEER_ANGLE */                        \
  {.msg = {{0x13E, 0, 64, 50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* ESP_SPEED */                          \
  {.msg = {{0x46, 0, 48, 100U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* GAS_PEDAL */                          \
  {.msg = {{0x16E, 2, 48, 50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* ACC_CMD */                            \

// AccAccelReq and AccTorqueReq
static const LongitudinalLimits MG_CANFD_LONG_LIMITS = {
  .max_accel = 1644,       // 1.0 m/s^2
  .min_accel = 744,        // -3.5 m/s^2
  .inactive_accel = 1444,  // 0 m/s^2
  .max_gas = 1751,
  .min_gas = 1696,
  .inactive_gas = 1696,    // no drive torque
};

static unsigned int mg_canfd_get_checksum_byte(const CANPacket_t *msg) {
  // GAS_PEDAL and ESP_SPEED are checked on their third PDU
  return ((msg->addr == 0x46U) || (msg->addr == 0x13EU)) ? 28U : 4U;
}

static uint32_t mg_canfd_get_checksum(const CANPacket_t *msg) {
  return msg->data[mg_canfd_get_checksum_byte(msg)];
}

static uint32_t mg_canfd_compute_checksum(const CANPacket_t *msg) {
  // CRC8 SAE J1850 over the 7 PDU bytes after the checksum
  unsigned int checksum_byte = mg_canfd_get_checksum_byte(msg);

  uint8_t crc = 0;
  for (unsigned int i = checksum_byte + 1U; i < (checksum_byte + 8U); i++) {
    crc = crc8_update(crc, msg->data[i], 0x1DU);
  }
  return crc;
}

static void mg_canfd_rx_hook(const CANPacket_t *msg) {
  // Steering angle
  if (msg_matches(msg, 0xABU, 0U)) {
    int angle_meas_new = from_offset(GET_BYTES_BE(msg, 6, 2), 32768);
    update_sample(&safety.angle_meas, angle_meas_new);
  }

  // Vehicle speed
  if (msg_matches(msg, 0x13EU, 0U)) {
    uint32_t speed_raw = GET_BYTES_BE(msg, 30, 2) & 0x7FFFU;
    float speed = (float)speed_raw * 0.015625f;
    safety.vehicle_moving = speed >= 0.1f;
    UPDATE_VEHICLE_SPEED(speed * KPH_TO_MS);
  }

  // Gas and brake pressed
  if (msg_matches(msg, 0x46U, 0U)) {
    safety.gas_pressed = msg->data[30] > 12U;  // 5%
    safety.brake_pressed = GET_BIT(msg, 237U);
  }

  // Stock ACC
  if (msg_matches(msg, 0x16EU, 2U)) {
    if (safety_setup.mg_longitudinal) {
      // The stock ACC is kept off, its message is only forwarded if it still requests braking
      uint32_t accel = (GET_BYTES_BE(msg, 7, 2) >> 5) & 0x7FFU;
      safety.mg_stock_braking = GET_BIT(msg, 54U) || ((int)accel < MG_CANFD_LONG_LIMITS.inactive_accel);
    } else {
      uint8_t acc_sts = msg->data[5] >> 5;
      bool cruise_engaged = (acc_sts >= 2U) && (acc_sts <= 6U);  // Active, Override, Brake Only, Standstill Active/Wait
      pcm_cruise_check(cruise_engaged);
    }
  }

  // Cruise buttons
  if (safety_setup.mg_longitudinal && msg_matches(msg, 0x1E1U, 0U)) {
    bool set_button = GET_BIT(msg, 45U);
    bool up_button = GET_BIT(msg, 63U);

    // like the stock ACC, the falling edge of SET toggles and the falling edge of up enters controls
    if (safety.mg_set_button_prev && !set_button) {
      if (safety.controls_allowed) {
        exit_controls();
      } else {
        enter_controls();
      }
    }
    if (safety.mg_up_button_prev && !up_button) {
      enter_controls();
    }

    safety.mg_set_button_prev = set_button;
    safety.mg_up_button_prev = up_button;
  }
}

static bool mg_canfd_tx_hook(const CANPacket_t *msg) {
  static const AngleSteeringLimits MG_CANFD_STEERING_LIMITS = {
    .max_angle = 1440,  // 90 deg
    .angle_deg_to_can = 16.0f,
    .angle_rate_up_lookup = {
      {0.f, 5.f, 25.f},
      {2.5f, 1.5f, 0.4f},
    },
    .angle_rate_down_lookup = {
      {0.f, 5.f, 25.f},
      {5.f, 2.f, 0.8f},
    },
  };

  const int MG_CANFD_MAX_LKA_TORQUE_LIMIT = 200;

  bool tx = true;

  // Steering control
  if (msg->addr == 0x89U) {
    int desired_angle = from_offset(GET_BYTES_BE(msg, 6, 2), 32600);
    uint8_t lka_sts = msg->data[5] >> 4;
    bool steer_control_enabled = lka_sts == 4U;

    if (steer_angle_cmd_checks(desired_angle, steer_control_enabled, MG_CANFD_STEERING_LIMITS)) {
      tx = false;
    }

    if (!steer_control_enabled && (lka_sts != 0U)) {
      tx = false;
    }

    // EPS torque limits to the left and right
    int torque_limit_left = from_offset((GET_BYTES_BE(msg, 16, 2) >> 5) & 0x7FFU, 1024);
    int torque_limit_right = from_offset((GET_BYTES_BE(msg, 17, 2) >> 2) & 0x7FFU, 1024);
    int max_torque_limit = steer_control_enabled ? MG_CANFD_MAX_LKA_TORQUE_LIMIT : 0;
    if (safety_max_limit_check(torque_limit_left, max_torque_limit, 0) || safety_max_limit_check(torque_limit_right, 0, -max_torque_limit)) {
      tx = false;
    }

    // The unknown field is sent as the stock camera does
    if (GET_BYTES_LE(msg, 8, 4) != 0xFFFF1F80U) {
      tx = false;
    }
  }

  // Longitudinal control
  if (msg->addr == 0x16EU) {
    uint8_t acc_sts = msg->data[5] >> 5;
    bool go_req = GET_BIT(msg, 44U);
    bool decel_req = GET_BIT(msg, 54U);
    uint32_t accel_raw = (GET_BYTES_BE(msg, 7, 2) >> 5) & 0x7FFU;
    int accel = (int)accel_raw;
    bool torque_act = GET_BIT(msg, 372U);
    uint32_t torque_raw = GET_BYTES_BE(msg, 46, 2) & 0xFFFU;
    int torque = (int)torque_raw;

    if (longitudinal_accel_checks(accel, MG_CANFD_LONG_LIMITS) || longitudinal_gas_checks(torque, MG_CANFD_LONG_LIMITS)) {
      tx = false;
    }

    // Stand By carries no request and is the only state allowed while not engaged
    bool standby = acc_sts == 1U;
    bool request = go_req || decel_req || torque_act || (accel != MG_CANFD_LONG_LIMITS.inactive_accel) || (torque != MG_CANFD_LONG_LIMITS.inactive_gas);
    if (standby ? request : !get_longitudinal_allowed()) {
      tx = false;
    }

    // Besides Stand By only Active and, while stopped, Standstill Active are sent
    bool standstill_active = (acc_sts == 5U) && !safety.vehicle_moving;
    if (!standby && (acc_sts != 2U) && !standstill_active) {
      tx = false;
    }

    // No drive torque while braking
    if (decel_req && (torque_act || (torque != MG_CANFD_LONG_LIMITS.inactive_gas))) {
      tx = false;
    }

    // The unknown field is sent as the stock ACC does
    if (GET_BYTES_LE(msg, 18, 2) != 0x0F6AU) {
      tx = false;
    }

    // The message of the stock ACC is forwarded while it brakes
    if (safety.mg_stock_braking) {
      tx = false;
    }
  }

  // Cruise buttons to the stock ACC: no button may be pressed
  if (msg->addr == 0x1E1U) {
    if (((msg->data[5] & 0xF0U) != 0U) || (msg->data[6] != 0U) || (msg->data[7] != 0U) || ((msg->data[8] & 0x7FU) != 0U)) {
      tx = false;
    }
  }

  return tx;
}

static bool mg_canfd_fwd_hook(int bus_num, int addr) {
  // ACC_CMD
  return safety_setup.mg_longitudinal && (bus_num == 2) && (addr == 0x16E) && !safety.mg_stock_braking;
}

static safety_config mg_canfd_init(uint16_t param) {
  // 0x89 = LKA_CMD, 0x1DA = LKA_STATE
  static const CanMsg MG_CANFD_TX_MSGS[] = {
    {0x89, 0, 24, .check_relay = true},
    {0x1DA, 0, 48, .check_relay = true},
  };

  // 0x16E = ACC_CMD, 0x1E1 = CRUISE_BUTTONS
  static const CanMsg MG_CANFD_LONG_TX_MSGS[] = {
    {0x89, 0, 24, .check_relay = true},
    {0x16E, 0, 48, .check_relay = true, .disable_static_blocking = true},
    {0x1E1, 2, 12, .check_relay = true},
  };

  static const RxCheck mg_canfd_rx_checks[] = {
    MG_CANFD_COMMON_RX_CHECKS
  };

  static const RxCheck mg_canfd_long_rx_checks[] = {
    MG_CANFD_COMMON_RX_CHECKS
    {.msg = {{0x1E1, 0, 12, 20U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},   // CRUISE_BUTTONS
  };

  const uint16_t MG_CANFD_FLAG_LONG_CONTROL = 1;
  safety_setup.mg_longitudinal = GET_FLAG(param, MG_CANFD_FLAG_LONG_CONTROL);

  return safety_setup.mg_longitudinal ? BUILD_SAFETY_CFG(mg_canfd_long_rx_checks, MG_CANFD_LONG_TX_MSGS) : \
                                        BUILD_SAFETY_CFG(mg_canfd_rx_checks, MG_CANFD_TX_MSGS);
}

const safety_hooks mg_canfd_hooks = {
  .init = mg_canfd_init,
  .rx = mg_canfd_rx_hook,
  .tx = mg_canfd_tx_hook,
  .fwd = mg_canfd_fwd_hook,
  .get_checksum = mg_canfd_get_checksum,
  .compute_checksum = mg_canfd_compute_checksum,
};

#endif  // SAFETY_MODES_MG_CANFD_H
