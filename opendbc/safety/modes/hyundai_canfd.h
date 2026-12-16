#ifndef SAFETY_MODES_HYUNDAI_CANFD_H
#define SAFETY_MODES_HYUNDAI_CANFD_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/hyundai_common.h"

#define HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(bus) \
  {0x1CF, (bus), 8, .check_relay = false},  /* CRUISE_BUTTON */   \

#define HYUNDAI_CANFD_CRUISE_BUTTON_ALT_TX_MSGS(bus) \
  {0x1AA, bus, 16, .check_relay = false},  /* CRUISE_BUTTONS_ALT */ \

#define HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(a_can, e_can) \
  HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(e_can)                        \
  {0x50,  (a_can), 16, .check_relay = (a_can) == 0},  /* LKAS */      \
  {0x2A4, (a_can), 24, .check_relay = (a_can) == 0},  /* CAM_0x2A4 */ \

#define HYUNDAI_CANFD_LKA_STEER_MSG_ALT_COMMON_TX_MSGS(a_can, e_can) \
  HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(e_can)                        \
  {0x110, (a_can), 32, .check_relay = (a_can) == 0},  /* LKAS_ALT */  \
  {0x362, (a_can), 32, .check_relay = (a_can) == 0},  /* CAM_0x362 */ \

#define HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(e_can)  \
  {0x12A, (e_can), 16, .check_relay = (e_can) == 0},  /* LFA */            \
  {0x1E0, (e_can), 16, .check_relay = (e_can) == 0},  /* LFAHDA_CLUSTER */ \

#define HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(e_can, longitudinal) \
  {0x1A0, (e_can), 32, .check_relay = (longitudinal)},  /* SCC_CONTROL */ \

// *** Addresses checked in rx hook ***
#define HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(pt_bus)                                                                  \
  {.msg = {{0x35, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true},                  \
           {0x105, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }}},        \

// ICE: ACCELERATOR_BRAKE_ALT (0x100). Some ICE cars also send an invalid ACCELERATOR_ALT (0x105)
#define HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(pt_bus)                                                                        \
  {.msg = {{0x100, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

#define HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                          \
  {.msg = {{0x175, (pt_bus), 24, 50U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{0xa0, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{0xea, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(pt_bus)                                                                                            \
  HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                                                       \
  {.msg = {{0x1cf, (pt_bus), 8, 50U, .ignore_checksum = true, .max_counter = 0xfU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(pt_bus)                                                                                              \
  HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                                                         \
  {.msg = {{0x1aa, (pt_bus), 16, 50U, .ignore_checksum = true, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

// SCC_CONTROL (from ADAS unit or camera)
#define HYUNDAI_CANFD_SCC_ADDR_CHECK(scc_bus)                                                                            \
  {.msg = {{0x1a0, (scc_bus), 32, 50U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

static unsigned int hyundai_canfd_get_lka_addr(void) {
  return safety_setup.hyundai_canfd_lka_steer_msg_alt ? 0x110U : 0x50U;
}

static uint8_t hyundai_canfd_get_counter(const CANPacket_t *msg) {
  uint8_t ret = 0;
  if (GET_LEN(msg) == 8U) {
    ret = msg->data[1] >> 4;
  } else {
    ret = msg->data[2];
  }
  return ret;
}

static uint32_t hyundai_canfd_get_checksum(const CANPacket_t *msg) {
  uint32_t chksum = GET_BYTES_LE(msg, 0, 2);
  return chksum;
}

static void hyundai_canfd_rx_hook(const CANPacket_t *msg) {
  const unsigned pt_bus = safety_setup.hyundai_canfd_lka_steer_msg ? 1U : 0U;
  const unsigned int scc_bus = safety_setup.hyundai_camera_scc ? 2U : pt_bus;

  // driver torque
  if (msg_matches(msg, 0xeaU, pt_bus)) {
    int torque_driver_new = from_offset(GET_BYTES_LE(msg, 10, 2) & 0x1FFFU, 4095);
    update_sample(&safety.torque_driver, torque_driver_new);
    if (safety_setup.hyundai_pleos_connect) {
      const int angle = to_signed(GET_BYTES_LE(msg, 16, 2), 16);
      const uint8_t state = msg->data[18] & 0xFU;
      const bool ready = (state == 1U) || (state == 2U);
      const bool fault = ((msg->data[18] & 0x70U) != 0U) || ((msg->data[6] & 0xC0U) != 0U);
      // 0x7FFE and 0x7FFF are uninitialized/error. Keep the previous reference
      // for inactive frames and require fresh valid MDPS feedback to steer.
      const bool valid_angle = angle < 32766;
      safety.hyundai_angle_available = ready && !fault && valid_angle;
      if (valid_angle) {
        update_sample(&safety.angle_meas, angle);
      }
    }
  }

  // cruise buttons
  unsigned int button_addr = safety_setup.hyundai_canfd_alt_buttons ? 0x1aaU : 0x1cfU;
  if (safety_setup.hyundai_pleos_connect) {
    button_addr = 0x10bU;
  }
  if (msg_matches(msg, button_addr, pt_bus)) {
    bool main_button = false;
    uint8_t cruise_button = 0U;
    if (safety_setup.hyundai_pleos_connect) {
      cruise_button = GET_BIT(msg, 82U) ? HYUNDAI_BTN_CANCEL : (msg->data[10] & 0x3U);
      main_button = GET_BIT(msg, 83U);
      safety.mads_button_press = GET_BIT(msg, 87U) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
    } else if (msg_matches(msg, 0x1cfU, pt_bus)) {
      cruise_button = msg->data[2] & 0x7U;
      main_button = GET_BIT(msg, 19U);
      safety.mads_button_press = GET_BIT(msg, 23U) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
    } else {
      cruise_button = (msg->data[4] >> 4) & 0x7U;
      main_button = GET_BIT(msg, 34U);
      safety.mads_button_press = GET_BIT(msg, 39U) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
    }
    hyundai_common_cruise_buttons_check(cruise_button, main_button);
  }

  // gas press, different for EV, hybrid, and ICE models
  if (msg_matches(msg, 0x35U, pt_bus) && safety_setup.hyundai_ev_gas_signal) {
    safety.gas_pressed = msg->data[5] != 0U;
  }
  if (msg_matches(msg, 0x105U, pt_bus) && safety_setup.hyundai_hybrid_gas_signal) {
    safety.gas_pressed = ((msg->data[12] >> 7) | msg->data[13] | (msg->data[14] & 1U)) != 0U;
  }
  if (msg_matches(msg, 0x100U, pt_bus)) {
    safety.gas_pressed = GET_BIT(msg, 176U);
  }

  // brake press
  if (msg_matches(msg, 0x175U, pt_bus)) {
    safety.brake_pressed = GET_BIT(msg, 81U);
  }

  // vehicle moving
  if (msg_matches(msg, 0xa0U, pt_bus)) {
    uint32_t fl = (GET_BYTES_LE(msg, 8, 2)) & 0x3FFFU;
    uint32_t fr = (GET_BYTES_LE(msg, 10, 2)) & 0x3FFFU;
    uint32_t rl = (GET_BYTES_LE(msg, 12, 2)) & 0x3FFFU;
    uint32_t rr = (GET_BYTES_LE(msg, 14, 2)) & 0x3FFFU;
    safety.vehicle_moving = (fl > HYUNDAI_STANDSTILL_THRSLD) || (fr > HYUNDAI_STANDSTILL_THRSLD) ||
                     (rl > HYUNDAI_STANDSTILL_THRSLD) || (rr > HYUNDAI_STANDSTILL_THRSLD);
    if (safety_setup.hyundai_pleos_connect) {
      // The angle model needs speed in m/s, not just the moving flag.
      const uint32_t speed_sum = fl + fr + rl + rr;
      UPDATE_VEHICLE_SPEED((float)speed_sum / 4.0f * 0.03125f * KPH_TO_MS);
    }
  }

  // cruise state
  if (!safety_setup.hyundai_longitudinal && msg_matches(msg, 0x1a0U, scc_bus)) {
    // 1=enabled, 2=driver override
    uint8_t cruise_status = (msg->data[8] >> 4) & 0x7U;
    bool cruise_engaged = (cruise_status == 1U) || (cruise_status == 2U);
    hyundai_common_cruise_state_check(cruise_engaged);
    safety.acc_main_on = GET_BIT(msg, 66U);
  }

  hyundai_common_reset_acc_main_on_mismatches();
}

static bool hyundai_canfd_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits HYUNDAI_CANFD_STEERING_LIMITS = {
    .max_torque = 270,
    .max_rt_delta = 112,
    .max_rate_up = 2,
    .max_rate_down = 3,
    .driver_torque_allowance = 250,
    .driver_torque_multiplier = 2,
    .type = TorqueDriverLimited,

    // the EPS faults when the steering angle is above a certain threshold for too long. to prevent this,
    // we allow setting torque actuation bit to 0 while maintaining the requested torque value for two consecutive frames
    .min_valid_request_frames = 89,
    .max_invalid_request_frames = 2,
    .min_valid_request_rt_interval = 810000,  // 810ms; a ~10% buffer on cutting every 90 frames
    .has_steer_req_tolerance = true,
  };

  // Match the PV5 controller's absolute limit in both active and inactive states.
  // The vehicle model also limits lateral acceleration, jerk and command frequency.
  const AngleSteeringLimits HYUNDAI_PV5_STEERING_LIMITS = {
    .max_angle = 1750,
    .angle_deg_to_can = 10.0f,
    .frequency = 100U,
  };
  const AngleSteeringParams HYUNDAI_PV5_STEERING_PARAMS = {
    .slip_factor = -0.0008615808609487565f,  // calc_slip_factor(VM)
    .steer_ratio = 16.4f,
    .wheelbase = 2.995f,
  };

  bool tx = true;

  // Only the validated PV5 configuration below whitelists LFA_ALT.
  if (msg->addr == 0xCBU) {
    const uint8_t state = msg->data[3] >> 4U;
    const bool steer_angle_req = state == 2U;
    const int desired_angle = to_signed(GET_BYTES_LE(msg, 4, 2) & 0x3FFFU, 14);
    const uint8_t gain_raw = msg->data[6];
    const bool angle_violation = safety_max_limit_check(desired_angle, HYUNDAI_PV5_STEERING_LIMITS.max_angle,
                                                       -HYUNDAI_PV5_STEERING_LIMITS.max_angle);
    const bool gain_violation = (gain_raw > 250U) || (!steer_angle_req && (gain_raw != 0U));
    const bool state_violation = (state != 1U) && !steer_angle_req;
    // Cap direct MDPS requests at 2.2 degrees per 10 ms even at parking speeds.
    const bool step_violation = safety_max_limit_check(desired_angle - safety.desired_angle_last, 22, -22);
    const bool active_violation = steer_angle_req && (!safety.hyundai_angle_available || step_violation);
    // LFA_ALT only uses the level 2 interface.
    const bool other_request = ((msg->data[3] & 0xFU) != 0U) || ((msg->data[7] & 0x3U) != 0U) || (msg->data[8] != 0U);
    // Rejected requests must never advance the reference for the next step.
    if (angle_violation || gain_violation || state_violation || active_violation || other_request) {
      tx = false;
    } else {
      tx = !steer_angle_cmd_checks_vm(desired_angle, steer_angle_req, HYUNDAI_PV5_STEERING_LIMITS,
                                      HYUNDAI_PV5_STEERING_PARAMS);
    }
  }

  // steering
  const unsigned int steer_addr = (safety_setup.hyundai_canfd_lka_steer_msg && !safety_setup.hyundai_longitudinal) ? hyundai_canfd_get_lka_addr() : 0x12aU;
  if (msg->addr == steer_addr) {
    int desired_torque = from_offset((GET_BYTES_LE(msg, 5, 2) >> 1U) & 0x7FFU, 1024);
    bool steer_req = GET_BIT(msg, 52U);

    if (steer_torque_cmd_checks(desired_torque, steer_req, HYUNDAI_CANFD_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // cruise buttons check
  if (((msg->addr == 0x1cfU) || (msg->addr == 0x1aaU)) && !(safety_setup.hyundai_ccnc && safety_setup.hyundai_camera_scc && safety_setup.hyundai_longitudinal)) {
    uint8_t button = (msg->addr == 0x1cfU) ? (msg->data[2] & 0x7U) : ((msg->data[4] >> 4) & 0x7U);
    bool is_cancel = (button == HYUNDAI_BTN_CANCEL);
    bool is_resume = (button == HYUNDAI_BTN_RESUME);
    bool is_set = (button == HYUNDAI_BTN_SET);

    bool allowed = (is_cancel && safety.cruise_engaged_prev) || ((is_resume || is_set) && safety.controls_allowed);
    if (!allowed) {
      tx = false;
    }
  }

  // UDS: only tester present ("\x02\x3E\x80\x00\x00\x00\x00\x00") allowed on diagnostics address
  if ((safety_setup.hyundai_canfd_lka_steer_msg && (msg->addr == 0x730U)) || (!safety_setup.hyundai_camera_scc && (msg->addr == 0x7D0U))) {
    if (GET_BYTES_64_LE(msg, 0, 8) != 0x0000000000803E02ULL) {
      tx = false;
    }
  }

  // ACCEL: safety check
  if (msg->addr == 0x1a0U) {
    int desired_accel_raw = from_offset(GET_BYTES_LE(msg, 16, 2) & 0x7FFU, 1023);
    int desired_accel_val = from_offset(GET_BYTES_LE(msg, 17, 2) >> 4, 1023);

    bool violation = false;

    if (safety_setup.hyundai_longitudinal) {
      const bool raw_violation = longitudinal_accel_checks(desired_accel_raw, HYUNDAI_LONG_LIMITS);
      const bool val_violation = longitudinal_accel_checks(desired_accel_val, HYUNDAI_LONG_LIMITS);
      violation = raw_violation || val_violation;
    } else {
      // only used to cancel on here
      const uint8_t acc_mode = (msg->data[8] >> 4) & 0x7U;
      if (acc_mode != 4U) {
        violation = true;
      }

      if ((desired_accel_raw != 0) || (desired_accel_val != 0)) {
        violation = true;
      }
    }

    if (violation) {
      tx = false;
    }

    safety.hyundai_acc_main_on_tx = GET_BIT(msg, 66U);
    hyundai_common_acc_main_on_sync();
  }

  return tx;
}

static safety_config hyundai_canfd_init(uint16_t param) {
  const uint16_t HYUNDAI_PARAM_CANFD_LKA_STEER_MSG_ALT = 128;
  const uint16_t HYUNDAI_PARAM_CANFD_ALT_BUTTONS = 32;
  const uint16_t HYUNDAI_PARAM_CANFD_ANGLE_STEERING = 1024;
  const uint16_t HYUNDAI_PARAM_PLEOS_CONNECT = 4096;

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(0, 1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_ALT_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_ALT_COMMON_TX_MSGS(0, 1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_ALT_BUTTONS_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(0, 1)
    HYUNDAI_CANFD_CRUISE_BUTTON_ALT_TX_MSGS(1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_ALT_ALT_BUTTONS_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_ALT_COMMON_TX_MSGS(0, 1)
    HYUNDAI_CANFD_CRUISE_BUTTON_ALT_TX_MSGS(1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_LONG_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(0, 1)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(1)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(1, true)
    {0x51,  0, 32, .check_relay = false},  // ADRV_0x51
    {0x730, 1,  8, .check_relay = false},  // tester present for ADAS ECU disable
    {0x160, 1, 16, .check_relay = false},  // ADRV_0x160
    {0x1EA, 1, 32, .check_relay = false},  // ADRV_0x1ea
    {0x200, 1,  8, .check_relay = false},  // ADRV_0x200
    {0x345, 1,  8, .check_relay = false},  // ADRV_0x345
    {0x1DA, 1, 32, .check_relay = false},  // ADRV_0x1da
  };

  static const CanMsg HYUNDAI_CANFD_LFA_STEERING_TX_MSGS[] = {
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, false)
  };

  // ADRV_0x160 is checked for radar liveness
  static const CanMsg HYUNDAI_CANFD_LFA_STEERING_LONG_TX_MSGS[] = {
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, true)
    {0x160, 0, 16, .check_relay = true},  // ADRV_0x160
    {0x7D0, 0, 8, .check_relay = false},  // tester present for radar ECU disable
  };

  // ADRV_0x160 is checked for relay malfunction
#define HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(longitudinal) \
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2) \
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0) \
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, (longitudinal)) \
    {0x160, 0, 16, .check_relay = (longitudinal)}, /* ADRV_0x160 */ \

  hyundai_common_init(param);

  safety_setup.hyundai_canfd_alt_buttons = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ALT_BUTTONS);
  safety_setup.hyundai_canfd_lka_steer_msg_alt = GET_FLAG(param, HYUNDAI_PARAM_CANFD_LKA_STEER_MSG_ALT);

  safety_setup.hyundai_pleos_connect = GET_FLAG(param, HYUNDAI_PARAM_PLEOS_CONNECT);
  const bool angle_steering = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ANGLE_STEERING);

  const bool ice_gas = !safety_setup.hyundai_ev_gas_signal && !safety_setup.hyundai_hybrid_gas_signal;

  safety_config ret = {0};
  if (safety_setup.hyundai_pleos_connect || angle_steering) {
    // PV5 uses stock camera SCC. Do not fall through to the torque/ccNC variants.
    static const RxCheck hyundai_canfd_pleos_connect_rx_checks[] = {
      {.msg = {{0x35, 0, 32, 100U, .max_counter = 0xffU, .counter_step = 2U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      HYUNDAI_CANFD_COMMON_RX_CHECKS(0)
      {.msg = {{0x10b, 0, 16, 1U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},
      HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
    };
    static const CanMsg hyundai_canfd_pleos_connect_tx_msgs[] = {
      HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, false)
      {0x161, 0, 32, .check_relay = true},  // CCNC_0x161
      {0x162, 0, 32, .check_relay = true},  // CCNC_0x162
      {0x7C4, 2,  8, .check_relay = true},
      {0xEA,  2, 24, .check_relay = true},  // MDPS
      {0xCB,  0, 24, .check_relay = true},  // LFA_ALT
    };
    if (safety_setup.hyundai_pleos_connect && angle_steering &&
        safety_setup.hyundai_ev_gas_signal && safety_setup.hyundai_camera_scc &&
        !safety_setup.hyundai_longitudinal && !safety_setup.hyundai_canfd_lka_steer_msg) {
      ret = BUILD_SAFETY_CFG(hyundai_canfd_pleos_connect_rx_checks, hyundai_canfd_pleos_connect_tx_msgs);
    }
  } else if (safety_setup.hyundai_longitudinal) {
    if (safety_setup.hyundai_canfd_lka_steer_msg) {
      static const RxCheck hyundai_canfd_lka_steer_msg_long_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(1)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
      };

      static const RxCheck hyundai_canfd_lka_steer_msg_long_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(1)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
      };

      if (ice_gas) {
        SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_long_ice_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_long_rx_checks, ret);
      }
      SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_LONG_TX_MSGS, ret);
    } else {
      // Longitudinal checks for LFA steering
      static const RxCheck hyundai_canfd_long_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
      };

      static const RxCheck hyundai_canfd_long_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_long_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_long_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(true)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_ccnc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
        HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, true)
        {0x1CF, 2,  8, .check_relay = true},  // CRUISE_BUTTONS
        {0x161, 0, 32, .check_relay = true},  // CCNC_0x161
        {0x162, 0, 32, .check_relay = true},  // CCNC_0x162
        {0xEA,  2, 24, .check_relay = true},  // MDPS
      };

      if (safety_setup.hyundai_canfd_alt_buttons) {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_alt_buttons_long_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_alt_buttons_long_rx_checks, ret);
        }
      } else {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_long_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_long_rx_checks, ret);
        }
      }

      if (safety_setup.hyundai_camera_scc) {
        if (safety_setup.hyundai_ccnc) {
          SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_ccnc_tx_msgs, ret);
        } else {
          SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_tx_msgs, ret);
        }
      } else {
        SET_TX_MSGS(HYUNDAI_CANFD_LFA_STEERING_LONG_TX_MSGS, ret);
      }
    }
  } else {
    if (safety_setup.hyundai_canfd_lka_steer_msg) {
      // *** LKA steering checks ***
      // E-CAN is on bus 1, SCC messages are sent on cars with ADRV ECU.
      static const RxCheck hyundai_canfd_lka_steer_msg_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(1)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
      };

      static const RxCheck hyundai_canfd_lka_steer_msg_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(1)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
      };

      static const RxCheck hyundai_canfd_lka_steer_msg_alt_buttons_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(1)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(1)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
      };

      static const RxCheck hyundai_canfd_lka_steer_msg_alt_buttons_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(1)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(1)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
      };

      if (safety_setup.hyundai_canfd_alt_buttons) {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_alt_buttons_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_alt_buttons_rx_checks, ret);
        }
        if (safety_setup.hyundai_canfd_lka_steer_msg_alt) {
          SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_ALT_ALT_BUTTONS_TX_MSGS, ret);
        } else {
          SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_ALT_BUTTONS_TX_MSGS, ret);
        }
      } else {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_rx_checks, ret);
        }
        if (safety_setup.hyundai_canfd_lka_steer_msg_alt) {
          SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_ALT_TX_MSGS, ret);
        } else {
          SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_TX_MSGS, ret);
        }
      }
    } else if (!safety_setup.hyundai_camera_scc) {
      // Radar sends SCC messages on these cars instead of camera
      static const RxCheck hyundai_canfd_radar_scc_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      static const RxCheck hyundai_canfd_radar_scc_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_radar_scc_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_radar_scc_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      SET_TX_MSGS(HYUNDAI_CANFD_LFA_STEERING_TX_MSGS, ret);

      if (safety_setup.hyundai_canfd_alt_buttons) {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_alt_buttons_radar_scc_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_alt_buttons_radar_scc_rx_checks, ret);
        }
      } else {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_radar_scc_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_radar_scc_rx_checks, ret);
        }
      }
    } else {
      // *** LFA steering checks ***
      // Camera sends SCC messages on LFA steering cars.
      // Both button messages exist on some platforms, so we ensure we track the correct one using flag
      static const RxCheck hyundai_canfd_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const RxCheck hyundai_canfd_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const RxCheck hyundai_canfd_alt_buttons_rx_checks[] = {
        HYUNDAI_CANFD_EV_HYBRID_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const RxCheck hyundai_canfd_alt_buttons_ice_rx_checks[] = {
        HYUNDAI_CANFD_ICE_GAS_ADDR_CHECK(0)
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(false)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_ccnc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(false)
        {0x161, 0, 32, .check_relay = true},  // CCNC_0x161
        {0x162, 0, 32, .check_relay = true},  // CCNC_0x162
        {0xEA,  2, 24, .check_relay = true},  // MDPS
      };

      if (safety_setup.hyundai_ccnc) {
        SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_ccnc_tx_msgs, ret);
      } else {
        SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_tx_msgs, ret);
      }

      if (safety_setup.hyundai_canfd_alt_buttons) {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_alt_buttons_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_alt_buttons_rx_checks, ret);
        }
      } else {
        if (ice_gas) {
          SET_RX_CHECKS(hyundai_canfd_ice_rx_checks, ret);
        } else {
          SET_RX_CHECKS(hyundai_canfd_rx_checks, ret);
        }
      }
    }
  }

  return ret;
}

static const safety_hooks hyundai_canfd_hooks = {
  .init = hyundai_canfd_init,
  .rx = hyundai_canfd_rx_hook,
  .tx = hyundai_canfd_tx_hook,
  .get_counter = hyundai_canfd_get_counter,
  .get_checksum = hyundai_canfd_get_checksum,
  .compute_checksum = hyundai_common_canfd_compute_checksum,
};

#endif  // SAFETY_MODES_HYUNDAI_CANFD_H
