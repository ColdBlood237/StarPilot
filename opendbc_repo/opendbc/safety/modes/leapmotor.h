#pragma once

#include "opendbc/safety/declarations.h"

// Leapmotor B10 (2025, global market). The front camera's ADAS_LKA (0x83) carries the LCC steering angle request;
// openpilot replaces it through a camera harness. Stock ACC stays in control of longitudinal, unless the longitudinal
// flag is set: then openpilot may also replace ADAS_LKA.ACC_ACCEL_REQ while stock ACC stays engaged.

#define LEAPMOTOR_ADAS_LKA          0x83U   // TX from openpilot (stock: front camera), steering angle request
#define LEAPMOTOR_VEHICLE_STATE     0xB6U   // RX from VCU, accelerator pedal, brake pressed, gear; TX to camera: resume tap
#define LEAPMOTOR_POWERTRAIN_STATE  0xB7U   // RX from VCU, stock ACC/LCC engaged; TX to camera: stalk-up cancel, override release
#define LEAPMOTOR_WHEEL_SPEEDS      0x184U  // RX from ESC, wheel speeds
#define LEAPMOTOR_EPS_STEERING      0x18DU  // RX from EPS, steering angle

#define LEAPMOTOR_MAIN_BUS 0U
#define LEAPMOTOR_CAM_BUS  2U

// Steering angle is 0.02 deg per bit with the center at raw 32490. Raw rises to the right, so the angle is
// negated to match openpilot's convention (positive = left)
#define LEAPMOTOR_ANGLE_CENTER 32490

// ADAS_LKA.LCC_RAMP (bytes 16-17, little-endian) sets how much effort the EPS may put into following the angle: idle
// 0x7801, 254 lower per step deeper. Stock LCC goes no deeper than 46 steps (0x4A5D); this device build lets openpilot's
// low-speed boost go to 56 steps (0x4071). Must match leapmotorcan.LCC_RAMP_IDLE and LCC_RAMP_STEPS_BOOST_MAX.
#define LEAPMOTOR_LCC_RAMP_IDLE 0x7801
#define LEAPMOTOR_LCC_RAMP_DEEPEST 0x4071

// ADAS_LKA.ACC_ACCEL_REQ: byte 4, 0.05 m/s^2 per bit, raw 100 = 0 m/s^2. Must match CarControllerParams.
#define LEAPMOTOR_ACCEL_INACTIVE 100
// The camera's request at or below this (-2.0 m/s^2) is passed on: openpilot may ask for more braking, not less
#define LEAPMOTOR_ACCEL_STOCK_BRAKE 60
#define LEAPMOTOR_FLAG_LONGITUDINAL_CONTROL 1U
// openpilot builds its frame from a camera frame that can be older than the latest one the panda has seen: on 6 log
// segments by 0 (88%), 1 (10%), 2 to 6 frames (0.4%). So the camera's last 8 requests (160 ms at 50 Hz) count.
#define LEAPMOTOR_CAMERA_ACCEL_HISTORY 8U
// Resume tap: after a stop behind a close lead the camera holds the car until the driver's accelerator, and cancels ACC
// if the car moves without it. openpilot may show the camera an accelerator press (a copy of VEHICLE_STATE that the VCU
// never sees) only with longitudinal control and controls allowed, at a standstill (0.5 m/s at most, in vehicle_speed's
// units), with the brake released and no more pedal than LEAPMOTOR_TAP_MAX_PEDAL. Must match CarControllerParams.
#define LEAPMOTOR_TAP_MAX_SPEED 500
#define LEAPMOTOR_TAP_MAX_PEDAL 30U  // raw, 0.4 % per bit
// The camera keeps the first frame of each VEHICLE_STATE counter and drops the repeat: copies that reached it just after
// the car's frame of the same counter were all ignored. So the car's own frame is held back from the camera for this
// long after each copy (openpilot sends one every 10 ms while it taps).
#define LEAPMOTOR_TAP_FWD_BLOCK_US 30000U
// Accelerator release (device build): the stock ACC cancels itself after 60 s of a held accelerator. While the driver
// really presses it and the car moves, openpilot may show the camera the pedal released (exactly 0), with longitudinal
// control, controls allowed and the brake released: for 0.3 s at most, every 40 s at most. The VCU never sees it.
// The camera also wants the VCU's override flag off (POWERTRAIN_STATE bit 29). Under the same conditions and in the same
// window, openpilot may send it a copy of a recent POWERTRAIN_STATE in which only that flag is cleared (the counter and
// checksum are its own). The car's own frame is held back for less than the 2 x 20 ms to the next but one.
#define LEAPMOTOR_RELEASE_MAX_US 300000U
#define LEAPMOTOR_OVERRIDE_FLAG 0x20U  // in byte 3
#define LEAPMOTOR_OVERRIDE_FWD_BLOCK_US 25000U
#define LEAPMOTOR_POWERTRAIN_LEN 32U
#define LEAPMOTOR_POWERTRAIN_HISTORY 4U  // 80 ms at 50 Hz: openpilot's latest can be older than the panda's
#define LEAPMOTOR_RELEASE_PERIOD_US 40000000U

static bool leapmotor_longitudinal = false;
static int leapmotor_camera_accel[LEAPMOTOR_CAMERA_ACCEL_HISTORY];  // the camera's ADAS_LKA.ACC_ACCEL_REQ, raw
static uint8_t leapmotor_camera_accel_idx = 0U;
static bool leapmotor_tap_sent = false;
static uint32_t leapmotor_tap_last_ts = 0U;
static bool leapmotor_release_started = false;
static uint32_t leapmotor_release_start_ts = 0U;
static bool leapmotor_override_sent = false;
static uint32_t leapmotor_override_last_ts = 0U;
static uint8_t leapmotor_powertrain[LEAPMOTOR_POWERTRAIN_HISTORY][LEAPMOTOR_POWERTRAIN_LEN];  // the car's recent frames
static uint8_t leapmotor_powertrain_idx = 0U;

static void leapmotor_reset_powertrain(void) {
  for (uint8_t i = 0U; i < LEAPMOTOR_POWERTRAIN_HISTORY; i++) {
    for (uint8_t j = 0U; j < LEAPMOTOR_POWERTRAIN_LEN; j++) {
      leapmotor_powertrain[i][j] = 0U;
    }
  }
  leapmotor_powertrain_idx = 0U;
}

// is this one of the car's recent POWERTRAIN_STATE frames with ACC engaged, with the override flag cleared and nothing
// else changed but the checksum (byte 0) and the counter (low half of byte 1)?
static bool leapmotor_is_override_release(const CANPacket_t *msg) {
  bool found = false;
  for (uint8_t i = 0U; i < LEAPMOTOR_POWERTRAIN_HISTORY; i++) {
    bool same = ((msg->data[1] ^ leapmotor_powertrain[i][1]) & 0xF0U) == 0U;
    for (uint8_t j = 2U; j < LEAPMOTOR_POWERTRAIN_LEN; j++) {
      uint8_t expected = leapmotor_powertrain[i][j];
      if (j == 3U) {
        expected &= (uint8_t)(~LEAPMOTOR_OVERRIDE_FLAG);
      }
      same = same && (msg->data[j] == expected);
    }
    found = found || same;
  }
  return found && GET_BIT(msg, 30U);  // ASSIST_ENGAGED
}

// the release window, shared by both copies: opened by the first one allowed
static bool leapmotor_release_window(bool allowed) {
  uint32_t now = microsecond_timer_get();
  uint32_t elapsed = safety_get_ts_elapsed(now, leapmotor_release_start_ts);
  bool new_window = !leapmotor_release_started || (elapsed >= LEAPMOTOR_RELEASE_PERIOD_US);
  bool ok = allowed && (new_window || (elapsed < LEAPMOTOR_RELEASE_MAX_US));
  if (ok && new_window) {
    leapmotor_release_started = true;
    leapmotor_release_start_ts = now;
  }
  return ok;
}

static void leapmotor_reset_camera_accel(void) {
  for (uint8_t i = 0U; i < LEAPMOTOR_CAMERA_ACCEL_HISTORY; i++) {
    leapmotor_camera_accel[i] = LEAPMOTOR_ACCEL_INACTIVE;
  }
  leapmotor_camera_accel_idx = 0U;
}

// was this request among the camera's recent ones?
static bool leapmotor_is_camera_accel(int accel) {
  bool found = false;
  for (uint8_t i = 0U; i < LEAPMOTOR_CAMERA_ACCEL_HISTORY; i++) {
    found = found || (leapmotor_camera_accel[i] == accel);
  }
  return found;
}

// the least braking (highest raw) among the camera's recent requests
static int leapmotor_camera_accel_max(void) {
  int max_accel = leapmotor_camera_accel[0];
  for (uint8_t i = 1U; i < LEAPMOTOR_CAMERA_ACCEL_HISTORY; i++) {
    max_accel = SAFETY_MAX(max_accel, leapmotor_camera_accel[i]);
  }
  return max_accel;
}

typedef struct {
  uint32_t addr;
  uint8_t constants[16];
} LeapmotorE2EConstants;

static uint32_t leapmotor_get_checksum(const CANPacket_t *msg) {
  return (uint8_t)msg->data[0];
}

static uint8_t leapmotor_get_counter(const CANPacket_t *msg) {
  return (uint8_t)msg->data[1] & 0xFU;
}

// AUTOSAR E2E Profile 2, as volkswagen_mqb_meb_compute_crc: CRC-8H2F over bytes 1..end, then a
// per-message constant chosen by the counter. Constants learned from logs; exact on held-out routes.
#define LEAPMOTOR_E2E_COUNT 5U

static uint32_t leapmotor_compute_checksum(const CANPacket_t *msg) {
  static const LeapmotorE2EConstants E2E[LEAPMOTOR_E2E_COUNT] = {
    {LEAPMOTOR_WHEEL_SPEEDS, {0xD9U, 0x90U, 0x33U, 0xE1U, 0x3AU, 0x1AU, 0xDFU, 0xC6U, 0xB5U, 0xDCU, 0xEEU, 0x04U, 0xFAU, 0xD7U, 0xD4U, 0x99U}},
    {LEAPMOTOR_EPS_STEERING, {0x61U, 0x4BU, 0x17U, 0xE4U, 0x78U, 0x0BU, 0xA1U, 0xB4U, 0xBCU, 0xD8U, 0xEAU, 0xF5U, 0xD9U, 0x21U, 0xCAU, 0x86U}},
    {LEAPMOTOR_VEHICLE_STATE, {0x71U, 0x0DU, 0x0BU, 0xC2U, 0x08U, 0xC6U, 0x63U, 0x4BU, 0x3FU, 0x2BU, 0x06U, 0x10U, 0xF0U, 0xD2U, 0x87U, 0x0DU}},
    {LEAPMOTOR_POWERTRAIN_STATE, {0xEBU, 0x4EU, 0xAEU, 0xCEU, 0x79U, 0x7CU, 0x52U, 0x03U, 0x6AU, 0x84U, 0xC2U, 0x3AU, 0x0AU, 0x64U, 0x2FU, 0x17U}},
    {LEAPMOTOR_ADAS_LKA, {0xCDU, 0x81U, 0x0AU, 0xC1U, 0x99U, 0x7FU, 0x8DU, 0x05U, 0x3BU, 0xA2U, 0x43U, 0xD2U, 0xB6U, 0x72U, 0x2AU, 0xD9U}},
  };

  uint8_t constant = 0U;
  for (uint8_t i = 0U; i < LEAPMOTOR_E2E_COUNT; i++) {
    constant = (E2E[i].addr == msg->addr) ? E2E[i].constants[leapmotor_get_counter(msg)] : constant;
  }

  int len = GET_LEN(msg);
  uint8_t crc = 0xFFU;
  for (int i = 1; i < len; i++) {
    crc = crc8_update(crc, (uint8_t)msg->data[i], 0x2FU);
  }
  crc = crc8_update(crc, constant, 0x2FU);
  return (uint8_t)(crc ^ 0xFFU);
}

static void leapmotor_rx_hook(const CANPacket_t *msg) {
  if (msg->bus == LEAPMOTOR_MAIN_BUS) {
    if (msg->addr == LEAPMOTOR_WHEEL_SPEEDS) {
      // four 16-bit little-endian wheel speeds at 0.01 km/h: FL, FR, RL, RR
      uint32_t sum = GET_BYTES_LE(msg, 2, 2) + GET_BYTES_LE(msg, 4, 2) + GET_BYTES_LE(msg, 6, 2) + GET_BYTES_LE(msg, 8, 2);
      vehicle_moving = sum > 0U;
      UPDATE_VEHICLE_SPEED((sum / 4.0) * 0.01 * KPH_TO_MS);
    }

    if (msg->addr == LEAPMOTOR_EPS_STEERING) {
      int angle_meas_new = LEAPMOTOR_ANGLE_CENTER - (int)GET_BYTES_LE(msg, 3, 2);
      update_sample(&angle_meas, angle_meas_new);
    }

    if (msg->addr == LEAPMOTOR_VEHICLE_STATE) {
      gas_pressed = msg->data[11] > 0U;           // ACCEL_PEDAL
      brake_pressed = GET_BIT(msg, 99U);          // BRAKE_PRESSED
    }

    if (msg->addr == LEAPMOTOR_POWERTRAIN_STATE) {
      pcm_cruise_check(GET_BIT(msg, 30U));        // ASSIST_ENGAGED
      for (uint8_t i = 0U; i < LEAPMOTOR_POWERTRAIN_LEN; i++) {
        leapmotor_powertrain[leapmotor_powertrain_idx][i] = msg->data[i];
      }
      leapmotor_powertrain_idx++;
      if (leapmotor_powertrain_idx >= LEAPMOTOR_POWERTRAIN_HISTORY) {
        leapmotor_powertrain_idx = 0U;
      }
    }
  }

  // only in rx_checks with the longitudinal flag
  // only rx-checked frames reach this hook, and on the camera bus that is only ADAS_LKA (with the longitudinal flag)
  if (msg->bus == LEAPMOTOR_CAM_BUS) {
    leapmotor_camera_accel[leapmotor_camera_accel_idx] = msg->data[4];  // ACC_ACCEL_REQ
    leapmotor_camera_accel_idx++;
    if (leapmotor_camera_accel_idx >= LEAPMOTOR_CAMERA_ACCEL_HISTORY) {
      leapmotor_camera_accel_idx = 0U;
    }
  }
}

static bool leapmotor_tx_hook(const CANPacket_t *msg) {
  // Must match LEAPMOTOR_B10 CarControllerParams.ANGLE_LIMITS: lateral accel and jerk limited through a vehicle model
  static const AngleSteeringLimits LEAPMOTOR_STEERING_LIMITS = {
    .max_angle = 25000,       // 500 deg at 50 per deg; mechanical lock is about 522 deg
    .angle_deg_to_can = 50,
    .frequency = 50U,
  };

  static const AngleSteeringParams LEAPMOTOR_STEERING_PARAMS = {
    .slip_factor = -0.0006132659333604452,  // calc_slip_factor(VM) for LEAPMOTOR_B10
    .steer_ratio = 15.2,
    .wheelbase = 2.735,
  };

  bool tx = true;

  // To the camera only a cancel, STALK_PUSH (bits 40-41) 3, stalk pushed up, or the override release described at
  // LEAPMOTOR_RELEASE_MAX_US
  if (msg->addr == LEAPMOTOR_POWERTRAIN_STATE) {
    if (((msg->data[5]) & 0x3U) != 3U) {
      bool moving = vehicle_speed.max > LEAPMOTOR_TAP_MAX_SPEED;
      tx = leapmotor_release_window(leapmotor_longitudinal && controls_allowed && moving && gas_pressed && !brake_pressed &&
                                    leapmotor_is_override_release(msg));
      if (tx) {
        leapmotor_override_sent = true;
        leapmotor_override_last_ts = microsecond_timer_get();
      }
    }
  }

  // The resume tap, only as described at LEAPMOTOR_TAP_MAX_SPEED. The real brake and the copy's own bit must both be off.
  if (msg->addr == LEAPMOTOR_VEHICLE_STATE) {
    bool stopped = vehicle_speed.max <= LEAPMOTOR_TAP_MAX_SPEED;
    bool pedal_ok = msg->data[11] <= LEAPMOTOR_TAP_MAX_PEDAL;  // ACCEL_PEDAL
    bool brake_bit = GET_BIT(msg, 99U);                         // BRAKE_PRESSED
    tx = leapmotor_longitudinal && controls_allowed && !brake_pressed && !brake_bit;
    if (stopped) {
      tx = tx && pedal_ok;
    } else {
      // the accelerator release, only as described at LEAPMOTOR_RELEASE_MAX_US
      tx = leapmotor_release_window(tx && gas_pressed && (msg->data[11] == 0U));
    }
    if (tx) {
      leapmotor_tap_sent = true;
      leapmotor_tap_last_ts = microsecond_timer_get();
    }
  }

  if (msg->addr == LEAPMOTOR_ADAS_LKA) {
    int desired_angle = LEAPMOTOR_ANGLE_CENTER - (int)GET_BYTES_LE(msg, 13, 2);  // STEER_ANGLE_REQ
    bool lka_active = GET_BIT(msg, 99U);                                         // LCC_STEERING_ACTIVE_COPY
    if (steer_angle_cmd_checks_vm(desired_angle, lka_active, LEAPMOTOR_STEERING_LIMITS, LEAPMOTOR_STEERING_PARAMS)) {
      tx = false;
    }

    // while openpilot steers, the EPS effort may go no deeper than the boost's maximum. Otherwise the field carries the
    // camera's own value, which is not a ramp depth (LCC state bits), and is passed on.
    int lcc_ramp = (int)GET_BYTES_LE(msg, 16, 2);  // LCC_RAMP
    if (lka_active && ((lcc_ramp < LEAPMOTOR_LCC_RAMP_DEEPEST) || (lcc_ramp > LEAPMOTOR_LCC_RAMP_IDLE))) {
      tx = false;
    }

    if (leapmotor_longitudinal) {
      int accel = msg->data[4];  // ACC_ACCEL_REQ
      // The camera's own request may always be passed on: that is what the stock ACC sends when openpilot is not in
      // control. openpilot's own request must be within -3.5..2.0 m/s^2 (raw 30..140) with controls allowed. Not also
      // with the accelerator released, as longitudinal_accel_checks() wants: the panda sees a press one frame before
      // openpilot can hand back to the stock ACC, and a blocked ADAS_LKA cancels the stock ACC. The car follows the
      // pedal over any ACC request anyway, as with the camera's own requests, which it keeps sending for a few frames.
      bool own_accel_ok = controls_allowed && !safety_max_limit_check(accel, 140, 30);
      bool inactive = accel == LEAPMOTOR_ACCEL_INACTIVE;
      if (!leapmotor_is_camera_accel(accel) && !own_accel_ok && !inactive) {
        tx = false;
      }
      // never less braking than the camera asks for while all its recent requests are hard braking
      int camera_floor = leapmotor_camera_accel_max();
      if ((camera_floor <= LEAPMOTOR_ACCEL_STOCK_BRAKE) && (accel > camera_floor)) {
        tx = false;
      }
    }
  }
  return tx;
}

// the car's VEHICLE_STATE is held back from the camera while openpilot taps (see LEAPMOTOR_TAP_FWD_BLOCK_US), and its
// POWERTRAIN_STATE during the override release
static bool leapmotor_fwd_hook(int bus_num, int addr) {
  bool block = false;
  if ((bus_num == (int)LEAPMOTOR_MAIN_BUS) && (addr == (int)LEAPMOTOR_VEHICLE_STATE) && leapmotor_tap_sent) {
    block = safety_get_ts_elapsed(microsecond_timer_get(), leapmotor_tap_last_ts) < LEAPMOTOR_TAP_FWD_BLOCK_US;
  }
  if ((bus_num == (int)LEAPMOTOR_MAIN_BUS) && (addr == (int)LEAPMOTOR_POWERTRAIN_STATE) && leapmotor_override_sent) {
    block = safety_get_ts_elapsed(microsecond_timer_get(), leapmotor_override_last_ts) < LEAPMOTOR_OVERRIDE_FWD_BLOCK_US;
  }
  return block;
}

static safety_config leapmotor_init(uint16_t param) {
  leapmotor_longitudinal = GET_FLAG(param, LEAPMOTOR_FLAG_LONGITUDINAL_CONTROL);
  leapmotor_reset_camera_accel();
  leapmotor_tap_sent = false;
  leapmotor_tap_last_ts = 0U;
  leapmotor_release_started = false;
  leapmotor_release_start_ts = 0U;
  leapmotor_override_sent = false;
  leapmotor_override_last_ts = 0U;
  leapmotor_reset_powertrain();

  static const CanMsg LEAPMOTOR_TX_MSGS[] = {
    {LEAPMOTOR_ADAS_LKA, LEAPMOTOR_MAIN_BUS, 32, .check_relay = true},
    {LEAPMOTOR_POWERTRAIN_STATE, LEAPMOTOR_CAM_BUS, 32, .check_relay = false},
    {LEAPMOTOR_VEHICLE_STATE, LEAPMOTOR_CAM_BUS, 16, .check_relay = false},
  };

  safety_config ret;
  if (leapmotor_longitudinal) {
    // with openpilot longitudinal, the camera's own ADAS_LKA is also checked: its acceleration request is passed on
    static const RxCheck leapmotor_long_rx_checks[] = {
      {.msg = {{LEAPMOTOR_WHEEL_SPEEDS, LEAPMOTOR_MAIN_BUS, 32, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{LEAPMOTOR_EPS_STEERING, LEAPMOTOR_MAIN_BUS, 32, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{LEAPMOTOR_VEHICLE_STATE, LEAPMOTOR_MAIN_BUS, 16, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{LEAPMOTOR_POWERTRAIN_STATE, LEAPMOTOR_MAIN_BUS, 32, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{LEAPMOTOR_ADAS_LKA, LEAPMOTOR_CAM_BUS, 32, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    };
    ret = BUILD_SAFETY_CFG(leapmotor_long_rx_checks, LEAPMOTOR_TX_MSGS);
  } else {
    static const RxCheck leapmotor_rx_checks[] = {
      {.msg = {{LEAPMOTOR_WHEEL_SPEEDS, LEAPMOTOR_MAIN_BUS, 32, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{LEAPMOTOR_EPS_STEERING, LEAPMOTOR_MAIN_BUS, 32, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{LEAPMOTOR_VEHICLE_STATE, LEAPMOTOR_MAIN_BUS, 16, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
      {.msg = {{LEAPMOTOR_POWERTRAIN_STATE, LEAPMOTOR_MAIN_BUS, 32, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    };
    ret = BUILD_SAFETY_CFG(leapmotor_rx_checks, LEAPMOTOR_TX_MSGS);
  }
  return ret;
}

const safety_hooks leapmotor_hooks = {
  .init = leapmotor_init,
  .rx = leapmotor_rx_hook,
  .tx = leapmotor_tx_hook,
  .fwd = leapmotor_fwd_hook,
  .get_counter = leapmotor_get_counter,
  .get_checksum = leapmotor_get_checksum,
  .compute_checksum = leapmotor_compute_checksum,
};
