#pragma once

// Auto Stop/Start OFF (angle LKAS Gen2 Outback only, sunnypilot safety param STOP_START_OFF).
// Based on StarPilot. openpilot may send a short press of the dash Stop/Start OFF button: a copy of the car's newest
// Dashlights (0x390, bus 1) frame with the counter advanced by one, the STOP_START bit set and the checksum fixed,
// and nothing else changed.
// Allowed only while the brake is pressed (any gear, moving or stopped), no gas, EyeSight not faulted, the car has not
// already turned Auto Stop/Start off, and every source frame is fresh, sequential and valid.
// A press is at most 6 frames within 0.3 s. At most 3 presses per drive, at least 3 s apart, and the brake must have
// been released between presses. Once the driver presses the button, the car reports OFF, or a source is invalid, no more
// presses this drive.

#define MSG_SUBARU_Dashlights          0x390U
#define MSG_SUBARU_Engine_Stop_Start   0x174U

#define SUBARU_STOP_START_SOURCES 3
#define SUBARU_STOP_START_FRESH_US    300000U
#define SUBARU_STOP_START_START_US   1000000U
#define SUBARU_STOP_START_PULSE_US    300000U
#define SUBARU_STOP_START_GAP_US       50000U
#define SUBARU_STOP_START_RETRY_US   3000000U
#define SUBARU_STOP_START_MAX_SENDS 6U
#define SUBARU_STOP_START_MAX_PRESSES 3U

static bool subaru_stop_start_enabled = false;
static uint8_t subaru_stop_start_data[SUBARU_STOP_START_SOURCES][8];
static bool subaru_stop_start_seen[SUBARU_STOP_START_SOURCES];
static bool subaru_stop_start_seq[SUBARU_STOP_START_SOURCES];
static uint32_t subaru_stop_start_ts[SUBARU_STOP_START_SOURCES];
static uint32_t subaru_stop_start_start = 0U;
static uint32_t subaru_stop_start_press_first = 0U;
static uint32_t subaru_stop_start_last = 0U;
static uint8_t subaru_stop_start_press_sends = 0U;
static uint8_t subaru_stop_start_presses = 0U;
static uint8_t subaru_stop_start_template_counter = 0U;
static bool subaru_stop_start_released = true;
static bool subaru_stop_start_done = true;

// source index -> address, all on bus 1: Dashlights, Engine_Stop_Start, ES_Distance
static const unsigned int SUBARU_STOP_START_ADDRS[SUBARU_STOP_START_SOURCES] = {MSG_SUBARU_Dashlights, MSG_SUBARU_Engine_Stop_Start,
                                                                               MSG_SUBARU_ES_Distance};

static void subaru_stop_start_init(bool enabled) {
  subaru_stop_start_enabled = enabled;
  subaru_stop_start_start = microsecond_timer_get();
  subaru_stop_start_press_first = 0U;
  subaru_stop_start_last = 0U;
  subaru_stop_start_press_sends = 0U;
  subaru_stop_start_presses = 0U;
  subaru_stop_start_template_counter = 0U;
  subaru_stop_start_released = true;
  subaru_stop_start_done = !enabled;
  for (int i = 0; i < SUBARU_STOP_START_SOURCES; i++) {
    subaru_stop_start_seen[i] = false;
    subaru_stop_start_seq[i] = false;
    subaru_stop_start_ts[i] = 0U;
    for (int j = 0; j < 8; j++) {
      subaru_stop_start_data[i][j] = 0U;
    }
  }
}

static uint8_t subaru_stop_start_checksum(unsigned int addr, const uint8_t *data) {
  uint8_t checksum = (uint8_t)(addr) + (uint8_t)(addr >> 8U);
  for (int j = 1; j < 8; j++) {
    checksum += data[j];
  }
  return checksum;
}

static void subaru_stop_start_rx(const CANPacket_t *msg) {
  if (!brake_pressed) {
    subaru_stop_start_released = true;
  }

  if (!subaru_stop_start_done) {
    for (int i = 0; i < SUBARU_STOP_START_SOURCES; i++) {
      if ((msg->addr == SUBARU_STOP_START_ADDRS[i]) && (msg->bus == SUBARU_ALT_BUS)) {
        if ((GET_LEN(msg) != 8U) || (msg->data[0] != subaru_stop_start_checksum(msg->addr, msg->data))) {
          subaru_stop_start_done = true;
        } else {
          const uint8_t counter = msg->data[1] & 0xFU;
          const uint8_t previous = subaru_stop_start_data[i][1] & 0xFU;
          if (!subaru_stop_start_seen[i] || (counter != previous)) {
            subaru_stop_start_seq[i] = subaru_stop_start_seen[i] && (counter == ((previous + 1U) & 0xFU));
            subaru_stop_start_seen[i] = true;
            subaru_stop_start_ts[i] = microsecond_timer_get();
            for (int j = 0; j < 8; j++) {
              subaru_stop_start_data[i][j] = msg->data[j];
            }
          } else {
            // same counter, different payload: not a clean source
            for (int j = 0; j < 8; j++) {
              if (msg->data[j] != subaru_stop_start_data[i][j]) {
                subaru_stop_start_done = true;
              }
            }
          }
          // driver pressed the button, Auto Stop/Start already OFF, or EyeSight faulted
          if ((i == 0) && ((msg->data[6] & 0x40U) != 0U)) {
            subaru_stop_start_done = true;
          }
          if ((i == 1) && ((msg->data[4] >> 6U) == 3U)) {
            subaru_stop_start_done = true;
          }
          if ((i == 2) && GET_BIT(msg, 15U)) {
            subaru_stop_start_done = true;
          }
        }
      }
    }
  }
}

static bool subaru_stop_start_tx(const CANPacket_t *msg) {
  const uint32_t now = microsecond_timer_get();

  bool allowed = subaru_stop_start_enabled && !subaru_stop_start_done &&
    (msg->addr == MSG_SUBARU_Dashlights) && (msg->bus == SUBARU_ALT_BUS) && (GET_LEN(msg) == 8U) &&
    !relay_malfunction && !safety_rx_checks_invalid &&
    brake_pressed && !gas_pressed &&
    (safety_get_ts_elapsed(now, subaru_stop_start_start) >= SUBARU_STOP_START_START_US);

  for (int i = 0; i < SUBARU_STOP_START_SOURCES; i++) {
    allowed = allowed && subaru_stop_start_seen[i] && subaru_stop_start_seq[i] &&
      (safety_get_ts_elapsed(now, subaru_stop_start_ts[i]) <= SUBARU_STOP_START_FRESH_US);
  }

  // Engine_Stop_Start state 0, 1 or 2 (3 is OFF); ES_Distance Cruise_Fault clear
  allowed = allowed && ((subaru_stop_start_data[1][4] >> 6U) != 3U);
  allowed = allowed && ((subaru_stop_start_data[2][1] & 0x80U) == 0U);

  // a press in progress: a new car frame each time, 50 ms apart, within 0.3 s, at most 6 frames
  const bool in_press = (subaru_stop_start_press_sends > 0U) &&
    (safety_get_ts_elapsed(now, subaru_stop_start_press_first) < SUBARU_STOP_START_PULSE_US);
  if (in_press) {
    allowed = allowed && (subaru_stop_start_press_sends < SUBARU_STOP_START_MAX_SENDS);
    allowed = allowed && ((subaru_stop_start_data[0][1] & 0xFU) != subaru_stop_start_template_counter);
    allowed = allowed && (safety_get_ts_elapsed(now, subaru_stop_start_last) >= SUBARU_STOP_START_GAP_US);
  } else {
    // a new press: at most 3 per drive, 3 s apart, and the brake was released since the last one
    allowed = allowed && (subaru_stop_start_presses < SUBARU_STOP_START_MAX_PRESSES) && subaru_stop_start_released;
    if (subaru_stop_start_presses > 0U) {
      allowed = allowed && (safety_get_ts_elapsed(now, subaru_stop_start_press_first) >= SUBARU_STOP_START_RETRY_US);
    }
  }

  // exact copy of the newest Dashlights frame: counter + 1, STOP_START bit set, checksum fixed
  uint8_t expected[8];
  for (int j = 0; j < 8; j++) {
    expected[j] = subaru_stop_start_data[0][j];
  }
  expected[1] = (expected[1] & 0xF0U) | ((expected[1] + 1U) & 0xFU);
  expected[6] |= 0x40U;
  expected[0] = subaru_stop_start_checksum(MSG_SUBARU_Dashlights, expected);
  for (int j = 0; j < 8; j++) {
    allowed = allowed && (msg->data[j] == expected[j]);
  }

  if (allowed) {
    if (!in_press) {
      subaru_stop_start_press_first = now;
      subaru_stop_start_press_sends = 0U;
      subaru_stop_start_presses++;
      subaru_stop_start_released = false;
    }
    subaru_stop_start_template_counter = subaru_stop_start_data[0][1] & 0xFU;
    subaru_stop_start_last = now;
    subaru_stop_start_press_sends++;
  }
  return allowed;
}
