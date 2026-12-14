#pragma once

// Auto Stop/Start OFF at startup (angle LKAS Gen2 Outback only, sunnypilot safety param STOP_START_OFF).
// Ported from StarPilot. openpilot may send a short press of the dash Stop/Start OFF button once per drive:
// a copy of the car's newest Dashlights (0x390, bus 1) frame with the counter advanced by one, the STOP_START bit
// set and the checksum fixed, and nothing else changed. Allowed only 1 to 10 s after the safety mode is set,
// while the car is stopped in P or N, openpilot is not engaged, no gas is pressed, EyeSight is not faulted, the
// car has not already turned Auto Stop/Start off, and every source frame is fresh, sequential and valid.
// Any engagement, motion or gas ends the window for the rest of the drive.

#define MSG_SUBARU_Dashlights          0x390U
#define MSG_SUBARU_Transmission        0x48U
#define MSG_SUBARU_Engine_Stop_Start   0x174U

#define SUBARU_STOP_START_SOURCES 4
#define SUBARU_STOP_START_FRESH_US   300000U
#define SUBARU_STOP_START_START_US  1000000U
#define SUBARU_STOP_START_END_US   10000000U
#define SUBARU_STOP_START_PULSE_US   300000U
#define SUBARU_STOP_START_GAP_US      50000U
#define SUBARU_STOP_START_MAX_SENDS 6U

static bool subaru_stop_start_enabled = false;
static uint8_t subaru_stop_start_data[SUBARU_STOP_START_SOURCES][8];
static bool subaru_stop_start_seen[SUBARU_STOP_START_SOURCES];
static bool subaru_stop_start_seq[SUBARU_STOP_START_SOURCES];
static uint32_t subaru_stop_start_ts[SUBARU_STOP_START_SOURCES];
static uint32_t subaru_stop_start_start = 0U;
static uint32_t subaru_stop_start_first = 0U;
static uint32_t subaru_stop_start_last = 0U;
static uint8_t subaru_stop_start_count = 0U;
static uint8_t subaru_stop_start_template_counter = 0U;
static bool subaru_stop_start_done = true;

// source index -> address and bus: Dashlights, Transmission (gear, bus 0 like carstate), Engine_Stop_Start, ES_Distance
static const unsigned int SUBARU_STOP_START_ADDRS[SUBARU_STOP_START_SOURCES] = {MSG_SUBARU_Dashlights, MSG_SUBARU_Transmission,
                                                                               MSG_SUBARU_Engine_Stop_Start, MSG_SUBARU_ES_Distance};
static const unsigned int SUBARU_STOP_START_BUSES[SUBARU_STOP_START_SOURCES] = {SUBARU_ALT_BUS, SUBARU_MAIN_BUS,
                                                                               SUBARU_ALT_BUS, SUBARU_ALT_BUS};

static void subaru_stop_start_init(bool enabled) {
  subaru_stop_start_enabled = enabled;
  subaru_stop_start_start = microsecond_timer_get();
  subaru_stop_start_first = 0U;
  subaru_stop_start_last = 0U;
  subaru_stop_start_count = 0U;
  subaru_stop_start_template_counter = 0U;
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
  if (!subaru_stop_start_done && (controls_allowed || controls_allowed_lateral || vehicle_moving || gas_pressed)) {
    subaru_stop_start_done = true;
  }

  if (!subaru_stop_start_done) {
    for (int i = 0; i < SUBARU_STOP_START_SOURCES; i++) {
      if ((msg->addr == SUBARU_STOP_START_ADDRS[i]) && (msg->bus == SUBARU_STOP_START_BUSES[i])) {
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
          // button already pressed, EyeSight faulted, or Auto Stop/Start already OFF
          if ((i == 0) && ((msg->data[6] & 0x40U) != 0U)) {
            subaru_stop_start_done = true;
          }
          if ((i == 3) && GET_BIT(msg, 15U)) {
            subaru_stop_start_done = true;
          }
          if ((i == 2) && ((msg->data[4] >> 6U) == 3U)) {
            subaru_stop_start_done = true;
          }
        }
      }
    }
  }
}

static bool subaru_stop_start_tx(const CANPacket_t *msg) {
  const uint32_t now = microsecond_timer_get();
  const uint32_t since_start = safety_get_ts_elapsed(now, subaru_stop_start_start);

  bool allowed = subaru_stop_start_enabled && !subaru_stop_start_done &&
    (msg->addr == MSG_SUBARU_Dashlights) && (msg->bus == SUBARU_ALT_BUS) && (GET_LEN(msg) == 8U) &&
    !relay_malfunction && !safety_rx_checks_invalid &&
    !controls_allowed && !controls_allowed_lateral && !vehicle_moving && !gas_pressed &&
    (since_start >= SUBARU_STOP_START_START_US) && (since_start <= SUBARU_STOP_START_END_US) &&
    (subaru_stop_start_count < SUBARU_STOP_START_MAX_SENDS);

  for (int i = 0; i < SUBARU_STOP_START_SOURCES; i++) {
    allowed = allowed && subaru_stop_start_seen[i] && subaru_stop_start_seq[i] &&
      (safety_get_ts_elapsed(now, subaru_stop_start_ts[i]) <= SUBARU_STOP_START_FRESH_US);
  }

  // ES_Distance Cruise_Fault clear
  allowed = allowed && ((subaru_stop_start_data[3][1] & 0x80U) == 0U);
  // Transmission Gear: P (4) or N (2)
  allowed = allowed && ((subaru_stop_start_data[1][3] == 4U) || (subaru_stop_start_data[1][3] == 2U));
  // Engine_Stop_Start state 0, 1 or 2 (3 is OFF)
  allowed = allowed && ((subaru_stop_start_data[2][4] >> 6U) != 3U);

  if (subaru_stop_start_count > 0U) {
    allowed = allowed && ((subaru_stop_start_data[0][1] & 0xFU) != subaru_stop_start_template_counter);
    allowed = allowed && (safety_get_ts_elapsed(now, subaru_stop_start_first) < SUBARU_STOP_START_PULSE_US);
    allowed = allowed && (safety_get_ts_elapsed(now, subaru_stop_start_last) >= SUBARU_STOP_START_GAP_US);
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
    if (subaru_stop_start_count == 0U) {
      subaru_stop_start_first = now;
    }
    subaru_stop_start_template_counter = subaru_stop_start_data[0][1] & 0xFU;
    subaru_stop_start_last = now;
    subaru_stop_start_count++;
  }
  return allowed;
}
