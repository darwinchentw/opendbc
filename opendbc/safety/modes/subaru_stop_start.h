#ifndef SAFETY_MODES_SUBARU_STOP_START_H
#define SAFETY_MODES_SUBARU_STOP_START_H

#include "opendbc/safety/declarations.h"

// Auto Stop/Start OFF (angle LKAS Gen2 Outback only, sunnypilot safety param STOP_START_OFF).
// Based on StarPilot. openpilot may send a short press of the dash Stop/Start OFF button: a copy of the car's newest
// Dashlights (0x390, bus 1) frame with the counter advanced by one, the STOP_START bit set and the checksum fixed,
// and nothing else changed.
// Allowed only while the car is fully stopped with the brake pressed (any gear), no gas, EyeSight not faulted, the car
// has not already turned Auto Stop/Start off, and every source frame is fresh, sequential and valid.
// A press is at most 6 frames within 0.3 s. At most 3 presses per drive, at least 3 s apart, and the car must have
// moved between presses. Once the driver presses the button, the car reports OFF, or a source is invalid, no more
// presses this drive.
// All state lives in SafetyState: every hook runs once per safety copy, so a static would be updated twice per frame.

#define MSG_SUBARU_Dashlights          0x390U
#define MSG_SUBARU_Engine_Stop_Start   0x174U

#define SUBARU_STOP_START_FRESH_US    300000U
#define SUBARU_STOP_START_START_US   1000000U
#define SUBARU_STOP_START_PULSE_US    300000U
#define SUBARU_STOP_START_GAP_US       50000U
#define SUBARU_STOP_START_RETRY_US   3000000U
#define SUBARU_STOP_START_MAX_SENDS 6U
#define SUBARU_STOP_START_MAX_PRESSES 3U

static void subaru_stop_start_init(bool enabled) {
  safety.subaru_stop_start.enabled = enabled;
  safety.subaru_stop_start.start_ts = safety_ts;
  safety.subaru_stop_start.press_first_ts = 0U;
  safety.subaru_stop_start.last_ts = 0U;
  safety.subaru_stop_start.press_sends = 0U;
  safety.subaru_stop_start.presses = 0U;
  safety.subaru_stop_start.template_counter = 0U;
  safety.subaru_stop_start.moved = true;
  safety.subaru_stop_start.done = !enabled;
  for (int i = 0; i < SUBARU_STOP_START_SOURCES; i++) {
    safety.subaru_stop_start.seen[i] = false;
    safety.subaru_stop_start.seq[i] = false;
    safety.subaru_stop_start.ts[i] = 0U;
    for (int j = 0; j < 8; j++) {
      safety.subaru_stop_start.data[i][j] = 0U;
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
  // source index -> address, all on bus 1
  static const uint32_t SUBARU_STOP_START_ADDRS[SUBARU_STOP_START_SOURCES] = {MSG_SUBARU_Dashlights, MSG_SUBARU_Engine_Stop_Start,
                                                                              MSG_SUBARU_ES_Distance};

  if (safety.vehicle_moving) {
    safety.subaru_stop_start.moved = true;
  }

  if (!safety.subaru_stop_start.done) {
    for (int i = 0; i < SUBARU_STOP_START_SOURCES; i++) {
      if ((msg->addr == SUBARU_STOP_START_ADDRS[i]) && (msg->bus == SUBARU_ALT_BUS)) {
        if ((GET_LEN(msg) != 8U) || (msg->data[0] != subaru_stop_start_checksum(msg->addr, msg->data))) {
          safety.subaru_stop_start.done = true;
        } else {
          const uint8_t counter = msg->data[1] & 0xFU;
          const uint8_t previous = safety.subaru_stop_start.data[i][1] & 0xFU;
          if (!safety.subaru_stop_start.seen[i] || (counter != previous)) {
            safety.subaru_stop_start.seq[i] = safety.subaru_stop_start.seen[i] && (counter == ((previous + 1U) & 0xFU));
            safety.subaru_stop_start.seen[i] = true;
            safety.subaru_stop_start.ts[i] = safety_ts;
            for (int j = 0; j < 8; j++) {
              safety.subaru_stop_start.data[i][j] = msg->data[j];
            }
          } else {
            // same counter, different payload: not a clean source
            for (int j = 0; j < 8; j++) {
              if (msg->data[j] != safety.subaru_stop_start.data[i][j]) {
                safety.subaru_stop_start.done = true;
              }
            }
          }
          // driver pressed the button, Auto Stop/Start already OFF, or EyeSight faulted
          if ((i == 0) && ((msg->data[6] & 0x40U) != 0U)) {
            safety.subaru_stop_start.done = true;
          }
          if ((i == 1) && ((msg->data[4] >> 6U) == 3U)) {
            safety.subaru_stop_start.done = true;
          }
          if ((i == 2) && GET_BIT(msg, 15U)) {
            safety.subaru_stop_start.done = true;
          }
        }
      }
    }
  }
}

static bool subaru_stop_start_tx(const CANPacket_t *msg) {
  const uint32_t now = safety_ts;

  bool allowed = safety.subaru_stop_start.enabled && !safety.subaru_stop_start.done &&
    (msg->addr == MSG_SUBARU_Dashlights) && (msg->bus == SUBARU_ALT_BUS) && (GET_LEN(msg) == 8U) &&
    !safety.relay_malfunction && !safety.safety_rx_checks_invalid &&
    !safety.vehicle_moving && safety.brake_pressed && !safety.gas_pressed &&
    (safety_get_ts_elapsed(now, safety.subaru_stop_start.start_ts) >= SUBARU_STOP_START_START_US);

  for (int i = 0; i < SUBARU_STOP_START_SOURCES; i++) {
    allowed = allowed && safety.subaru_stop_start.seen[i] && safety.subaru_stop_start.seq[i] &&
      (safety_get_ts_elapsed(now, safety.subaru_stop_start.ts[i]) <= SUBARU_STOP_START_FRESH_US);
  }

  // Engine_Stop_Start state 0, 1 or 2 (3 is OFF); ES_Distance Cruise_Fault clear
  allowed = allowed && ((safety.subaru_stop_start.data[1][4] >> 6U) != 3U);
  allowed = allowed && ((safety.subaru_stop_start.data[2][1] & 0x80U) == 0U);

  // a press in progress: a new car frame each time, 50 ms apart, within 0.3 s, at most 6 frames
  const bool in_press = (safety.subaru_stop_start.press_sends > 0U) &&
    (safety_get_ts_elapsed(now, safety.subaru_stop_start.press_first_ts) < SUBARU_STOP_START_PULSE_US);
  if (in_press) {
    allowed = allowed && (safety.subaru_stop_start.press_sends < SUBARU_STOP_START_MAX_SENDS);
    allowed = allowed && ((safety.subaru_stop_start.data[0][1] & 0xFU) != safety.subaru_stop_start.template_counter);
    allowed = allowed && (safety_get_ts_elapsed(now, safety.subaru_stop_start.last_ts) >= SUBARU_STOP_START_GAP_US);
  } else {
    // a new press: at most 3 per drive, 3 s apart, and the car moved since the last one
    allowed = allowed && (safety.subaru_stop_start.presses < SUBARU_STOP_START_MAX_PRESSES) && safety.subaru_stop_start.moved;
    if (safety.subaru_stop_start.presses > 0U) {
      allowed = allowed && (safety_get_ts_elapsed(now, safety.subaru_stop_start.press_first_ts) >= SUBARU_STOP_START_RETRY_US);
    }
  }

  // exact copy of the newest Dashlights frame: counter + 1, STOP_START bit set, checksum fixed
  uint8_t expected[8];
  for (int j = 0; j < 8; j++) {
    expected[j] = safety.subaru_stop_start.data[0][j];
  }
  expected[1] = (expected[1] & 0xF0U) | ((expected[1] + 1U) & 0xFU);
  expected[6] |= 0x40U;
  expected[0] = subaru_stop_start_checksum(MSG_SUBARU_Dashlights, expected);
  for (int j = 0; j < 8; j++) {
    allowed = allowed && (msg->data[j] == expected[j]);
  }

  if (allowed) {
    if (!in_press) {
      safety.subaru_stop_start.press_first_ts = now;
      safety.subaru_stop_start.press_sends = 0U;
      safety.subaru_stop_start.presses++;
      safety.subaru_stop_start.moved = false;
    }
    safety.subaru_stop_start.template_counter = safety.subaru_stop_start.data[0][1] & 0xFU;
    safety.subaru_stop_start.last_ts = now;
    safety.subaru_stop_start.press_sends++;
  }
  return allowed;
}

#endif  // SAFETY_MODES_SUBARU_STOP_START_H
