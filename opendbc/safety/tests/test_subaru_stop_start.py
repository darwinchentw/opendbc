#!/usr/bin/env python3
"""Panda safety for the Subaru angle Gen2 Auto Stop/Start OFF button press at startup."""
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.subaru.values import SubaruSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.subaru.values_ext import SubaruSafetyFlagsSP

DASHLIGHTS = 0x390
TRANSMISSION = 0x48
ENGINE_STOP_START = 0x174
ES_DISTANCE = 0x221
THROTTLE = 0x40
WHEEL_SPEEDS = 0x13A
ES_STATUS = 0x222

GEAR_P, GEAR_N, GEAR_D = 4, 2, 121


def checksum(addr, dat):
  return ((addr & 0xFF) + (addr >> 8) + sum(dat[1:])) & 0xFF


def frame(addr, counter, payload=None):
  dat = bytearray(payload if payload is not None else b"\x00" * 8)
  dat[1] = (dat[1] & 0xF0) | (counter & 0xF)
  dat[0] = checksum(addr, dat)
  return bytes(dat)


def press_of(template):
  dat = bytearray(template)
  dat[1] = (dat[1] & 0xF0) | (((template[1] & 0xF) + 1) & 0xF)
  dat[6] |= 0x40
  dat[0] = checksum(DASHLIGHTS, dat)
  return bytes(dat)


class TestSubaruStopStartSafety(unittest.TestCase):
  SAFETY_PARAM = SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LKAS_ANGLE
  SAFETY_PARAM_SP = SubaruSafetyFlagsSP.STOP_START_OFF

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.safety.set_timer(0)
    self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)
    self.assertEqual(self.safety.set_safety_hooks(CarParams.SafetyModel.subaru, int(self.SAFETY_PARAM)), 0)
    self.safety.init_tests()
    self.counter = 0
    self.gear = GEAR_P
    self.state = 1
    self.cruise_fault = False
    self.dash_payload = bytearray(b"\x00\x00\x12\x34\x05\x00\x08\x00")  # some unrelated dash bits set
    self.now = 0

  def tearDown(self):
    self.safety.set_current_safety_param_sp(0)

  def _rx(self, addr, bus, dat):
    return self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))

  def _tx(self, dat, bus=1, addr=DASHLIGHTS):
    return self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))

  def _advance(self, us):
    self.now += us
    self.safety.set_timer(self.now)

  def _sources(self):
    """One round of fresh, sequential source frames. Returns the Dashlights frame (the template)."""
    self.counter = (self.counter + 1) & 0xF
    dash = frame(DASHLIGHTS, self.counter, self.dash_payload)
    self._rx(DASHLIGHTS, 1, dash)
    gear = bytearray(8)
    gear[3] = self.gear
    self._rx(TRANSMISSION, 0, frame(TRANSMISSION, self.counter, gear))
    ess = bytearray(8)
    ess[4] = self.state << 6
    self._rx(ENGINE_STOP_START, 1, frame(ENGINE_STOP_START, self.counter, ess))
    esd = bytearray(8)
    if self.cruise_fault:
      esd[1] |= 0x80
    self._rx(ES_DISTANCE, 1, frame(ES_DISTANCE, self.counter, esd))
    return dash

  def _ready(self, wait_us=1_100_000):
    """Feed sources at 20 Hz until wait_us has passed since init."""
    dash = self._sources()
    while self.now < wait_us:
      self._advance(50_000)
      dash = self._sources()
    return dash

  def test_press_allowed_when_ready(self):
    dash = self._ready()
    self.assertTrue(self._tx(press_of(dash)))

  def test_not_without_sp_flag(self):
    self.safety.set_current_safety_param_sp(0)
    self.safety.set_safety_hooks(CarParams.SafetyModel.subaru, int(self.SAFETY_PARAM))
    self.safety.init_tests()
    dash = self._ready()
    self.assertFalse(self._tx(press_of(dash)))

  def test_not_on_gen1_angle(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.subaru, int(SubaruSafetyFlags.LKAS_ANGLE))
    self.safety.init_tests()
    dash = self._ready()
    self.assertFalse(self._tx(press_of(dash)))

  def test_too_early_and_too_late(self):
    dash = self._ready(wait_us=900_000)
    self.assertFalse(self._tx(press_of(dash)))
    dash = self._ready(wait_us=10_100_000)
    self.assertFalse(self._tx(press_of(dash)))

  def test_only_exact_copy(self):
    dash = self._ready()
    good = press_of(dash)
    for i in range(1, 8):
      bad = bytearray(good)
      bad[i] ^= 0x02
      bad[0] = checksum(DASHLIGHTS, bad)
      self.assertFalse(self._tx(bytes(bad)), f"byte {i}")
    no_button = bytearray(good)
    no_button[6] &= ~0x40
    no_button[0] = checksum(DASHLIGHTS, no_button)
    self.assertFalse(self._tx(bytes(no_button)))
    bad_checksum = bytearray(good)
    bad_checksum[0] ^= 1
    self.assertFalse(self._tx(bytes(bad_checksum)))
    self.assertFalse(self._tx(good, bus=0))
    self.assertFalse(self._tx(good, bus=2))
    self.assertTrue(self._tx(good))

  def test_gear(self):
    for gear, ok in ((GEAR_P, True), (GEAR_N, True), (GEAR_D, False)):
      with self.subTest(gear=gear):
        self.setUp()
        self.gear = gear
        dash = self._ready()
        self.assertEqual(ok, self._tx(press_of(dash)))

  def test_engine_state(self):
    for state, ok in ((0, True), (1, True), (2, True), (3, False)):
      with self.subTest(state=state):
        self.setUp()
        self.state = state
        dash = self._ready()
        self.assertEqual(ok, self._tx(press_of(dash)))

  def test_state_off_ends_window(self):
    self._ready()
    self.state = 3
    self._advance(50_000)
    self._sources()
    self.state = 1
    self._advance(50_000)
    dash = self._sources()
    self.assertFalse(self._tx(press_of(dash)))

  def test_cruise_fault(self):
    self.cruise_fault = True
    dash = self._ready()
    self.assertFalse(self._tx(press_of(dash)))

  def test_driver_already_pressed(self):
    self._ready()
    self.dash_payload[6] |= 0x40
    self._advance(50_000)
    self._sources()
    self.dash_payload[6] &= ~0x40
    self._advance(50_000)
    dash = self._sources()
    self.assertFalse(self._tx(press_of(dash)))

  def test_engaged_moving_or_gas_ends_window(self):
    for name in ("controls", "lateral", "moving", "gas"):
      with self.subTest(name=name):
        self.setUp()
        self._ready(wait_us=500_000)
        if name == "controls":
          self.safety.set_controls_allowed(True)
          self._sources()
          self.safety.set_controls_allowed(False)
        elif name == "lateral":
          self.safety.set_controls_allowed_lateral(True)
          self._sources()
          self.safety.set_controls_allowed_lateral(False)
        elif name == "moving":
          speeds = bytearray(8)
          speeds[2] = 0x10  # FR non-zero
          self._rx(WHEEL_SPEEDS, 1, frame(WHEEL_SPEEDS, 1, speeds))
          self.assertTrue(self.safety.get_vehicle_moving())
          self._rx(WHEEL_SPEEDS, 1, frame(WHEEL_SPEEDS, 2, bytes(8)))
        elif name == "gas":
          gas = bytearray(8)
          gas[4] = 10
          self._rx(THROTTLE, 0, frame(THROTTLE, 1, gas))
          self.assertTrue(self.safety.get_gas_pressed_prev())
          self._rx(THROTTLE, 0, frame(THROTTLE, 2, bytes(8)))
        dash = self._ready()
        self.assertFalse(self._tx(press_of(dash)))

  def test_stale_or_non_sequential_source(self):
    dash = self._ready()
    self._advance(400_000)
    self.assertFalse(self._tx(press_of(dash)))

    self.setUp()
    self._ready()
    self.counter = (self.counter + 3) & 0xF  # skip counters
    dash = self._sources()
    self.assertFalse(self._tx(press_of(dash)))

  def test_pulse_limits(self):
    dash = self._ready()
    self.assertTrue(self._tx(press_of(dash)))
    # same template again: no
    self.assertFalse(self._tx(press_of(dash)))
    # new car frame but too soon (< 50 ms): no
    self._advance(20_000)
    dash = self._sources()
    self.assertFalse(self._tx(press_of(dash)))
    # 50 ms later: yes, up to 0.3 s after the first frame
    sent = 1
    while True:
      self._advance(50_000)
      dash = self._sources()
      if not self._tx(press_of(dash)):
        break
      sent += 1
    self.assertLessEqual(sent, 6)
    self.assertGreaterEqual(sent, 5)
    # never again this drive
    for _ in range(20):
      self._advance(50_000)
      dash = self._sources()
      self.assertFalse(self._tx(press_of(dash)))


if __name__ == "__main__":
  unittest.main()
