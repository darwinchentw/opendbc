#!/usr/bin/env python3
"""Panda safety for the Subaru angle Gen2 Auto Stop/Start OFF button press (brake pressed, any gear, moving or stopped)."""
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.subaru.values import SubaruSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.subaru.values_ext import SubaruSafetyFlagsSP

DASHLIGHTS = 0x390
ENGINE_STOP_START = 0x174
ES_DISTANCE = 0x221
THROTTLE = 0x40
WHEEL_SPEEDS = 0x13A
BRAKE_STATUS = 0x13C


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
    self.state = 1
    self.cruise_fault = False
    self.dash_payload = bytearray(b"\x00\x00\x12\x34\x05\x00\x08\x00")  # some unrelated dash bits set
    self.now = 0
    self.wheel_counter = 0
    self.brake_counter = 0
    self.gas_counter = 0
    self._brake(True)

  def tearDown(self):
    self.safety.set_current_safety_param_sp(0)

  def _rx(self, addr, bus, dat):
    return self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))

  def _tx(self, dat, bus=1, addr=DASHLIGHTS):
    return self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))

  def _advance(self, us):
    self.now += us
    self.safety.set_timer(self.now)

  def _brake(self, pressed):
    self.brake_counter = (self.brake_counter + 1) & 0xF
    dat = bytearray(8)
    if pressed:
      dat[7] |= 0x40
    self._rx(BRAKE_STATUS, 1, frame(BRAKE_STATUS, self.brake_counter, dat))
    self.assertEqual(pressed, self.safety.get_brake_pressed_prev())

  def _speed(self, moving):
    self.wheel_counter = (self.wheel_counter + 1) & 0xF
    dat = bytearray(8)
    if moving:
      dat[2] = 0x10
    self._rx(WHEEL_SPEEDS, 1, frame(WHEEL_SPEEDS, self.wheel_counter, dat))
    self.assertEqual(moving, self.safety.get_vehicle_moving())

  def _gas(self, pressed):
    self.gas_counter = (self.gas_counter + 1) & 0xF
    dat = bytearray(8)
    if pressed:
      dat[4] = 10
    self._rx(THROTTLE, 0, frame(THROTTLE, self.gas_counter, dat))
    self.assertEqual(pressed, self.safety.get_gas_pressed_prev())

  def _sources(self):
    """One round of fresh, sequential source frames. Returns the Dashlights frame (the template)."""
    self.counter = (self.counter + 1) & 0xF
    dash = frame(DASHLIGHTS, self.counter, self.dash_payload)
    self._rx(DASHLIGHTS, 1, dash)
    ess = bytearray(8)
    ess[4] = self.state << 6
    self._rx(ENGINE_STOP_START, 1, frame(ENGINE_STOP_START, self.counter, ess))
    esd = bytearray(8)
    if self.cruise_fault:
      esd[1] |= 0x80
    self._rx(ES_DISTANCE, 1, frame(ES_DISTANCE, self.counter, esd))
    return dash

  def _run_until(self, t_us):
    """Feed sources at 20 Hz until t_us."""
    dash = self._sources()
    while self.now < t_us:
      self._advance(50_000)
      dash = self._sources()
    return dash

  def _press(self):
    """Try a full press; returns the number of frames the panda allowed."""
    sent = 0
    for _ in range(12):
      self._advance(50_000)
      dash = self._sources()
      if self._tx(press_of(dash)):
        sent += 1
    return sent

  def test_press_allowed_with_brake(self):
    dash = self._run_until(1_100_000)
    self.assertTrue(self._tx(press_of(dash)))

  def test_any_time_in_drive(self):
    dash = self._run_until(120_000_000)
    self.assertTrue(self._tx(press_of(dash)))

  def test_not_before_one_second(self):
    dash = self._run_until(900_000)
    self.assertFalse(self._tx(press_of(dash)))

  def test_not_without_sp_flag(self):
    self.safety.set_current_safety_param_sp(0)
    self.safety.set_safety_hooks(CarParams.SafetyModel.subaru, int(self.SAFETY_PARAM))
    self.safety.init_tests()
    self._brake(True)
    dash = self._run_until(1_100_000)
    self.assertFalse(self._tx(press_of(dash)))

  def test_not_on_gen1_angle(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.subaru, int(SubaruSafetyFlags.LKAS_ANGLE))
    self.safety.init_tests()
    dash = self._run_until(1_100_000)
    self.assertFalse(self._tx(press_of(dash)))

  def test_needs_brake(self):
    self._brake(False)
    dash = self._run_until(1_100_000)
    self.assertFalse(self._tx(press_of(dash)))
    self._brake(True)
    self.assertTrue(self._tx(press_of(dash)))

  def test_braking_while_moving_ok(self):
    self._speed(True)
    dash = self._run_until(1_100_000)
    self.assertTrue(self._tx(press_of(dash)))

  def test_moving_without_brake_not_ok(self):
    self._speed(True)
    self._brake(False)
    dash = self._run_until(1_100_000)
    self.assertFalse(self._tx(press_of(dash)))

  def test_not_with_gas(self):
    self._gas(True)
    dash = self._run_until(1_100_000)
    self.assertFalse(self._tx(press_of(dash)))
    self._gas(False)
    self.assertTrue(self._tx(press_of(dash)))

  def test_engaged_does_not_matter(self):
    self.safety.set_controls_allowed(True)
    self.safety.set_controls_allowed_lateral(True)
    dash = self._run_until(1_100_000)
    self.assertTrue(self._tx(press_of(dash)))

  def test_only_exact_copy(self):
    dash = self._run_until(1_100_000)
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

  def test_engine_state(self):
    for state, ok in ((0, True), (1, True), (2, True), (3, False)):
      with self.subTest(state=state):
        self.setUp()
        self.state = state
        dash = self._run_until(1_100_000)
        self.assertEqual(ok, self._tx(press_of(dash)))

  def test_state_off_ends_drive(self):
    self._run_until(1_100_000)
    self.state = 3
    self._advance(50_000)
    self._sources()
    self.state = 1
    dash = self._run_until(10_000_000)
    self.assertFalse(self._tx(press_of(dash)))

  def test_cruise_fault(self):
    self.cruise_fault = True
    dash = self._run_until(1_100_000)
    self.assertFalse(self._tx(press_of(dash)))

  def test_driver_already_pressed(self):
    self._run_until(1_100_000)
    self.dash_payload[6] |= 0x40
    self._advance(50_000)
    self._sources()
    self.dash_payload[6] &= ~0x40
    dash = self._run_until(5_000_000)
    self.assertFalse(self._tx(press_of(dash)))

  def test_stale_or_non_sequential_source(self):
    dash = self._run_until(1_100_000)
    self._advance(400_000)
    self.assertFalse(self._tx(press_of(dash)))

    self.setUp()
    self._run_until(1_100_000)
    self.counter = (self.counter + 3) & 0xF  # skip counters
    dash = self._sources()
    self.assertFalse(self._tx(press_of(dash)))

  def test_one_press_is_short(self):
    dash = self._run_until(1_100_000)
    self.assertTrue(self._tx(press_of(dash)))
    self.assertFalse(self._tx(press_of(dash)))  # same template again
    self._advance(20_000)
    dash = self._sources()
    self.assertFalse(self._tx(press_of(dash)))  # < 50 ms
    sent = 1 + self._press()
    self.assertGreaterEqual(sent, 5)
    self.assertLessEqual(sent, 6)

  def test_retry_needs_release_and_gap_and_limit(self):
    self._run_until(1_100_000)
    self.assertGreater(self._press(), 0)
    # same brake press, long after (e.g. a long brake on the highway): no
    self._speed(True)
    self._run_until(self.now + 5_000_000)
    self.assertEqual(0, self._press())
    # released and pressed again, more than 3 s later: yes (second press)
    self._brake(False)
    self._brake(True)
    self.assertGreater(self._press(), 0)
    # released and pressed again, but only ~1 s since the second press started: no
    self._brake(False)
    self._brake(True)
    self._run_until(self.now + 500_000)
    self.assertEqual(0, self._press())
    # after 3 s: third press
    self._run_until(self.now + 3_000_000)
    self.assertGreater(self._press(), 0)
    # fourth: never
    self._brake(False)
    self._brake(True)
    self._run_until(self.now + 5_000_000)
    self.assertEqual(0, self._press())

if __name__ == "__main__":
  unittest.main()
