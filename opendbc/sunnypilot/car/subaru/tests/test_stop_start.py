from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR
from opendbc.sunnypilot.car.subaru.stop_start import (MSG_DASHLIGHTS, MSG_ENGINE_STOP_START, MSG_ES_DISTANCE, StopStartController,
                                                      stop_start_supported, subaru_checksum)
from opendbc.sunnypilot.car.subaru.values_ext import SubaruFlagsSP

GearShifter = structs.CarState.GearShifter
DASH = bytes([0, 0, 0x12, 0x34, 0x05, 0x00, 0x08, 0x00])


def frame(addr, counter, payload):
  dat = bytearray(payload)
  dat[1] = (dat[1] & 0xF0) | (counter & 0xF)
  dat[0] = subaru_checksum(addr, dat)
  return bytes(dat)


def make_cp(car=CAR.SUBARU_OUTBACK_2023, flag=True):
  CP = CarInterface.get_non_essential_params(car)
  CP_SP = structs.CarParamsSP()
  if flag:
    CP_SP.flags |= SubaruFlagsSP.STOP_START_OFF.value
  return CP, CP_SP


class Harness:
  def __init__(self, flag=True, car=CAR.SUBARU_OUTBACK_2023):
    self.ctrl = StopStartController(*make_cp(car, flag))
    self.counter = 0
    self.state = 1
    self.dash = bytearray(DASH)
    self.cruise_fault = False
    self.out = structs.CarState(standstill=True, brakePressed=True, canValid=True, gearShifter=GearShifter.drive)
    self.CC = structs.CarControl()
    self.sent = []

  def step(self):
    self.counter = (self.counter + 1) & 0xF
    ess = bytearray(8)
    ess[4] = self.state << 6
    esd = bytearray(8)
    if self.cruise_fault:
      esd[1] |= 0x80
    frames = [(MSG_DASHLIGHTS, frame(MSG_DASHLIGHTS, self.counter, self.dash), 1),
              (MSG_ENGINE_STOP_START, frame(MSG_ENGINE_STOP_START, self.counter, ess), 1),
              (MSG_ES_DISTANCE, frame(MSG_ES_DISTANCE, self.counter, esd), 1)]
    self.ctrl.observe([(0, frames)])
    out = self.ctrl.update(self.CC, SimpleNamespace(out=self.out))
    self.sent.extend(out)
    return out

  def run(self, n):
    start = len(self.sent)
    for _ in range(n):
      self.step()
    return self.sent[start:]

  def drive(self, n=50):
    self.out.standstill = False
    self.out.brakePressed = False
    self.run(n)
    self.out.standstill = True
    self.out.brakePressed = True


def test_supported():
  assert stop_start_supported(make_cp()[0])
  assert not stop_start_supported(make_cp(CAR.SUBARU_FORESTER_2022)[0])
  assert not stop_start_supported(make_cp(CAR.SUBARU_OUTBACK)[0])


def test_disabled_without_toggle():
  h = Harness(flag=False)
  assert h.run(300) == []
  assert h.ctrl.sources is None


def test_press_at_stop_in_drive():
  h = Harness()
  sent = h.run(200)
  assert 5 <= len(sent) <= 6
  dat = sent[0].dat
  assert sent[0].address == MSG_DASHLIGHTS and sent[0].src == 1
  assert dat[6] & 0x40
  assert dat[2:6] == DASH[2:6] and dat[7] == DASH[7]
  assert dat[0] == subaru_checksum(MSG_DASHLIGHTS, dat)
  # all frames of one press within 0.3 s
  assert h.ctrl.presses == 1


def test_any_gear():
  for gear in (GearShifter.park, GearShifter.neutral, GearShifter.drive, GearShifter.reverse):
    h = Harness()
    h.out.gearShifter = gear
    assert len(h.run(200)) > 0, gear


def test_waits_one_second():
  h = Harness()
  assert h.run(99) == []
  assert len(h.run(2)) == 1


def test_needs_full_stop_and_brake():
  h = Harness()
  h.out.brakePressed = False
  assert h.run(300) == []
  h = Harness()
  h.out.standstill = False  # braking while rolling
  assert h.run(300) == []
  h = Harness()
  h.out.gasPressed = True
  assert h.run(300) == []


def test_first_stop_later_in_drive():
  h = Harness()
  h.out.standstill = False
  h.out.brakePressed = False
  assert h.run(6000) == []  # driving for a minute
  h.out.brakePressed = True
  assert h.run(100) == []   # braking, still rolling
  h.out.standstill = True
  assert len(h.run(50)) > 0  # full stop with brake


def test_engaged_does_not_matter():
  h = Harness()
  h.CC.enabled = True
  h.CC.latActive = True
  h.CC.longActive = True
  assert len(h.run(200)) > 0


def test_stops_when_car_reports_off():
  h = Harness()
  h.run(150)
  h.state = 3
  h.run(5)
  assert h.ctrl.done
  h.state = 1
  h.drive()
  assert h.run(500) == []


def test_retries_only_at_a_new_stop_max_three():
  h = Harness()
  assert len(h.run(150)) > 0           # press 1
  assert h.run(1000) == []             # same stop, no retry
  h.drive()
  assert len(h.run(100)) > 0           # press 2 (moved, > 3 s)
  h.drive(10)
  assert h.run(100) == []              # moved, but < 3 s since press 2
  assert len(h.run(200)) > 0           # press 3 once 3 s passed
  h.drive()
  assert h.run(500) == []              # never a 4th
  assert h.ctrl.done


def test_released_brake_ends_press_early():
  h = Harness()
  first = h.run(101)
  assert len(first) == 1
  h.out.brakePressed = False
  assert h.run(40) == []


def test_already_off_never_sends():
  h = Harness()
  h.state = 3
  assert h.run(300) == []


def test_cruise_fault_or_driver_press_never_sends():
  h = Harness()
  h.cruise_fault = True
  assert h.run(300) == []
  h = Harness()
  h.dash[6] |= 0x40
  assert h.run(300) == []
