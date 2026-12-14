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
    self.out = structs.CarState(standstill=True, canValid=True, gearShifter=GearShifter.park)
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
    for _ in range(n):
      self.step()
    return self.sent


def test_supported():
  assert stop_start_supported(make_cp()[0])
  assert not stop_start_supported(make_cp(CAR.SUBARU_FORESTER_2022)[0])
  assert not stop_start_supported(make_cp(CAR.SUBARU_OUTBACK)[0])


def test_disabled_without_toggle():
  h = Harness(flag=False)
  assert h.run(300) == []
  assert h.ctrl.sources is None


def test_sends_short_press_once():
  h = Harness()
  sent = h.run(1200)
  assert 5 <= len(sent) <= 6
  first = sent[0]
  assert first.address == MSG_DASHLIGHTS and first.src == 1
  # copy of the car frame: only counter, button bit and checksum differ
  dat = first.dat
  assert dat[6] & 0x40
  assert dat[2:6] == DASH[2:6] and dat[7] == DASH[7]
  assert dat[0] == subaru_checksum(MSG_DASHLIGHTS, dat)
  assert h.ctrl.done


def test_waits_one_second():
  h = Harness()
  assert h.run(99) == []
  assert len(h.run(2)) == 1


def test_stops_when_car_reports_off():
  h = Harness()
  h.run(101)
  h.state = 3
  n = len(h.sent)
  h.run(100)
  assert len(h.sent) == n and h.ctrl.done


def test_already_off_never_sends():
  h = Harness()
  h.state = 3
  assert h.run(300) == []


def test_not_in_drive_or_moving_or_engaged():
  for setup in ("drive", "moving", "engaged", "gas", "fault"):
    h = Harness()
    if setup == "drive":
      h.out.gearShifter = GearShifter.drive
    elif setup == "moving":
      h.out.standstill = False
    elif setup == "engaged":
      h.CC.latActive = True
    elif setup == "gas":
      h.out.gasPressed = True
    elif setup == "fault":
      h.cruise_fault = True
    assert h.run(1200) == [], setup


def test_neutral_ok():
  h = Harness()
  h.out.gearShifter = GearShifter.neutral
  assert len(h.run(200)) > 0


def test_driver_pressed_button():
  h = Harness()
  h.dash[6] |= 0x40
  assert h.run(300) == []


def test_gives_up_after_window():
  h = Harness()
  h.out.gearShifter = GearShifter.drive
  h.run(1001)
  h.out.gearShifter = GearShifter.park
  assert h.run(300) == []
