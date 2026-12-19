"""
Auto Stop/Start OFF for the Subaru angle LKAS Gen2 platform (2022 Asia-Pacific / 2023+ Outback).

Based on StarPilot's Stop/Start OFF request, but triggered the first time the brake is pressed (any gear, moving or
stopped) instead of only in P/N right after startup, so it also works when the driver starts the car and leaves at once,
and turns Auto Stop/Start off before the first stop.

It sends a short press of the dash Stop/Start OFF button by copying the car's own Dashlights (0x390) frame with the
STOP_START bit set. The car answers on Engine_Stop_Start (0x174): state 3 means Auto Stop/Start is OFF.

A press goes out only while the brake is pressed, the gas is not, EyeSight is not faulted, and every source frame is
fresh, sequential and checksum-valid. If the car does not report OFF, it tries again at a later brake press (the brake
must be released in between), at most 3 presses per drive. Panda safety checks the same conditions and
that the frame is an exact copy of the car's newest Dashlights frame with only the counter, the button bit and the
checksum changed.
"""
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.subaru.values import CAR, SubaruFlags
from opendbc.sunnypilot.car.subaru.values_ext import SubaruFlagsSP

MSG_DASHLIGHTS = 0x390
MSG_ENGINE_STOP_START = 0x174
MSG_ES_DISTANCE = 0x221
# All three are read on the alt bus (bus 1), where the request also goes.
SOURCE_BUS = 1
SOURCES = (MSG_DASHLIGHTS, MSG_ENGINE_STOP_START, MSG_ES_DISTANCE)

STOP_START_CARS = (CAR.SUBARU_OUTBACK_2023,)

# timings in control frames (100 Hz)
START_DELAY_FRAMES = 100     # wait 1 s after the car interface starts
PULSE_FRAMES = 30            # a 0.3 s button press, like a real one
SEND_GAP_FRAMES = 5          # at most one frame every 0.05 s
MAX_SENDS_PER_PRESS = 6
RETRY_GAP_FRAMES = 300       # at least 3 s between presses, and the brake must be released in between
MAX_PRESSES = 3
FRESH_CYCLES = 30            # a source frame must be newer than 0.3 s

STATE_OFF = 3


def stop_start_supported(CP: structs.CarParams) -> bool:
  return (CP.brand == "subaru" and CP.carFingerprint in STOP_START_CARS and
          bool(CP.flags & SubaruFlags.LKAS_ANGLE) and bool(CP.flags & SubaruFlags.GLOBAL_GEN2) and
          not CP.openpilotLongitudinalControl and not CP.dashcamOnly)


def subaru_checksum(address: int, dat: bytes | bytearray) -> int:
  return ((address & 0xFF) + (address >> 8) + sum(dat[1:])) & 0xFF


class StopStartSources:
  """Keeps the newest raw frame of each source message so the request can copy Dashlights byte for byte."""

  def __init__(self):
    self.cycle = 0
    self.frames: dict[int, bytes] = {}
    self.seen_cycle: dict[int, int] = {}
    self.sequential: dict[int, bool] = {}
    self.blocked = False  # never press again this drive

  def observe(self, can_packets) -> None:
    self.cycle += 1
    for _, frames in can_packets:
      for address, dat, src in frames:
        if src != SOURCE_BUS or address not in SOURCES:
          continue
        dat = bytes(dat)
        if len(dat) != 8 or subaru_checksum(address, dat) != dat[0]:
          self.blocked = True
          continue

        # the driver pressed the button, the car reports OFF, or EyeSight is faulted: never press this drive
        if ((address == MSG_DASHLIGHTS and dat[6] & 0x40) or
            (address == MSG_ENGINE_STOP_START and dat[4] >> 6 == STATE_OFF) or
            (address == MSG_ES_DISTANCE and dat[1] & 0x80)):
          self.blocked = True

        old = self.frames.get(address)
        counter = dat[1] & 0xF
        if old is not None and (old[1] & 0xF) == counter:
          if dat != old:
            self.blocked = True  # same counter, different payload: not a clean source
          continue
        self.sequential[address] = old is not None and counter == ((old[1] + 1) & 0xF)
        self.frames[address] = dat
        self.seen_cycle[address] = self.cycle

  def fresh(self) -> bool:
    return all(address in self.frames and self.sequential.get(address, False) and
               self.cycle - self.seen_cycle[address] <= FRESH_CYCLES for address in SOURCES)

  def engine_stop_start_state(self) -> int | None:
    dat = self.frames.get(MSG_ENGINE_STOP_START)
    return None if dat is None else dat[4] >> 6


class StopStartController:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.enabled = bool(CP_SP.flags & SubaruFlagsSP.STOP_START_OFF) and stop_start_supported(CP)
    self.sources = StopStartSources() if self.enabled else None
    self.frame = 0
    self.presses = 0
    self.press_start_frame: int | None = None
    self.press_sends = 0
    self.last_send_frame: int | None = None
    self.last_template_counter: int | None = None
    self.released_since_press = True
    self.done = not self.enabled

  def observe(self, can_packets) -> None:
    if not self.done and self.sources is not None:
      self.sources.observe(can_packets)

  def _end_press(self) -> None:
    self.press_start_frame = None
    self.press_sends = 0
    self.released_since_press = False
    if self.presses >= MAX_PRESSES:
      self.done = True

  def update(self, CC: structs.CarControl, CS) -> list[CanData]:
    if self.done:
      return []

    frame = self.frame
    self.frame += 1

    out = CS.out
    src = self.sources
    if src.blocked or src.engine_stop_start_state() == STATE_OFF:
      self.done = True
      return []

    if not out.brakePressed:
      self.released_since_press = True

    pressing = self.press_start_frame is not None
    ready = (frame >= START_DELAY_FRAMES and out.brakePressed and not out.gasPressed and
             not out.accFaulted and out.canValid and not out.canTimeout and src.fresh() and
             src.engine_stop_start_state() in (0, 1, 2))

    if pressing:
      # conditions dropped or the 0.3 s press is over: release the button
      if not ready or frame - self.press_start_frame >= PULSE_FRAMES or self.press_sends >= MAX_SENDS_PER_PRESS:
        self._end_press()
        return []
    else:
      if not ready or not self.released_since_press:
        return []
      if self.last_send_frame is not None and frame - self.last_send_frame < RETRY_GAP_FRAMES:
        return []
      self.press_start_frame = frame
      self.presses += 1

    if self.last_send_frame is not None and frame - self.last_send_frame < SEND_GAP_FRAMES:
      return []

    template = src.frames[MSG_DASHLIGHTS]
    counter = template[1] & 0xF
    if counter == self.last_template_counter:
      return []  # wait for a new car frame so the copy is always the next counter

    dat = bytearray(template)
    dat[1] = (dat[1] & 0xF0) | ((counter + 1) & 0xF)
    dat[6] |= 0x40
    dat[0] = subaru_checksum(MSG_DASHLIGHTS, dat)

    self.last_template_counter = counter
    self.last_send_frame = frame
    self.press_sends += 1
    return [CanData(MSG_DASHLIGHTS, bytes(dat), SOURCE_BUS)]
