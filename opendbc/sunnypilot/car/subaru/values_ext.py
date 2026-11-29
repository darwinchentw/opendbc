"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import IntFlag

from opendbc.car.subaru.values import SubaruFlags


class SubaruSafetyFlagsSP:
  STOP_AND_GO = 1


class SubaruFlagsSP(IntFlag):
  STOP_AND_GO = 1
  STOP_AND_GO_MANUAL_PARKING_BRAKE = 2


def is_gen2_angle(flags: int) -> bool:
  return bool(flags & SubaruFlags.GLOBAL_GEN2) and bool(flags & SubaruFlags.LKAS_ANGLE)


def has_stop_and_go(flags: int) -> bool:
  # Gen2 cars are excluded, except Gen2 angle LKAS cars, which can only resume by spoofing the throttle
  # (no manual parking brake variant). Hybrids have no Throttle message.
  if flags & SubaruFlags.HYBRID:
    return False
  return not (flags & SubaruFlags.GLOBAL_GEN2) or is_gen2_angle(flags)
