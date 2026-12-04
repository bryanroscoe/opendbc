import math

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.values import DBC, HyundaiFlags

RADAR_START_ADDR = 0x500
CANFD_RADAR_START_ADDR = 0x3A5
CANFD_RADAR_MSG_LEN = 24
RADAR_MSG_COUNT = 32

# CAN FD front radar tracks (2025 Kia Carnival HDA I), see hyundai_canfd_radar.py for the evidence
CANFD_TRACK_CONFIRMED = (3, 4)  # TRACK_STATUS: measured this cycle, or coasting on its prediction. 1, 2 and 7 are tentative
CANFD_TRACK_MOVING = 2  # MOTION_CLASS: 0 not classified (new tracks, oncoming traffic), 1 stationary, 2 moving

# POC for parsing corner radars: https://github.com/commaai/openpilot/pull/24221/


def get_radar_start_addr(CP) -> int:
  return CANFD_RADAR_START_ADDR if CP.flags & HyundaiFlags.CANFD else RADAR_START_ADDR


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  start_addr = get_radar_start_addr(CP)
  messages = [(f"RADAR_TRACK_{addr:x}", 20 if CP.flags & HyundaiFlags.CANFD else 50)
              for addr in range(start_addr, start_addr + RADAR_MSG_COUNT)]
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.canfd = bool(CP.flags & HyundaiFlags.CANFD)
    self.start_addr = get_radar_start_addr(CP)
    self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)
    self.trigger_msg = self.start_addr + RADAR_MSG_COUNT - 1
    self.track_age: dict[int, float] = {}

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    for addr in range(self.start_addr, self.start_addr + RADAR_MSG_COUNT):
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

      if self.canfd:
        self._update_canfd_track(addr, msg)
        continue

      if addr not in self.pts:
        self.pts[addr] = structs.RadarData.RadarPoint()
        self.pts[addr].trackId = self.track_id
        self.track_id += 1

      valid = msg['STATE'] in (3, 4)
      if valid:
        azimuth = math.radians(msg['AZIMUTH'])
        self.pts[addr].dRel = math.cos(azimuth) * msg['LONG_DIST']
        self.pts[addr].yRel = 0.5 * -math.sin(azimuth) * msg['LONG_DIST']
        self.pts[addr].vRel = msg['REL_SPEED']

      else:
        del self.pts[addr]

    ret.points = list(self.pts.values())
    return ret

  def _update_canfd_track(self, addr, msg):
    # Only confirmed tracks the radar classes as moving become points. Below 4 m/s radard takes any point close ahead
    # as a lead, and most tracks are parked cars, poles and guard rails (stationary) or tracks under half a second old
    # (not classified). A lead that brakes to a stop keeps its moving class. A car that was already standing when the
    # radar first saw it is not published until it moves off, so it is left to vision.
    # An empty track has LONG_DIST 0.
    valid = msg['LONG_DIST'] > 0 and msg['TRACK_STATUS'] in CANFD_TRACK_CONFIRMED and msg['MOTION_CLASS'] == CANFD_TRACK_MOVING
    if not valid:
      self.pts.pop(addr, None)
      self.track_age.pop(addr, None)
      return

    # a track's age restarts when the radar reuses the slot for another object
    if addr not in self.pts or msg['AGE'] < self.track_age.get(addr, 0):
      self.pts[addr] = structs.RadarData.RadarPoint()
      self.pts[addr].trackId = self.track_id
      self.track_id += 1
    self.track_age[addr] = msg['AGE']

    pt = self.pts[addr]
    pt.dRel = msg['LONG_DIST']
    pt.yRel = msg['LAT_DIST']  # left is positive
    pt.vRel = msg['REL_SPEED']
