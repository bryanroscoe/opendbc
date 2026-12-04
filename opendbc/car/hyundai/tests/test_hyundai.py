import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.structs import CarControl, CarParams, CarState
from opendbc.car.fw_versions import build_fw_dict
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.carstate import CarState as HyundaiCarState
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.radar_interface import CANFD_RADAR_START_ADDR, RADAR_MSG_COUNT, RADAR_START_ADDR, RadarInterface
from opendbc.car.hyundai.values import CAR, DBC, CarControllerParams, DATE_FW_ECUS, CANFD_FUZZY_WHITELIST, CANFD_LKA_STEER_ALT_BUTTONS_CAR, \
                                         PLATFORM_CODE_ECUS, HYUNDAI_VERSION_REQUEST_LONG, \
                                         HyundaiFlags, get_platform_codes, HyundaiSafetyFlags, match_fw_to_car_fuzzy
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.testing import fuzzy_test

Ecu = CarParams.Ecu

# Some platforms have date codes in a different format we don't yet parse (or are missing).
# For now, assert list of expected missing date cars
NO_DATES_PLATFORMS = {
  # CAN FD
  CAR.KIA_SPORTAGE_5TH_GEN,
  CAR.HYUNDAI_SANTA_CRUZ_1ST_GEN,
  CAR.HYUNDAI_TUCSON_4TH_GEN,
  # CAN
  CAR.HYUNDAI_ELANTRA,
  CAR.HYUNDAI_ELANTRA_GT_I30,
  CAR.KIA_CEED,
  CAR.KIA_CEED_PHEV,
  CAR.KIA_FORTE,
  CAR.KIA_OPTIMA_G4,
  CAR.KIA_OPTIMA_G4_FL,
  CAR.KIA_SORENTO,
  CAR.HYUNDAI_KONA,
  CAR.HYUNDAI_KONA_EV,
  CAR.HYUNDAI_KONA_EV_2022,
  CAR.HYUNDAI_KONA_HEV,
  CAR.HYUNDAI_SONATA_LF,
  CAR.HYUNDAI_VELOSTER,
  CAR.HYUNDAI_KONA_2022,
}

CANFD_EXPECTED_ECUS = {Ecu.fwdCamera, Ecu.fwdRadar}

# CAN-only feature flags that should not appear on CAN FD platforms
CAN_FEATURE_FLAGS = (HyundaiFlags.CLUSTER_GEARS | HyundaiFlags.TCU_GEARS | HyundaiFlags.CHECKSUM_CRC8 |
                     HyundaiFlags.CHECKSUM_6B | HyundaiFlags.LEGACY | HyundaiFlags.UNSUPPORTED_LONGITUDINAL |
                     HyundaiFlags.CAMERA_SCC)


def cars_with(flags):
  return {c for c in CAR if c.config.flags & flags}


ButtonType = CarState.ButtonEvent.Type


class TestHyundaiFingerprint(unittest.TestCase):
  def test_feature_detection(self):
    # LKA steering
    for lka_steering in (True, False):
      fingerprint = gen_empty_fingerprint()
      if lka_steering:
        cam_can = CanBus(None, fingerprint).CAM
        fingerprint[cam_can] = [0x50, 0x110]  # LKA steering messages
      CP = CarInterface.get_params(CAR.KIA_EV6, fingerprint, [], False, False, False)
      assert bool(CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG) == lka_steering

    # radar available
    for radar in (True, False):
      fingerprint = gen_empty_fingerprint()
      if radar:
        fingerprint[1][RADAR_START_ADDR] = 8
      CP = CarInterface.get_params(CAR.HYUNDAI_SONATA, fingerprint, [], False, False, False)
      assert CP.radarUnavailable != radar

  def test_alt_buttons_detection(self):
    # LFA steering cars: alt buttons when CRUISE_BUTTONS (0x1cf) is missing
    for has_std_buttons in (True, False):
      fingerprint = gen_empty_fingerprint()
      if has_std_buttons:
        fingerprint[0][0x1cf] = 8
      CP = CarInterface.get_params(CAR.KIA_EV6, fingerprint, [], False, False, False)
      assert bool(CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS) != has_std_buttons

    # LKA steering cars: only known platforms, an intermittent 0x1cf must not change existing cars
    for car_model in (CAR.KIA_EV6, CAR.KIA_CARNIVAL_2025):
      for has_std_buttons in (True, False):
        fingerprint = gen_empty_fingerprint()
        fingerprint[CanBus(None, fingerprint).CAM] = {0x110: 32}  # LKAS_ALT
        fingerprint[1][0x1aa] = 16
        if has_std_buttons:
          fingerprint[1][0x1cf] = 8
        CP = CarInterface.get_params(car_model, fingerprint, [], False, False, False)
        assert CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG
        alt_buttons = car_model in CANFD_LKA_STEER_ALT_BUTTONS_CAR and not has_std_buttons
        assert bool(CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS) == alt_buttons
        assert bool(CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_ALT_BUTTONS) == alt_buttons

  def test_canfd_alt_limits(self):
    # CAN FD platforms with the higher steering torque limit set the matching panda safety param
    for car_model in CAR:
      CP = CarInterface.get_params(car_model, gen_empty_fingerprint(), [], False, False, False)
      if not CP.flags & HyundaiFlags.CANFD:
        continue
      alt = bool(CP.flags & HyundaiFlags.CANFD_ALT_LIMITS)
      assert alt == bool(CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_ALT_LIMITS)
      assert CarControllerParams(CP).STEER_MAX == (384 if alt else 270)
    assert CAR.KIA_CARNIVAL_2025.config.flags & HyundaiFlags.CANFD_ALT_LIMITS

  def test_ccnc_detection(self):
    # ccNC handling is only for known LFA steering platforms whose camera sends CCNC_0x161/CCNC_0x162
    for car_model in (CAR.KIA_EV6, CAR.KIA_CARNIVAL_2025):
      for has_ccnc in (True, False):
        for lka_steering in (True, False):
          fingerprint = gen_empty_fingerprint()
          cam = CanBus(None, fingerprint).CAM
          if has_ccnc:
            fingerprint[cam].update({0x161: 32, 0x162: 32})
          if lka_steering:
            fingerprint[cam][0x110] = 32
          CP = CarInterface.get_params(car_model, fingerprint, [], False, False, False)
          ccnc = car_model == CAR.KIA_CARNIVAL_2025 and has_ccnc and not lka_steering
          assert bool(CP.flags & HyundaiFlags.CCNC) == ccnc
          assert bool(CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_CCNC) == ccnc

  def test_ccnc_longitudinal(self):
    # openpilot longitudinal is available on ccNC LFA steering, not yet on the LKA steering (HDA II) Carnival
    for lka_steering in (True, False):
      fingerprint = gen_empty_fingerprint()
      cam = CanBus(None, fingerprint).CAM
      fingerprint[cam].update({0x161: 32, 0x162: 32})
      if lka_steering:
        fingerprint[cam][0x110] = 32
      CP = CarInterface.get_params(CAR.KIA_CARNIVAL_2025, fingerprint, [], True, False, False)
      assert CP.alphaLongitudinalAvailable != lka_steering
      assert CP.openpilotLongitudinalControl != lka_steering
      assert bool(CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.LONG) != lka_steering

  def test_canfd_engage_matches_panda(self):
    # panda handles CAN messages one at a time, openpilot a batch. A set button released just before the brake comes
    # off, or just before the car comes to rest, is refused by panda and must not look like a clean release here:
    # engaged without panda, every LFA and SCC_CONTROL frame is blocked and the MDPS and ESC latch faults
    fingerprint = gen_empty_fingerprint()
    cam = CanBus(None, fingerprint).CAM
    fingerprint[cam].update({0x161: 32, 0x162: 32})
    CP = CarInterface.get_params(CAR.KIA_CARNIVAL_2025, fingerprint, [], True, False, False)
    CAN = CanBus(CP)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    wheels = ("WHL_SpdFLVal", "WHL_SpdFRVal", "WHL_SpdRLVal", "WHL_SpdRRVal")

    def run(batches):
      # each batch is a list of (button, braking, wheel speed) samples in the order they arrive
      CI = CarInterface(CP)
      out = []
      for t, samples in enumerate(batches, 1):
        msgs = []
        for button, braking, speed in samples:
          msgs += [packer.make_can_msg("CRUISE_BUTTONS_ALT", CAN.ECAN, {"CRUISE_BUTTONS": button}),
                   packer.make_can_msg("TCS", CAN.ECAN, {"DriverBraking": braking}),
                   packer.make_can_msg("WHEEL_SPEEDS", CAN.ECAN, dict.fromkeys(wheels, speed))]
        CS = CI.update([(t, [CanData(*m) for m in msgs])])
        out.append((CS.brakePressed, CS.standstill, [(b.type, b.pressed) for b in CS.buttonEvents]))
      return out

    released = [(ButtonType.decelCruise, False)]

    # set and brake released together while moving, the button first
    out = run([[(0, 0, 30)], [(2, 1, 30)], [(0, 1, 30), (0, 0, 30)], [(0, 0, 30)], [(0, 0, 30)]])
    assert out[2] == (True, False, released)
    assert out[4][:2] == (False, False)

    # set released while braking to a stop, just before the car comes to rest
    out = run([[(0, 0, 5)], [(2, 1, 5)], [(0, 1, 5), (0, 1, 0)], [(0, 1, 0)], [(0, 1, 0)]])
    assert out[2] == (True, False, released)
    assert out[4][:2] == (True, True)

    # a brake tap that starts and ends inside one batch, around the release
    out = run([[(0, 0, 30)], [(2, 0, 30)], [(2, 1, 30), (0, 1, 30), (0, 0, 30)], [(0, 0, 30)], [(0, 0, 30)]])
    assert out[2] == (True, False, released)
    assert out[4][:2] == (False, False)

    # the brake still pressed in the batch before the release
    out = run([[(0, 0, 30)], [(2, 1, 30)], [(0, 0, 30)], [(0, 0, 30)]])
    assert out[2] == (True, False, released)
    assert out[3][:2] == (False, False)

    # nothing held when the brake was off all along, or when holding the brake at a standstill
    out = run([[(0, 0, 30)], [(2, 0, 30)], [(0, 0, 30)]])
    assert out[2] == (False, False, released)
    out = run([[(0, 1, 0)], [(0, 1, 0)], [(2, 1, 0)], [(0, 1, 0)]])
    assert out[3] == (True, True, released)

  def test_speed_limit(self):
    # ccNC cars read the speed limit the camera shows on the cluster, and the car's own target for it
    mph = 0.44704
    parse = HyundaiCarState.parse_speed_limit
    for limit, target, is_metric, expected in (
      (45, 50, False, (45 * mph, 50 * mph)),
      (75, 80, False, (75 * mph, 80 * mph)),
      (60, 55, False, (60 * mph, 55 * mph)),   # a negative offset set in the car
      (60, 20, False, (60 * mph, 60 * mph)),   # an offset the car cannot have: use the limit itself
      (30, 20, False, (30 * mph, 30 * mph)),   # 20 is the target's value for no limit
      (30, 36, False, (30 * mph, 30 * mph)),
      (15, 0, False, (15 * mph, 15 * mph)),
      (0, 20, False, (0, 0)),                  # no limit shown
      (5, 20, False, (0, 0)),                  # car park signs
      (47, 52, False, (0, 0)),
      (90, 95, False, (0, 0)),
      (253, 20, False, (0, 0)), (254, 20, False, (0, 0)), (255, 20, False, (0, 0)),
      (50, 60, True, (50 / 3.6, 60 / 3.6)),
      (50, 61, True, (50 / 3.6, 50 / 3.6)),
      (15, 20, True, (0, 0)),
    ):
      got = parse({"ISLW_SpdCluMainDis": limit, "ISLA_SpdwOffst": target}, is_metric)
      assert abs(got[0] - expected[0]) < 1e-3 and abs(got[1] - expected[1]) < 1e-3, (limit, target, is_metric, got)

    fingerprint = gen_empty_fingerprint()
    fingerprint[CanBus(None, fingerprint).CAM].update({0x161: 32, 0x162: 32})
    CP = CarInterface.get_params(CAR.KIA_CARNIVAL_2025, fingerprint, [], True, False, False)
    CAN = CanBus(CP)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    CI = CarInterface(CP)

    def state(CI) -> HyundaiCarState:
      assert isinstance(CI.CS, HyundaiCarState)
      return CI.CS

    def buttons():
      return CanData(*packer.make_can_msg("CRUISE_BUTTONS_ALT", CAN.ECAN, {"DISTANCE_UNIT": 1}))  # mph

    # no limit until the cluster's unit is known: 45 would be read as km/h
    limit_msg = packer.make_can_msg("FR_CMR_02_100ms", CAN.CAM, {"ISLW_SpdCluMainDis": 45, "ISLA_SpdwOffst": 50})
    CI.update([(1, [CanData(*limit_msg)])])
    assert (state(CI).speed_limit, state(CI).speed_limit_target) == (0, 0)

    for t, (limit, expected) in enumerate(((45, (45 * mph, 50 * mph)), (0, (0, 0)), (25, (25 * mph, 30 * mph))), 2):
      limit_msg = packer.make_can_msg("FR_CMR_02_100ms", CAN.CAM, {"ISLW_SpdCluMainDis": limit, "ISLA_SpdwOffst": max(limit + 5, 20)})
      CI.update([(t, [buttons(), CanData(*limit_msg)])])
      assert not state(CI).is_metric
      assert abs(state(CI).speed_limit - expected[0]) < 1e-3 and abs(state(CI).speed_limit_target - expected[1]) < 1e-3

    # a limit the camera stopped sending is dropped after a second
    for dt, expected in ((int(0.9e9), 25 * mph), (int(1.1e9), 0)):
      CI.update([(t + dt, [buttons()])])
      assert abs(state(CI).speed_limit - expected) < 1e-3

    # the message is optional: without it there is no limit, and it is never why the camera bus is invalid
    valid = []
    for with_limit in (False, True):
      CI = CarInterface(CP)
      for t in range(1, 300):
        CI.update([(int(t * 1e7), [buttons()] + ([CanData(*limit_msg)] if with_limit else []))])
      assert (state(CI).speed_limit > 0) == with_limit
      assert CI.can_parsers[Bus.cam].message_states[0x1FA].valid(int(300 * 1e7), False)
      valid.append(CI.can_parsers[Bus.cam].can_valid)
    assert valid[0] == valid[1]

    # only ccNC cars read it
    CP = CarInterface.get_params(CAR.KIA_EV6, gen_empty_fingerprint(), [], False, False, False)
    assert 0x1FA not in CarInterface(CP).can_parsers[Bus.cam].message_states

  def test_ccnc_hud(self):
    # The cruise display follows openpilot with openpilot longitudinal, and is the camera's own otherwise
    fingerprint = gen_empty_fingerprint()
    fingerprint[CanBus(None, fingerprint).CAM].update({0x161: 32, 0x162: 32})
    packer = CANPacker(DBC[CAR.KIA_CARNIVAL_2025][Bus.pt])
    stock_161 = {"SETSPEED": 1, "SETSPEED_HUD": 1, "SETSPEED_SPEED": 40, "DISTANCE": 4, "ALERTS_2": 5, "SOUNDS_2": 1}
    stock_162 = {"LEAD": 1, "LEAD_DISTANCE": 30.0, "SPEEDLIMIT": 45}

    def hud(long, enabled=True, available=True, override=False, lead=True, set_speed=55.0):
      CP = CarInterface.get_params(CAR.KIA_CARNIVAL_2025, fingerprint, [], long, False, False)
      assert CP.openpilotLongitudinalControl == long
      CAN = CanBus(CP)
      hud_control = CarControl.HUDControl(leadVisible=lead, leadDistanceBars=3)
      msgs = hyundaicanfd.create_ccnc_hud(packer, CAN, CP, stock_161, stock_162, enabled, enabled, available, override,
                                          set_speed, hud_control, 20.0)
      parser = CANParser(DBC[CP.carFingerprint][Bus.pt], [("CCNC_0x161", 0), ("CCNC_0x162", 0)], CAN.ECAN)
      parser.update([(1, msgs)])
      return parser.vl["CCNC_0x161"], parser.vl["CCNC_0x162"]

    # stock cruise: the camera's cruise display and lead pass through, the break alert is suppressed
    m161, m162 = hud(False)
    assert (m161["SETSPEED"], m161["SETSPEED_SPEED"], m161["DISTANCE"], m161["LFA_ICON"]) == (1, 40, 4, 2)
    assert (m161["ALERTS_2"], m161["SOUNDS_2"]) == (0, 0)
    assert (m162["LEAD"], m162["LEAD_DISTANCE"], m162["SPEEDLIMIT"]) == (1, 30.0, 45)

    # openpilot longitudinal engaged, following a lead at the gap for 3 bars: 1.75 s * 20 m/s + 6 m
    m161, m162 = hud(True)
    assert (m161["SETSPEED"], m161["SETSPEED_HUD"], m161["SETSPEED_SPEED"], m161["DISTANCE"]) == (3, 2, 55, 3)
    assert (m161["DISTANCE_SPACING"], m161["DISTANCE_LEAD"], m161["DISTANCE_CAR"], m161["TARGET"]) == (1, 2, 2, 1)
    assert abs(m161["TARGET_DISTANCE"] - 41.0) < 0.1 and abs(m162["LEAD_DISTANCE"] - 41.0) < 0.1
    assert (m162["LEAD"], m162["SPEEDLIMIT"]) == (2, 45)

    # no lead
    m161, m162 = hud(True, lead=False)
    assert (m161["DISTANCE_LEAD"], m162["LEAD"]) == (0, 0) and abs(m162["LEAD_DISTANCE"] - 204.6) < 0.1

    # gas override
    m161, m162 = hud(True, override=True)
    assert (m161["SETSPEED"], m161["SETSPEED_HUD"], m161["DISTANCE_SPACING"], m161["TARGET"], m162["LEAD"]) == (3, 3, 0, 0, 0)

    # standby, and an unset speed (255 km/h, 158 mph) is blank
    m161, m162 = hud(True, enabled=False)
    assert (m161["SETSPEED"], m161["SETSPEED_HUD"], m161["SETSPEED_SPEED"], m161["DISTANCE_CAR"], m161["LFA_ICON"]) == (1, 1, 55, 1, 0)
    for unset in (158.0, 255.0):
      m161, _ = hud(True, enabled=False, set_speed=unset)
      assert m161["SETSPEED_SPEED"] == 255

    # cruise unavailable
    m161, m162 = hud(True, enabled=False, available=False)
    assert (m161["SETSPEED"], m161["SETSPEED_SPEED"], m161["DISTANCE"], m161["DISTANCE_CAR"], m162["LEAD"]) == (0, 255, 0, 0, 0)

  def test_ccnc_messages(self):
    # the HUD copies mirror the camera's alive counters, the MDPS copy counts on its own
    fingerprint = gen_empty_fingerprint()
    cam = CanBus(None, fingerprint).CAM
    fingerprint[cam].update({0x161: 32, 0x162: 32})
    CP = CarInterface.get_params(CAR.KIA_CARNIVAL_2025, fingerprint, [], False, False, False)
    CAN = CanBus(CP)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    parser_ecan = CANParser(DBC[CP.carFingerprint][Bus.pt], [("CCNC_0x161", 0), ("CCNC_0x162", 0)], CAN.ECAN)
    parser_cam = CANParser(DBC[CP.carFingerprint][Bus.pt], [("MDPS", 0)], CAN.CAM)

    mdps_in = {"COUNTER": 42, "MDPS_LkaToiActvSta": 1, "MDPS_LkaToiUnblSta": 0, "MDPS_StrTqSnsrVal": 120}
    msg_161_in = {"COUNTER": 7, "SETSPEED_SPEED": 45, "ALERTS_2": 5, "SOUNDS_2": 2, "DAW_ICON": 1}
    msg_162_in = {"COUNTER": 9, "SPEEDLIMIT": 40, "COUNTRY": 7}

    mdps_counters, c161_counters, c162_counters = [], [], []
    for step, (lat_active, in_cnt) in enumerate(((True, 7), (True, 7), (False, 9))):
      mdps_in["COUNTER"] = in_cnt
      msg_161_in["COUNTER"] = in_cnt
      msg_162_in["COUNTER"] = in_cnt

      mdps_msg = hyundaicanfd.create_ccnc_mdps(packer, CAN, mdps_in)
      parser_cam.update([(step + 1, [mdps_msg])])
      mdps_out = parser_cam.vl["MDPS"]
      assert mdps_msg[2] == CAN.CAM
      assert mdps_out["MDPS_LkaToiActvSta"] == 0
      assert mdps_out["MDPS_LkaToiUnblSta"] == 1
      assert mdps_out["MDPS_StrTqSnsrVal"] == 120
      mdps_counters.append(int(mdps_out["COUNTER"]))

      hud_msgs = hyundaicanfd.create_ccnc_hud(packer, CAN, CP, msg_161_in, msg_162_in, lat_active, lat_active, True, False,
                                              0.0, CarControl.HUDControl(), 0.0)
      parser_ecan.update([(step + 1, hud_msgs)])
      out_161 = parser_ecan.vl["CCNC_0x161"]
      out_162 = parser_ecan.vl["CCNC_0x162"]
      assert [m[2] for m in hud_msgs] == [CAN.ECAN, CAN.ECAN]
      assert out_161["LKA_ICON"] == (4 if lat_active else 3)
      assert out_161["LFA_ICON"] == (2 if lat_active else 0)
      assert out_161["LANELINE_LEFT"] == (6 if lat_active else 0)
      assert out_161["LANELINE_RIGHT"] == (6 if lat_active else 0)
      assert out_161["CENTERLINE"] == (1 if lat_active else 0)
      assert out_161["DAW_ICON"] == 0
      assert out_161["ALERTS_2"] == 0
      assert out_161["SOUNDS_2"] == 0
      assert out_161["SETSPEED_SPEED"] == 45
      assert out_162["SPEEDLIMIT"] == 40
      assert out_162["COUNTRY"] == 7
      c161_counters.append(int(out_161["COUNTER"]))
      c162_counters.append(int(out_162["COUNTER"]))

    # the MDPS copy counts on its own; the HUD messages must carry the camera's count or the camera faults
    assert mdps_counters == [0, 1, 2]
    assert c161_counters == [7, 7, 9]
    assert c162_counters == [7, 7, 9]

    # Non-DAW alerts on ALERTS_2 are preserved
    msg_161_other = {**msg_161_in, "ALERTS_2": 3, "SOUNDS_2": 1}
    hud_msgs = hyundaicanfd.create_ccnc_hud(packer, CAN, CP, msg_161_other, msg_162_in, True, True, True, False, 0.0,
                                            CarControl.HUDControl(), 0.0)
    parser_ecan.update([(10, hud_msgs)])
    assert parser_ecan.vl["CCNC_0x161"]["ALERTS_2"] == 3
    assert parser_ecan.vl["CCNC_0x161"]["SOUNDS_2"] == 1

  def test_canfd_radar_available(self):
    # The 2025 Carnival's front radar tracks: 32 messages of 24 bytes on bus 1 at 0x3A5-0x3C4, on LFA steering cars
    radar_addrs = range(CANFD_RADAR_START_ADDR, CANFD_RADAR_START_ADDR + RADAR_MSG_COUNT)

    def radar_unavailable(car=CAR.KIA_CARNIVAL_2025, tracks=None, lka_steering=False):
      fingerprint = gen_empty_fingerprint()
      fingerprint[1].update({addr: 24 for addr in radar_addrs} if tracks is None else tracks)
      if lka_steering:
        fingerprint[CanBus(None, fingerprint).CAM][0x110] = 32  # LKAS_ALT
      return CarInterface.get_params(car, fingerprint, [], False, False, False).radarUnavailable

    assert not radar_unavailable()
    assert radar_unavailable(tracks={})
    # every track has to be there, with the length the DBC was decoded for
    assert radar_unavailable(tracks={addr: 24 for addr in radar_addrs[:-1]})
    assert radar_unavailable(tracks={addr: 32 for addr in radar_addrs})
    assert radar_unavailable(tracks={addr: 16 if addr == radar_addrs[5] else 24 for addr in radar_addrs})
    # LKA steering (HDA II) cars have the E-CAN on bus 1
    assert radar_unavailable(lka_steering=True)
    # other CAN FD platforms have no radar DBC
    assert radar_unavailable(car=CAR.KIA_EV6)

    # without the tracks the radar interface publishes nothing from the bus
    fingerprint = gen_empty_fingerprint()
    assert RadarInterface(CarInterface.get_params(CAR.KIA_CARNIVAL_2025, fingerprint, [], False, False, False)).rcp is None

  def test_canfd_radar_tracks(self):
    # Only confirmed tracks the radar classes as moving are published: radard takes any point close ahead as a lead
    # below 4 m/s, and most tracks are parked cars, poles and guard rails or tracks too new to be classified
    radar_addrs = range(CANFD_RADAR_START_ADDR, CANFD_RADAR_START_ADDR + RADAR_MSG_COUNT)
    fingerprint = gen_empty_fingerprint()
    fingerprint[1].update({addr: 24 for addr in radar_addrs})
    CP = CarInterface.get_params(CAR.KIA_CARNIVAL_2025, fingerprint, [], False, False, False)
    packer = CANPacker(DBC[CAR.KIA_CARNIVAL_2025][Bus.radar])
    RI = RadarInterface(CP)
    first, second = radar_addrs[0], radar_addrs[7]
    frame = 0

    def update(*tracks):
      # tracks go in the first and the second slot, all other slots are empty
      nonlocal frame
      frame += 1
      slots = dict(zip((first, second), tracks, strict=False))
      msgs = [packer.make_can_msg(f"RADAR_TRACK_{addr:x}", 1, slots.get(addr, {})) for addr in radar_addrs]
      ret = RI.update([(int(frame * 5e7), msgs)])  # 20 Hz
      assert ret is not None and not ret.errors.canError
      return ret.points

    def track(status=3, motion_class=2, age=40, long_dist=25.5, **kwargs):
      return {"TRACK_STATUS": status, "MOTION_CLASS": motion_class, "AGE": age, "LONG_DIST": long_dist, **kwargs}

    # a confirmed moving track
    pts = update(track(LAT_DIST=-3.2, REL_SPEED=-1.25))
    assert len(pts) == 1
    assert (round(pts[0].dRel, 2), round(pts[0].yRel, 2), round(pts[0].vRel, 2)) == (25.5, -3.2, -1.25)
    lead = pts[0].trackId
    ids = {lead}

    # the same object: its age goes up and stops at 255, it coasts for a few scans, it brakes to a stop
    assert [p.trackId for p in update(track(age=41, long_dist=25.4))] == [lead]
    assert [p.trackId for p in update(track(status=4, age=42, long_dist=25.3, COAST_COUNT=1))] == [lead]
    assert [p.trackId for p in update(track(age=255, long_dist=25.2))] == [lead]
    assert [p.trackId for p in update(track(age=255, long_dist=6.0, REL_SPEED=0.0))] == [lead]

    # not published: stationary, not classified, tentative, the placeholder at the maximum range, empty
    for hidden in (track(motion_class=1), track(motion_class=0), track(motion_class=3),
                   track(status=1), track(status=2), track(status=7), track(status=0, age=0, long_dist=409.55),
                   track(long_dist=0.0), {}):
      assert len(update(hidden)) == 0, hidden
      # and the track gets a new id once it is published again
      pts = update(track(age=255))
      assert len(pts) == 1 and pts[0].trackId not in ids, hidden
      ids.add(pts[0].trackId)

    # the radar reuses the slot for another object: the age restarts, and so does the id
    before = update(track(age=200, long_dist=30.0))[0].trackId
    after = update(track(age=9, long_dist=80.0))
    assert len(after) == 1 and after[0].trackId != before and after[0].trackId not in ids
    assert round(after[0].dRel, 2) == 80.0
    ids.add(after[0].trackId)

    # a car standing at a light is stationary to the radar until it moves off, a parked car next to it stays hidden
    assert len(update(track(motion_class=0, age=3, status=2, long_dist=12.0), track(motion_class=1, long_dist=9.0, LAT_DIST=2.5))) == 0
    assert len(update(track(motion_class=1, age=20, long_dist=12.0), track(motion_class=1, long_dist=9.0, LAT_DIST=2.5))) == 0
    pts = update(track(motion_class=2, age=90, long_dist=14.0, REL_SPEED=3.3), track(motion_class=1, long_dist=9.0, LAT_DIST=2.5))
    assert len(pts) == 1 and round(pts[0].dRel, 2) == 14.0 and pts[0].trackId not in ids
    ids.add(pts[0].trackId)

    # two moving tracks are two points with their own ids
    pts = update(track(age=91, long_dist=14.2, REL_SPEED=3.5), track(long_dist=40.0, LAT_DIST=-3.5))
    assert sorted(round(p.dRel, 2) for p in pts) == [14.2, 40.0]
    assert len({p.trackId for p in pts} | ids) == len(ids) + 1

  def test_lka_steer_acc_cancel(self):
    # LKA steering cars cancel with a copy of the ADAS ECU's SCC_CONTROL, changing only the cancel fields
    fingerprint = gen_empty_fingerprint()
    fingerprint[CanBus(None, fingerprint).CAM] = {0x110: 32}  # LKAS_ALT
    CP = CarInterface.get_params(CAR.KIA_CARNIVAL_2025, fingerprint, [], False, False, False)
    CAN = CanBus(CP)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    parser = CANParser(DBC[CP.carFingerprint][Bus.pt], [("SCC_CONTROL", 0)], CAN.ECAN)

    stock = {"COUNTER": 7, "ACCMode": 1, "VSetDis": 60, "SET_ME_2": 4, "SET_ME_3": 3, "SET_ME_TMP_64": 100,
             "JerkLowerLimit": 5.0, "DISTANCE_SETTING": 3, "MainMode_ACC": 1, "aReqRaw": 1.0, "aReqValue": 1.0}
    stock_frame = packer.make_can_msg("SCC_CONTROL", CAN.ECAN, stock)
    parser.update([(1, [stock_frame])])
    cruise_info = dict(parser.vl["SCC_CONTROL"])

    addr, dat, bus = hyundaicanfd.create_acc_cancel(packer, CP, CAN, cruise_info)
    parser.update([(2, [(addr, dat, bus)])])
    cancel = parser.vl["SCC_CONTROL"]
    assert bus == CAN.ECAN
    for sig, val in cruise_info.items():
      if sig == "ACCMode":
        assert cancel[sig] == 4
      elif sig in ("aReqRaw", "aReqValue"):
        assert cancel[sig] == 0
      elif sig != "CHECKSUM":
        assert cancel[sig] == val, sig

  def test_alternate_limits(self):
    # Alternate lateral control limits, for high torque cars, verify Panda safety mode flag is set
    fingerprint = gen_empty_fingerprint()
    for car_model in CAR:
      CP = CarInterface.get_params(car_model, fingerprint, [], False, False, False)
      assert bool(CP.flags & HyundaiFlags.ALT_LIMITS) == bool(CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.ALT_LIMITS)

  def test_can_features(self):
    for car_model in CAR:
      flags = car_model.config.flags
      # Test no EV/HEV with cluster/TCU gears (should all use ELECT_GEAR)
      if flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
        assert not (flags & (HyundaiFlags.CLUSTER_GEARS | HyundaiFlags.TCU_GEARS))

      # Test CAN FD car not in CAN feature lists
      if flags & HyundaiFlags.CANFD:
        assert not (flags & CAN_FEATURE_FLAGS), "CAN FD car unexpectedly has a CAN feature flag"

  def test_hybrid_ev_flags(self):
    for car_model in CAR:
      flags = car_model.config.flags
      assert not (flags & HyundaiFlags.HYBRID and flags & HyundaiFlags.EV), "Shared cars between hybrid and EV"
      assert not (flags & HyundaiFlags.CANFD and flags & HyundaiFlags.HYBRID), \
        "Hard coding CAN FD cars as hybrid is no longer supported"

  def test_canfd_ecu_whitelist(self):
    # Asserts only expected Ecus can exist in database for CAN-FD cars
    for car_model in CAR:
      if not (car_model.config.flags & HyundaiFlags.CANFD):
        continue
      ecus = {fw[0] for fw in FW_VERSIONS[car_model].keys()}
      ecus_not_in_whitelist = ecus - CANFD_EXPECTED_ECUS
      ecu_strings = ", ".join([f"Ecu.{ecu}" for ecu in ecus_not_in_whitelist])
      assert len(ecus_not_in_whitelist) == 0, \
                       f"{car_model}: Car model has unexpected ECUs: {ecu_strings}"

  def test_blacklisted_parts(self):
    # Asserts no ECUs known to be shared across platforms exist in the database.
    # Tucson having Santa Cruz camera and EPS for example
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        if car_model == CAR.HYUNDAI_SANTA_CRUZ_1ST_GEN:
          raise unittest.SkipTest("Skip checking Santa Cruz for its parts")

        for code, _ in get_platform_codes(ecus[(Ecu.fwdCamera, 0x7c4, None)]):
          if b"-" not in code:
            continue
          part = code.split(b"-")[1]
          assert not part.startswith(b'CW'), "Car has bad part number"

  def test_correct_ecu_response_database(self):
    """
    Assert standard responses for certain ECUs, since they can
    respond to multiple queries with different data
    """
    expected_fw_prefix = HYUNDAI_VERSION_REQUEST_LONG[1:]
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for ecu, fws in ecus.items():
          assert all(fw.startswith(expected_fw_prefix) for fw in fws), \
                          f"FW from unexpected request in database: {(ecu, fws)}"

  @fuzzy_test(max_examples=100)
  def test_platform_codes_fuzzy_fw(self, fuzzy):
    """Ensure function doesn't raise an exception"""
    get_platform_codes(fuzzy.list(fuzzy.binary))

  def test_expected_platform_codes(self):
    # Ensures we don't accidentally add multiple platform codes for a car unless it is intentional
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for ecu, fws in ecus.items():
          if ecu[0] not in PLATFORM_CODE_ECUS:
            continue

          # Third and fourth character are usually EV/hybrid identifiers
          codes = {code.split(b"-")[0][:2] for code, _ in get_platform_codes(fws)}
          if car_model == CAR.HYUNDAI_PALISADE:
            assert codes == {b"LX", b"ON"}, f"Car has unexpected platform codes: {car_model} {codes}"
          elif car_model == CAR.HYUNDAI_KONA_EV and ecu[0] == Ecu.fwdCamera:
            assert codes == {b"OE", b"OS"}, f"Car has unexpected platform codes: {car_model} {codes}"
          else:
            assert len(codes) == 1, f"Car has multiple platform codes: {car_model} {codes}"

  # Tests for platform codes, part numbers, and FW dates which Hyundai will use to fuzzy
  # fingerprint in the absence of full FW matches:
  def test_platform_code_ecus_available(self):
    # TODO: add queries for these non-CAN FD cars to get EPS
    no_eps_platforms = cars_with(HyundaiFlags.CANFD) | {CAR.KIA_SORENTO, CAR.KIA_OPTIMA_G4, CAR.KIA_OPTIMA_G4_FL, CAR.KIA_OPTIMA_H, CAR.KIA_K7_2017,
                                    CAR.KIA_OPTIMA_H_G4_FL, CAR.HYUNDAI_SONATA_LF, CAR.HYUNDAI_TUCSON, CAR.GENESIS_G90, CAR.GENESIS_G80, CAR.HYUNDAI_ELANTRA}

    # Asserts ECU keys essential for fuzzy fingerprinting are available on all platforms
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for platform_code_ecu in PLATFORM_CODE_ECUS:
          if platform_code_ecu in (Ecu.fwdRadar, Ecu.eps) and car_model == CAR.HYUNDAI_GENESIS:
            continue
          if platform_code_ecu == Ecu.eps and car_model in no_eps_platforms:
            continue
          assert platform_code_ecu in [e[0] for e in ecus]

  def test_fw_format(self):
    # Asserts:
    # - every supported ECU FW version returns one platform code
    # - every supported ECU FW version has a part number
    # - expected parsing of ECU FW dates

    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for ecu, fws in ecus.items():
          if ecu[0] not in PLATFORM_CODE_ECUS:
            continue

          codes = set()
          for fw in fws:
            result = get_platform_codes([fw])
            assert 1 == len(result), f"Unable to parse FW: {fw}"
            codes |= result

          if ecu[0] not in DATE_FW_ECUS or car_model in NO_DATES_PLATFORMS:
            assert all(date is None for _, date in codes)
          else:
            assert all(date is not None for _, date in codes)

          if car_model == CAR.HYUNDAI_GENESIS:
            raise unittest.SkipTest("No part numbers for car model")

          # Hyundai places the ECU part number in their FW versions, assert all parsable
          # Some examples of valid formats: b"56310-L0010", b"56310L0010", b"56310/M6300"
          assert all(b"-" in code for code, _ in codes), \
                          f"FW does not have part number: {fw}"

  def test_platform_codes_spot_check(self):
    # Asserts basic platform code parsing behavior for a few cases
    results = get_platform_codes([b"\xf1\x00DH LKAS 1.1 -150210"])
    assert results == {(b"DH", b"150210")}

    # Some cameras and all radars do not have dates
    results = get_platform_codes([b"\xf1\x00AEhe SCC H-CUP      1.01 1.01 96400-G2000         "])
    assert results == {(b"AEhe-G2000", None)}

    results = get_platform_codes([b"\xf1\x00CV1_ RDR -----      1.00 1.01 99110-CV000         "])
    assert results == {(b"CV1-CV000", None)}

    results = get_platform_codes([
      b"\xf1\x00DH LKAS 1.1 -150210",
      b"\xf1\x00AEhe SCC H-CUP      1.01 1.01 96400-G2000         ",
      b"\xf1\x00CV1_ RDR -----      1.00 1.01 99110-CV000         ",
    ])
    assert results == {(b"DH", b"150210"), (b"AEhe-G2000", None), (b"CV1-CV000", None)}

    results = get_platform_codes([
      b"\xf1\x00LX2 MFC  AT USA LHD 1.00 1.07 99211-S8100 220222",
      b"\xf1\x00LX2 MFC  AT USA LHD 1.00 1.08 99211-S8100 211103",
      b"\xf1\x00ON  MFC  AT USA LHD 1.00 1.01 99211-S9100 190405",
      b"\xf1\x00ON  MFC  AT USA LHD 1.00 1.03 99211-S9100 190720",
    ])
    assert results == {(b"LX2-S8100", b"220222"), (b"LX2-S8100", b"211103"),
                               (b"ON-S9100", b"190405"), (b"ON-S9100", b"190720")}

  def test_fuzzy_excluded_platforms(self):
    # Asserts a list of platforms that will not fuzzy fingerprint with platform codes due to them being shared.
    # This list can be shrunk as we combine platforms and detect features
    excluded_platforms = {
      CAR.GENESIS_G70,            # shared platform code, part number, and date
      CAR.GENESIS_G70_2020,
    }
    excluded_platforms |= cars_with(HyundaiFlags.CANFD) - cars_with(HyundaiFlags.EV) - CANFD_FUZZY_WHITELIST  # shared platform codes
    excluded_platforms |= NO_DATES_PLATFORMS  # date codes are required to match

    platforms_with_shared_codes = set()
    for platform, fw_by_addr in FW_VERSIONS.items():
      car_fw = []
      for ecu, fw_versions in fw_by_addr.items():
        ecu_name, addr, sub_addr = ecu
        for fw in fw_versions:
          car_fw.append(CarParams.CarFw(ecu=ecu_name, fwVersion=fw, address=addr,
                                        subAddress=0 if sub_addr is None else sub_addr))

      CP = CarParams(carFw=car_fw)
      matches = match_fw_to_car_fuzzy(build_fw_dict(CP.carFw), CP.carVin, FW_VERSIONS)
      if len(matches) == 1:
        assert list(matches)[0] == platform
      else:
        platforms_with_shared_codes.add(platform)

    assert platforms_with_shared_codes == excluded_platforms
