#!/usr/bin/env python3
from opendbc.testing import parameterized_class
import unittest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.hyundai_common as hyundai_common

# All combinations of radar/camera-SCC and gas/hybrid/EV cars
ALL_GAS_EV_HYBRID_COMBOS = [
  # Radar SCC
  {"GAS_MSG": ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": 0},
  {"GAS_MSG": ("ACCELERATOR", "ACCELERATOR_PEDAL"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.EV_GAS},
  {"GAS_MSG": ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL"), "SCC_BUS": 0, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.HYBRID_GAS},
  # Camera SCC
  {"GAS_MSG": ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.CAMERA_SCC},
  {"GAS_MSG": ("ACCELERATOR", "ACCELERATOR_PEDAL"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC},
  {"GAS_MSG": ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL"), "SCC_BUS": 2, "EXTRA_SAFETY_PARAM": HyundaiSafetyFlags.HYBRID_GAS | HyundaiSafetyFlags.CAMERA_SCC},
]


class TestHyundaiCanfdBase(hyundai_common.HyundaiButtonBase, common.CarSafetyTest, common.DriverTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):

  DBC = "hyundai_canfd_generated"
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiCanfd

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0]]
  STANDSTILL_THRESHOLD = 12  # 0.375 kph
  FWD_BLACKLISTED_ADDRS = {2: [0x50, 0x2a4]}

  MAX_RATE_UP = 2
  MAX_RATE_DOWN = 3
  MAX_TORQUE_LOOKUP = [0], [270]

  MAX_RT_DELTA = 112

  DRIVER_TORQUE_ALLOWANCE = 250
  DRIVER_TORQUE_FACTOR = 2

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 89
  MAX_INVALID_STEERING_FRAMES = 2

  PT_BUS = 0
  SCC_BUS = 2
  STEER_BUS = 0
  STEER_MSG = ""
  GAS_MSG = ("", "")
  BUTTONS_TX_BUS = 1

  def _torque_driver_msg(self, torque):
    values = {"MDPS_StrTqSnsrVal": torque}
    return self.packer.make_can_msg_safety("MDPS", self.PT_BUS, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"StrTqReqVal": torque, "ActToiSta": steer_req}
    return self.packer.make_can_msg_safety(self.STEER_MSG, self.STEER_BUS, values)

  def _speed_msg(self, speed):
    values = {f"WHL_Spd{pos}Val": speed * 0.03125 for pos in ("FL", "FR", "RL", "RR")}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", self.PT_BUS, values)

  def _user_brake_msg(self, brake):
    values = {"DriverBraking": brake}
    return self.packer.make_can_msg_safety("TCS", self.PT_BUS, values)

  def _user_gas_msg(self, gas):
    values = {self.GAS_MSG[1]: gas}
    return self.packer.make_can_msg_safety(self.GAS_MSG[0], self.PT_BUS, values)

  def _pcm_status_msg(self, enable):
    values = {"ACCMode": 1 if enable else 0}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, values)

  def _button_msg(self, buttons, main_button=0, bus=None):
    if bus is None:
      bus = self.PT_BUS
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", bus, values)

  def test_other_gas_msgs_ignored(self):
    # only the configured gas message is checked and parsed. Other gas messages seen first, valid or not
    # (some ICE cars send an invalid all-zero ACCELERATOR_ALT), must not take its RX check
    for msg, addr, sig in (("ACCELERATOR", 0x35, "ACCELERATOR_PEDAL"), ("ACCELERATOR_ALT", 0x105, "ACCELERATOR_PEDAL"),
                           ("ACCELERATOR_BRAKE_ALT", 0x100, "ACCELERATOR_PEDAL_PRESSED")):
      if msg != self.GAS_MSG[0]:
        for other in (self.packer.make_can_msg_safety(msg, self.PT_BUS, {sig: 1}),
                      libsafety_py.make_CANPacket(addr, self.PT_BUS, b"\x00" * 32)):
          with self.subTest(msg=msg):
            self._reset_safety_hooks()
            self.assertTrue(self._rx(other))
            self.assertFalse(self.safety.get_gas_pressed_prev())

            self.assertTrue(self._rx(self._user_gas_msg(1)))
            self.assertTrue(self.safety.get_gas_pressed_prev())

  def test_cruise_engaged_prev(self):
    super().test_cruise_engaged_prev()
    # driver override is engaged
    self._rx(self.packer.make_can_msg_safety("SCC_CONTROL", self.SCC_BUS, {"ACCMode": 2}))
    self.assertTrue(self.safety.get_cruise_engaged_prev())

  def test_ccnc_tx(self):
    # Full-length ccNC TX messages (32/24 B) are allowed only when CANFD_CCNC is active on LFA camera-SCC
    ccnc = (bool(self.SAFETY_PARAM & HyundaiSafetyFlags.CANFD_CCNC) and
            not self.SAFETY_PARAM & HyundaiSafetyFlags.CANFD_LKA_STEER_MSG and
            bool(self.SAFETY_PARAM & HyundaiSafetyFlags.CAMERA_SCC))
    for name, bus in (("CCNC_0x161", 0), ("CCNC_0x162", 0), ("MDPS", 2)):
      for controls_allowed in (True, False):
        with self.subTest(msg=name, controls_allowed=controls_allowed):
          self.safety.set_controls_allowed(controls_allowed)
          self.assertEqual(ccnc, self._tx(self.packer.make_can_msg_safety(name, bus, {})))


class TestHyundaiCanfdLFASteeringBase(TestHyundaiCanfdBase):

  TX_MSGS = [[0x12A, 0], [0x1A0, 1], [0x1CF, 0], [0x1E0, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0)}  # LFA, LFAHDA_CLUSTER
  FWD_BLACKLISTED_ADDRS = {2: [0x12A, 0x1E0]}

  STEER_MSG = "LFA"
  BUTTONS_TX_BUS = 2
  EXTRA_SAFETY_PARAM: int

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ in ("TestHyundaiCanfdLFASteering", "TestHyundaiCanfdLFASteeringAltButtons"):
      raise unittest.SkipTest

  @property
  def SAFETY_PARAM(self):
    return self.EXTRA_SAFETY_PARAM


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteering(TestHyundaiCanfdLFASteeringBase):
  pass


class TestHyundaiCanfdLFASteeringAltButtonsBase(TestHyundaiCanfdLFASteeringBase):

  EXTRA_SAFETY_PARAM: int

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.CANFD_ALT_BUTTONS | self.EXTRA_SAFETY_PARAM

  def _button_msg(self, buttons, main_button=0, bus=1):
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, values)

  def _acc_cancel_msg(self, cancel, accel_raw=0, accel_val=0):
    values = {"ACCMode": 4 if cancel else 0, "aReqRaw": accel_raw, "aReqValue": accel_val}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)

  def test_button_sends(self):
    """
      No button send allowed with alt buttons.
    """
    for enabled in (True, False):
      for btn in range(8):
        self.safety.set_controls_allowed(enabled)
        self.assertFalse(self._tx(self._button_msg(btn)))

  def test_acc_cancel(self):
    # FIXME: the CANFD_ALT_BUTTONS cars are the only ones that use SCC_CONTROL to cancel, why can't we use buttons?
    for enabled in (True, False):
      self.safety.set_controls_allowed(enabled)
      self.assertTrue(self._tx(self._acc_cancel_msg(True)))
      self.assertFalse(self._tx(self._acc_cancel_msg(True, accel_raw=1)))
      self.assertFalse(self._tx(self._acc_cancel_msg(True, accel_val=1)))
      self.assertFalse(self._tx(self._acc_cancel_msg(False)))


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringAltButtons(TestHyundaiCanfdLFASteeringAltButtonsBase):
  pass


# ccNC (e.g. 2026 Kia Carnival without HDA II): camera SCC, alt buttons, and the camera's cluster HUD and MDPS view are replaced
@parameterized_class([c for c in ALL_GAS_EV_HYBRID_COMBOS if c["SCC_BUS"] == 2])
class TestHyundaiCanfdLFASteeringCcnc(TestHyundaiCanfdLFASteeringAltButtonsBase):

  TX_MSGS = [[0x12A, 0], [0x1A0, 0], [0x1CF, 2], [0x1E0, 0], [0x161, 0], [0x162, 0], [0xEA, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0x161, 0x162), 2: (0xEA,)}  # LFA, LFAHDA_CLUSTER, CCNC HUD, MDPS
  FWD_BLACKLISTED_ADDRS = {2: [0x12A, 0x1E0, 0x161, 0x162], 0: [0xEA]}

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiCanfdLFASteeringCcnc":
      raise unittest.SkipTest
    super().setUpClass()

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.CANFD_ALT_BUTTONS | HyundaiSafetyFlags.CANFD_CCNC | self.EXTRA_SAFETY_PARAM

  def test_adrv_0x160_not_allowed(self):
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("ADRV_0x160", 0, {})))


# 2026 Kia Carnival without HDA II: ccNC with the higher CAN FD steering torque limit
@parameterized_class([c for c in ALL_GAS_EV_HYBRID_COMBOS if c["SCC_BUS"] == 2])
class TestHyundaiCanfdLFASteeringCcncAltLimits(TestHyundaiCanfdLFASteeringCcnc):

  MAX_TORQUE_LOOKUP = [0], [384]

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiCanfdLFASteeringCcncAltLimits":
      raise unittest.SkipTest
    super().setUpClass()

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.CANFD_ALT_BUTTONS | HyundaiSafetyFlags.CANFD_CCNC | HyundaiSafetyFlags.CANFD_ALT_LIMITS | self.EXTRA_SAFETY_PARAM


class TestHyundaiCanfdLKASteeringStdButtonsBase(TestHyundaiCanfdBase):
  def test_no_acc_cancel(self):
    # LKA steering cars with CRUISE_BUTTONS cancel with buttons, SCC_CONTROL must not be sent without longitudinal
    if self.SAFETY_PARAM & HyundaiSafetyFlags.LONG:
      raise unittest.SkipTest("SCC_CONTROL is sent with longitudinal")
    for enabled in (True, False):
      self.safety.set_controls_allowed(enabled)
      self.assertFalse(self._tx(self.packer.make_can_msg_safety("SCC_CONTROL", 1, {"ACCMode": 4})))


class TestHyundaiCanfdLKASteeringEV(TestHyundaiCanfdLKASteeringStdButtonsBase):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.EV_GAS

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x50, 0x2a4)}  # LKAS, CAM_0x2A4
  FWD_BLACKLISTED_ADDRS = {2: [0x50, 0x2a4]}

  PT_BUS = 1
  SCC_BUS = 1
  STEER_MSG = "LKAS"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")


# TODO: Handle ICE and HEV configurations once we see cars that use the new messages
class TestHyundaiCanfdLKASteeringAltEV(TestHyundaiCanfdLKASteeringStdButtonsBase):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT

  TX_MSGS = [[0x110, 0], [0x1CF, 1], [0x362, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x110, 0x362)}  # LKAS_ALT, CAM_0x362
  FWD_BLACKLISTED_ADDRS = {2: [0x110, 0x362]}

  PT_BUS = 1
  SCC_BUS = 1
  STEER_MSG = "LKAS_ALT"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")


GAS_COMBOS = [
  {"GAS_MSG": ("ACCELERATOR_BRAKE_ALT", "ACCELERATOR_PEDAL_PRESSED"), "GAS_SAFETY_PARAM": 0},
  {"GAS_MSG": ("ACCELERATOR", "ACCELERATOR_PEDAL"), "GAS_SAFETY_PARAM": HyundaiSafetyFlags.EV_GAS},
  {"GAS_MSG": ("ACCELERATOR_ALT", "ACCELERATOR_PEDAL"), "GAS_SAFETY_PARAM": HyundaiSafetyFlags.HYBRID_GAS},
]

LKA_STEER_MSG_COMBOS = [
  # LKAS, CAM_0x2A4
  {"STEER_MSG": "LKAS", "LKA_SAFETY_PARAM": 0, "TX_MSGS": [[0x50, 0], [0x2A4, 0], [0x1A0, 1]],
   "RELAY_MALFUNCTION_ADDRS": {0: (0x50, 0x2A4)}, "FWD_BLACKLISTED_ADDRS": {2: [0x50, 0x2A4]}},
  # LKAS_ALT, CAM_0x362
  {"STEER_MSG": "LKAS_ALT", "LKA_SAFETY_PARAM": HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT, "TX_MSGS": [[0x110, 0], [0x362, 0], [0x1A0, 1]],
   "RELAY_MALFUNCTION_ADDRS": {0: (0x110, 0x362)}, "FWD_BLACKLISTED_ADDRS": {2: [0x110, 0x362]}},
]

LKA_STEER_ALT_BUTTONS_COMBOS = [{**gas, **lka} for gas in GAS_COMBOS for lka in LKA_STEER_MSG_COMBOS]


# LKA steering cars that only have the alt buttons message, such as the 2025 Kia Carnival with HDA II
@parameterized_class(LKA_STEER_ALT_BUTTONS_COMBOS)
class TestHyundaiCanfdLKASteeringAltButtons(TestHyundaiCanfdBase):

  PT_BUS = 1
  SCC_BUS = 1

  GAS_SAFETY_PARAM: int
  LKA_SAFETY_PARAM: int

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLKASteeringAltButtons":
      raise unittest.SkipTest

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.CANFD_ALT_BUTTONS | self.LKA_SAFETY_PARAM | self.GAS_SAFETY_PARAM

  def _button_msg(self, buttons, main_button=0, bus=None):
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, values)

  def _acc_cancel_msg(self, cancel, accel_raw=0, accel_val=0):
    values = {"ACCMode": 4 if cancel else 0, "aReqRaw": accel_raw, "aReqValue": accel_val}
    return self.packer.make_can_msg_safety("SCC_CONTROL", self.PT_BUS, values)

  def test_button_sends(self):
    """
      No button send allowed with alt buttons (neither CRUISE_BUTTONS_ALT nor CRUISE_BUTTONS).
    """
    for enabled in (True, False):
      for btn in range(8):
        self.safety.set_controls_allowed(enabled)
        self.safety.set_cruise_engaged_prev(enabled)
        self.assertFalse(self._tx(self._button_msg(btn)))
        self.assertFalse(self._tx(TestHyundaiCanfdBase._button_msg(self, btn, bus=self.PT_BUS)))

  def test_std_buttons_not_used_for_engagement(self):
    # 0x1cf must not count as a button press when the car is configured for alt buttons
    self._rx(self._pcm_status_msg(False))
    self._rx(TestHyundaiCanfdBase._button_msg(self, hyundai_common.Buttons.SET, bus=self.PT_BUS))
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_acc_cancel(self):
    for enabled in (True, False):
      self.safety.set_controls_allowed(enabled)
      self.assertTrue(self._tx(self._acc_cancel_msg(True)))
      self.assertFalse(self._tx(self._acc_cancel_msg(True, accel_raw=1)))
      self.assertFalse(self._tx(self._acc_cancel_msg(True, accel_val=1)))
      self.assertFalse(self._tx(self._acc_cancel_msg(False)))


# 2025 Kia Carnival HDA II: LKA steering with alt buttons and the higher CAN FD steering torque limit
@parameterized_class(LKA_STEER_ALT_BUTTONS_COMBOS)
class TestHyundaiCanfdLKASteeringAltButtonsAltLimits(TestHyundaiCanfdLKASteeringAltButtons):

  MAX_TORQUE_LOOKUP = [0], [384]

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiCanfdLKASteeringAltButtonsAltLimits":
      raise unittest.SkipTest
    super().setUpClass()

  @property
  def SAFETY_PARAM(self):
    return (HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.CANFD_ALT_BUTTONS |
            HyundaiSafetyFlags.CANFD_ALT_LIMITS | self.LKA_SAFETY_PARAM | self.GAS_SAFETY_PARAM)


class TestHyundaiCanfdLKASteeringLongEV(hyundai_common.HyundaiLongitudinalBase, TestHyundaiCanfdLKASteeringEV):

  SAFETY_PARAM = HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.EV_GAS

  TX_MSGS = [[0x50, 0], [0x1CF, 1], [0x2A4, 0], [0x51, 0], [0x730, 1], [0x12a, 1], [0x160, 1],
             [0x1e0, 1], [0x1a0, 1], [0x1ea, 1], [0x200, 1], [0x345, 1], [0x1da, 1]]

  RELAY_MALFUNCTION_ADDRS = {0: (0x50, 0x2a4), 1: (0x1a0,)}  # LKAS, CAM_0x2A4, SCC_CONTROL

  DISABLED_ECU_UDS_MSG = (0x730, 1)

  STEER_MSG = "LFA"
  GAS_MSG = ("ACCELERATOR", "ACCELERATOR_PEDAL")
  STEER_BUS = 1

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
    }
    return self.packer.make_can_msg_safety("SCC_CONTROL", 1, values)

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))


@parameterized_class(GAS_COMBOS)
class TestHyundaiCanfdLKASteeringLongAltButtons(TestHyundaiCanfdLKASteeringLongEV):

  GAS_SAFETY_PARAM: int

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLKASteeringLongAltButtons":
      raise unittest.SkipTest

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CANFD_ALT_BUTTONS | self.GAS_SAFETY_PARAM

  def _button_msg(self, buttons, main_button=0, bus=None):
    values = {
      "CRUISE_BUTTONS": buttons,
      "ADAPTIVE_CRUISE_MAIN_BTN": main_button,
    }
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", self.PT_BUS, values)


# Tests longitudinal for ICE, hybrid, EV cars with LFA steering
class TestHyundaiCanfdLFASteeringLongBase(hyundai_common.HyundaiLongitudinalBase, TestHyundaiCanfdLFASteeringBase):

  FWD_BLACKLISTED_ADDRS = {2: [0x12a, 0x1e0, 0x1a0, 0x160]}

  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0x1a0, 0x160)}  # LFA, LFAHDA_CLUSTER, SCC_CONTROL, ADRV_0x160

  DISABLED_ECU_UDS_MSG = (0x7D0, 0)

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.LONG | self.EXTRA_SAFETY_PARAM

  def _accel_msg(self, accel, aeb_req=False, aeb_decel=0, accel_value=None):
    values = {
      "aReqRaw": accel,
      "aReqValue": accel if accel_value is None else accel_value,
    }
    return self.packer.make_can_msg_safety("SCC_CONTROL", 0, values)

  def test_accel_signals_checked_independently(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0, accel_value=0)))
    self.assertFalse(self._tx(self._accel_msg(0, accel_value=5.0)))
    self.assertFalse(self._tx(self._accel_msg(5.0, accel_value=0)))

  def test_tester_present_allowed(self, ecu_disable: bool = True):
    super().test_tester_present_allowed(ecu_disable=not self.EXTRA_SAFETY_PARAM & HyundaiSafetyFlags.CAMERA_SCC)


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringLong(TestHyundaiCanfdLFASteeringLongBase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringLong":
      raise unittest.SkipTest


@parameterized_class(ALL_GAS_EV_HYBRID_COMBOS)
class TestHyundaiCanfdLFASteeringLongAltButtons(TestHyundaiCanfdLFASteeringLongBase, TestHyundaiCanfdLFASteeringAltButtonsBase):
  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    if cls.__name__ == "TestHyundaiCanfdLFASteeringLongAltButtons":
      raise unittest.SkipTest

  @property
  def SAFETY_PARAM(self):
    return HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CANFD_ALT_BUTTONS | self.EXTRA_SAFETY_PARAM

  def test_acc_cancel(self):
    # Alt buttons does not use SCC_CONTROL to cancel if longitudinal
    pass


# ccNC with openpilot longitudinal (2026 Kia Carnival without HDA II): openpilot drives the camera's cruise HUD, and the camera
# keeps sending ADRV_0x160
@parameterized_class([c for c in ALL_GAS_EV_HYBRID_COMBOS if c["SCC_BUS"] == 2])
class TestHyundaiCanfdLFASteeringCcncLong(TestHyundaiCanfdLFASteeringLongBase, TestHyundaiCanfdLFASteeringAltButtonsBase):

  TX_MSGS = [[0x12A, 0], [0x1A0, 0], [0x1CF, 2], [0x1E0, 0], [0x161, 0], [0x162, 0], [0xEA, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12A, 0x1E0, 0x1A0, 0x161, 0x162), 2: (0xEA,)}
  FWD_BLACKLISTED_ADDRS = {2: [0x12A, 0x1E0, 0x1A0, 0x161, 0x162], 0: [0xEA]}
  MAX_TORQUE_LOOKUP = [0], [384]

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestHyundaiCanfdLFASteeringCcncLong":
      raise unittest.SkipTest
    super().setUpClass()

  @property
  def SAFETY_PARAM(self):
    return (HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CANFD_ALT_BUTTONS | HyundaiSafetyFlags.CANFD_CCNC |
            HyundaiSafetyFlags.CANFD_ALT_LIMITS | self.EXTRA_SAFETY_PARAM)

  def test_acc_cancel(self):
    # Alt buttons does not use SCC_CONTROL to cancel if longitudinal
    pass

  def test_adrv_0x160_not_sent(self):
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self.packer.make_can_msg_safety("ADRV_0x160", 0, {})))

if __name__ == "__main__":
  unittest.main()
