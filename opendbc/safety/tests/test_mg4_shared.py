#!/usr/bin/env python3
"""MG4 EV (CAN FD, angle steering) on opendbc's shared safety test suites (TuxPilot, test-only).

test_mg4.py (from the port) has plain unittest cases. These classes run the same safety code through the shared suites
(CarSafetyTest, AngleSteeringSafetyTest, LongitudinalAccelSafetyTest), for both configs: stock ACC and openpilot
longitudinal. Expected failures and skips that come from the safety code are marked "TuxPilot sync finding" and are
explained in TUXPILOT_MG4_TESTS.md.
"""
import itertools
import math
import random
import unittest

import numpy as np

from opendbc.car.mg.mgcan import mg4_crc
from opendbc.car.mg.values import CarControllerParams
from opendbc.car.structs import CarParams
from opendbc.can.packer import set_value
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py

MG_PARAM_CANFD = 1
MG_PARAM_LONGITUDINAL = 2

STEER_ANGLE = 0xAB
GAS_PEDAL = 0x46
ESP_SPEED = 0x13E
LKA_CMD = 0x89
ACC_CMD = 0x16E
ACC_STATE = 0x1DA
CRUISE_BUTTONS = 0x1E1

# AccAccelReq: byte 7, 0.0386 m/s2 per count, offset -7.0136. The safety decodes it in mm/s2 with C integer division
ACCEL_FACTOR, ACCEL_OFFSET = 0.0386, -7.0136
TORQUE_FLOOR, TORQUE_MAX = CarControllerParams.MG4_TORQUE_FLOOR, CarControllerParams.MG4_TORQUE_MAX
AUTHORITY = CarControllerParams.MG4_STEER_AUTHORITY


def accel_to_byte(accel: float) -> int:
  # rounded toward zero, so the value on CAN is never beyond the request (the shared suite tests 0.05 m/s2 steps)
  raw = (accel - ACCEL_OFFSET) / ACCEL_FACTOR
  return math.floor(raw) if accel >= 0 else math.ceil(raw)


def byte_to_accel_mm(accel_byte: int) -> int:
  return math.trunc((accel_byte * 386 - 70136) / 10)  # C integer division truncates toward zero


class TestMG4SharedSafetyBase(common.CarSafetyTest, common.AngleSteeringSafetyTest, common.LongitudinalAccelSafetyTest):
  DBC = "mg4"
  SAFETY_MODEL = CarParams.SafetyModel.mg
  SAFETY_PARAM = MG_PARAM_CANFD

  # ESP_SPEED VehSpdAvg raw > 6 (1/64 km/h) is moving
  STANDSTILL_THRESHOLD = 6 / 64 / 3.6
  # GAS_PEDAL GasPdlPos raw > 12 (> 4.7 %) is pressed
  GAS_PRESSED_THRESHOLD = 12 * 0.392157

  STEER_ANGLE_MAX = 90
  # mg.h clamps the commanded angle to +-90 deg even while steering (S1), so the rate checks stay inside it
  STEER_ANGLE_TEST_MAX = 85
  DEG_TO_CAN = 16
  ANGLE_RATE_BP = [0., 5., 25.]
  ANGLE_RATE_UP = [2.5, 1.5, 0.4]
  ANGLE_RATE_DOWN = [5.0, 2.0, 0.8]

  MAX_ACCEL = 1.5   # mg.h MG4_LONG_LIMITS (L4); the car asks for at most CarControllerParams.MG4_ACCEL_MAX
  MIN_ACCEL = -3.5

  lka_counter = 0

  # *** messages ***

  def _angle_cmd_msg(self, angle: float, enabled: bool, increment_timer: bool = True, authority: tuple[int, int] | None = None,
                     lka_sts: int | None = None, counter: int | None = None):
    left, right = authority if authority is not None else ((AUTHORITY, -AUTHORITY) if enabled else (0, 0))
    if counter is None:
      counter = self.__class__.lka_counter % 15
      self.__class__.lka_counter += 1
    values = {
      "PDU_HEADER_0": 0x02090708,
      "ROLLING_COUNTER": counter,
      "LKACmdSts": lka_sts if lka_sts is not None else (4 if enabled else 0),
      "LKACmd": angle,
      "SET_ME_X801FFFFF": 0x801FFFFF,
      "PDU_HEADER_1": 0x02091108,
      "LKAReqToqA": left,
      "LKAReqToqB": right,
    }
    return self.packer.make_can_msg_safety("LKA_CMD", 0, values)

  def _angle_meas_msg(self, angle: float):
    return self.packer.make_can_msg_safety("STEER_ANGLE", 0, {"StrgWhlAng": angle})

  def _speed_msg(self, speed):
    return self.packer.make_can_msg_safety("ESP_SPEED", 0, {"VehSpdAvg": speed * 3.6})

  def _speed_msg_2(self, speed):
    return None  # one speed source

  def _user_brake_msg(self, brake):
    return self.packer.make_can_msg_safety("GAS_PEDAL", 0, {"BrkPdlSw": brake})

  def _user_gas_msg(self, gas):
    return self.packer.make_can_msg_safety("GAS_PEDAL", 0, {"GasPdlPos": gas})

  def _acc_state_msg(self, acc_sts=0, warn=1, bus=2, raw: bytes | None = None):
    if raw is not None:
      return libsafety_py.make_CANPacket(ACC_STATE, bus, raw)
    return self.packer.make_can_msg_safety("ACC_STATE", bus, {"AccSts": acc_sts, "HandsOnWarnLvl": warn})

  def _pcm_status_msg(self, enable):
    return self._acc_state_msg(acc_sts=1 if enable else 0)

  def _acc_cmd_msg(self, mode=4, accel_byte=182, decel_req=False, torque_act=True, torque_byte=164, bus=0, raw: bytes | None = None):
    # raw values; the packer fills both PDU CRCs (CHECKSUM at byte 4, CHECKSUM_TORQUE at byte 40)
    values = {}
    if raw is not None:
      values = {f"Raw{i:02d}": int.from_bytes(raw[4 * i:4 * i + 4], "big") for i in range(12)}
    values |= {
      "AccCmdMode": mode,
      "AccDecelReq": decel_req,
      "AccAccelReq": accel_byte * ACCEL_FACTOR + ACCEL_OFFSET,
      "AccTorqueAct": torque_act,
      "AccTorqueReq": torque_byte,
    }
    return self.packer.make_can_msg_safety("ACC_CMD", bus, values)

  def _accel_msg(self, accel: float):
    # torque regime for >= 0, decel regime below: both are what the car controller sends
    accel_byte = accel_to_byte(accel)
    if accel >= 0:
      return self._acc_cmd_msg(accel_byte=accel_byte, torque_act=True, torque_byte=164)
    return self._acc_cmd_msg(accel_byte=accel_byte, decel_req=True, torque_act=False, torque_byte=TORQUE_FLOOR)

  def _button_msg(self, bus=0, counter=0, **buttons):
    values = {"PDU_HEADER": 0x11000008, "ROLLING_COUNTER": counter, "SET_ME_X8000FFFF": 0x8000FFFF, **buttons}
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", bus, values)

  @staticmethod
  def _data(msg) -> bytearray:
    return bytearray(msg[0].data[0:common.DLC_TO_LEN[msg[0].data_len_code]])

  @staticmethod
  def _with_crc(msg, *crc_bytes):
    dat = TestMG4SharedSafetyBase._data(msg)
    for b in crc_bytes:
      dat[b] = mg4_crc(dat, b)
    return libsafety_py.make_CANPacket(msg[0].addr, msg[0].bus, bytes(dat))

  @staticmethod
  def _flip(msg, byte, mask):
    dat = TestMG4SharedSafetyBase._data(msg)
    dat[byte] ^= mask
    return libsafety_py.make_CANPacket(msg[0].addr, msg[0].bus, bytes(dat))

  # *** MG4 specific: steering (S1) ***

  def test_angle_cmd_max(self):
    # +-90 deg even when reached within the rate limits
    max_can = self.STEER_ANGLE_MAX * self.DEG_TO_CAN
    self.safety.set_controls_allowed(True)
    for sign in (-1, 1):
      for target, allowed in ((max_can, True), (max_can + 1, False)):
        self._reset_angle_measurement(sign * self.STEER_ANGLE_MAX)
        self.safety.set_desired_angle_last(sign * (target - 1))
        self.assertEqual(allowed, self._tx(self._angle_cmd_msg(sign * target / self.DEG_TO_CAN, True)), (sign, target))

  def test_lka_cmd_sts(self):
    # LKACmdSts: 0 off or 4 active
    self.safety.set_controls_allowed(True)
    for lka_sts in range(16):
      self.assertEqual(lka_sts in (0, 4), self._tx(self._angle_cmd_msg(0, lka_sts == 4, lka_sts=lka_sts)), lka_sts)

  def test_lka_torque_limit(self):
    # LKAReqToqA (left) 0..200, LKAReqToqB (right) -200..0 while active, both 0 while not
    self.safety.set_controls_allowed(True)
    for enabled in (True, False):
      for left in (-AUTHORITY - 1, -1, 0, 1, AUTHORITY - 1, AUTHORITY, AUTHORITY + 1, 1023):
        for right in (-1024, -AUTHORITY - 1, -AUTHORITY, -AUTHORITY + 1, -1, 0, 1, AUTHORITY + 1):
          should_tx = (0 <= left <= AUTHORITY and -AUTHORITY <= right <= 0) if enabled else (left == 0 and right == 0)
          self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(0, enabled, authority=(left, right))), (enabled, left, right))

  def test_lka_cmd_counter(self):
    self.safety.set_controls_allowed(True)
    for counter in range(16):
      self.assertEqual(counter < 15, self._tx(self._angle_cmd_msg(0, True, counter=counter)), counter)

  def test_lka_cmd_crc(self):
    # PDU 0 CRC (byte 4) over bytes 5-11, every bit
    self.safety.set_controls_allowed(True)
    for byte in range(4, 12):
      for bit in range(8):
        self.assertFalse(self._tx(self._flip(self._angle_cmd_msg(0, True), byte, 1 << bit)), (byte, bit))

  def test_lka_cmd_fixed_fields(self):
    # PDU headers 02 09 07 08 / 02 09 11 08, bytes 8-11 80 1F FF FF, byte 18 bits 0-1 and bytes 19-23 zero
    self.safety.set_controls_allowed(True)
    fixed = [(byte, 0xFF) for byte in (*range(4), *range(8, 16), *range(19, 24))] + [(18, 0x03)]
    for byte, mask in fixed:
      for bit in range(8):
        if mask & (1 << bit):
          msg = self._flip(self._angle_cmd_msg(0, True), byte, 1 << bit)
          self.assertFalse(self._tx(self._with_crc(msg, 4)), (byte, bit))
    # and the unmodified frame still passes
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

  # *** MG4 specific: forwarding of the radar's ACC_STATE (L11), both configs ***

  def test_acc_state_tx(self):
    # only the radar's last ACC_STATE, with the hands-on warning (byte 29 bits 4-5) set to 1, whatever controls_allowed
    for controls_allowed in (True, False):
      self._reset_safety_hooks()
      self.safety.set_controls_allowed(controls_allowed)
      self.assertFalse(self._tx(self._acc_state_msg(warn=1, bus=0)))   # nothing received yet
      rand = random.Random(controls_allowed).randbytes(48)
      for warn in range(4):
        radar = bytearray(rand)
        radar[29] = (radar[29] & 0xCF) | (warn << 4)
        self.assertTrue(self._rx(self._acc_state_msg(raw=bytes(radar))))
        self.safety.set_controls_allowed(controls_allowed)  # in stock mode the random AccSts may have engaged
        for tx_warn in range(4):
          sent = bytearray(radar)
          sent[29] = (sent[29] & 0xCF) | (tx_warn << 4)
          self.assertEqual(tx_warn == 1, self._tx(self._acc_state_msg(raw=bytes(sent), bus=0)), (warn, tx_warn))

      good = bytearray(radar)
      good[29] = (good[29] & 0xCF) | 0x10
      for byte, bit in itertools.product(range(48), range(8)):
        if byte == 29 and bit in (4, 5):
          continue
        sent = bytearray(good)
        sent[byte] ^= 1 << bit
        self.assertFalse(self._tx(self._acc_state_msg(raw=bytes(sent), bus=0)), (byte, bit))
      self.assertTrue(self._tx(self._acc_state_msg(raw=bytes(good), bus=0)))

  def test_acc_state_tx_follows_last_frame(self):
    first = self.packer.make_can_msg("ACC_STATE", 2, {"AccSts": 1, "HandsOnWarnLvl": 1})[1]
    second = self.packer.make_can_msg("ACC_STATE", 2, {"AccSts": 2, "HandsOnWarnLvl": 1})[1]
    self._rx(self._acc_state_msg(raw=first))
    self._rx(self._acc_state_msg(raw=second))
    self.assertFalse(self._tx(self._acc_state_msg(raw=first, bus=0)))
    self.assertTrue(self._tx(self._acc_state_msg(raw=second, bus=0)))


class TestMG4SharedStockSafety(TestMG4SharedSafetyBase):
  TX_MSGS = [[LKA_CMD, 0], [ACC_STATE, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (LKA_CMD, ACC_STATE)}
  FWD_BLACKLISTED_ADDRS = {2: [LKA_CMD, ACC_STATE]}

  LONGITUDINAL = False

  def test_acc_state_engagement(self):
    # E2: ACC_STATE.AccSts 1..4 engages, 0 and 5..7 disengage
    for acc_sts in range(8):
      self._rx(self._acc_state_msg(acc_sts=0))
      self._rx(self._acc_state_msg(acc_sts=acc_sts))
      self.assertEqual(1 <= acc_sts <= 4, self.safety.get_controls_allowed(), acc_sts)

  def test_acc_state_reads_only_acc_sts(self):
    # every other bit of ACC_STATE leaves the engagement alone
    for byte, bit in itertools.product(range(48), range(8)):
      if byte == 17 and bit >= 5:
        continue
      dat = bytearray(48)
      dat[byte] |= 1 << bit
      self._reset_safety_hooks()
      self._rx(self._acc_state_msg(raw=bytes(dat)))
      self.assertFalse(self.safety.get_controls_allowed(), (byte, bit))

  def test_radar_acc_cmd_forwarded(self):
    # without openpilot longitudinal the radar's ACC_CMD always reaches the car, whatever it requests
    for mode, decel_req, accel_byte in ((2, False, 180), (4, True, 100), (8, True, 91), (14, False, 182)):
      self._rx(self._acc_cmd_msg(mode=mode, decel_req=decel_req, accel_byte=accel_byte, bus=2))
      self.assertEqual(0, self.safety.safety_fwd_hook(2, ACC_CMD))

  def test_no_longitudinal_msgs(self):
    # ACC_CMD and CRUISE_BUTTONS at their real lengths, even the radar's own frame
    radar = self._acc_cmd_msg(mode=2, accel_byte=180, torque_act=False, torque_byte=TORQUE_FLOOR, bus=2)
    self._rx(radar)
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(ACC_CMD, 0, bytes(self._data(radar)))))
      self.assertFalse(self._tx(self._acc_cmd_msg()))
      self.assertFalse(self._tx(self._button_msg(bus=2)))

  def test_buttons_do_not_engage(self):
    for button in ("BtnSet", "BtnUp"):
      self._rx(self._button_msg(**{button: 1}))
      self._rx(self._button_msg())
      self.assertFalse(self.safety.get_controls_allowed(), button)


class TestMG4SharedLongitudinalSafety(TestMG4SharedSafetyBase):
  SAFETY_PARAM = MG_PARAM_CANFD | MG_PARAM_LONGITUDINAL

  TX_MSGS = [[LKA_CMD, 0], [ACC_STATE, 0], [ACC_CMD, 0], [CRUISE_BUTTONS, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (LKA_CMD, ACC_STATE, ACC_CMD), 2: (CRUISE_BUTTONS,)}
  # L3: the radar's ACC_CMD is never forwarded, openpilot sends it (its own or the radar's copied through)
  FWD_BLACKLISTED_ADDRS = {0: [CRUISE_BUTTONS], 2: [LKA_CMD, ACC_STATE, ACC_CMD]}

  # *** shared-suite results that differ from the safety code ***

  @unittest.expectedFailure
  def test_accel_actuation_limits(self):
    """TuxPilot sync finding: MG4 has no "inactive" ACC_CMD. The shared suite expects an accel of exactly 0 to pass
    without controls_allowed; mg.h allows nothing synthesised without controls (only the radar's own frame), and
    AccAccelReq can't encode 0 anyway (-0.027 or +0.011 m/s2). test_accel_limits_engaged checks the limits instead."""
    super().test_accel_actuation_limits()

  @unittest.expectedFailure
  def test_rx_checksum(self):
    """TuxPilot sync finding: the RX check of the radar's ACC_CMD checks the CRC of PDU 0 (byte 4) only, not the
    torque PDU's (CHECKSUM_TORQUE, byte 40, over bytes 41-47). test_rx_checksum_pdu0 runs the rest."""
    super().test_rx_checksum()

  def test_rx_checksum_pdu0(self):
    # the shared test_rx_checksum, with ACC_CMD's CHECKSUM_TORQUE left out
    for i, m, _ in self._rx_check_builders():
      if m.ignore_checksum:
        continue
      sigs = self.packer.dbc.addr_to_msg[m.addr].sigs.values()
      checksums = [(sig, sig.calc_checksum) for sig in sigs if sig.calc_checksum]
      checked = [(sig, calc) for sig, calc in checksums if sig.name == "CHECKSUM"]
      self.assertTrue(checked, f"{m.addr=:#x}")
      rand = random.Random(m.addr).randbytes(m.len)
      for dat in (bytearray(rand), bytearray(b ^ 0xFF for b in rand)):
        for sig, calc in checksums:
          set_value(dat, sig, calc(m.addr, sig, dat))
        for byte in range(m.len):
          for bit in range(8):
            err_msg = f"{m.addr=:#x} {m.bus=} {byte=} {bit=}"
            flipped = bytearray(dat)
            flipped[byte] ^= 1 << bit
            valid = all(calc(m.addr, sig, bytearray(flipped)) == sig.get_raw_value(flipped) for sig, calc in checked)
            msg = libsafety_py.make_CANPacket(m.addr, m.bus, bytes(flipped))
            self._reset_safety_hooks()
            if valid:
              self._rx(msg)
            else:
              self.assertTrue(self._rx_invalid(msg, err_msg), err_msg)
            self.assertEqual(valid, self.safety.safety_a.state.rx_status[i].valid_checksum, err_msg)

  # openpilot longitudinal engages on the buttons, the cruise state is not read
  def test_enable_control_allowed_from_cruise(self):
    self.skipTest("op-long engages on CRUISE_BUTTONS, see test_set_button / test_up_button")

  def test_disable_control_allowed_from_cruise(self):
    self.skipTest("op-long engages on CRUISE_BUTTONS, see test_cruise_state_ignored")

  def test_cruise_engaged_prev(self):
    self.skipTest("op-long engages on CRUISE_BUTTONS, see test_cruise_state_ignored")

  def test_cruise_state_ignored(self):
    for controls_allowed in (True, False):
      for acc_sts in range(8):
        self.safety.set_controls_allowed(controls_allowed)
        self._rx(self._acc_state_msg(acc_sts=acc_sts))
        self.assertEqual(controls_allowed, self.safety.get_controls_allowed(), (controls_allowed, acc_sts))
        self.assertFalse(self.safety.get_cruise_engaged_prev())

  # *** engagement on the buttons (E1) ***

  def test_set_button(self):
    # the SET release toggles
    for controls_allowed in (True, False):
      self._rx(self._button_msg())
      self.safety.set_controls_allowed(controls_allowed)
      self._rx(self._button_msg(BtnSet=1))
      self.assertEqual(controls_allowed, self.safety.get_controls_allowed())
      self._rx(self._button_msg(BtnSet=1))
      self.assertEqual(controls_allowed, self.safety.get_controls_allowed())
      self._rx(self._button_msg())
      self.assertEqual(not controls_allowed, self.safety.get_controls_allowed())
      self._rx(self._button_msg())
      self.assertEqual(not controls_allowed, self.safety.get_controls_allowed())

  def test_up_button(self):
    # the "up" release engages, never disengages
    for controls_allowed in (True, False):
      self._rx(self._button_msg())
      self.safety.set_controls_allowed(controls_allowed)
      self._rx(self._button_msg(BtnUp=1))
      self.assertEqual(controls_allowed, self.safety.get_controls_allowed())
      self._rx(self._button_msg())
      self.assertTrue(self.safety.get_controls_allowed())
      self._rx(self._button_msg())
      self.assertTrue(self.safety.get_controls_allowed())

  def test_set_and_up_released_together(self):
    # E1: both released in the same frame is a SET release only (the old mg_canfd.h toggled, then engaged)
    for controls_allowed in (True, False):
      self._rx(self._button_msg())
      self.safety.set_controls_allowed(controls_allowed)
      self._rx(self._button_msg(BtnSet=1, BtnUp=1))
      self._rx(self._button_msg())
      self.assertEqual(not controls_allowed, self.safety.get_controls_allowed())

  def test_other_buttons(self):
    for button in ("BtnDown", "BtnClick", "BtnGapLeft", "BtnGapRight"):
      for controls_allowed in (True, False):
        self._rx(self._button_msg())
        self.safety.set_controls_allowed(controls_allowed)
        self._rx(self._button_msg(**{button: 1}))
        self._rx(self._button_msg())
        self.assertEqual(controls_allowed, self.safety.get_controls_allowed(), button)

  def test_buttons_wrong_bus(self):
    self._rx(self._button_msg(bus=2, BtnUp=1))
    self._rx(self._button_msg(bus=2))
    self.assertFalse(self.safety.get_controls_allowed())

  # *** CRUISE_BUTTONS to the radar: always blank ***

  def test_cruise_buttons_tx(self):
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for counter in range(15):
        self.assertTrue(self._tx(self._button_msg(bus=2, counter=counter)), counter)
      self.assertFalse(self._tx(self._button_msg(bus=0)))
      # every button bit, with the CRC fixed so only the button check can block it
      for byte, mask in ((5, 0xF0), (6, 0xFF), (7, 0xFF), (8, 0x7F)):
        for bit in range(8):
          msg = self._with_crc(self._flip(self._button_msg(bus=2), byte, 1 << bit), 4)
          self.assertEqual(not (mask >> bit) & 1, self._tx(msg), (byte, bit))
      for button in ("BtnSet", "BtnUp", "BtnDown", "BtnClick", "BtnGapLeft", "BtnGapRight"):
        self.assertFalse(self._tx(self._button_msg(bus=2, **{button: 1})), button)
      for bit in range(8):
        self.assertFalse(self._tx(self._flip(self._button_msg(bus=2), 4, 1 << bit)), bit)

  # *** ACC_CMD (L2, L4, L6, L7, L8, L9) ***

  def _radar_acc_cmd(self, seed: int, mode=2, accel_byte=180, decel_req=False):
    # a radar frame: random unknown fields, the packer's PDU CRCs
    raw = random.Random(seed).randbytes(48)
    return self._acc_cmd_msg(mode=mode, accel_byte=accel_byte, decel_req=decel_req, torque_act=False, torque_byte=TORQUE_FLOOR, bus=2, raw=raw)

  def _to_bus0(self, msg):
    return libsafety_py.make_CANPacket(ACC_CMD, 0, bytes(self._data(msg)))

  def test_accel_limits_engaged(self):
    # the shared test_accel_actuation_limits without its inactive value: engaged within -3.5..+1.5, nothing when not
    for accel in sorted({round(a, 2) for a in np.arange(self.MIN_ACCEL - 1, self.MAX_ACCEL + 1, 0.05)} | {0.}):
      for controls_allowed in (True, False):
        self.safety.set_controls_allowed(controls_allowed)
        should_tx = controls_allowed and self.MIN_ACCEL <= accel <= self.MAX_ACCEL
        self.assertEqual(should_tx, self._tx(self._accel_msg(accel)), (accel, controls_allowed))

  def test_accel_byte_limits(self):
    # every AccAccelReq byte in both regimes, engaged: the safety's limits and the regime windows
    self.safety.set_controls_allowed(True)
    for accel_byte in range(256):
      accel_mm = byte_to_accel_mm(accel_byte)
      in_limits = -3500 <= accel_mm <= 1500
      self.assertEqual(in_limits and accel_byte <= 185,
                       self._tx(self._acc_cmd_msg(accel_byte=accel_byte, decel_req=True, torque_act=False, torque_byte=TORQUE_FLOOR)), accel_byte)
      self.assertEqual(in_limits and accel_byte >= 165, self._tx(self._acc_cmd_msg(accel_byte=accel_byte)), accel_byte)
    # the edges, in m/s2: byte 91 is -3.501, 92 -3.462, 220 +1.478, 221 +1.517
    self.assertEqual((byte_to_accel_mm(91), byte_to_accel_mm(92)), (-3501, -3462))
    self.assertEqual((byte_to_accel_mm(220), byte_to_accel_mm(221)), (1478, 1517))

  def test_acc_cmd_modes(self):
    # only "regulating" (4) may be synthesised outside hold and resume, at speed
    self._reset_speed_measurement(20)
    self.safety.set_controls_allowed(True)
    for mode in range(16):
      self.assertEqual(mode == 4, self._tx(self._acc_cmd_msg(mode=mode)), mode)
      self.assertEqual(mode == 4, self._tx(self._acc_cmd_msg(mode=mode, accel_byte=150, decel_req=True, torque_act=False,
                                                              torque_byte=TORQUE_FLOOR)), mode)

  def test_acc_cmd_torque(self):
    # torque regime: AccTorqueReq 160..215; decel regime: exactly 160 and the torque bit off
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for torque_byte in range(256):
        should_tx = controls_allowed and TORQUE_FLOOR <= torque_byte <= TORQUE_MAX
        self.assertEqual(should_tx, self._tx(self._acc_cmd_msg(torque_byte=torque_byte)), (controls_allowed, torque_byte))
        should_tx = controls_allowed and torque_byte == TORQUE_FLOOR
        self.assertEqual(should_tx, self._tx(self._acc_cmd_msg(accel_byte=150, decel_req=True, torque_act=False, torque_byte=torque_byte)),
                         (controls_allowed, torque_byte))

  def test_acc_cmd_regime_bits(self):
    # AccDecelReq and AccTorqueAct: exactly one of them
    self.safety.set_controls_allowed(True)
    for decel_req, torque_act in itertools.product((False, True), repeat=2):
      self.assertEqual(decel_req != torque_act, self._tx(self._acc_cmd_msg(accel_byte=175, decel_req=decel_req, torque_act=torque_act,
                                                                            torque_byte=TORQUE_FLOOR)), (decel_req, torque_act))

  @unittest.expectedFailure
  def test_acc_cmd_torque_high_nibble(self):
    """TuxPilot sync finding (L6): the drive torque is a 12-bit value whose high nibble is byte 46's low nibble
    (constant 6, copied from the radar). mg.h checks only byte 47, so a frame with another high nibble passes."""
    self.safety.set_controls_allowed(True)
    msg = self._acc_cmd_msg(torque_byte=TORQUE_MAX)
    for nibble in range(16):
      dat = self._data(msg)
      dat[46] = (dat[46] & 0xF0) | nibble
      dat[40] = mg4_crc(dat, 40)
      self.assertEqual(nibble == 6, self._tx(libsafety_py.make_CANPacket(ACC_CMD, 0, bytes(dat))), nibble)

  def test_acc_cmd_crc(self):
    # PDU 0 (byte 4) and the torque PDU (byte 40), every covered bit
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._acc_cmd_msg()))
    for crc_byte in (4, 40):
      for byte in range(crc_byte, crc_byte + 8):
        for bit in range(8):
          msg = self._flip(self._acc_cmd_msg(), byte, 1 << bit)
          if byte != crc_byte:
            # fix the other PDU's CRC only, so only this one can block
            msg = self._with_crc(msg, 44 - crc_byte)
          self.assertFalse(self._tx(msg), (crc_byte, byte, bit))

  def test_acc_cmd_gas_pressed(self):
    # L8: gas is an override, controls stay allowed, but no synthesised frame passes; the radar's own does
    radar = self._radar_acc_cmd(1)
    self.assertTrue(self._rx(radar))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._accel_msg(0.5)))
    self._rx(self._user_gas_msg(self.GAS_PRESSED_THRESHOLD + 1))
    self.assertTrue(self.safety.get_controls_allowed())
    for accel in (-3.5, -1., -0.1, 0., 0.1, 1.):
      self.assertFalse(self._tx(self._accel_msg(accel)), accel)
    self.assertTrue(self._tx(self._to_bus0(radar)))
    self._rx(self._user_gas_msg(0))
    self.assertTrue(self._tx(self._accel_msg(0.5)))

  def test_acc_cmd_passthrough(self):
    # L2: a copy of one of the last 4 radar frames passes without controls; only bytes 28-30 may differ
    frames = [self._radar_acc_cmd(seed) for seed in range(5)]
    self.assertFalse(self._tx(self._to_bus0(frames[0])))   # nothing received yet
    for frame in frames:
      self.assertTrue(self._rx(frame))
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertFalse(self._tx(self._to_bus0(frames[0])))  # pushed out of the ring
      for frame in frames[1:]:
        self.assertTrue(self._tx(self._to_bus0(frame)))
      for byte in range(48):
        msg = self._flip(self._to_bus0(frames[-1]), byte, 0x01)
        self.assertEqual(byte in (28, 29, 30), self._tx(msg), (controls_allowed, byte))

  def test_acc_cmd_passthrough_any_mode(self):
    # the radar's frames pass whatever they request, including braking (L3: openpilot copies them through)
    for seed, (mode, accel_byte, decel_req) in enumerate(((2, 180, False), (14, 182, False), (4, 120, True), (8, 60, True))):
      frame = self._radar_acc_cmd(seed, mode=mode, accel_byte=accel_byte, decel_req=decel_req)
      self.assertTrue(self._rx(frame))
      self.assertTrue(self._tx(self._to_bus0(frame)), mode)
      self.assertEqual(-1, self.safety.safety_fwd_hook(2, ACC_CMD))

  def test_hold_frame(self):
    # L9: mode 10 only stopped, with the stock values: accel byte 130 (-2.0 m/s2), torque 160, brake bit, no torque bit
    hold = dict(mode=10, accel_byte=130, decel_req=True, torque_act=False, torque_byte=TORQUE_FLOOR)
    for speed, controls_allowed in itertools.product((0., self.STANDSTILL_THRESHOLD, self.STANDSTILL_THRESHOLD + 0.01, 1.), (True, False)):
      self._reset_speed_measurement(speed)
      self.safety.set_controls_allowed(controls_allowed)
      stopped = not self.safety.get_vehicle_moving()
      self.assertEqual(stopped and controls_allowed, self._tx(self._acc_cmd_msg(**hold)), (speed, controls_allowed))
    self._reset_speed_measurement(0)
    self.safety.set_controls_allowed(True)
    for change in (dict(accel_byte=129), dict(accel_byte=131), dict(torque_byte=161), dict(decel_req=False), dict(torque_act=True)):
      self.assertFalse(self._tx(self._acc_cmd_msg(**(hold | change))), change)

  def test_resume_frame(self):
    # L9: mode 5 below 3 km/h (the max of the speed samples), torque bit, torque <= 171, accel byte 165..191, no brake bit
    resume = dict(mode=5, accel_byte=182, decel_req=False, torque_act=True, torque_byte=166)
    for kph, controls_allowed in itertools.product((0., 2.9, 2.99, 3.0, 10.), (True, False)):
      self._reset_speed_measurement(kph / 3.6)
      self.safety.set_controls_allowed(controls_allowed)
      self.assertEqual(kph < 3.0 and controls_allowed, self._tx(self._acc_cmd_msg(**resume)), (kph, controls_allowed))
    self._reset_speed_measurement(0)
    self.safety.set_controls_allowed(True)
    for torque_byte in range(TORQUE_FLOOR - 1, TORQUE_MAX + 2):
      self.assertEqual(TORQUE_FLOOR <= torque_byte <= 171, self._tx(self._acc_cmd_msg(**(resume | dict(torque_byte=torque_byte)))), torque_byte)
    for accel_byte in range(150, 200):
      self.assertEqual(165 <= accel_byte <= 191, self._tx(self._acc_cmd_msg(**(resume | dict(accel_byte=accel_byte)))), accel_byte)
    for change in (dict(decel_req=True), dict(torque_act=False)):
      self.assertFalse(self._tx(self._acc_cmd_msg(**(resume | change))), change)
    # a fast sample in the buffer blocks it
    self._rx(self._speed_msg(3.0 / 3.6))
    self._rx(self._speed_msg(0.))
    self.assertFalse(self._tx(self._acc_cmd_msg(**resume)))


class TestMG4Ignition(common.SafetyTestBase):
  """A2: ESP_SPEED (0x13E, bus 0, 64 bytes) is MG4's CAN ignition, by presence (the car only sends it while on).
  The shared CanIgnitionSafetyTest models a power-state signal with on and off values, which MG4 doesn't have."""
  DBC = "mg4"
  SAFETY_MODEL = None

  def _ignition(self, msg, read: bool) -> bool:
    self.safety.ignition_can_cnt = 1234
    self.safety.ignition_can_hook(msg)
    self.assertEqual(read, self.safety.ignition_can_cnt == 0)
    return self.safety.get_ignition_can()

  def test_ignition_on_presence(self):
    # any ESP_SPEED turns it on, whatever it carries
    for dat in (bytes(64), bytes([0xFF] * 64), random.Random(0).randbytes(64)):
      self.safety.init_tests()
      self.assertFalse(self.safety.get_ignition_can())
      self.assertTrue(self._ignition(libsafety_py.make_CANPacket(ESP_SPEED, 0, dat), read=True))

  def test_ignition_never_off_by_msg(self):
    # only panda's ignition timeout turns it off
    self.safety.init_tests()
    self.assertTrue(self._ignition(self.packer.make_can_msg_safety("ESP_SPEED", 0, {}), read=True))
    for _ in range(10):
      self.assertTrue(self._ignition(self.packer.make_can_msg_safety("ESP_SPEED", 0, {"VehSpdAvg": 0}), read=True))

  def test_ignition_wrong_bus_or_length(self):
    for bus, length in ((1, 64), (2, 64), (0, 48), (0, 32)):
      self.safety.init_tests()
      self.assertFalse(self._ignition(libsafety_py.make_CANPacket(ESP_SPEED, bus, bytes(length)), read=False), (bus, length))


if __name__ == "__main__":
  unittest.main()
