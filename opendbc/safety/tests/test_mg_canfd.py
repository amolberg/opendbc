#!/usr/bin/env python3
import unittest

from opendbc.car.mg.values import CarControllerParams, MgSafetyFlags
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests import mads_common

LKA_CMD = 0x89
ACC_CMD = 0x16E
LKA_STATE = 0x1DA
CRUISE_BUTTONS = 0x1E1


class TestMgCanfdSafetyBase(common.CarSafetyTest, common.AngleSteeringSafetyTest, common.LongitudinalAccelSafetyTest):
  DBC = "mg_canfd"
  SAFETY_MODEL = CarParams.SafetyModel.mgCanfd

  STANDSTILL_THRESHOLD = 0.1 / 3.6
  GAS_PRESSED_THRESHOLD = 4.7  # raw 12, pressed from 5%

  STEER_ANGLE_MAX = 90
  DEG_TO_CAN = 16

  ANGLE_RATE_BP = [0., 5., 25.]
  ANGLE_RATE_UP = [2.5, 1.5, 0.4]
  ANGLE_RATE_DOWN = [5.0, 2.0, 0.8]

  MAX_ACCEL = 1.0

  def _angle_cmd_msg(self, angle: float, enabled: bool, torque_limit: tuple[int, int] | None = None, lka_sts: int | None = None):
    left, right = torque_limit or ((CarControllerParams.LKA_TORQUE_LIMIT, -CarControllerParams.LKA_TORQUE_LIMIT) if enabled else (0, 0))
    values = {"LKACmd": angle, "LKACmdSts": lka_sts if lka_sts is not None else 4 if enabled else 0,
              "SET_ME_X801FFFFF": 0x801FFFFF, "LKAReqToqA": left, "LKAReqToqB": right}
    return self.packer.make_can_msg_safety("LKA_CMD", 0, values)

  def _angle_meas_msg(self, angle: float):
    values = {"StrgWhlAng": angle}
    return self.packer.make_can_msg_safety("STEER_ANGLE", 0, values)

  def _speed_msg(self, speed):
    values = {"VehSpdAvg": speed * 3.6}
    return self.packer.make_can_msg_safety("ESP_SPEED", 0, values)

  def _user_brake_msg(self, brake):
    values = {"BrkPdlSw": brake}
    return self.packer.make_can_msg_safety("GAS_PEDAL", 0, values)

  def _user_gas_msg(self, gas):
    values = {"GasPdlPos": gas}
    return self.packer.make_can_msg_safety("GAS_PEDAL", 0, values)

  def _acc_cmd_msg(self, acc_sts, accel=0., go_req=False, decel_req=False, torque_act=False, torque_req=CarControllerParams.TORQUE_IDLE, bus=0):
    values = {"AccSysSts": acc_sts, "AccGoReq": go_req, "AccDecelReq": decel_req, "AccAccelReq": accel,
              "SET_ME_X6A0F": 0x6A0F, "AccTorqueAct": torque_act, "AccTorqueReq": torque_req}
    return self.packer.make_can_msg_safety("ACC_CMD", bus, values)

  def _pcm_status_msg(self, enable):
    return self._acc_cmd_msg(2 if enable else 1, bus=2)

  def _accel_msg(self, accel: float):
    return self._acc_cmd_msg(2 if accel != 0 else 1, accel)

  def test_rx_hook(self):
    # the checksum is in the third PDU of the speed and pedal messages
    for msg, checksum_byte in ((self._angle_meas_msg, 4), (self._speed_msg, 28), (self._user_gas_msg, 28), (lambda _: self._pcm_status_msg(True), 4)):
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._rx(msg(0)))
      self.assertTrue(self.safety.get_controls_allowed())

      for byte in range(checksum_byte, checksum_byte + 8):
        to_push = msg(0)
        to_push[0].data[byte] ^= 0x1
        self.assertFalse(self._rx(to_push), byte)
        self.assertFalse(self.safety.get_controls_allowed())

      for byte in (checksum_byte - 1, checksum_byte + 8):
        to_push = msg(0)
        to_push[0].data[byte] ^= 0x1
        self.assertTrue(self._rx(to_push), byte)

  def test_vehicle_moving_threshold(self):
    for speed, moving in ((0.09375, False), (0.109375, True)):
      self._rx(self.packer.make_can_msg_safety("ESP_SPEED", 0, {"VehSpdAvg": speed}))
      self.assertEqual(moving, self.safety.get_vehicle_moving())

  def test_gas_pressed_threshold(self):
    for gas, pressed in ((12, False), (13, True)):
      self._rx(self._user_gas_msg(gas * 0.392157))
      self.assertEqual(pressed, self.safety.get_gas_pressed_prev())

  def test_lka_cmd_sts(self):
    self.safety.set_controls_allowed(True)
    for lka_sts in range(16):
      self.assertEqual(lka_sts in (0, 4), self._tx(self._angle_cmd_msg(0, lka_sts == 4, lka_sts=lka_sts)))

  def test_lka_torque_limit(self):
    self.safety.set_controls_allowed(True)
    max_limit = CarControllerParams.LKA_TORQUE_LIMIT
    for enabled in (True, False):
      for left in (-1, 0, 1, max_limit, max_limit + 1):
        for right in (-max_limit - 1, -max_limit, -1, 0, 1):
          should_tx = (0 <= left <= max_limit and -max_limit <= right <= 0) if enabled else (left == 0 and right == 0)
          self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(0, enabled, torque_limit=(left, right))), (enabled, left, right))

  def test_lka_cmd_unknown_field(self):
    self.safety.set_controls_allowed(True)
    for bit in range(64, 96):
      msg = self._angle_cmd_msg(0, True)
      msg[0].data[bit // 8] ^= 1 << (bit % 8)
      self.assertFalse(self._tx(msg), bit)


class TestMgCanfdStockSafety(TestMgCanfdSafetyBase):
  TX_MSGS = [[LKA_CMD, 0], [LKA_STATE, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (LKA_CMD, LKA_STATE)}
  FWD_BLACKLISTED_ADDRS = {2: [LKA_CMD, LKA_STATE]}

  LONGITUDINAL = False

  def test_acc_sts(self):
    # Active, Override, Brake Only, Standstill Active and Standstill Wait
    for acc_sts in range(8):
      self._rx(self._acc_cmd_msg(acc_sts, bus=2))
      self.assertEqual(2 <= acc_sts <= 6, self.safety.get_controls_allowed())

  def test_lka_state(self):
    # for hiding the hands on wheel warning
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for hands_on_warn_lvl in range(4):
        values = {"HandsOnWarnLvl": hands_on_warn_lvl}
        self.assertTrue(self._tx(self.packer.make_can_msg_safety("LKA_STATE", 0, values)))


class TestMgCanfdLongitudinalSafety(TestMgCanfdSafetyBase):
  SAFETY_PARAM = MgSafetyFlags.LONG_CONTROL

  TX_MSGS = [[LKA_CMD, 0], [ACC_CMD, 0], [CRUISE_BUTTONS, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (LKA_CMD, ACC_CMD), 2: (CRUISE_BUTTONS,)}
  FWD_BLACKLISTED_ADDRS = {0: [CRUISE_BUTTONS], 2: [LKA_CMD, ACC_CMD]}

  def _button_msg(self, bus=0, **buttons):
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS", bus, buttons)

  # override these tests from CarSafetyTest, openpilot longitudinal uses button enable
  def test_disable_control_allowed_from_cruise(self):
    pass

  def test_enable_control_allowed_from_cruise(self):
    pass

  def test_cruise_engaged_prev(self):
    pass

  def test_set_button(self):
    # the falling edge toggles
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
    # the falling edge enters controls
    for controls_allowed in (True, False):
      self._rx(self._button_msg())
      self.safety.set_controls_allowed(controls_allowed)
      self._rx(self._button_msg(BtnUp=1))
      self.assertEqual(controls_allowed, self.safety.get_controls_allowed())
      self._rx(self._button_msg())
      self.assertTrue(self.safety.get_controls_allowed())
      self._rx(self._button_msg())
      self.assertTrue(self.safety.get_controls_allowed())

  def test_other_buttons(self):
    for button in ("BtnDown", "BtnClick", "BtnGapLeft", "BtnGapRight"):
      for controls_allowed in (True, False):
        self.safety.set_controls_allowed(controls_allowed)
        self._rx(self._button_msg(**{button: 1}))
        self._rx(self._button_msg())
        self.assertEqual(controls_allowed, self.safety.get_controls_allowed())

  def test_cruise_buttons_tx(self):
    # the stock ACC is kept off by sending it no button presses
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._button_msg(bus=2, ROLLING_COUNTER=14)))
    for byte, mask in ((5, 0xF0), (6, 0xFF), (7, 0xFF), (8, 0x7F)):
      for bit in range(8):
        msg = self._button_msg(bus=2)
        msg[0].data[byte] ^= 1 << bit
        self.assertEqual(not (mask >> bit) & 1, self._tx(msg), (byte, bit))
    msg = self._button_msg(bus=2)
    msg[0].data[8] = 0x80
    self.assertTrue(self._tx(msg))

  def test_acc_cmd_standby(self):
    # Stand By without a request is the only message allowed while not engaged
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._acc_cmd_msg(1)))
      for request in ({"go_req": True}, {"decel_req": True}, {"torque_act": True}, {"accel": 0.005}, {"accel": -0.005}):
        self.assertFalse(self._tx(self._acc_cmd_msg(1, **request)), request)

  def test_acc_cmd_sts(self):
    # only Stand By, Active and Standstill Active are sent, Standstill Active while stopped
    for speed in (0., 1.):
      self._rx(self._speed_msg(speed))
      for controls_allowed in (True, False):
        for acc_sts in range(8):
          self.safety.set_controls_allowed(controls_allowed)
          should_tx = acc_sts == 1 or (controls_allowed and (acc_sts == 2 or (acc_sts == 5 and speed == 0.)))
          self.assertEqual(should_tx, self._tx(self._acc_cmd_msg(acc_sts)), (speed, controls_allowed, acc_sts))

  def test_acc_cmd_gas_pressed(self):
    # gas is an override: controls stay allowed, but no request is
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._acc_cmd_msg(2, torque_act=True)))
    self._rx(self._user_gas_msg(self.GAS_PRESSED_THRESHOLD + 1))
    self.assertFalse(self._tx(self._acc_cmd_msg(2, torque_act=True)))
    self.assertFalse(self._tx(self._acc_cmd_msg(2)))
    self.assertTrue(self._tx(self._acc_cmd_msg(1)))

  def test_acc_cmd_torque(self):
    idle, max_torque = CarControllerParams.TORQUE_IDLE, CarControllerParams.TORQUE_MAX
    for controls_allowed in (True, False):
      for torque in (0, 0x600, idle - 1, idle, idle + 1, max_torque, max_torque + 1, 0x7A0, 0xEA0, 0xFFF):
        self.safety.set_controls_allowed(controls_allowed)
        should_tx = controls_allowed and idle <= torque <= max_torque
        self.assertEqual(should_tx, self._tx(self._acc_cmd_msg(2, torque_act=True, torque_req=torque)), (controls_allowed, torque))
        self.assertEqual(torque == idle, self._tx(self._acc_cmd_msg(1, torque_req=torque)), (controls_allowed, torque))

  def test_acc_cmd_no_torque_while_braking(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._acc_cmd_msg(2, -1., decel_req=True)))
    self.assertTrue(self._tx(self._acc_cmd_msg(2, -1., torque_act=True, torque_req=CarControllerParams.TORQUE_IDLE + 1)))
    self.assertFalse(self._tx(self._acc_cmd_msg(2, -1., decel_req=True, torque_act=True)))
    self.assertFalse(self._tx(self._acc_cmd_msg(2, -1., decel_req=True, torque_req=CarControllerParams.TORQUE_IDLE + 1)))

  def test_acc_cmd_unknown_field(self):
    self.safety.set_controls_allowed(True)
    for bit in range(144, 160):
      msg = self._acc_cmd_msg(1)
      msg[0].data[bit // 8] ^= 1 << (bit % 8)
      self.assertFalse(self._tx(msg), bit)

    # the field after it is not checked
    msg = self._acc_cmd_msg(1)
    msg[0].data[20] ^= 0x1
    self.assertTrue(self._tx(msg))

  def test_acc_cmd_go_req(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self._acc_cmd_msg(2, go_req=True, torque_act=True)))

  def test_stock_braking(self):
    # the message of the stock ACC is forwarded while it requests braking, openpilot's is blocked
    for stock_request, braking in (({}, False), ({"accel": 0.005}, False), ({"accel": -0.005}, True), ({"decel_req": True}, True),
                                   ({"acc_sts": 4, "accel": -3., "decel_req": True}, True), ({}, False)):
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._rx(self._acc_cmd_msg(**({"acc_sts": 1} | stock_request), bus=2)))
      self.assertEqual(-1 if not braking else 0, self.safety.safety_fwd_hook(2, ACC_CMD))
      self.assertEqual(not braking, self._tx(self._acc_cmd_msg(1)))
      self.assertEqual(not braking, self._tx(self._acc_cmd_msg(2, 1., torque_act=True)))
      self.assertTrue(self.safety.get_controls_allowed())


# *** TuxPilot MADS v1 (proposal 0001, section 8.1) ***
# v1 adds no MG4 MADS input: no main switch and no lateral button. Lateral is granted only on the rising edge of
# controls_allowed (unified engagement), and the v1 brake mode is "disengage" (ALT_EXP 1024 | 2048).

class MgCanfdMadsSafetyTestBase(TestMgCanfdSafetyBase, mads_common.MadsSafetyTestBase):
  """MG4 cases of proposal 0001 section 8.1, for the two MADS classes (a *Base class: skipped on its own)"""

  def setUp(self):
    super().setUp()  # the car's setUp; SafetyTestBase does not chain further
    mads_common.MadsSafetyTestBase.setUp(self)  # MADS disabled, heartbeat_engaged_mads set

  def _engage(self):
    raise NotImplementedError

  def _cancel(self):
    raise NotImplementedError

  def _lka_ok(self) -> bool:
    return self._tx(self._lateral_steer_msg())

  def _lateral_only(self):
    """lateral-only through the real path: engage, then cancel the speed control"""
    self.safety.set_mads_params(True, True, False)
    self._engage()
    self._cancel()
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

  # 1.
  def test_lka_cmd_needs_rising_edge(self):
    for enable_mads in (True, False):
      with self.subTest(enable_mads=enable_mads):
        self.setUp()
        self.safety.set_mads_params(enable_mads, True, False)
        self.assertFalse(self._lka_ok())

        self._engage()
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())
        self.assertTrue(self._lka_ok())

        self._cancel()
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertEqual(enable_mads, self.safety.get_controls_allowed_lateral())
        self.assertEqual(enable_mads, self._lka_ok())

  def test_lateral_never_from_level(self):
    # no edge, no lateral: MADS enabled while controls_allowed is already set, the heartbeat, or speed frames alone
    self.safety.set_controls_allowed(True)
    self._rx(self._speed_msg(0))
    self.safety.set_mads_params(True, True, False)
    for speed in (0, 10, 0):
      self._rx(self._speed_msg(speed))
      self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.safety.set_controls_allowed(False)
    self.safety.set_heartbeat_engaged_mads(True)
    for speed in (0, 10, 0):
      self._rx(self._speed_msg(speed))
      self.safety.safety_heartbeat_check()
      self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._lka_ok())

  # 2. and 3.: the lateral permission changes no longitudinal TX decision
  def _long_tx_msgs(self):
    msgs = [self._acc_cmd_msg(acc_sts) for acc_sts in range(8)]
    for request in ({"go_req": True}, {"decel_req": True}, {"torque_act": True}, {"accel": 0.005}, {"accel": -0.005},
                    {"torque_req": CarControllerParams.TORQUE_IDLE + 1}, {"torque_act": True, "torque_req": CarControllerParams.TORQUE_MAX}):
      msgs += [self._acc_cmd_msg(1, **request), self._acc_cmd_msg(2, **request), self._acc_cmd_msg(5, **request)]
    msgs.append(self.packer.make_can_msg_safety("CRUISE_BUTTONS", 2, {}))
    for button in ("BtnSet", "BtnUp", "BtnDown", "BtnClick", "BtnGapLeft", "BtnGapRight"):
      msgs.append(self.packer.make_can_msg_safety("CRUISE_BUTTONS", 2, {button: 1}))
    return msgs

  def test_lateral_only_long_tx_unchanged(self):
    for speed in (0., 10.):
      for msg_idx in range(len(self._long_tx_msgs())):
        results = []
        for controls_allowed_lateral in (False, True):
          self.setUp()
          self.safety.set_mads_params(True, True, False)
          self._rx(self._speed_msg(speed))
          self.safety.set_controls_allowed(False)
          self.safety.set_controls_allowed_lateral(controls_allowed_lateral)
          results.append(self._tx(self._long_tx_msgs()[msg_idx]))
          self.assertFalse(self.safety.get_longitudinal_allowed())
        self.assertEqual(results[0], results[1], (speed, msg_idx))

  def test_lateral_only_acc_cmd_blocked(self):
    self._lateral_only()
    requests = ({"go_req": True}, {"decel_req": True}, {"torque_act": True}, {"accel": 0.005}, {"accel": -0.005},
                {"torque_req": CarControllerParams.TORQUE_IDLE + 1})
    for acc_sts in range(8):
      if acc_sts != 1:
        self.assertFalse(self._tx(self._acc_cmd_msg(acc_sts)), acc_sts)
      for request in requests:
        self.assertFalse(self._tx(self._acc_cmd_msg(acc_sts, **request)), (acc_sts, request))
    # only the inactive Stand By frame of op-long passes; the stock config does not send ACC_CMD at all
    self.assertEqual(self.LONGITUDINAL, self._tx(self._acc_cmd_msg(1)))
    self.assertTrue(self._lka_ok())

  # 6. brake modes, moving and at standstill
  def _brake_case(self, mads_flags, speed):
    self.setUp()
    self.safety.set_mads_params(*mads_flags)
    self._rx(self._user_brake_msg(False))
    self._rx(self._speed_msg(speed))
    self._engage()
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._rx(self._user_brake_msg(True))
    held = self.safety.get_controls_allowed_lateral()
    self._rx(self._speed_msg(speed))
    self.assertEqual(held, self.safety.get_controls_allowed_lateral())
    self._rx(self._user_brake_msg(False))
    self._rx(self._speed_msg(speed))
    released = self.safety.get_controls_allowed_lateral()
    self.assertFalse(self.safety.get_controls_allowed())
    return held, released

  def test_brake_modes(self):
    # (enable, disengage, pause): lateral (while held, after release)
    modes = {(True, True, False): (False, False),   # disengage, the v1 default
             (True, False, True): (False, True),    # pause, back on release when the brake was the only reason
             (True, False, False): (True, True)}    # remain
    for flags, expected in modes.items():
      for speed in (0., 10.):
        with self.subTest(flags=flags, speed=speed):
          self.assertEqual(expected, self._brake_case(flags, speed))

  def test_engage_with_brake_held(self):
    # at standstill the brake may be held while engaging: there is no brake edge then. Moving, the held brake exits
    # controls in the same frame, so there is no controls_allowed edge and no lateral
    for flags, standstill_lat in (((True, True, False), True), ((True, False, True), False), ((True, False, False), True)):
      for speed in (0., 10.):
        with self.subTest(flags=flags, speed=speed):
          self.setUp()
          self.safety.set_mads_params(*flags)
          self._rx(self._speed_msg(speed))
          self._rx(self._user_brake_msg(True))
          self._engage()
          self.assertEqual(standstill_lat if speed == 0. else False, self.safety.get_controls_allowed_lateral())
          self._rx(self._user_brake_msg(False))
          # pause: the pending request is granted on release, at standstill only
          self.assertEqual(speed == 0., self.safety.get_controls_allowed_lateral())

  # 7. RX lag and RX check failures clear lateral at the next tick
  def test_rx_lag_clears_lateral(self):
    lag_us = 1000000
    for stale in range(self.safety.get_rx_checks_len()):
      for age, kept in ((lag_us, True), (lag_us + 1, False)):
        with self.subTest(stale=stale, age=age):
          self.setUp()
          self._lateral_only()
          self.safety.set_timer(2 * lag_us)
          self.safety.set_rx_checks_received(stale, age)
          self.safety.safety_tick()
          self.assertEqual(kept, self.safety.get_controls_allowed_lateral())
          self.assertEqual(kept, self._lka_ok())

  def _rx_checked_msgs(self):
    # (frame, checksum byte) of every MG4 RX check
    msgs = [(self._angle_meas_msg(0), 4), (self._speed_msg(0), 28), (self._user_gas_msg(0), 28), (self._acc_cmd_msg(1, bus=2), 4)]
    if self.LONGITUDINAL:
      msgs.append((self.packer.make_can_msg_safety("CRUISE_BUTTONS", 0, {}), 4))
    return msgs

  def test_bad_checksum_clears_lateral(self):
    self.assertEqual(self.safety.get_rx_checks_len(), len(self._rx_checked_msgs()))
    for i in range(len(self._rx_checked_msgs())):
      with self.subTest(msg=i):
        self.setUp()
        self._lateral_only()
        self.safety.set_timer(0)
        self.safety.set_rx_checks_received(-1, 0)
        msg, checksum_byte = self._rx_checked_msgs()[i]
        msg[0].data[checksum_byte] ^= 0x1
        self.assertFalse(self._rx(msg))
        self.safety.safety_tick()
        self.assertFalse(self.safety.get_controls_allowed_lateral())
        self.assertFalse(self._lka_ok())

  # 8. heartbeat
  def test_heartbeat_mads_mismatch(self):
    self._lateral_only()
    self.safety.set_heartbeat_engaged_mads(False)
    for _ in range(2):
      self.safety.safety_heartbeat_check()
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    # a new engagement resets the count
    self._engage()
    self._cancel()
    for _ in range(2):
      self.safety.safety_heartbeat_check()
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.safety.safety_heartbeat_check()
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self._lka_ok())

  # 9. safety mode init
  def test_mode_init_clears_lateral_keeps_flags(self):
    self._lateral_only()
    self._reset_safety_hooks()
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self.assertTrue(self.safety.get_enable_mads())
    self.assertTrue(self.safety.get_disengage_lateral_on_brake())
    self.assertFalse(self.safety.get_pause_lateral_on_brake())
    self.assertFalse(self._lka_ok())
    # the alternative experience set before the mode, as pandad does, still works after it
    self._engage()
    self._cancel()
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.assertFalse(self.safety.get_controls_allowed())

  def test_mode_init_keeps_heartbeat_mads(self):
    # the heartbeat value survives a mode change, like heartbeat_engaged, so lateral is not dropped after it
    self.safety.set_heartbeat_engaged_mads(True)
    self.safety.set_mads_params(True, True, False)
    self._reset_safety_hooks()
    self._lateral_only()
    for _ in range(3):
      self.safety.safety_heartbeat_check()
    self.assertTrue(self.safety.get_controls_allowed_lateral())


class TestMgCanfdStockMadsSafety(MgCanfdMadsSafetyTestBase, TestMgCanfdStockSafety):
  def _engage(self):
    self._rx(self._pcm_status_msg(False))
    self._rx(self._pcm_status_msg(True))

  def _cancel(self):
    self._rx(self._pcm_status_msg(False))

  # 5.
  def test_acc_sts_edges(self):
    for engaged_sts in range(2, 7):
      for dropped_sts in (0, 1, 7):
        with self.subTest(engaged=engaged_sts, dropped=dropped_sts):
          self.setUp()
          self.safety.set_mads_params(True, True, False)
          self._rx(self._acc_cmd_msg(1, bus=2))
          self.assertFalse(self.safety.get_controls_allowed_lateral())
          self._rx(self._acc_cmd_msg(engaged_sts, bus=2))
          self.assertTrue(self.safety.get_controls_allowed())
          self.assertTrue(self.safety.get_controls_allowed_lateral())
          self._rx(self._acc_cmd_msg(dropped_sts, bus=2))
          self.assertFalse(self.safety.get_controls_allowed())
          self.assertTrue(self.safety.get_controls_allowed_lateral())

  def test_lka_state_unchanged(self):
    # the hands-on warning forward does not depend on engagement, lateral-only included
    self._lateral_only()
    for hands_on_warn_lvl in range(4):
      self.assertTrue(self._tx(self.packer.make_can_msg_safety("LKA_STATE", 0, {"HandsOnWarnLvl": hands_on_warn_lvl})))


class TestMgCanfdLongitudinalMadsSafety(MgCanfdMadsSafetyTestBase, TestMgCanfdLongitudinalSafety):
  def _press(self, button):
    self._rx(self._button_msg(**{button: 1}))
    self._rx(self._button_msg())

  def _engage(self):
    self._rx(self._button_msg())
    if not self.safety.get_controls_allowed():
      self._press("BtnSet")

  def _cancel(self):
    if self.safety.get_controls_allowed():
      self._press("BtnSet")

  # 4.
  def test_set_and_up_in_lateral_only(self):
    for button in ("BtnSet", "BtnUp"):
      with self.subTest(button=button):
        self.setUp()
        self._lateral_only()
        self._press(button)
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertTrue(self.safety.get_controls_allowed_lateral())
        self.assertTrue(self._tx(self._acc_cmd_msg(2, torque_act=True)))
        self._press("BtnSet")
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertTrue(self.safety.get_controls_allowed_lateral())
        self.assertFalse(self._tx(self._acc_cmd_msg(2, torque_act=True)))
        self.assertTrue(self._lka_ok())

  def test_other_buttons_lateral_only(self):
    # no other cruise button changes either permission
    for button in ("BtnDown", "BtnClick", "BtnGapLeft", "BtnGapRight"):
      with self.subTest(button=button):
        self.setUp()
        self._lateral_only()
        self._press(button)
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertTrue(self.safety.get_controls_allowed_lateral())


if __name__ == "__main__":
  unittest.main()
