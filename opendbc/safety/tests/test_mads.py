#!/usr/bin/env python3
# TuxPilot MADS v1 (proposal 0001, section 8.1): checks of the shared MADS code that are not tied to one safety mode.
import unittest

import opendbc.safety.tests.common as common
from opendbc.safety.tests import test_ford, test_hyundai, test_mg_canfd, test_tesla, test_toyota, test_volkswagen_meb

# *** Same steering limits with the permission from controls_allowed_lateral ***
# lateral.h accepts controls_allowed || controls_allowed_lateral in every torque, angle and curvature check. Re-run the
# steering tests of one safety mode per check function with MADS on and controls_allowed replaced by
# controls_allowed_lateral (controls_allowed stays false): every result must be the same, so the limits are unchanged.

STEERING_BASES = (common.TorqueSteeringSafetyTestBase, common.SteerRequestCutSafetyTest, common.DriverTorqueSteeringSafetyTest,
                  common.MotorTorqueSteeringSafetyTest, common.AngleSteeringSafetyTest, common.CurvatureSteeringSafetyTest)
STEERING_TESTS = {name for base in STEERING_BASES for name in vars(base) if name.startswith("test_")}
MG4_V1_MADS_PARAMS = (True, True, False)  # MADS on, disengage lateral on brake


class LateralPermissionSafety:
  """libsafety, with controls_allowed replaced by MADS' controls_allowed_lateral"""

  def __init__(self, lib):
    self._lib = lib

  def __getattr__(self, name):
    return getattr(self._lib, name)

  def set_controls_allowed(self, c):
    self._lib.set_controls_allowed(False)
    self._lib.set_controls_allowed_lateral(c)

  def get_controls_allowed(self):
    assert not self._lib.get_controls_allowed()
    return self._lib.get_controls_allowed_lateral()

  def init_tests(self):
    # init_tests() keeps controls_allowed but resets MADS, so restore the MADS flags and the lateral permission
    lateral = self._lib.get_controls_allowed_lateral()
    self._lib.init_tests()
    self._lib.set_mads_params(*MG4_V1_MADS_PARAMS)
    self._lib.set_controls_allowed_lateral(lateral)


class LateralPermissionTests:
  def setUp(self):
    super().setUp()
    self.safety.set_mads_params(*MG4_V1_MADS_PARAMS)
    self.safety = LateralPermissionSafety(self.safety)


def lateral_permission_class(base: type, extra_tests: set[str] = frozenset()) -> type:
  name = base.__name__.removesuffix("Safety") + "LateralPermissionSafety"
  cls = type(name, (LateralPermissionTests, base), {"__module__": __name__})
  keep = STEERING_TESTS | extra_tests
  for attr in dir(cls):
    if attr.startswith("test_") and attr not in keep:
      setattr(cls, attr, None)  # unittest only collects callables
  globals()[name] = cls
  return cls


MG4_LATERAL_TESTS = {"test_lka_cmd_sts", "test_lka_torque_limit", "test_lka_cmd_unknown_field"}
FORD_LATERAL_TESTS = {"test_steer_allowed", "test_curvature_rate_limits", "test_curvature_violation", "test_max_lateral_acceleration"}
LATERAL_PERMISSION_CASES = (
  (test_mg_canfd.TestMgCanfdStockSafety, MG4_LATERAL_TESTS),          # steer_angle_cmd_checks
  (test_mg_canfd.TestMgCanfdLongitudinalSafety, MG4_LATERAL_TESTS),
  (test_tesla.TestTeslaStockSafety, frozenset()),                     # steer_angle_cmd_checks_vm
  (test_hyundai.TestHyundaiSafety, frozenset()),                      # steer_torque_cmd_checks, driver torque
  (test_toyota.TestToyotaSafetyTorque, frozenset()),                  # steer_torque_cmd_checks, motor torque
  (test_toyota.TestToyotaSafetyAngle, frozenset()),                   # steer_angle_cmd_checks, LTA
  (test_volkswagen_meb.TestVolkswagenMebSafety, frozenset()),         # steer_curvature_cmd_checks with steer power
  (test_ford.TestFordCANFDStockSafety, FORD_LATERAL_TESTS),           # steer_curvature_cmd_checks without steer power
)
for case in LATERAL_PERMISSION_CASES:
  lateral_permission_class(*case)
del case  # a test class left in the module namespace would run again here


if __name__ == "__main__":
  unittest.main()
