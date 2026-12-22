"""TuxPilot: tests for the MG4 blind-spot scaffold (opendbc/car/mg/blindspot.py).

The real BSD message is not known yet, so the decode path is tested with a synthetic message appended
to a temporary copy of mg_canfd.dbc. Replace TEST_* with the confirmed address/layout once known.
"""
import os
import shutil
import tempfile
import unittest
from functools import partial
from unittest import mock

from opendbc import DBC_PATH
from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.mg import blindspot
from opendbc.car.mg.blindspot import MG4_BSD, BlindspotSignals, update_blindspot
from opendbc.car.mg.interface import CarInterface
from opendbc.car.mg.values import CAR

# Synthetic candidate: one 8-byte frame with a 2-bit warning field per side (0 none, 1 level 1, 2 level 2).
# 0x7F0 is not used by the MG4 port.
TEST_ADDR = 0x7F0
TEST_DBC_MSG = f"""
BO_ {TEST_ADDR} BSD_WARNING: 8 XXX
 SG_ LBSDAndLCAWrnng : 1|2@0+ (1,0) [0|3] "" XXX
 SG_ RBSDAndLCAWrnng : 3|2@0+ (1,0) [0|3] "" XXX
"""
TEST_SIGNALS = BlindspotSignals(msg="BSD_WARNING", left="LBSDAndLCAWrnng", right="RBSDAndLCAWrnng", bus=Bus.pt, confirmed=True)


def make_test_dbc(tmpdir: str) -> str:
  path = os.path.join(tmpdir, "mg_canfd_bsdtest.dbc")
  shutil.copyfile(os.path.join(DBC_PATH, "mg_canfd.dbc"), path)
  with open(path) as f:
    dbc = f.read()
  # messages must come before the CM_/VAL_ section
  idx = dbc.index("\nCM_ ")
  with open(path, "w") as f:
    f.write(dbc[:idx] + TEST_DBC_MSG + dbc[idx:])
  return path


def make_ci() -> CarInterface:
  CP = CarInterface.get_params(CAR.MG_4_EV, gen_empty_fingerprint(), [], False, False, False)
  return CarInterface(CP)


class TestMG4BlindspotScaffold(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.tmpdir = tempfile.mkdtemp()
    cls.dbc_path = make_test_dbc(cls.tmpdir)
    cls.packer = CANPacker(cls.dbc_path)

  @classmethod
  def tearDownClass(cls):
    shutil.rmtree(cls.tmpdir)

  def frame(self, left: int, right: int, bus: int = 0) -> CanData:
    dat = self.packer.pack(TEST_ADDR, {"LBSDAndLCAWrnng": left, "RBSDAndLCAWrnng": right})
    return CanData(TEST_ADDR, bytes(dat), bus)

  def test_unconfirmed_by_default(self):
    # The gate: until a drive log confirms the signal, blindspot must stay off.
    self.assertFalse(MG4_BSD.confirmed)

  def test_unconfirmed_never_reports_blindspot(self):
    cp = CANParser(self.dbc_path, [], 0)
    for t, (left, right) in enumerate([(0, 0), (1, 0), (0, 2), (2, 2), (3, 1)]):
      cp.update([(int((t + 1) * 1e7), [self.frame(left, right)])])
      self.assertEqual(update_blindspot({Bus.pt: cp}), (False, False))
    # and the (not yet real) message is never even looked up
    self.assertNotIn(TEST_ADDR, cp.addresses)

  def test_confirmed_decode(self):
    cp = CANParser(self.dbc_path, [], 0)
    cases = {(0, 0): (False, False), (1, 0): (True, False), (0, 1): (False, True),
             (2, 0): (True, False), (0, 2): (False, True), (2, 1): (True, True), (0, 0, "again"): (False, False)}
    for t, (vals, expected) in enumerate(cases.items()):
      cp.update([(int((t + 1) * 1e7), [self.frame(vals[0], vals[1])])])
      self.assertEqual(update_blindspot({Bus.pt: cp}, TEST_SIGNALS), expected, vals)

  def test_confirmed_ignores_other_bus(self):
    cp = CANParser(self.dbc_path, [], 0)
    cp.update([(int(1e7), [self.frame(1, 1, bus=2)])])
    self.assertEqual(update_blindspot({Bus.pt: cp}, TEST_SIGNALS), (False, False))

  def test_carstate_default_is_false(self):
    # Full CarInterface path with the stock DBC, also with the synthetic frame present on the bus.
    CI = make_ci()
    for t in range(1, 20):
      CS = CI.update([(int(t * 1e7), [self.frame(1, 2)])])
      self.assertFalse(CS.leftBlindspot)
      self.assertFalse(CS.rightBlindspot)

  def test_carstate_confirmed_plumbing(self):
    # Same path, with the parser swapped for the test DBC and the signal marked confirmed.
    CI = make_ci()
    CI.can_parsers[Bus.pt] = CANParser(self.dbc_path, [], 0)
    with mock.patch("opendbc.car.mg.carstate.update_blindspot", partial(blindspot.update_blindspot, signals=TEST_SIGNALS)):
      seq = [((0, 0), (False, False)), ((1, 0), (True, False)), ((2, 2), (True, True)), ((0, 1), (False, True)), ((0, 0), (False, False))]
      for t, ((left, right), expected) in enumerate(seq):
        CS = CI.update([(int((t + 1) * 1e7), [self.frame(left, right)])])
        self.assertEqual((CS.leftBlindspot, CS.rightBlindspot), expected)


if __name__ == "__main__":
  unittest.main()
