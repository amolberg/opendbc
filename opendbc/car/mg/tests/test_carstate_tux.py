"""TuxPilot: tests for MG4 carstate signals added on top of the port (RX only)."""
import unittest

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.mg.interface import CarInterface
from opendbc.car.mg.values import CAR

ESP_ACCEL = 0x13F
EHBS_HOLD = 0x1F1


def make_ci() -> CarInterface:
  CP = CarInterface.get_params(CAR.MG_4_EV, gen_empty_fingerprint(), [], False, False, False)
  return CarInterface(CP)


class TestMG4CarStateTux(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker("mg_canfd")
    self.ci = make_ci()
    self.t = 0

  def send(self, addr: int, values: dict):
    self.t += 1
    dat = self.packer.pack(addr, values)
    return self.ci.update([(int(self.t * 1e7), [CanData(addr, bytes(dat), 0)])])

  def test_wheel_speeds(self):
    # values on each signal's resolution grid, FR is coarser (0.03125 km/h) than the others (0.0078125 km/h)
    for fl, fr, rl, rr in [(0., 0., 0., 0.), (50.0078125, 50.03125, 49.9921875, 50.015625), (100.5, 100.53125, 100.25, 100.75)]:
      CS = self.send(ESP_ACCEL, {"WhlSpdFL": fl, "WhlSpdFR": fr, "WhlSpdRL": rl, "WhlSpdRR": rr})
      for got, kph in zip((CS.wheelSpeeds.fl, CS.wheelSpeeds.fr, CS.wheelSpeeds.rl, CS.wheelSpeeds.rr), (fl, fr, rl, rr), strict=True):
        self.assertAlmostEqual(got, kph * CV.KPH_TO_MS, places=4)

  def test_brake_hold_not_published(self):
    # EHBS_HOLD.BrkHoldActive is also set while driving and braking (seen up to 71 km/h on the public MG4 route),
    # so it is not the auto-hold state. brakeHoldActive stays unset until a real auto-hold signal is found.
    for val in (0, 1, 1, 0):
      CS = self.send(EHBS_HOLD, {"BrkHoldActive": val})
      self.assertFalse(CS.brakeHoldActive)


if __name__ == "__main__":
  unittest.main()
