"""TuxPilot: MG4 blind-spot (BSD/LCA) warning decoding. RX only, nothing here is sent to the car.

The rear radars (RDA) report one warning field per side. The head-unit names them
RDA_LBSDAndLCAWrnng / RDA_RBSDAndLCAWrnng with values 0 = no warning, 1 = level 1 (object in the
blind spot), 2 = level 2 (object in the blind spot while the blinker is on). The CAN address is
not known yet, so the signal is disabled until it has been confirmed on a drive log
(see docs/tuxpilot/SIGNALS.md and docs/tuxpilot/DRIVE-CAPTURE.md in the openpilot repo).

To enable it once confirmed:
  1. add the message (named as in MG4_BSD) to opendbc/dbc/mg_canfd.dbc,
  2. set the address/bus/signal names below and flip confirmed=True,
  3. extend opendbc/car/mg/tests/test_blindspot.py with frames from the drive log.
"""
from dataclasses import dataclass

from opendbc.car import Bus


@dataclass(frozen=True)
class BlindspotSignals:
  msg: str          # DBC message name
  left: str         # left warning signal, non-zero = object in the left blind spot
  right: str        # right warning signal
  bus: Bus          # parser the message is read from (Bus.pt = bus 0, Bus.cam = bus 2)
  confirmed: bool   # False keeps left/rightBlindspot False


MG4_BSD = BlindspotSignals(
  msg="BSD_WARNING",
  left="LBSDAndLCAWrnng",
  right="RBSDAndLCAWrnng",
  bus=Bus.pt,
  confirmed=False,  # BLOCKED-ON-DATA: address unknown until a drive log is decoded
)


def update_blindspot(can_parsers, signals: BlindspotSignals = MG4_BSD) -> tuple[bool, bool]:
  """Returns (leftBlindspot, rightBlindspot). Always (False, False) while the signal is unconfirmed,
  in which case the message is never looked up and doesn't need to exist in the DBC."""
  if not signals.confirmed:
    return False, False

  msg = can_parsers[signals.bus].vl[signals.msg]
  return msg[signals.left] != 0, msg[signals.right] != 0
