#!/usr/bin/env python3
# TuxPilot MADS v1 (proposal 0001, section 8.1): checks of the shared MADS code that are not tied to one safety mode.
import os
import random
import subprocess
import tempfile
import unittest
from pathlib import Path

from cffi import FFI

from opendbc.car.structs import CarParams
from opendbc.safety import DLC_TO_LEN, LEN_TO_DLC
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py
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


class LateralPermissionTestBase(common.SafetyTestBase):
  def setUp(self):
    super().setUp()
    self.safety.set_mads_params(*MG4_V1_MADS_PARAMS)
    self.safety = LateralPermissionSafety(self.safety)


def lateral_permission_class(base: type, extra_tests: frozenset[str] = frozenset()) -> type:
  name = base.__name__.removesuffix("Safety") + "LateralPermissionSafety"
  cls = type(name, (LateralPermissionTestBase, base), {"__module__": __name__})
  keep = STEERING_TESTS | extra_tests
  for attr in dir(cls):
    if attr.startswith("test_") and attr not in keep:
      setattr(cls, attr, None)  # unittest only collects callables
  globals()[name] = cls
  return cls


MG4_LATERAL_TESTS = frozenset({"test_lka_cmd_sts", "test_lka_torque_limit", "test_lka_cmd_unknown_field"})
FORD_LATERAL_TESTS = frozenset({"test_steer_allowed", "test_curvature_rate_limits", "test_curvature_violation", "test_max_lateral_acceleration"})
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


# *** MADS off = the safety before MADS (proposal 0001, section 8.1 case 11) ***
# Build libsafety from the last commit before MADS and from this tree, feed both the same input and compare, after
# every input: each RX valid, TX allowed and forward decision, and every byte of the safety state that existed before
# MADS (both copies). The new state at the end of SafetyState (the MADS fields) is checked to never grant lateral.
# Inputs: a seeded random MG4 sequence in both configs and several alternative experiences without the MADS enable
# bit, and optionally a route (MADS_DIFF_ROUTE = a directory of rlogs, or rlog files separated by ":").

MADS_DIFF_BASE = os.environ.get("MADS_DIFF_BASE", "5ab73f112c98cef18af3f7779c133e5c4778b397")  # amolberg/opendbc tuxpilot
MADS_DIFF_STEPS = int(os.environ.get("MADS_DIFF_STEPS", "4000"))
# MADS off: card.py sets no MADS bits. The brake mode bits alone must not change anything either
MADS_OFF_ALT_EXPS = (0, 8, 16, 2048, 4096, 2048 | 4096, 16 | 2048)
ROOT = Path(libsafety_py.libsafety_dir).parents[3]


def build_libsafety_from(root: Path, out_dir: str) -> str:
  """libsafety of the tree at root, with the dev build flags and without coverage or UBSan, like for both sides"""
  so = os.path.join(out_dir, f"libsafety_{abs(hash(str(root)))}.so")
  cflags = ['-Wall', '-Wextra', '-Werror', '-nostdlib', '-fno-builtin', '-std=gnu11', '-Wfatal-errors', '-Wno-pointer-to-int-cast',
            '-g', '-O0', '-fno-omit-frame-pointer', *libsafety_py.single_precision_flags(), '-DALLOW_DEBUG']
  subprocess.check_call(['cc', '-fPIC', '-shared', *cflags, '-I', str(root), str(root / "opendbc/safety/tests/libsafety/safety.c"), '-o', so])
  return so


def ffi_for(root: Path) -> FFI:
  safety_dir = root / "opendbc/safety"
  headers = [safety_dir / "declarations.h", safety_dir / "ignition.h", safety_dir / "tests/libsafety/safety.c"]
  if (safety_dir / "sunnypilot/mads_declarations.h").exists():
    headers.insert(0, safety_dir / "sunnypilot/mads_declarations.h")
  ffi = FFI()
  ffi.cdef(libsafety_py.cdef_from_files(safety_dir / "can.h"), packed=True)
  ffi.cdef(libsafety_py.cdef_from_files(*headers))
  ffi.cdef("extern SafetyCopy safety_a; extern SafetyCopy safety_b; extern bool safety_redundancy_fault;")
  return ffi


class SafetySide:
  def __init__(self, root: Path, out_dir: str):
    self.ffi = ffi_for(root)
    self.lib = self.ffi.dlopen(build_libsafety_from(root, out_dir))

  def packet(self, addr: int, bus: int, dat: bytes):
    pkt = self.ffi.new('CANPacket_t *')
    pkt[0].extended = 1 if addr >= 0x800 else 0
    pkt[0].addr = addr
    pkt[0].data_len_code = LEN_TO_DLC[len(dat)]
    pkt[0].bus = bus
    pkt[0].data = dat + bytes(len(pkt[0].data) - len(dat))
    return pkt

  def state(self, copy: str, length: int) -> bytes:
    return bytes(self.ffi.buffer(self.ffi.addressof(getattr(self.lib, copy), "state")))[:length]


class MadsOffDifferential:
  """the safety before MADS (ref) and this tree with MADS off (new), driven the same way"""

  def __init__(self, test: unittest.TestCase, out_dir: str, base_root: Path):
    self.test = test
    self.ref = SafetySide(base_root, out_dir)
    self.new = SafetySide(ROOT, out_dir)
    # the state before MADS is a prefix of the new state: MADS only appends to SafetyState
    self.prefix = self.new.ffi.offsetof("SafetyState", "mads_button_press")
    last = "volkswagen_brake_pressure_detected"
    test.assertEqual(self.ref.ffi.offsetof("SafetyState", last), self.new.ffi.offsetof("SafetyState", last))
    test.assertLessEqual(self.prefix, self.ref.ffi.sizeof("SafetyState"))
    # two separate libraries: a write to one is not seen by the other
    self.new.lib.set_controls_allowed(True)
    test.assertFalse(self.ref.lib.get_controls_allowed())
    self.new.lib.set_controls_allowed(False)
    self.steps = 0

  def init(self, mode: int, param: int, alt_exp: int):
    for side in (self.ref, self.new):
      side.lib.set_timer(0)
      # pandad: alternative experience first (with the MADS setter on the new side, like the panda's 0xdf), then the mode
      side.lib.set_alternative_experience(alt_exp)
      if side is self.new:
        side.lib.safety_mads_alternative_experience()
      self.test.assertEqual(0, side.lib.set_safety_hooks(mode, param))
      side.lib.safety_heartbeat(True)
    self.test.assertFalse(self.new.lib.get_enable_mads())
    self.compare("init")

  def call(self, what: str, fn: str, *args):
    results = [getattr(side.lib, fn)(*args) for side in (self.ref, self.new)]
    self.test.assertEqual(results[0], results[1], what)
    return results[0]

  def rx(self, addr, bus, dat, what):
    self.call(f"fwd {what}", "safety_fwd_hook", bus, addr)
    results = [side.lib.safety_rx_hook(side.packet(addr, bus, dat)) for side in (self.ref, self.new)]
    self.test.assertEqual(results[0], results[1], f"rx {what}")
    self.compare(f"rx {what}")

  def tx(self, addr, bus, dat, what):
    results = [side.lib.safety_tx_hook(side.packet(addr, bus, dat)) for side in (self.ref, self.new)]
    self.test.assertEqual(results[0], results[1], f"tx {what}")
    self.compare(f"tx {what}")
    return results[0]

  def set_timer(self, t):
    for side in (self.ref, self.new):
      side.lib.set_timer(t)

  def compare(self, what: str):
    self.steps += 1
    for copy in ("safety_a", "safety_b"):
      self.test.assertEqual(self.ref.state(copy, self.prefix), self.new.state(copy, self.prefix), f"{copy} after {what}")
    self.test.assertEqual(self.ref.lib.safety_redundancy_fault, self.new.lib.safety_redundancy_fault, what)
    self.test.assertFalse(self.new.lib.safety_a.state.controls_allowed_lateral, what)
    self.test.assertFalse(self.new.lib.safety_b.state.controls_allowed_lateral, what)


def raw(msg) -> tuple[int, int, bytes]:
  return msg[0].addr, msg[0].bus, bytes(msg[0].data)[:DLC_TO_LEN[msg[0].data_len_code]]


class MgCanfdRandomInput:
  """seeded random MG4 frames with engagement, brake, gas, buttons and speed changes"""

  def __init__(self, seed: int):
    self.rng = random.Random(seed)
    self.packer = common.CANPackerSafety("mg_canfd")
    self.angle = 0.

  def frame(self):
    r = self.rng
    kind = r.choices(("speed", "pedals", "angle", "acc", "buttons", "lka", "acc_tx", "buttons_tx", "lka_state"),
                     weights=(3, 3, 3, 2, 3, 4, 3, 1, 1))[0]
    is_tx = kind in ("lka", "acc_tx", "buttons_tx", "lka_state")
    if kind == "speed":
      msg = self.packer.make_can_msg_safety("ESP_SPEED", 0, {"VehSpdAvg": r.choice((0., 0.05, 0.2, 5., 30., 120.))})
    elif kind == "pedals":
      msg = self.packer.make_can_msg_safety("GAS_PEDAL", 0, {"BrkPdlSw": r.random() < 0.15, "GasPdlPos": r.choice((0, 0, 0, 4, 5.5, 30))})
    elif kind == "angle":
      self.angle = max(-100., min(100., self.angle + r.uniform(-3., 3.)))
      msg = self.packer.make_can_msg_safety("STEER_ANGLE", 0, {"StrgWhlAng": self.angle})
    elif kind == "acc":
      msg = self.packer.make_can_msg_safety("ACC_CMD", 2, {"AccSysSts": r.choice((0, 1, 1, 2, 2, 3, 4, 5, 6, 7)), "AccDecelReq": r.random() < 0.1,
                                                           "AccAccelReq": r.choice((0., 0., -0.5, 0.5)), "SET_ME_X6A0F": 0x6A0F})
    elif kind == "buttons":
      button = r.choices((None, "BtnSet", "BtnUp", "BtnDown", "BtnClick", "BtnGapLeft", "BtnGapRight"), weights=(10, 3, 2, 1, 1, 1, 1))[0]
      msg = self.packer.make_can_msg_safety("CRUISE_BUTTONS", 0, {button: 1} if button else {})
    elif kind == "lka":
      enabled = r.random() < 0.7
      limit = r.choice((0, 50, 200, 201)) if enabled else r.choice((0, 0, 0, 10))
      msg = self.packer.make_can_msg_safety("LKA_CMD", 0, {"LKACmd": self.angle + r.uniform(-2., 2.), "LKACmdSts": 4 if enabled else r.choice((0, 0, 2)),
                                                           "SET_ME_X801FFFFF": 0x801FFFFF, "LKAReqToqA": limit, "LKAReqToqB": -limit})
    elif kind == "acc_tx":
      msg = self.packer.make_can_msg_safety("ACC_CMD", 0, {"AccSysSts": r.choice((1, 1, 2, 5, 3)), "AccGoReq": r.random() < 0.1,
                                                           "AccDecelReq": r.random() < 0.1, "AccAccelReq": r.choice((0., 0.5, -1., 2.)),
                                                           "SET_ME_X6A0F": 0x6A0F, "AccTorqueAct": r.random() < 0.3,
                                                           "AccTorqueReq": r.choice((1696, 1696, 1700, 1751, 1752))})
    elif kind == "buttons_tx":
      msg = self.packer.make_can_msg_safety("CRUISE_BUTTONS", 2, {"BtnSet": 1} if r.random() < 0.2 else {})
    else:
      msg = self.packer.make_can_msg_safety("LKA_STATE", 0, {"HandsOnWarnLvl": r.randint(0, 3)})

    addr, bus, dat = raw(msg)
    if r.random() < 0.02:  # a corrupted frame
      dat = bytearray(dat)
      dat[r.randrange(len(dat))] ^= 1 << r.randrange(8)
      dat = bytes(dat)
    if not is_tx and r.random() < 0.02:  # a frame on another bus
      bus = r.choice((0, 1, 2))
    return is_tx, addr, bus, dat, kind


class TestMadsOffDifferential(unittest.TestCase):
  # both libraries are built from source here, so mutation.py's mutants never reach this test
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.tmp = tmp.name
    self.base_root = Path(tmp.name) / "base"
    self.base_root.mkdir()
    try:
      archive = subprocess.run(["git", "-C", str(ROOT), "archive", MADS_DIFF_BASE, "opendbc/safety"], check=True, capture_output=True).stdout
    except (subprocess.CalledProcessError, FileNotFoundError) as e:
      raise unittest.SkipTest(f"pre-MADS commit {MADS_DIFF_BASE} not available (shallow clone?): {e}") from e
    subprocess.run(["tar", "-x", "-C", str(self.base_root)], input=archive, check=True)

  def test_random_mg4_frames(self):
    diff = MadsOffDifferential(self, self.tmp, self.base_root)
    mode = CarParams.SafetyModel.mgCanfd
    engaged = 0
    for param in (0, 1):  # stock ACC, op-long
      for alt_exp in MADS_OFF_ALT_EXPS:
        with self.subTest(param=param, alt_exp=alt_exp):
          diff.init(mode, param, alt_exp)
          frames = MgCanfdRandomInput(seed=param * 100003 + alt_exp)
          t = 0
          for _ in range(MADS_DIFF_STEPS):
            t += frames.rng.randint(0, 20000)
            diff.set_timer(t)
            is_tx, addr, bus, dat, kind = frames.frame()
            if is_tx:
              diff.tx(addr, bus, dat, kind)
            else:
              diff.rx(addr, bus, dat, kind)
            engaged += diff.ref.lib.get_controls_allowed()
            r = frames.rng.random()
            if r < 0.01:
              diff.call("tick", "safety_tick")
              diff.compare("tick")
            elif r < 0.02:
              diff.call("heartbeat check", "safety_heartbeat_check")
              diff.compare("heartbeat check")
            elif r < 0.025:
              engaged_hb = frames.rng.random() < 0.5
              diff.call("heartbeat", "safety_heartbeat", engaged_hb)
              diff.new.lib.safety_heartbeat_mads(frames.rng.random() < 0.5)  # what pandad sends must not matter with MADS off
              diff.compare("heartbeat")
    # the sequence must actually engage, or it proves little
    self.assertGreater(engaged, MADS_DIFF_STEPS // 10)
    print(f"\nMADS-off differential, random MG4 frames: {diff.steps} inputs compared, {engaged} with controls allowed")

  def test_route(self):
    route = os.environ.get("MADS_DIFF_ROUTE")
    if not route:
      raise unittest.SkipTest("set MADS_DIFF_ROUTE to a directory of rlogs (or rlog paths separated by ':')")
    from opendbc.car.logreader import LogReader
    if os.path.isdir(route):
      files = sorted(Path(route).rglob("rlog*"), key=lambda p: [int(x) if x.isdigit() else x for x in p.parent.name.split("--")] + [p.name])
    else:
      files = [Path(f) for f in route.split(":")]
    self.assertTrue(files)

    diff = MadsOffDifferential(self, self.tmp, self.base_root)
    mode = CarParams.SafetyModel.mgCanfd
    totals = {}
    for param in (0, 1):
      diff.init(mode, param, 0)
      rx = tx = tx_allowed = engaged = 0
      last_tick = None
      for fn in files:
        msgs = sorted((m for m in LogReader(str(fn), only_union_types=True) if m.which() in ("can", "sendcan")), key=lambda m: m.logMonoTime)
        for msg in msgs:
          diff.set_timer((msg.logMonoTime // 1000) % 0xFFFFFFFF)
          if msg.which() == "sendcan":
            for c in msg.sendcan:
              tx_allowed += diff.tx(c.address, c.src % 4, bytes(c.dat), f"{fn.parent.name} sendcan {c.address:#x}")
              tx += 1
          else:
            for c in msg.can:
              if c.src < 128:
                diff.rx(c.address, c.src % 4, bytes(c.dat), f"{fn.parent.name} can {c.address:#x}")
                rx += 1
          engaged += diff.ref.lib.get_controls_allowed()
          if last_tick is None or msg.logMonoTime - last_tick >= 1e9:  # the 1 Hz safety tick
            last_tick = msg.logMonoTime
            diff.call("tick", "safety_tick")
            diff.compare("tick")
      totals[param] = (rx, tx, tx_allowed, engaged)
    print(f"\nMADS-off differential, route {route}: {len(files)} rlogs; per param (rx, tx, tx allowed, events with controls allowed): {totals}")


if __name__ == "__main__":
  unittest.main()
