# MG4 safety tests on opendbc's shared suites (TuxPilot, test-only)

File: `test_mg4_shared.py`. It tests the MG4 code in `opendbc/safety/modes/mg.h` (safety model `mg`, `safetyParam`
bit 0 = CAN FD, bit 1 = openpilot longitudinal) with opendbc's shared suites (`CarSafetyTest`, `AngleSteeringSafetyTest`,
`LongitudinalAccelSafetyTest`), in both configs the port supports. The port's own `test_mg4.py` (26 plain `unittest`
cases) is unchanged and still runs. No safety code, DBC or car code was changed. The behaviour-change IDs (S1, E1, L3, …)
are the ones in the sync doc `docs/tuxpilot/sync/20261222.md` (openpilot tree).

Messages are built with the `mg4` packer (`mg4.dbc`), so the real layouts apply: 12-byte PDUs, CRC8 J1850 per PDU
(`CHECKSUM`, and `CHECKSUM_TORQUE` at byte 40 of `ACC_CMD`), 0-14 rolling counters.

## Test classes

| Class | Config | Tests | What it covers |
|---|---|---|---|
| `TestMG4SharedSafetyBase` | – | – | Helpers and the MG4 tests both configs share. Not run on its own |
| `TestMG4SharedStockSafety` | stock ACC (`safetyParam` 1) | 51 (5 skipped) | Shared suites + stock engagement and forwarding |
| `TestMG4SharedLongitudinalSafety` | openpilot longitudinal (`safetyParam` 3) | 66 (8 skipped, 3 expected failures) | Shared suites + button engagement, ACC_CMD rules, CRUISE_BUTTONS |
| `TestMG4Ignition` | none (runs `ignition_can_hook`) | 3 | MG4 CAN ignition (A2) |

### Shared suites, both configs

- **RX checks** (`test_rx_checksum`, `test_rx_counter`, `test_rx_quality_flag`, `test_rx_reads_only_signal_bits`,
  `test_rx_lagging`, `test_safety_tick`, `test_rx_checks_unused_msgs`), for every RX-checked message: `STEER_ANGLE`
  0xAB, `ESP_SPEED` 0x13E, `GAS_PEDAL` 0x46, `ACC_STATE` 0x1DA (bus 2), and in op-long also `ACC_CMD` 0x16E (bus 2)
  and `CRUISE_BUTTONS` 0x1E1. Every bit flip of a CRC-covered byte must fail RX and disengage; a lagging message (> 1 s)
  disengages; the safety reads no bit outside the DBC's signals. All counters are ignored by the RX checks (the senders
  repeat and skip values), so the counter test only checks that replays and skips pass.
- **Relay malfunction / TX blocking** (`test_relay_malfunction`): seeing any of our TX messages on its TX bus sets
  relay malfunction, which then blocks every TX and every forward.
- **TX whitelist** (`test_spam_can_buses`, `test_tx_msg_in_scanned_range`, `test_tx_hook_on_wrong_safety_mode`): stock
  sends only `LKA_CMD` and `ACC_STATE` on bus 0; op-long adds `ACC_CMD` (bus 0) and `CRUISE_BUTTONS` (bus 2). Other
  cars' messages are blocked, and other safety modes block ours.
- **Forwarding** (`test_fwd_hook`, all 11-bit addresses and the UDS ranges): stock blocks `LKA_CMD` and `ACC_STATE`
  from the camera side (bus 2), everything else passes. op-long also blocks the radar's `ACC_CMD` from bus 2 and the
  car's `CRUISE_BUTTONS` from bus 0. This is the **L3 change**: in op-long the panda never forwards the radar's ACC_CMD,
  whatever it requests (`test_acc_cmd_passthrough_any_mode` also checks this after radar braking frames), while in stock
  it always does (`test_radar_acc_cmd_forwarded`).
- **Gas / brake** (`test_gas_pressed_bits`, `test_prev_gas`, `test_no_disengage_on_gas`,
  `test_allow_engage_with_gas_pressed`, `test_prev_user_brake`, `test_allow_user_brake_at_zero_speed`,
  `test_not_allow_user_brake_when_moving`): gas (> 4.7 %, raw > 12) is an override that only removes longitudinal;
  a brake press while moving, or a new press at standstill, disengages.
- **Speed** (`test_vehicle_moving`, `test_vehicle_moving_bits`, `test_vehicle_speed_measurements`): moving above raw 6
  (1/64 km/h), every bit of `VehSpdAvg` decoded right.
- **Angle steering** (`test_angle_cmd_when_enabled`, `test_angle_cmd_when_disabled`, `test_angle_violation`,
  `test_steering_angle_measurements`): rate up `[2.5, 1.5, 0.4]` / down `[5.0, 2.0, 0.8]` deg per frame at 0/5/25 m/s,
  inactive frames must stay at the measured angle, a violation blocks until back at 0.
- **Accel** (`test_accel_limits_correct`, `test_accel_actuation_limits`): stock blocks every `ACC_CMD`; op-long allows
  -3.5 … **+1.5** m/s² (L4; the car itself asks for at most +1.0).
- **Engagement**: stock, the shared cruise tests on `ACC_STATE.AccSts` (`test_enable/disable_control_allowed_from_cruise`,
  `test_cruise_engaged_prev`, `test_default_controls_not_allowed`).

### MG4 tests added on top

Both configs (in the base class):

- `test_angle_cmd_max`: S1, the commanded angle is limited to ±90° even when reached within the rate limits (1440 raw
  passes, 1441 doesn't).
- `test_lka_cmd_sts`, `test_lka_torque_limit`, `test_lka_cmd_counter`, `test_lka_cmd_crc`, `test_lka_cmd_fixed_fields`:
  S1 frame format of `LKA_CMD`: state 0 or 4 only; EPS torque authority 0…200 left / −200…0 right while active, both 0
  while inactive; counter < 15; every bit of the PDU 0 CRC; the PDU headers, bytes 8-11 `80 1F FF FF`, byte 18 bits 0-1
  and bytes 19-23 zero.
- `test_acc_state_tx`, `test_acc_state_tx_follows_last_frame`: L11, `ACC_STATE` may only be the radar's last 0x1DA
  with the hands-on warning set to 1 (byte 29 bits 4-5), whatever `controls_allowed`; nothing before the first 0x1DA;
  every other bit flip is blocked.

Stock ACC:

- `test_acc_state_engagement`: E2, `AccSts` 1…4 engages, 0 and 5…7 disengage.
- `test_acc_state_reads_only_acc_sts`: no other bit of 0x1DA engages.
- `test_radar_acc_cmd_forwarded`, `test_no_longitudinal_msgs`, `test_buttons_do_not_engage`: the radar's ACC_CMD always
  reaches the car; openpilot can't send ACC_CMD or CRUISE_BUTTONS, even at their real lengths; the buttons don't engage.

openpilot longitudinal:

- `test_set_button`, `test_up_button`, `test_other_buttons`, `test_buttons_wrong_bus`, `test_cruise_state_ignored`: SET
  release toggles, "up" release engages, other buttons and bus 2 do nothing, `AccSts` neither engages nor disengages.
- `test_set_and_up_released_together`: **E1 corner case pinned**: SET and "up" released in the same frame toggle only
  (from engaged that disengages; the old `mg_canfd.h` ended engaged).
- `test_cruise_buttons_tx`: the frame sent to the radar must be blank (every button bit tested with a correct CRC), on
  bus 2 only, with a correct CRC.
- `test_accel_limits_engaged`, `test_accel_byte_limits`: every `AccAccelReq` byte in both regimes against −3.5/+1.5 and
  the regime windows (decel ≤ byte 185, torque ≥ byte 165).
- `test_acc_cmd_modes`, `test_acc_cmd_torque`, `test_acc_cmd_regime_bits`, `test_acc_cmd_crc`: L7, only mode 4 is
  synthesised at speed; torque byte 160…215 in the torque regime, exactly 160 in the decel regime; exactly one of
  `AccDecelReq`/`AccTorqueAct`; both PDU CRCs (byte 4 and byte 40) checked.
- `test_hold_frame`, `test_resume_frame`: L9, hold (mode 10, −2.0 m/s², torque 160, brake bit) only stopped; resume
  (mode 5) only while every speed sample is below 3 km/h, torque ≤ 171, accel byte 165…191.
- `test_acc_cmd_gas_pressed`: L8, with gas pressed no synthesised frame passes, the radar's own does.
- `test_acc_cmd_passthrough`, `test_acc_cmd_passthrough_any_mode`: L2, a copy of one of the last 4 radar frames passes
  without `controls_allowed` (bytes 28-30, the cluster fields, may differ; any other byte may not); the 5th-oldest
  frame no longer passes.

Ignition (`TestMG4Ignition`): A2, any `ESP_SPEED` (0x13E, bus 0, 64 bytes) turns CAN ignition on and resets the
timeout, whatever it carries; no message turns it off (only panda's timeout does); other buses and lengths are ignored.
The shared `CanIgnitionSafetyTest` needs a power-state signal with on and off values, which MG4 doesn't have.

## Findings (expected failures)

Each is marked `@unittest.expectedFailure` with a "TuxPilot sync finding" docstring. If the safety code is changed so
the test passes, unittest reports an "unexpected success" and the marker has to go.

1. **`TestMG4SharedLongitudinalSafety.test_accel_actuation_limits`: no "inactive" ACC_CMD.** The shared suite expects
   an accel of exactly 0 to pass even when openpilot is not engaged (every other port has such a neutral value). In
   `mg.h` nothing openpilot makes up passes without `controls_allowed`: when not engaged, only a copy of the radar's own
   frame passes. And `AccAccelReq` can't encode 0 anyway (nearest −0.027 / +0.011 m/s²). Every other point of the
   shared test (−4.5 … +2.5 m/s² in 0.05 steps, engaged and not) agrees with the safety; `test_accel_limits_engaged`
   runs them. **Driving: no effect.** The car controller sends the radar's frame whenever it isn't engaged (L2), and
   that frame passes.
2. **`TestMG4SharedLongitudinalSafety.test_rx_checksum`: the radar's ACC_CMD is RX-checked on PDU 0 only.** The DBC
   has two CRCs in 0x16E (`CHECKSUM`, byte 4, and `CHECKSUM_TORQUE`, byte 40). The RX check verifies only byte 4, so a
   radar frame whose torque PDU (bytes 40-47) is corrupt still counts as valid and goes into the pass-through ring.
   Pass-through frames skip the TX CRC checks. All other RX-checked messages pass the shared test
   (`test_rx_checksum_pdu0` runs it without `CHECKSUM_TORQUE`). **Driving: very low risk.** CAN FD already protects
   every frame with its own CRC, so on-the-wire corruption is caught before the panda sees it; a bad PDU CRC could only
   come from the radar itself, and the pass-through frame is then the same frame the car would get without openpilot.
3. **`TestMG4SharedLongitudinalSafety.test_acc_cmd_torque_high_nibble`: drive torque only partly checked (L6).** The
   drive torque was a 12-bit value (old safety: 1696…1751 on all 12 bits). In the new layout its high nibble is
   byte 46's low nibble (always 6, copied from the radar) and `mg.h` checks only byte 47 (160…215). A frame with
   another high nibble passes, which the old safety would have blocked. **Driving: matters only if openpilot (bug) or
   the radar ever puts something other than 6 there.** If the car reads the 12-bit value, that could be a drive-torque
   request far above the 1751 cap. Worth raising with the port author; a one-line check in `mg.h` would close it.

## Other findings (no test marker)

4. **Coverage gate can't reach 100 % from tests.** With these tests `mg.h` branch coverage goes from 84 % to **97 %**
   (216/222). The 6 missing branches (`mg.h` lines 130, 131, 201, 210) re-check things the TX whitelist in `safety.h`
   already enforces before the MG4 TX hook runs: that op-long is on (ACC_CMD and CRUISE_BUTTONS are only in the op-long
   list) and the frame length (48 / 12 bytes). No test can reach the "else" side. **Driving: none** (dead defensive
   code); to pass commaai's 100 % gate, `mg.h` would have to drop or restructure those checks.
5. **`ACC_STATE` (0x1DA) has no integrity check (E2/E6).** It has no CRC in `mg4.dbc`, and its RX check ignores
   checksum and counter, so the shared RX checksum test skips it automatically. In stock ACC this frame decides
   engagement. **Driving: low risk** (CAN FD frame CRC still applies), but it is the one engagement source without a
   PDU CRC. Already noted in the sync doc.

## Skips and configuration choices (not findings)

- `test_rt_limits` (both): skipped by the shared suite itself ("No real time limits"). Angle-steering safety has no
  real-time message-rate limit (the `.frequency = 100U` in `mg.h` isn't used by `steer_angle_cmd_checks`), as for the
  other angle-steering ports.
- `test_rx_hook_speed_mismatch` (both): `mg.h` reads one speed source (`ESP_SPEED`), so there is no second one to
  compare.
- `test_*_regen_*` (3 per class): no regen signal is read by the safety.
- op-long `test_enable_control_allowed_from_cruise`, `test_disable_control_allowed_from_cruise`,
  `test_cruise_engaged_prev`: op-long engages on the buttons, by design; covered by the button tests and
  `test_cruise_state_ignored`.
- `STEER_ANGLE_TEST_MAX = 85`: the shared rate test sweeps to 2× the max angle by default, assuming the safety doesn't
  clamp the angle while steering. `mg.h` does (S1, ±90°, stricter), so the sweep stays within ±85° (+ the rate step);
  `test_angle_cmd_max` tests the ±90° edge exactly.
- Accel encoding: `AccAccelReq` steps are 0.0386 m/s², the shared suite tests 0.05 steps. `_accel_msg` rounds each
  request toward zero, so the CAN value is never beyond the request. Values ≥ 0 go out in the torque regime, < 0 in the
  decel regime, like the car controller.

## Numbers (2026-12-22, sync branch, single process)

| | Before (`e273665c`) | After |
|---|---|---|
| Full safety suite (`SAFETY_COVERAGE=0 python -m unittest discover -s .`) | 4008 OK, 402 skipped | 4128 OK, 416 skipped, 3 expected failures |
| MG4 tests | 26 (`test_mg4.py`) | 146 (`test_mg4.py` 26 + `test_mg4_shared.py` 120) |
| `mg.h` branch coverage (full suite, gcovr) | 84 % (188/222) | 97 % (216/222) |
| `ignition.h` branch coverage | 97 % (line 83 missing) | 100 % |
| All safety files, branches | 98 % (2071/2106) | 99 % (2100/2106) |
| MISRA (`misra/test_misra.sh`) | 14 findings, all `mg.h` | unchanged (tests don't touch C code) |
| `ruff check .` | passed | passed |
