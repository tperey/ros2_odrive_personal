# FurataStateMachine — Build Plan

Fill in the TODOs in this order. Each stage ends with something you can **test on hardware**,
and the motor can't produce torque until everything feeding it has been checked.

**Sensing → estimation → logic → torque.** Don't skip ahead of Stage 3.

Build: `pio run -e furata_balance`  ·  Upload: `pio run -e furata_balance -t upload`

---

## Stage 1 — Small helpers (no hardware needed) ✅ DONE

File: `lib/FurataSM/FurataStateMachine.cpp`

- [x] `_saturate` — clamp into `[-lim, lim]`
- [x] `_wrapPi` — wrap into `(-pi, pi]`
- [x] `_post` / `_has` — event bitmask (consider a `_bit(Event)` helper)
- [x] `_timeInStateMs` — `millis() - _stateEntryMs`
- [x] `_motorArmed` — true for `SWING_UP`, `BALANCE`

**Test:** optional desktop tests in `host_tests/`. Remove each `(void)x;` as you fill in a function.

---

## Stage 2 — Wrapper sensing and telemetry ✅ DONE

File: `lib/OdriveCANWrapper/OdriveCANWrapper.cpp`

- [x] `onHeartbeat` — set `last_heartbeat_ms = millis()`
- [x] `command_odrv0_torque` — wrap `poll_telemetry()` in `if (poll)`
- [x] `convert_current_odrv0_feedback` — turns → rad, flip sign, ZOH, the **only** place that clears `received_feedback`
- [x] `read_current_odrv0_health` — axis error / state / ms since heartbeat
- [x] `request_motor_idle_nonblocking` — one `setState(IDLE)`, no wait, no `clearErrors()`
- [x] `sendTelemetry_furata` — 53-byte packet: state, sm_fault, tau_cmd, x_hat[4], Iq set/meas, tau target/est, t1_meas, t2_meas
- [x] **PC parser** — `logger_teensy_node.py --full` (53-byte packet)

**Test:** builds. Existing envs still build (`pio run`).

---

## Stage 2.5 — Friction comp + UKF on hardware, outside the state machine ✅ DONE

Run from `src/test_ukf/test_ukf.cpp` (UKF loop kept in the main, so the wrapper stays KF-free).
Commit `eec7483`.

Standalone test functions in `lib/OdriveCANWrapper/OdriveCANWrapper.cpp`, each run from its own
main + `platformio.ini` env, like the SID mains (`perform_*` pattern: own 1 kHz loop, `check_for_shutdown_msg()`).
Log with `logger_teensy_node.py --full` via `sendTelemetry_furata` (`state = 0`, `sm_fault = 0`).

**Why here:** the state machine assumes friction is compensated and the UKF works. Check both
without any state machine logic in the way.

> ✅ Raw `t1_meas` / `t2_meas` added to the packet (53 bytes, `FURATA_TEL_PKCT_SIZE`, logger
> `--full`, `MotorSingleTelemetry.msg`). Logging `(tau, t1, t2)` allows offline UKF replay in Python.

### 2.5a — Implement friction comp in `command_odrv0_torque` ✅ DONE

Implemented as `fric_comp(tau_cmd, vel_revs)` in `OdriveCANWrapper.cpp`, called from
`command_odrv0_torque` when `doAntifriction`. Returns the compensation only (added like the anticog
term). Config: `load_friction_comp(FrictionCompParams)`, values in
`lib/config/m8325s_furata/friction_comp.hpp` (`fs` from `Arm1FsConfig::fs1`). The old friction
arguments of `load_anticogging_config` are disabled.

Two regimes, chosen by arm velocity `v` (ODrive `Vel_Estimate` → telemetry frame rad/s) and the
requested torque `tau_cmd` (`tau_setpoint`, before anticog):

```
fs = pct * fs1                      // recomputed every call, so live changes take effect

MOVING  (entered |v| > V_TH_HI, left |v| < V_TH_LO):
    comp = copysignf(fs, v)         // cancel Coulomb friction, which opposes motion
STATIC:
    if |tau_cmd| > TAU_TH:  comp = copysignf(fs, tau_cmd)   // breakaway help
    else:                   comp = 0                        // settle; no creep, no buzz
```

- [x] Implement the two regimes above
- [x] Hysteresis on `V_TH` (`V_TH_HI` / `V_TH_LO`, function-local `static FrictionState`)
- [x] Velocity in the telemetry frame, rad/s (`-kTwoPi * Vel_Estimate`); signs verified through to `setTorque`
- [x] Config struct + `load_friction_comp`, copied into a file-static; `fs` derived per call
- [x] Placeholder values in `friction_comp.hpp`: `PCT = 0.7`, `V_TH_HI = 0.05`, `V_TH_LO = 0.02`,
      `TAU_TH = 0.01` (tuned in 2.5b / Stage 5)
- [x] KF/UKF is fed the **pre-compensation** tau (the model assumes friction is cancelled)

### 2.5b — Test friction comp at tau = 0 ✅ DONE

Run in `test_ukf` (`tau_setpoint = 0`, anticog + friction comp).

- [x] **Flick test:** spin the arm by hand and let go. With good comp the velocity decays
      exponentially from viscous damping only: time constant ≈ `J1zz_hat / b1` = 0.0022 / 0.0005 ≈ **4.4 s**.
      Compare against comp off (should stop much sooner, roughly linearly = Coulomb friction).
- [x] **No creep:** at rest, the arm doesn't drift or buzz on its own
- [x] **Not overcompensated:** the arm doesn't speed up after release or settle into a limit cycle.
      (The original 0.05 / 0.02 rad/s thresholds sat below the noise floor and chattered at rest.)
- [x] Set `V_TH_HI` / `V_TH_LO` above the velocity noise floor at rest: ODrive `Vel_Estimate`
      RMS at rest = **0.120 rad/s** → `V_TH_HI = 0.48` (4×), `V_TH_LO = 0.24` (2×)
- [x] Tune `PCT`: **0.85** for now (still to be confirmed on the full Furata)
- [ ] Note: at `tau_cmd = 0` the STATIC branch never adds torque (below `TAU_TH`), so this tests
      the MOVING regime only, and "no creep" holds by design. `TAU_TH = 0.01` is **still untuned**:
      tune it on the Furata in Stage 5

### 2.5c — Add the UKF, tau = 0 ✅ DONE

Same loop as 2.5b plus the UKF: read the encoder, `ukf.step(tau_prev, t1, t2)`, send `x_hat`.
(Function takes `FurataKFBase*` + `Encoder*`, like `perform_sid_with_pend_*` took `AccelKF*`.
Alternative: put this loop in the test main instead, so the wrapper stays KF-free. Both work.)

- [x] Signs and units: `ENC_SIGN`, t1 in rad, dt2 wraps cleanly near ±pi
- [x] **Hands-off free swing:** raise pendulum ~90°, release, don't touch. Velocities should
      match the differentiated measurement with little lag (this is the real filter check)
- [x] Moving things by hand: positions track; velocities lag while you push (expected, unmodeled torque)
- [x] Loop time: UKF + CAN polls + telemetry fit in 1 ms (time it with `micros()`)
- [x] Tune `Q`, `R`

### 2.5d — UKF with a sinusoidal torque input ✅ DONE

Ran `tau = 0.1 sin(2π·2 t)` in `test_ukf`.

Same as 2.5c with `tau = A sin(2 pi f t)` (reuse `OdriveSinusoidTorqueSID`), still feeding the
pre-compensation tau to the UKF.

- [x] Small amplitude first (below your step-SID 0.08 N-m), add a timeout or cycle limit
- [x] A few frequencies, including near the pendulum's natural frequency
      (`sqrt(m2 g l2 / J2zz_hat)` ≈ 9.4 rad/s ≈ **1.5 Hz**). At resonance the swing grows every
      cycle and nothing in a standalone test stops it, so use a cycle limit. Going over the top is
      fine for the UKF (dt2 wraps at hanging, which normal swings already cross); and the rig has slip
      rings, so a deliberate over-the-top run is a good full-range test of the nonlinear model.
- [x] Estimates stay smooth and track the measurement; no growing bias in t1d / t2d
- [x] Arm stays within a safe range (keep the amplitude low or add a t1 limit that stops the motor)

---

## Stage 3 — Read-only state machine, motor never armed

File: `lib/FurataSM/FurataStateMachine.cpp`

- [x] `begin(fcp, cogging_map, anticog_pct)` — `initialize_singleODCW(1, DEFAULT_BAUD, false, false)`
      (no arming, no PC wait), anticog + friction comp, `_enc.write(0)`, seed filter, enter **BOOT**
- [ ] `tick` — the fixed skeleton
- [x] `_sense` — t1 from ODrive, t2 from encoder (raw, not wrapped)
- [x] `_estimate` — `kf.step(_tauPrev, t1, t2)`, `kf.getState(_x)`
- [x] `_seedFilterFromMeasurements` — reads t2 + fresh t1 itself, x0 = [t1, wrap(t2 − π), 0, 0], P0 from `SMConfig::P0_DIAG`
      (TODO before Stage 4: cap the fresh-feedback loop so a dead ODrive can't hang SWING_UP entry)
- [ ] `_actuate` — saturate, gate with `_motorArmed`, store `_tauPrev`
- [ ] `_sendTelemetry` — fill `FurataTelemetry`, call `sendTelemetry_furata`. **Skip in BOOT.**
- [ ] **BOOT handshake** (needed now, or the logger never starts and you see no telemetry):
  - `_readSerialCommands`: post `HOST_CONNECTED` on the `0x01` byte, checked before the line buffer
  - `_handleEvents`: the single rule BOOT + `HOST_CONNECTED` → send the `0x10` ack (effect), → IDLE
  - `_transitionTo`: needed for that one transition (`_entry`/`_exit` can stay stubs)
- [x] `furata_balance.cpp`: build `fcp` from `FrictionCompConfig::*`, call
      `sm.begin(fcp, CoggingConfig::cogging_map, ANTICOG_PCT)`, fix the "blocks until PC handshake" comment.
      `Q` / `R` copied from `test_ukf`
- ~~Temporary `stop_motor_single()` at the end of `begin()`~~ no longer needed: `begin()` never arms the axis

**Test:** UKF and friction comp were already checked in Stage 2.5, so this checks that the SM
reproduces those results through `begin()` / `tick()`. Should look like 2.5c. Move the arm and pendulum by hand,
plot `x_hat` against `t1_meas` / `t2_meas` (run the logger with `--full`).

- [ ] Logger connects: state goes BOOT (4) → IDLE (0); no telemetry before the ack
- [ ] Restart the logger without rebooting the Teensy → it reconnects
- [ ] `ENC_SIGN` correct (+t2 matches the model)
- [ ] t1 units (rad) and sign correct
- [ ] dt2 wraps cleanly near upright (±pi)
- [ ] velocities look sane, no lag / blow-up
- [ ] tick fits in 1 ms (UKF + CAN polls + telemetry)
- [ ] tune `Q`, `R` in `src/furata_balance/furata_balance.cpp`

---

## Stage 4 — Events and transitions, all torques zero

Files: `lib/FurataSM/FurataStateMachine.cpp`, `src/furata_balance/furata_balance.cpp`

There are no operator commands. The PC only connects (`0x01` → `HOST_CONNECTED`) and leaves
(`stop` line or dropped link → `HOST_DISCONNECTED`). IDLE → SWING_UP is automatic on `PEND_SETTLED`.

- [ ] `_readSerialCommands` — non-blocking line reader for the logger's `stop` line → `HOST_DISCONNECTED`
      (keep the `0x01` check first)
- [ ] Detect a dropped serial link (hard kill / unplug) → `HOST_DISCONNECTED`
- [ ] Define `PEND_SETTLED` (pendulum hanging down and still) and its thresholds in `SMConfig`
      (`START_MAX_T2` / `START_MAX_T2D` are placeholders; rename to match your definition)
- [ ] `_checkEvents` — faults (`_fault` = first cause only), thresholds, timer, settled
- [ ] `_handleEvents` — the state table, in priority order (faults → disconnect → per-state);
      effects inside their rule, internal reactions fall through without returning
- [ ] Decide how FAULT is left (currently TBD), and whether auto-retry after FELL / timeout is wanted
- [ ] `_transitionTo`, `_entry` / `_exit` (BOOT entry must disarm: it can follow an armed state)
- [ ] `_during` — return `0` in **every** state for now
- [ ] `main` overrun policy — entry actions block ~150 ms; don't fire a burst of catch-up ticks

**Test:** walk the whole machine by hand, motor armed but zero torque. Watch `state` / `fault` in telemetry.

- [ ] logger connects → IDLE; pendulum swinging stays IDLE; settles → SWING_UP
- [ ] lift pendulum up → CAUGHT → BALANCE
- [ ] let go → FELL → IDLE
- [ ] wait in SWING_UP → SWINGUP_TIMEOUT → IDLE
- [ ] quit the logger (sends `stop`) from IDLE / SWING_UP / BALANCE → BOOT, motor disarmed, no telemetry
- [ ] kill the logger hard / unplug USB → BOOT, and the loop doesn't stall on serial writes
- [ ] reconnect the logger → IDLE again
- [ ] heartbeat loss in BOOT → FAULT
- [ ] turn arm past `T1_LIMIT` → FAULT; leaving FAULT works the way you decided
- [ ] unplug CAN → heartbeat fault → FAULT (and the SM doesn't hang)

---

## Stage 5 — LQR, catching by hand

- [ ] `_lqrTorque` — state feedback with `LQRConfig::K`
- [ ] `_during(BALANCE)` returns it; `_swingUpTorque` stays `return 0.0f`

**Test:** small `TAU_MAX` first, and a long `SWINGUP_TIMEOUT_MS`. Let the pendulum settle so the SM
enters SWING_UP (zero torque), then lift it by hand into the catch window, and **check the torque
pushes the right way before letting go**. Wrong direction is almost
always a sign mismatch between the encoder / t1 frame and the frame the LQR was designed in.

- [ ] torque direction correct
- [ ] balances with hand-catch
- [ ] raise `TAU_MAX`, tune `CATCH_ANGLE`, `CATCH_RATE`, `FALL_ANGLE`

---

## Stage 6 — Swing-up

- [ ] `_swingUpTorque` — energy pumping (see the TODO for the reference)
- [ ] `_during(SWING_UP)` returns it

**Test:** tiny `SWINGUP_GAIN` first to check the sign (energy should grow), then tune.

- [ ] energy grows, not shrinks
- [ ] arm stays inside `T1_LIMIT`
- [ ] catch → BALANCE works from a real swing-up
- [ ] tune `SWINGUP_GAIN`, `SWINGUP_TIMEOUT_MS`
