# FurataStateMachine — Remaining Work

Stages 1–6 are done: sensing, UKF, friction comp, BOOT handshake, `stop` line, PEND_SETTLED / CAUGHT / FELL,
LQR balance, energy-pumping swing-up, and RESET runs for data logging.
What's left is below.

Build: `pio run -e furata_balance`  ·  Upload: `pio run -e furata_balance -t upload`

---

## Faults (nothing feeds FAULT yet)

Files: `lib/FurataSM/FurataStateMachine.cpp`, `lib/config/m8325s_furata/sm_config.hpp`

- [ ] `_checkEvents`: post `ODRIVE_FAULT` from `read_current_odrv0_health` (axis error, heartbeat age > `HEARTBEAT_TIMEOUT_MS`)
- [ ] `_checkEvents`: post `T1_LIMIT` when `|t1| > T1_LIMIT` (value is still a placeholder)
- [ ] `_checkEvents`: estimate sanity: NaN / inf in `x_hat` → `ESTIMATE_INVALID`
- [ ] `_fault` records the FIRST cause only (a later fault can't overwrite it)
- [ ] `_handleEvents`: global `ODRIVE_FAULT` / `T1_LIMIT` → FAULT rule, checked before `HOST_DISCONNECTED`
- [ ] FAULT `_entry`: idle the axis WITHOUT blocking (`stop_motor_single()` loops forever on a dead ODrive)
- [ ] Decide how FAULT is left, and whether `_exit(FAULT)` clears `_fault`
- [ ] Decide whether `T1_LIMIT` should fault when the motor isn't armed

## Swing-up timeout

- [ ] Post `SWINGUP_TIMEOUT` (`SWINGUP_TIMEOUT_MS` exists but is unused)
- [ ] Handle it in `SWING_UP` → IDLE

## Serial link

- [ ] Detect a dropped link (hard kill / unplug) → `HOST_DISCONNECTED`, and make sure serial writes can't stall the loop
- [ ] `_readSerialCommands`: guard `_incoming` against unbounded growth (no newline ever arrives)
- [ ] Test: a `0x01` arriving mid-`stop` line (connect interrupting a stop)

## Blocking / hangs

- [ ] `_seedFilterFromMeasurements`: cap the fresh-feedback `poll_telemetry` loop, fault on failure
      (a dead ODrive currently hangs SWING_UP entry)
- [ ] BOOT `_entry`: `stop_motor_single()` blocks ~150 ms and hangs on a dead ODrive; decide how to handle it
- [ ] `furata_balance.cpp` overrun policy: currently `t_prev = now` (skip ahead, small drift); decide if that's final

## Event refinements

- [ ] CAUGHT: also require `|t2d| < CATCH_RATE` (defined in config, unused)
- [ ] FELL: consider velocity
- [ ] PEND_SETTLED: require it to hold for some time (timer) instead of a single tick
- [ ] `BALANCE_TIMEOUT` / `RESET_TIMEOUT` are posted from every state on time-in-state alone; fine while only
      BALANCE / RESET handle them, but gate them if another state ever does

## Tuning

File: `lib/config/m8325s_furata/sm_config.hpp`

- [ ] `TAU_MAX` (0.75 N-m)
- [ ] `START_MAX_T2D` (0.10 rad/s)
- [ ] `SWINGUP_GAIN` (10.0)
- [ ] `SWINGUP_TIMEOUT_MS` (15000 ms; tune once `SWINGUP_TIMEOUT` is wired up)
- [ ] `T1_LIMIT` (6.28 rad; tune once the `T1_LIMIT` fault is wired up)

## Tests still to run

- [ ] Kill the logger hard / unplug USB → BOOT, loop doesn't stall
- [ ] Wait in SWING_UP → SWINGUP_TIMEOUT → IDLE
- [ ] Heartbeat loss in BOOT → FAULT
- [ ] Turn arm past `T1_LIMIT` → FAULT; leaving FAULT works the way you decided
- [ ] Unplug CAN → heartbeat fault → FAULT (and the SM doesn't hang)
