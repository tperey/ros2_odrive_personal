# ros2_odrive_personal

> **Last Commits Tested on Hardware**
> - **master:** `2c50b8e796fe5e0fdb8a8cffa1134c048e363712` (`origin/swing_up_initial`, `swing_up_initial`)
> - **With `BALANCE_TIMEOUT`:** `48d9985229cab8a609dbe24aa49a378c4c3b68e7`

## TODO
- DEAL WITH THE MF LAG IN YOUR DECOGGED LOGGING! I added a fix but you should confirm it worked in your newest logs
- Build your GitHub website/blog post!
- SWING_UP Control: learn what the equation is actually doing it, and tune/adjust it for better performance
  - Try u = -k (E - Eref) sign(v cos(theta))
  - Try adding a POSITIVE offset to Eref. Controller than tries to reach top with some KE, so offsets friction losses / swings up more aggressively. Astrom recommends 10-20% of starting PE error.
  - You could try injecting energy offsets to directly account for friction (i.e. )
  - Astrom paper assumes you directly control acceleration of the pendulum pivot point, which isn't perfectly true, since you control motor torque, which only controls pendulum accleration via coupling per the dynamcis. Use Cortez paper to map u from Astrom (the pivot acceleration desired) to motor torque.
- Explore WHY `furata_balance` is so much better:
  - Change the GAINS (implies it was your Sys ID)
  - Change the LOOP Speed (down from 1 kHz)
  - Turn off FRICTION and/or COGGING COMP in the configs 
- More controls exploration:
  - Analysis of initial results show a ~12 Hz oscillation in command. Explore why...
    - Collect data on disturbance rejection (balanced, and I hit it). Look for oscillations, to check for a MECHANICAL mode
    - Otherwise, look into CURRENT CONTROLLER LAG

### Lower priority
- Close-out TODO's in Furata State Machine, and/or clean-up code and comments
- Clean up repo: organize into better folder structure, and/or delete scripts that you don't (or shouldn't) use anymore
- Clean up CODE: organize Odrive CAN Wrapper better, remove dead code, clean extraneous comments, improve implementations, etc.

---

## SSH Info
- **Via WiFi:** If your laptop is connected to same WiFi as pi, `ssh tperey-desktop.local` or `ssh tperey@tperey-desktop.local` should work.
- **Via Ethernet:** When connected via Ethernet, at least to your Macbook, `ssh tperey@192.168.50.2` should work

> **NOTE:** if it doesn't, and nothing else seems to work, try forcing reconnect

**On Mac**
```bash
sudo ifconfig en9 down
sleep 2
sudo ifconfig en9 up
```

**On Linux**
```bash
sudo ip link set eth0 down
sleep 2
sudo ip link set eth0 up
```

---

## Code Explanation

### Teensy (`Teensy_ODrive_PIO/src/`)
Each folder is its own PlatformIO env (see `platformio.ini`).

- `furata_balance` = runs the actual state-machine-based Furata controller

#### Testers
- `read_furata_encoder` = basic furata pendulum encoder reader, no Kalman Filter
- `teensy_furata_encoder` = pendulum encoder reader, uses extended Kalman Filter based on UNFORCED dynamics (doesn't account for motor's affects, but rather just gravity physics); only outputs VELOCITY
- `teensy_KF_accel` = pendulum encoder reader, uses Kalman Filter assuming constant acceleration btw timesteps (with high uncertainty in that assumption). Outputs velocity AND ACCELERATION
- `encKF_only_logger` = pendulum encoder + constant-accel KF only (no ODrive); waits for the PC's `0x01` handshake, then streams raw and filtered pos/vel packets at 1 kHz
- `ex_odrvcanard` = ODrive's stock Arduino CAN example (ODriveCAN + FlexCAN_T4), for checking the Teensy ↔ ODrive CAN link
- `test_ocw` = smoke test for the `OdriveCANWrapper` lib; runs a simple sinusoidal torque at 1 kHz
- `test_ffwd_anticog` = commands ZERO torque with only the anticogging map + friction comp feedforward loaded
- `test_ukf` = tests the Furata UKF on live motor + pendulum measurements (torque command 0 by default)

#### Sys ID
These all run Sys ID experiments; the torque/position profile is in the name (`linear` / `sine` / `step`, `tau` = torque, `pos` = position, `pend` = includes pendulum encoder, `decog` = with cogging comp).
- `linear_pos_sid`
- `linear_tau_sid`
- `sine_tau_sid`
- `sine_tau_decog_sid`
- `sine_tau_pend_sid`
- `step_tau_sid`
- `step_tau_pend_sid`
- `sid_generator` = keeps generating RANDOM Sys ID runs with the pendulum: each run is randomly either a multi-sine (random number of components, amps, freqs) or a step torque profile

### ROS 2 / Python Code (`src/ps5_odrive_control/ps5_odrive_control/`)

#### Sys ID (`sys_id/`)

##### Analysis / Postprocessing
- `CoggingAnalyzer` = loads a cogging log and builds the cogging map; writes `cogging_map.json` / `friction_from_cogging.json` and the Teensy's `cogging_config.hpp`
- `MotorAnalyzer` = fits J, b (and optionally static friction) for the motor + load, after removing cogging; linear (derivative) and nonlinear (forward-sim) methods to cross-check
- `PendulumAnalyzer` = fits J, b for the pendulum alone from free-swing drops; same two methods
- `FurataAnalyzer` = fits the remaining full Furata pendulum params, using cogging + friction-corrected torque
- `FurataPostprocessor` = splits full-control logs (one or more folders) into runs by `sm_state`, then plots them in seeded random order: whole runs, catch zooms, LQR control-term breakdown, and swing-up energy analysis (`python FurataPostprocessor.py [log_dirs...] --plot {runs,catch,terms,swingup}`)
- `PostprocessLinearTau` = loader/plot helper for `linear_sysid_torque` pickles
- `PostprocessStepVel` = loader/plot helper for `step_sysid_velocity` pickles; splits data by velocity command
- `plot_log` = quick viewer for `.pkl` logs saved by `logger_teensy_node` (`python plot_log.py path/to/logs_*.pkl`)

##### Python Generators (largely deprecated) 
- `friction_sine_waves` = sinusoidal torque input for sys ID, WITH friction comp
- `friction_tester` = not srue
  - Sweeps a list of frequencies (0.1–100 Hz) in torque or velocity mode via Python ODrive, then saves/plots `friction_data*.pkl`
- `torque_sine_waves` = sinusoidal torque input for sys ID of JUST THE MOTOR AND ITS ARM
- `full_sysid_torquewaves` = like `torque_sine_waves` but also reads and includes pendulum encoder info
- `full_sysid_oop` = like `full_sysid_torquewaves` but includes a class to make it easy to do multi-frequency sinusoidal inputs
- `linear_sysid_torque` = LINEAR torque input for sys ID; typically ran with JUST THE MOTOR (no other coponents at all!)
- `postprocess_sys_id` = do the fit on JUST THE MOTOR AND ITS ARM based on output of `torque_sine_waves`
- `linear_sysid_position` = LINEAR position input for sys ID (i.e. cogging comp); typically ran with JUST THE MOTOR
- `step_sysid_velocity` = STEP velocity input for sys ID (list of amplitude/duration runs)
- `cogging_cal` = runs and logs onboard cogging
- `logger_teensy_node` = simply logs messages from Teensy
  - Currently set just for one standalone motor.
  - So, Expect `[0xAA] [0x55] [t] [pos] [vel] [iq_set] [iq_measured] [tau_target] [tau_actual] [cmd] [checksum]`

#### ROS 2 Nodes (largely deprecated)
- `acckf_encoder_node` = reads `teensy_KF_accel`
- `encoder_node` = reads `teensy_furata_encoder`
- `furata_controller` = tries to balance the pendulum with LQR, but no cogging comp, lower rate, and model params not from SID
- `integrated_furata` = `encoder_node` and `furata_controller` built into one (I think?)
- `odrive_profiler` = I don't really know, maybe the hanging weight stuff?
- `ps5_controller_node` = read PS5 controller?
- `ps5_odrive_node` = move Odrive with PS5 controller?
- `velocity_furata` = velocity loop control to balance the pendulum
- `test_node` = ROS hello-world; publishes a string on `chatter` every 0.5 s

#### `common/`
- `ReaderMCU` = plain-Python (non-ROS) class for reading pendulum pos/velocity packets from the MCU over serial, so it can be folded into a single node
- `playing_with_odrive` = ODrive helper functions (connect, erase/reconfigure/calibrate, set control mode) used by the Python ODrive nodes

### Other (ROS2 custom files, test files, build files, etc.)
- `src/ps5_odrive_control/launch/`
  - `ps5_odrive_launch.py` = launches `ps5_odrive_node` + `ps5_controller_node`
  - `furata_launch.py` = launches `furata_controller` + `encoder_node`
  - `encoder_record_launch.py` = launches `encoder_node` and records `/encoder_furata` to a timestamped rosbag
- `src/msgs_furata/` = custom ROS messages (e.g. `MotorSingleTelemetry`)
- `sim/FurataPendulum.py` = Python Furata pendulum dynamics sim (with LQR hook)
- `host_tests/test_templates.cpp` = runs on your computer (not the Teensy) to check the `FurataKFBase` matrix template helpers
- `config/m8325s_furata/` = fitted params as JSON (arm1/arm2 fits, cogging map, friction, LQR gains) plus residual models/plots
  - The analyzers write each JSON together with a matching C++ header in `Teensy_ODrive_PIO/lib/config/m8325s_furata/`
  - Fit pipeline: `MotorAnalyzer` (arm alone: `J1zz_hat`, `b1`, `fs1`) → `PendulumAnalyzer` (pendulum drop tests: `J2zz_hat`, `b2`, and optionally `fs2`) → `FurataAnalyzer` (full system: refits `J1zz_hat`, fits `J2yy_hat`, computes `sigma_a1` / `sigma_a2`)
  - The difference is in the PENDULUM model (`PendulumAnalyzer`): the arm1 fit is identical, and `MotorAnalyzer` writes it to both `arm1` and `arm1_fs2`
  - **non-`_fs` (`arm1`, `arm2`)** = pendulum fit with viscous damping only (`b2`). This set has been through the full `FurataAnalyzer` step (`withFs=False`). `Arm1Config` / `Arm2Config` in C++
  - **`_fs2` (`arm1_fs2`, `arm2_fs2`)** = pendulum fit with viscous damping + Coulomb friction `fs2*tanh(fs2_k*t2d)`, which gives different `J2zz_hat` and `b2`. This set has NOT been through `FurataAnalyzer` (that would be `withFs=True`): no `J2yy_hat`, no `sigma_a`s, and `J1zz_hat` is still the arm-only `MotorAnalyzer` value. `Arm1Fs2Config` / `Arm2Fs2Config` in C++
  - **`_fs` (`arm1_fs`, `arm2_fs`)** = OLD name for `_fs2`, renamed in `faa6870`. Stale leftovers: nothing reads them, and they have no C++ headers
  - **Currently used:** the non-`_fs` ones. `furata_balance`, `test_ukf` and the state machine include `arm1.hpp` / `arm2.hpp` ("No fs2 for now, to match LQR"), and friction comp takes `fs1` from `Arm1Config`. The `_fs2` headers exist, but nothing includes them
- `buildsource.sh` = `colcon build` + source in `~/ws_ros2_odrive`

---

## Notes
- Odrive values should be in REVS, not RADS as of 2026-08-30
- Odrive frame for everything except CURRENT is FLIPPED from your (the std, i.e. CCW positive) sign convention
- Code generally expects Teensy on ACM1 and Odrive on ACM0

### Odrive Onboard Cogging Notes
- Anytime you calibrate, ONBOARD cogging map goes by-by. Make sure its loaded, if you want it
- The Odrive onboard cogging map is kind of a black box. But in theory, you could load your own 1024 value map (which you scale)
- Once its on there, tho, I don't know what telemetry values it appears in vs not (i.e. setpoint vs actual). And it runs ALWAYS whenever you give it a torque command
- There may be some stability issues with Odrive cogging comp. Motor moves a lot if you are moving but set torque to 0 (and sometimes speed increases to infinity).
