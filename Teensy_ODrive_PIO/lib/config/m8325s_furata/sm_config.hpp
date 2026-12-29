#pragma once

#include <cstdint>
#include <m8325s_furata/arm2.hpp>

/*
 * SMConfig -- thresholds / constants for FurataStateMachine
 * ---------------------------------------------------------
 * Every value marked TODO is a PLACEHOLDER. Tune / verify on hardware.
 *
 * Angle conventions (match FurataKFBase):
 *   t1  : motor/arm angle [rad]
 *   t2  : RAW pendulum angle [rad], 0 = hanging down, pi = upright
 *   dt2 : wrap(t2 - pi), pendulum angle FROM UPRIGHT [rad]
 */

namespace SMConfig {

// ---- Timing ----
constexpr float    DT_S  = 0.001f;   // [s]  must match the KF dt and main's loop period
constexpr uint32_t DT_US = 1000;     // [us]

// ---- Pendulum encoder ----
constexpr float RAD_PER_PULSE = (2.0f * 3.14159265358979f) / 2400.0f;  // empirically 2400 pulses/rev
constexpr float ENC_SIGN      = 1.0f;   // Verified that +t2 direction matches the model's +t2

// ---- ODrive ----
constexpr float ANTICOG_PCT = 1.0f;     // same as your SID mains

// ---- Actuation ----
constexpr float TAU_MAX = 1.0f;         // [N-m] hard torque clamp applied every tick.

// ---- PEND_SETTLED guards for starting SWING_UP ----
constexpr float START_MAX_T2  = 0.20f;  // [rad]   |t2|  (raw, from hanging)
constexpr float START_MAX_T2D = 0.10f;  // TODO [rad/s] |t2d|

// ---- SWING_UP ----
constexpr uint32_t SWINGUP_TIMEOUT_MS = 15000;  // TODO [ms] give up -> IDLE
constexpr uint32_t SWINGUP_KICK_TIME  = 5;      // [ms]
constexpr float SWINGUP_KICK_TORQUE   = 0.1;    // [N-m]
constexpr float SWINGUP_GAIN          = 10.0f;  // TODO energy-pumping gain (0 = hand catch)

// TODO: try energy offset to improve swingup. Paper suggests 10-20% "energy excess", likely of 2*mgl2
// Law then is -SWINGUP_GAIN * (energy - SWINGUP_ENERGY_OFFSET) * x[3] * cosf(x[1])
constexpr float SWINGUP_ENERGY_OFFSET = 0.1f*2.0f*Arm2Config::m2*9.81f*Arm2Config::l2;  // [J]

// ---- SWING_UP -> BALANCE (catch) ----
enum class SwingType : uint8_t {
    ENERGY_STD = 0,
    CENTER_PD = 1,
};
constexpr float s_kp = 0.8;  // Proportional gain for a push to catch near center
constexpr float s_kd = 0.03;  // Derivative gain

constexpr SwingType SWING_CONTROLLER = SwingType::ENERGY_STD;  // Change to implement other swing up controllers
constexpr bool CENTER_AT_CATCH = false;    // Flag for whether to balance pendulum about start-up, or, catch point. Currently unused

constexpr float CATCH_ANGLE    = 0.50f;    // [rad]   |dt2| below this ...
constexpr float CATCH_RATE     = 3.0f;     // [rad/s] ... AND |t2d| below this

// ---- BALANCE -> IDLE (fell) ----
constexpr float FALL_ANGLE = 0.60f;     // [rad] |dt2| above this

// ---- RESET (for forcing runs) ----
constexpr uint32_t TIMEOUT_TO_FALL_MS = UINT32_MAX; // [ms]. UINT32_MAX disables. For forcing multiple runs for data logging
constexpr float RESET_TORQUE = 0.075; // [N-m]
constexpr uint32_t TIMEOUT_IN_RESET_MS = 200; // [ms]. Time giving torque to force pendulum to fall

// ---- Faults (any active state -> FAULT) ----
constexpr float    T1_LIMIT             = 6.28f;  // TODO [rad] |t1| above this (arm wandered off)
constexpr uint32_t HEARTBEAT_TIMEOUT_MS = 300;    // ODrive heartbeat default period is 100 ms

// ---- Filter (re)seeding: P[0|0] used by begin() and BALANCE entry ----
// Diagonal only. Order: [t1, dt2, t1d, t2d]
constexpr float POS_SIGMA_0 = 0.01f;     // [rad] 
constexpr float VEL_SIGMA_0 = 0.1f;      // [rad/s]
constexpr float P0_DIAG[4] = {(POS_SIGMA_0*POS_SIGMA_0),
                              (POS_SIGMA_0*POS_SIGMA_0),
                              (VEL_SIGMA_0*VEL_SIGMA_0),
                              (VEL_SIGMA_0*VEL_SIGMA_0)};

} // namespace SMConfig
