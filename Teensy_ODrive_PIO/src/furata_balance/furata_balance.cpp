#include <Arduino.h>
#include <Encoder.h>

#include <FurataUKF.hpp>
#include <FurataStateMachine.hpp>

#include <m8325s_furata/cogging_config.hpp>
#include <m8325s_furata/friction_comp.hpp>
#include <m8325s_furata/arm1.hpp>  // No fs2 for now, to match LQR
#include <m8325s_furata/arm2.hpp>
#include <m8325s_furata/sm_config.hpp>

/*
 * furata_balance -- main for the state-machine-driven Furata pendulum
 * -------------------------------------------------------------------
 * main's only jobs:
 *   1. Build the objects (filter choice + tuning + encoder pins live HERE)
 *   2. setup(): sm.begin()   (all hardware init happens inside, once)
 *   3. loop():  run the clock, call sm.tick() every DT
 *
 * Swap filter: change FurataUKF -> FurataEKF / FurataKF below.
 * The SM only sees FurataKFBase&.
 */

/* ---- Encoder ---- */
constexpr int ENC_PIN_A = 2;
constexpr int ENC_PIN_B = 3;
Encoder pendEncoder(ENC_PIN_A, ENC_PIN_B);

/* ---- Ffwd stuff ----*/
FrictionCompParams fcp = {
    FrictionCompConfig::FS,
    FrictionCompConfig::PCT,
    FrictionCompConfig::V_TH_HI,
    FrictionCompConfig::V_TH_LO,
    FrictionCompConfig::V_S,
    FrictionCompConfig::TAU_TH,
    FrictionCompConfig::TAU_S,
};
#define ANTICOG_PERCENT_TO_USE 1.0 // No scaling seems to be smoothest - TP 2026-07-29

/* ---- Filter params ---- */
FurataParams makeParams() {
    FurataParams p{};
    p.J1zz_hat = Arm1Config::J1zz_hat;
    p.b1       = Arm1Config::b1;
    p.L_1      = Arm1Config::L_1;
    p.J2zz_hat = Arm2Config::J2zz_hat;
    p.J2yy_hat = Arm2Config::J2yy_hat;
    p.J2xx     = Arm2Config::J2xx;
    p.b2       = Arm2Config::b2;
    p.m2       = Arm2Config::m2;
    p.l2       = Arm2Config::l2;
    return p;
}

/* ---- Filter tuning ----
 * State order: [t1, dt2, t1d, t2d].  x0/P0 only matter until begin() reseeds
 * from measurements (see FurataStateMachine::_seedFilterFromMeasurements).
 * 
 * Uses values from test_ukf
 */
const float X0[FurataKFBase::NX] = {0.0, FurataKFBase::kPi, 0.0, 0.0};
const float pos_sigma_0 = 0.01, vel_sigma_0 = 0.1;
const float P0[FurataKFBase::NX][FurataKFBase::NX] = {
    {(pos_sigma_0*pos_sigma_0), 0.0, 0.0, 0.0},
    {0.0, (pos_sigma_0*pos_sigma_0), 0.0, 0.0},
    {0.0, 0.0, (vel_sigma_0*vel_sigma_0), 0.0},
    {0.0, 0.0, 0.0, (vel_sigma_0*vel_sigma_0)},
};

// Process Covariance Q - use fit data to start, and tune
// Entries in Q = covariance in accel estimate error σₐ = RMSE from Sys ID!
// Per FurataAnalyzer, Overall accel RMSE: motor 7.746, pendulum 9.282 (rad/s^2)
// velocity	Δv = σₐ·dt	(σₐ·dt)² ≈ 1e-6 · σₐ²
// position	Δx = ½σₐ·dt²	(½σₐ·dt²)² ≈ 2.5e-13 · σₐ²
// TODO: Tune further
const float sa1 = Arm1Config::sigma_a1, sa2 = Arm2Config::sigma_a2;
const float Q[FurataKFBase::NX][FurataKFBase::NX]{
    {(1e-9), 0.0, 0.0, 0.0}, // Floor to 1e-9, since otherwise too small
    {0.0, (1e-9), 0.0, 0.0},
    {0.0, 0.0, (sa1*SMConfig::DT_S)*(sa1*SMConfig::DT_S), 0.0},
    {0.0, 0.0, 0.0, (sa2*SMConfig::DT_S)*(sa2*SMConfig::DT_S)},
};

// Measurement Covariance R - based on encoder quantization
// t2 (2400 counts/rev): (2π/2400)²/12 ≈ 5.7e-7
// t1: (1024 counts/rev):(2π/1024)²/12 ≈ 3e-6.
// Because it's pre-filtered, the real noise is probably lower.
// Start at 1e-6 to 3e-6. TODO: Tune further.
const float R[FurataKFBase::NZ][FurataKFBase::NZ] = {{2e-6f, 0}, {0, 5.7e-7f}};

FurataUKF kf(makeParams(), SMConfig::DT_S, X0, P0, Q, R);  // alpha/beta/kappa: defaults

/* ---- State machine ---- */
FurataStateMachine sm(pendEncoder, kf);

/* ---- Clock ---- */
uint32_t t_prev = 0;

void setup() {
    sm.begin(fcp, CoggingConfig::cogging_map, ANTICOG_PERCENT_TO_USE);  // Starts in BOOT
    t_prev = micros();
}

void loop() {
    uint32_t now = micros();
    if (now - t_prev >= SMConfig::DT_US) {
        // TODO: decide overrun policy. Entry actions that call start/stop_motor_single()
        // block ~150 ms. "+= DT_US" would then fire a burst of catch-up ticks.
        //   Normal tick:  t_prev += SMConfig::DT_US;     (no drift)
        //   Overrun:      t_prev = now;                  (skip ahead)
        // e.g. if (now - t_prev > 2 * SMConfig::DT_US) t_prev = now; else t_prev += SMConfig::DT_US;
        t_prev = now;

        sm.tick();
    }
}
