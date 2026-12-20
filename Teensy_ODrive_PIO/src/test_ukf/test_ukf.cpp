#include <OdriveCANWrapper.hpp>
#include <Arduino.h>
#include <FurataUKF.hpp>

#include <m8325s_furata/cogging_config.hpp>
#include <m8325s_furata/friction_comp.hpp>
#include <m8325s_furata/arm1.hpp>  // No fs2 for now, to match LQR
#include <m8325s_furata/arm2.hpp>

// Setup
constexpr float dt_s = 0.001f;  // dt in SECONDS
uint32_t t_prev = 0, t_init = 0;

// Ffwd stuff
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

/* UKF STUFF*/
const FurataParams furata_p = {
    Arm1Config::J1zz_hat,
    Arm1Config::b1,
    Arm1Config::L_1,
    Arm2Config::J2zz_hat,
    Arm2Config::J2yy_hat,
    Arm2Config::J2xx,
    Arm2Config::b2,
    Arm2Config::m2,
    Arm2Config::l2,
    0.0,
    10.0f,
    9.81f,
};
float x0[FurataKFBase::NX] = {0.0, FurataKFBase::kPi, 0.0, 0.0};

// Measurement Covariance R - based on encoder quantization
// t2 (2400 counts/rev): (2π/2400)²/12 ≈ 5.7e-7
// t1: (1024 counts/rev):(2π/1024)²/12 ≈ 3e-6.
// Because it's pre-filtered, the real noise is probably lower.
// Start at 1e-6 to 3e-6.
const float R[FurataKFBase::NZ][FurataKFBase::NZ] = {{2e-6f, 0}, {0, 5.7e-7f}};

// Process Covariance Q - use fit data to start, and tune
// Entries in Q = covariance in accel estimate error σₐ = RMSE from Sys ID!
// Per FurataAnalyzer, Overall accel RMSE: motor 7.746, pendulum 9.282 (rad/s^2)
// velocity	Δv = σₐ·dt	(σₐ·dt)² ≈ 1e-6 · σₐ²
// position	Δx = ½σₐ·dt²	(½σₐ·dt²)² ≈ 2.5e-13 · σₐ²
const float sa1 = Arm1Config::sigma_a1, sa2 = Arm2Config::sigma_a2;
const float Q[FurataKFBase::NX][FurataKFBase::NX]{
    {(1e-9), 0.0, 0.0, 0.0}, // Floor to 1e-9, since otherwise too small
    {0.0, (1e-9), 0.0, 0.0},
    {0.0, 0.0, (sa1*dt_s)*(sa1*dt_s), 0.0},
    {0.0, 0.0, 0.0, (sa2*dt_s)*(sa2*dt_s)},
};

// Initial estimate Covariance P - based on how well you know initial state
// position: 0.01 rad
// velocity: 0.1 rad/s
const float pos_sigma_0 = 0.01, vel_sigma_0 = 0.1;
const float P0[FurataKFBase::NX][FurataKFBase::NX] = {
    {(pos_sigma_0*pos_sigma_0), 0.0, 0.0, 0.0},
    {0.0, (pos_sigma_0*pos_sigma_0), 0.0, 0.0},
    {0.0, 0.0, (vel_sigma_0*vel_sigma_0), 0.0},
    {0.0, 0.0, 0.0, (vel_sigma_0*vel_sigma_0)},
};

// Object
FurataUKF furata_ukf(furata_p, dt_s, x0, P0, Q, R); // Default alpha/beta/kappa

// Encoder
constexpr float RAD_PER_PULSE = (2.0f * FurataKFBase::kPi)/2400.0f;
constexpr float ENC_SIGN = 1.0f;
int enc1Pin = 2;
int enc2Pin = 3;
Encoder furata_encoder(enc1Pin, enc2Pin);
OdriveFeedback odrive_feedback;
FurataTelemetry furata_telemetry;

// Torque cmd
static float tau_setpoint = 0.0; // Default to ONLY feedforward to test smoothness
static float tau_prev = 0.0; // What SHOULD be used on THIS step for UKF (since assumes ZOH)

/* MAIN */
void setup() {
    // Odrive
    initialize_singleODCW();

    // Ffwd
    load_anticogging_config(CoggingConfig::cogging_map, ANTICOG_PERCENT_TO_USE, 0.0, 0.0);
    load_friction_comp(fcp);

    // UKF
    furata_encoder.write(0);
    poll_telemetry();
    convert_current_odrv0_feedback(odrive_feedback);
    x0[0] = odrive_feedback.pos_rad; // Seed with startup absolute value
    furata_ukf.reset(x0, P0); // Confirm initialized

    t_prev = micros();
    t_init = micros();
}

void loop() {
    static bool status_ok = true;
    while (status_ok) {
        // Enforce 1 Khz Loop
        uint32_t now = micros();
        if ( (now-t_prev) > (uint32_t) (dt_s * 1e6)) {
            // // Change to simulate other torque inputs. i.e. sine
            // float amp = 0.1;  // [N-m]
            // float sine_freq = 2.0f; // Freq of commanded wave in Hz
            // float t = 0.001 * millis();
            // float phase = t * (2*FurataKFBase::kPi) * sine_freq;
            tau_setpoint = 0.0; // amp*sinf(phase);

            // Command, and poll
            command_odrv0_torque(tau_setpoint);  

            // UKF
            convert_current_odrv0_feedback(odrive_feedback);
            float cur_t1 = odrive_feedback.pos_rad;
            float cur_t2 = ENC_SIGN*RAD_PER_PULSE*( (float) (furata_encoder.read()) );
            furata_ukf.step(tau_prev, cur_t1, cur_t2); // Assumes actual torque = torque setpoint PREV

            // Send telemetry
            furata_telemetry.tau_cmd = tau_setpoint; // Cmd is intended PREcompensation
            furata_telemetry.t1_meas = cur_t1;  // Raw measurements the UKF just used
            furata_telemetry.t2_meas = cur_t2;
            float cur_out[FurataKFBase::NX]{};
            furata_ukf.getState(cur_out);
            memcpy(furata_telemetry.x_hat, cur_out, sizeof(cur_out));
            sendTelemetry_furata(furata_telemetry);

            // Wrap-up cycle
            status_ok = check_for_shutdown_msg();
            t_prev = now;
            tau_prev = tau_setpoint;
        }
    }
}
