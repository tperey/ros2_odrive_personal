#pragma once
#include "arm1.hpp"

namespace FrictionCompConfig {
constexpr float FS       = Arm1Config::fs1;  // [N-m] identified Coulomb friction (don't duplicate it)
constexpr float PCT      = 0.85f;              // TODO TUNE ON FURATA. was 0.85f in the working version
// Note Odrive velocity estimate mean RMS value is 0.120 rad/s. Use multiple for thresholds
constexpr float V_TH_HI  = 0.48f;              // [rad/s] enter MOVING above this. 4x RMS
constexpr float V_TH_LO  = 0.24f;              // [rad/s] leave MOVING below this. 2x RMS
constexpr float V_S      = 0.60f;              // [rad/s] for alternate MOVING comp, using tanh(vel/v_s);
constexpr float TAU_TH   = 0.08f;              // [N-m] breakaway only if |tau_cmd| > this. 0.01 on master. Note with K[1] = 7.117, a single encoder delta creates 0.0186 Nm
constexpr float TAU_S = 0.05f;                 // TODO TUNE [N-m] Alternate STATIC comp, using tanh(tau_cmd/tau_s)
}
