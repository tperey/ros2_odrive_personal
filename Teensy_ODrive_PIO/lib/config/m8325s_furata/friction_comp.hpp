#pragma once
#include "arm1.hpp"

namespace FrictionCompConfig {
constexpr float FS       = Arm1Config::fs1;  // [N-m] identified Coulomb friction (don't duplicate it)
constexpr float PCT      = 0.7f;               // Tuned on raw sinusoid.
// Note Odrive velocity estimate mean RMS value is 0.120 rad/s. Use multiple for thresholds
constexpr float V_TH_HI  = 0.48f;              // [rad/s] enter MOVING above this. 4x RMS
constexpr float V_TH_LO  = 0.24f;              // [rad/s] leave MOVING below this. 2x RMS
constexpr float TAU_TH   = 0.01f;              // TODO TUNE ON FURATA [N-m]  breakaway only if |tau_cmd| > this
}
