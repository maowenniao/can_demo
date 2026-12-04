#pragma once

namespace gimbal {

struct GapResult {
  bool ok = false;
  double theta_deg = 0;
  const char* error = "";
};

struct ThetaResult {
  bool ok = false;
  double gap_mm = 0;
  const char* error = "";
};

// θ = arcsin(1 − d/l)，d = l·(1 − sin θ)。θ 为顺时针 0–90°。
GapResult theta_from_gap(double arm_length_mm, double gap_mm);
ThetaResult gap_from_theta(double arm_length_mm, double theta_deg);

}  // namespace gimbal
