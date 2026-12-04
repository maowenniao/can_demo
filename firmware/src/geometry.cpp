#include "geometry.h"

#include <math.h>

namespace gimbal {

GapResult theta_from_gap(double arm_length_mm, double gap_mm) {
  GapResult result;
  if (!(arm_length_mm > 0.0)) {
    result.error = "臂长 l 必须大于 0";
    return result;
  }
  if (gap_mm < 0.0 || gap_mm > arm_length_mm) {
    result.error = "剩余间隙 d 必须在 0 与臂长 l 之间";
    return result;
  }
  double arg = 1.0 - gap_mm / arm_length_mm;
  if (arg > 1.0) {
    arg = 1.0;
  } else if (arg < -1.0) {
    arg = -1.0;
  }
  result.theta_deg = asin(arg) * (180.0 / M_PI);
  result.ok = true;
  return result;
}

ThetaResult gap_from_theta(double arm_length_mm, double theta_deg) {
  ThetaResult result;
  if (!(arm_length_mm > 0.0)) {
    result.error = "臂长 l 必须大于 0";
    return result;
  }
  if (theta_deg < 0.0 || theta_deg > 90.0) {
    result.error = "θ 必须在顺时针 0–90°";
    return result;
  }
  result.gap_mm = arm_length_mm * (1.0 - sin(theta_deg * (M_PI / 180.0)));
  result.ok = true;
  return result;
}

}  // namespace gimbal
