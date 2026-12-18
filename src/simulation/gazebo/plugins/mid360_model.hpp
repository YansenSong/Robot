#pragma once
#include <algorithm>

namespace mid360 {
// Approximation through official 40m@10% and 70m@80% spec anchors.
// Not a calibrated material/lighting response curve.
inline double DetectionRange(double reflectivity, double configured_max) {
  const double response = reflectivity <= 0.1 ? 400.0*reflectivity :
    40.0+(reflectivity-0.1)*30.0/0.7;
  return std::min(configured_max, std::clamp(response, 0.0, 70.0));
}
// Model the published precision bounds as independent Gaussian sigma.
inline double RangeStddev(double distance, double far_sigma) {
  return far_sigma*(1.0+0.5*std::clamp((10.0-distance)/9.8, 0.0, 1.0));
}
}  // namespace mid360
