// Proposed standalone helper; no ROS or Eigen dependencies.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace eaik_kinematics_plugin::detail
{
constexpr double kTau = 6.283185307179586476925286766559;
constexpr double kProjectionEpsilon = 1e-12;
struct Interval
{
  double lo, hi;
};

// For a continuous joint use the seed-centred shortest-angle chart; normalize
// the output only after projection. Bounded joints use their actual coordinates.
inline Interval effectiveInterval(double seed, double lower, double upper,
                                  bool continuous, double consistency)
{
  if (continuous)
  {
    const double radius = std::min(kTau / 2, consistency);
    return { seed - radius, seed + radius };
  }
  return { std::max(lower, seed - consistency), std::min(upper, seed + consistency) };
}

// Return the seed-optimal point and endpoints of every feasible winding.
// Endpoints supply additional callback candidates, not an exhaustive search.
inline std::vector<std::array<double, 2>> projectFamily(double c, int sign,
    double s4, double s6, Interval j4, Interval j6)
{
  std::vector<std::array<double, 2>> out;
  if (j4.lo > j4.hi || j6.lo > j6.hi || (sign != 1 && sign != -1))
    return out;
  const double lo = j4.lo + (sign == 1 ? j6.lo : -j6.hi);
  const double hi = j4.hi + (sign == 1 ? j6.hi : -j6.lo);
  const double first = std::ceil((lo - c - kProjectionEpsilon) / kTau);
  const double last = std::floor((hi - c + kProjectionEpsilon) / kTau);
  if (!std::isfinite(first) || !std::isfinite(last))
    return out;
  for (double k = first; k <= last; k += 1.0)
  {
    const double C = c + kTau * k;
    const double a = std::max(j4.lo, C + (sign == 1 ? -j6.hi : j6.lo));
    const double b = std::min(j4.hi, C + (sign == 1 ? -j6.lo : j6.hi));
    if (a > b + kProjectionEpsilon)
      continue;
    const double left = std::min(a, b), right = std::max(a, b);
    const double best = std::clamp(0.5 * (s4 + C - sign * s6), left, right);
    for (double x : { best, left, right })
    {
      const double y = sign * (C - x);
      if (x < j4.lo - kProjectionEpsilon || x > j4.hi + kProjectionEpsilon ||
          y < j6.lo - kProjectionEpsilon || y > j6.hi + kProjectionEpsilon)
        continue;
      const std::array<double, 2> pair{ x, y };
      if (std::none_of(out.begin(), out.end(), [&](const auto& p) {
            return std::abs(p[0] - x) <= kProjectionEpsilon && std::abs(p[1] - y) <= kProjectionEpsilon;
          }))
        out.push_back(pair);
    }
    if (k == last || k + 1.0 == k)
      break;
  }
  return out;
}
}  // namespace eaik_kinematics_plugin::detail
