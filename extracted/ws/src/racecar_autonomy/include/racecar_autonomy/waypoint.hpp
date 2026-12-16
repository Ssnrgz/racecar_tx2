#ifndef RACECAR_AUTONOMY__WAYPOINT_HPP_
#define RACECAR_AUTONOMY__WAYPOINT_HPP_

#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

namespace racecar_autonomy
{

struct Waypoint2D
{
  double x{0.0};
  double y{0.0};
  std::optional<double> yaw{};  // If unset, computed automatically toward next waypoint
};

inline bool isFiniteWaypoint(const Waypoint2D & wp) noexcept
{
  if (!std::isfinite(wp.x) || !std::isfinite(wp.y)) {
    return false;
  }
  return !wp.yaw.has_value() || std::isfinite(*wp.yaw);
}

inline double distance2D(const Waypoint2D & a, const Waypoint2D & b) noexcept
{
  return std::hypot(b.x - a.x, b.y - a.y);
}

/// Computes arrival heading (rad) for waypoint `index` in a route.
/// Uses explicit yaw if provided; otherwise aligns with the INCOMING segment
/// (prev -> cur) so SmacPlannerHybrid plans straight lines without outward swings.
inline double computeWaypointYaw(
  const std::vector<Waypoint2D> & route,
  std::size_t index,
  bool closed_loop) noexcept
{
  if (route.empty() || index >= route.size()) {
    return 0.0;
  }
  if (route[index].yaw.has_value()) {
    return *route[index].yaw;
  }
  if (route.size() < 2U) {
    return 0.0;
  }

  if (index > 0U) {
    const auto & prev = route[index - 1U];
    const auto & cur = route[index];
    return std::atan2(cur.y - prev.y, cur.x - prev.x);
  }
  if (closed_loop) {
    const auto & prev = route.back();
    const auto & cur = route[0U];
    return std::atan2(cur.y - prev.y, cur.x - prev.x);
  }
  const auto & cur = route[0U];
  const auto & nxt = route[1U];
  return std::atan2(nxt.y - cur.y, nxt.x - cur.x);
}

/// Total route length in meters (includes closing segment if closed_loop is true).
inline double computeRouteLength(
  const std::vector<Waypoint2D> & route,
  bool closed_loop) noexcept
{
  if (route.size() < 2U) {
    return 0.0;
  }
  double total = 0.0;
  for (std::size_t i = 0U; i + 1U < route.size(); ++i) {
    total += distance2D(route[i], route[i + 1U]);
  }
  if (closed_loop) {
    total += distance2D(route.back(), route.front());
  }
  return total;
}

}  // namespace racecar_autonomy

#endif  // RACECAR_AUTONOMY__WAYPOINT_HPP_
