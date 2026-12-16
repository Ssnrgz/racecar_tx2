#ifndef RACECAR_AUTONOMY__WAYPOINT_LOADER_HPP_
#define RACECAR_AUTONOMY__WAYPOINT_LOADER_HPP_

#include <string>
#include <vector>

#include "racecar_autonomy/waypoint.hpp"

namespace racecar_autonomy
{

struct LoadResult
{
  bool ok{false};
  std::vector<Waypoint2D> waypoints;
  std::string message;
};

/// Loads waypoints from a plain-text file ("x y [yaw]" per line; '#' comments ignored).
LoadResult loadWaypointsFromFile(const std::string & path);

/// Saves waypoints to a plain-text file ("x y" or "x y yaw" per line).
bool saveWaypointsToFile(
  const std::string & path,
  const std::vector<Waypoint2D> & waypoints,
  const std::string & frame_id,
  std::string & error_out);

/// Parses flat double array [x0, y0, x1, y1, ...] (from ROS 2 YAML parameters).
LoadResult parseFlatWaypointArray(const std::vector<double> & flat_xy);

}  // namespace racecar_autonomy

#endif  // RACECAR_AUTONOMY__WAYPOINT_LOADER_HPP_
