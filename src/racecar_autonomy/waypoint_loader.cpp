#include "racecar_autonomy/waypoint_loader.hpp"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace racecar_autonomy
{

LoadResult loadWaypointsFromFile(const std::string & path)
{
  LoadResult result;
  std::ifstream in(path);
  if (!in.is_open()) {
    result.message = "Unable to open waypoint file: " + path;
    return result;
  }

  std::string line;
  std::size_t line_no = 0U;
  while (std::getline(in, line)) {
    ++line_no;
    const auto first = line.find_first_not_of(" \t\r\n");
    if (first == std::string::npos || line[first] == '#') {
      continue;
    }

    std::istringstream iss(line.substr(first));
    Waypoint2D wp;
    if (!(iss >> wp.x >> wp.y)) {
      result.message = "Malformed waypoint at line " + std::to_string(line_no) + " in " + path;
      result.waypoints.clear();
      return result;
    }
    double yaw_val = 0.0;
    if (iss >> yaw_val) {
      wp.yaw = yaw_val;
    }
    if (!isFiniteWaypoint(wp)) {
      result.message = "Non-finite waypoint at line " + std::to_string(line_no) + " in " + path;
      result.waypoints.clear();
      return result;
    }
    result.waypoints.push_back(wp);
  }

  if (result.waypoints.empty()) {
    result.message = "No waypoints found in file: " + path;
    return result;
  }

  result.ok = true;
  result.message = "Loaded " + std::to_string(result.waypoints.size()) + " waypoints from " + path;
  return result;
}

bool saveWaypointsToFile(
  const std::string & path,
  const std::vector<Waypoint2D> & waypoints,
  const std::string & frame_id,
  std::string & error_out)
{
  if (waypoints.empty()) {
    error_out = "Cannot save an empty waypoint list.";
    return false;
  }

  std::ofstream out(path);
  if (!out.is_open()) {
    error_out = "Unable to open file for writing: " + path;
    return false;
  }

  out << std::fixed << std::setprecision(3);
  out << "# x y [yaw_rad] (frame: " << frame_id << ")\n";
  for (const auto & wp : waypoints) {
    out << wp.x << ' ' << wp.y;
    if (wp.yaw.has_value()) {
      out << ' ' << *wp.yaw;
    }
    out << '\n';
  }

  if (!out.good()) {
    error_out = "I/O error while writing waypoint file: " + path;
    return false;
  }

  return true;
}

LoadResult parseFlatWaypointArray(const std::vector<double> & flat_xy)
{
  LoadResult result;
  if (flat_xy.empty()) {
    result.message = "Flat waypoint parameter array is empty.";
    return result;
  }
  if (flat_xy.size() % 2U != 0U) {
    result.message = "Flat waypoint array must contain an even number of elements [x0, y0, ...].";
    return result;
  }

  result.waypoints.reserve(flat_xy.size() / 2U);
  for (std::size_t i = 0U; i < flat_xy.size(); i += 2U) {
    Waypoint2D wp{flat_xy[i], flat_xy[i + 1U], std::nullopt};
    if (!isFiniteWaypoint(wp)) {
      result.message = "Non-finite coordinate at waypoint index " + std::to_string(i / 2U);
      result.waypoints.clear();
      return result;
    }
    result.waypoints.push_back(wp);
  }

  result.ok = true;
  result.message = "Loaded " + std::to_string(result.waypoints.size()) +
    " waypoints from YAML parameters.";
  return result;
}

}  // namespace racecar_autonomy
