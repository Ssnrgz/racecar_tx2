#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "racecar_autonomy/waypoint.hpp"
#include "racecar_autonomy/waypoint_loader.hpp"

using racecar_autonomy::Waypoint2D;
using racecar_autonomy::computeRouteLength;
using racecar_autonomy::computeWaypointYaw;
using racecar_autonomy::loadWaypointsFromFile;
using racecar_autonomy::parseFlatWaypointArray;
using racecar_autonomy::saveWaypointsToFile;

TEST(WaypointGeometryTest, ParsesSaitv1SevenPoints)
{
  const std::vector<double> flat = {
    2.661, -0.016,
    5.368, -0.056,
    7.316,  1.162,
    5.427,  2.876,
    2.749,  2.825,
    0.660,  2.614,
    0.463,  0.385
  };
  const auto res = parseFlatWaypointArray(flat);
  ASSERT_TRUE(res.ok) << res.message;
  ASSERT_EQ(res.waypoints.size(), 7U);
  EXPECT_NEAR(res.waypoints[0].x, 2.661, 1e-6);
  EXPECT_NEAR(res.waypoints[6].y, 0.385, 1e-6);

  const double closed_len = computeRouteLength(res.waypoints, true);
  const double open_len = computeRouteLength(res.waypoints, false);
  EXPECT_GT(closed_len, open_len);
  EXPECT_GT(closed_len, 15.0);
}

TEST(WaypointGeometryTest, RejectsOddFlatArray)
{
  const auto res = parseFlatWaypointArray({1.0, 2.0, 3.0});
  EXPECT_FALSE(res.ok);
}

TEST(WaypointGeometryTest, ComputesClosedLoopYaw)
{
  const std::vector<Waypoint2D> square = {
    {0.0, 0.0, std::nullopt},
    {1.0, 0.0, std::nullopt},
    {1.0, 1.0, std::nullopt},
    {0.0, 1.0, std::nullopt}
  };
  EXPECT_NEAR(computeWaypointYaw(square, 0, true), -M_PI / 2.0, 1e-6);
  EXPECT_NEAR(computeWaypointYaw(square, 1, true), 0.0, 1e-6);
  EXPECT_NEAR(computeWaypointYaw(square, 2, true), M_PI / 2.0, 1e-6);
  EXPECT_NEAR(computeWaypointYaw(square, 3, true), M_PI, 1e-6);
}

TEST(WaypointLoaderTest, SaveAndLoadRoundTrip)
{
  const std::string tmp = "/tmp/test_racecar_autonomy_waypoints.txt";
  const std::vector<Waypoint2D> original = {
    {2.661, -0.016, std::nullopt},
    {5.368, -0.056, 0.125}
  };
  std::string err;
  ASSERT_TRUE(saveWaypointsToFile(tmp, original, "map", err)) << err;

  const auto loaded = loadWaypointsFromFile(tmp);
  std::remove(tmp.c_str());

  ASSERT_TRUE(loaded.ok) << loaded.message;
  ASSERT_EQ(loaded.waypoints.size(), 2U);
  EXPECT_NEAR(loaded.waypoints[0].x, 2.661, 1e-3);
  EXPECT_FALSE(loaded.waypoints[0].yaw.has_value());
  ASSERT_TRUE(loaded.waypoints[1].yaw.has_value());
  EXPECT_NEAR(*loaded.waypoints[1].yaw, 0.125, 1e-3);
}
