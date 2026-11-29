/*
 * STUDENT CODE - OPTIONAL - EDIT, REPLACE, OR DELETE
 *
 * Stores every debris discovery and answers range questions such as
 * "how much debris is on robot r's path between segments a and b?"
 *
 * Data structure: one sorted vector of debris segments per robot.
 *  - Robots only drive forward, so a robot finds its debris in increasing
 *    segment order. push_back keeps each vector sorted at O(1) per insert.
 *  - Since each vector is sorted, counting debris in [a, b] is two binary
 *    searches (lower_bound / upper_bound): O(log k).
 *  - Indexing by robot number is O(1) and was lighter on memory than a hash
 *    map in the 100k-robot test (no per-entry node overhead).
 */

#pragma once

#include <vector>

#include "mothership.h"

class SeafloorSurvey
{
public:
  void setRobotCount(int count);

  void recordDebris(Location location);

  // Debris within SIGNAL_RANGE of location.segment on the robot's path and
  // its left and right neighbors' paths (the assignment's signal strength).
  int getSignalStrength(Location location) const;

  // Same as above with a custom range.
  int countNearby(Location location, int range) const;

  // Debris found on one robot's path with low <= segment <= high.
  int countInRange(int robot, int low, int high) const;

  // The robot and its two neighbors (robots sit in a circle, so the ends
  // wrap around). Duplicates removed for very small robot counts.
  std::vector<int> affectedRobots(int robot) const;

private:
  int robotCount = 0;
  std::vector<std::vector<int>> debrisByRobot;
};