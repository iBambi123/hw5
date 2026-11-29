/*
 * STUDENT CODE - OPTIONAL - EDIT, REPLACE, OR DELETE
 */

#include "seafloor_survey.h"

#include <algorithm>

void SeafloorSurvey::setRobotCount(int count)
{
  robotCount = count;
  debrisByRobot.assign(count, {});
}

void SeafloorSurvey::recordDebris(Location location)
{
  if (location.robot < 0 || location.robot >= robotCount)
  {
    return;
  }
  std::vector<int> &segments = debrisByRobot[location.robot];
  // Normally the newest debris is the farthest out, so this is a push_back.
  // The fallback keeps the vector sorted no matter what.
  if (segments.empty() || segments.back() < location.segment)
  {
    segments.push_back(location.segment);
  }
  else if (!std::binary_search(segments.begin(), segments.end(), location.segment))
  {
    segments.insert(std::lower_bound(segments.begin(), segments.end(), location.segment),
                    location.segment);
  }
}

int SeafloorSurvey::countInRange(int robot, int low, int high) const
{
  if (robot < 0 || robot >= robotCount || low > high)
  {
    return 0;
  }
  const std::vector<int> &segments = debrisByRobot[robot];
  auto first = std::lower_bound(segments.begin(), segments.end(), low);
  auto last = std::upper_bound(segments.begin(), segments.end(), high);
  return static_cast<int>(last - first);
}

std::vector<int> SeafloorSurvey::affectedRobots(int robot) const
{
  std::vector<int> robots{robot};
  if (robotCount <= 1)
  {
    return robots;
  }
  const int left = (robot - 1 + robotCount) % robotCount;
  const int right = (robot + 1) % robotCount;
  robots.push_back(left);
  if (right != left)
  {
    robots.push_back(right);
  }
  return robots;
}

int SeafloorSurvey::countNearby(Location location, int range) const
{
  int total = 0;
  for (int robot : affectedRobots(location.robot))
  {
    total += countInRange(robot, location.segment - range, location.segment + range);
  }
  return total;
}

int SeafloorSurvey::getSignalStrength(Location location) const
{
  return countNearby(location, SIGNAL_RANGE);
}