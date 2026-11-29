/*
 * STUDENT CODE - EDIT THIS FILE
 *
 * SEARCH HEURISTIC
 * ----------------
 * Every path has some random "background" debris, so finding a piece of
 * debris means little on its own. What matters is debris density: an area
 * with much MORE debris than usual is likely near a wreck.
 *
 * 1. Background rate: total debris found / total segments explored, updated
 *    as we go.
 *
 * 2. Score for a robot: look at the last WINDOW segments behind it on its own
 *    path, and the same depth range (+- WINDOW) on its two neighbors' paths,
 *    counting only parts that have been explored. Compare the debris found
 *    there with what the background rate predicts:
 *
 *        score = (found - expected) / sqrt(expected + 1)
 *
 *    This is roughly "how many standard deviations above normal". Dividing
 *    by sqrt(expected) means a lot of explored area must show a clear excess
 *    before it counts, so a couple of random pieces don't trigger a chase.
 *
 * 3. Each step:
 *      - If some robot's score >= THRESHOLD, it is following a lead: drive
 *        the highest-scoring robot FOLLOW_CHUNK segments.
 *      - Otherwise, sweep outward: drive the robot that has travelled the
 *        least by EXPLORE_CHUNK segments. Large chunks keep the 200-tick
 *        switch cost small compared with the driving.
 *    A false lead (former wreck site) runs out once the robot drives past
 *    it: its window fills with normal debris, the score drops, and the
 *    sweep resumes.
 *
 * 4. A robot is finished at its last safe segment (before its first abyss
 *    or at the tether limit). When every robot is finished, the wreck is not
 *    findable.
 *
 * DATA STRUCTURES
 * ---------------
 *  - Two binary heaps (std::priority_queue):
 *      promising:  max-heap by score  -> best lead in O(log N)
 *      shallowest: min-heap by distance travelled -> next robot to sweep
 *    Scores change as debris is found and a heap can't update an entry in
 *    place. So we push a new entry with a bumped version number and throw
 *    away stale entries when they reach the top (lazy deletion). Only robots
 *    above THRESHOLD enter the promising heap, which keeps it small.
 *  - std::unordered_map robot -> last safe segment: abysses are processed
 *    once, O(A), instead of scanning every abyss for every robot.
 *  - SeafloorSurvey: per-robot sorted vectors of debris, so counting the
 *    debris in a range is two binary searches, O(log k).
 */

#include "search.h"

#include <algorithm>
#include <cmath>

Search::Search(Mothership &mothership)
    : mothership(mothership)
{
}

void Search::buildAbyssLimits()
{
  for (const Location &abyss : mothership.getAbysses())
  {
    if (abyss.robot < 0 || abyss.robot >= robotCount)
    {
      continue;
    }
    // An abyss behind the robot can never be reached.
    if (abyss.segment <= mothership.getRobotPosition(abyss.robot))
    {
      continue;
    }
    const int safe = abyss.segment - 1;
    auto it = abyssLimit.find(abyss.robot);
    if (it == abyssLimit.end())
    {
      abyssLimit.emplace(abyss.robot, safe);
    }
    else
    {
      it->second = std::min(it->second, safe);
    }
  }
}

int Search::lastSafeSegment(int robot) const
{
  auto it = abyssLimit.find(robot);
  if (it == abyssLimit.end())
  {
    return TETHER_LENGTH;
  }
  return std::min(TETHER_LENGTH, it->second);
}

double Search::backgroundRate() const
{
  // Small constants keep the estimate sensible before much is explored.
  return (totalDebris + 1.0) / (totalExplored + 1000.0);
}

double Search::score(int robot) const
{
  const int position = mothership.getRobotPosition(robot);
  double found = 0;
  double explored = 0;
  for (int path : seafloorSurvey.affectedRobots(robot))
  {
    const int low = std::max(1, position - WINDOW);
    // Own path: only behind the robot. Neighbors: around the same depth,
    // including anything they have already explored ahead of this robot.
    const int high = (path == robot) ? position : position + WINDOW;
    const int reached = std::min(high, mothership.getRobotPosition(path));
    if (reached < low)
    {
      continue; // nothing explored in this range yet
    }
    explored += reached - low + 1;
    found += seafloorSurvey.countInRange(path, low, reached);
  }
  const double expected = backgroundRate() * explored;
  return (found - expected) / std::sqrt(expected + 1.0);
}

void Search::refresh(int robot)
{
  if (finished[robot])
  {
    return;
  }
  const int position = mothership.getRobotPosition(robot);
  if (position >= lastSafeSegment(robot))
  {
    finished[robot] = true;
    return;
  }
  ++version[robot];
  const double robotScore = score(robot);
  if (robotScore >= THRESHOLD)
  {
    promising.push(Promise{robotScore, robot, version[robot]});
  }
  shallowest.push(Frontier{position, robot, version[robot]});
}

bool Search::topPromise(Promise &best)
{
  while (!promising.empty())
  {
    const Promise &top = promising.top();
    if (!finished[top.robot] && top.version == version[top.robot])
    {
      best = top;
      return true;
    }
    promising.pop(); // stale entry
  }
  return false;
}

bool Search::topFrontier(Frontier &best)
{
  while (!shallowest.empty())
  {
    const Frontier &top = shallowest.top();
    if (!finished[top.robot] && top.version == version[top.robot])
    {
      best = top;
      return true;
    }
    shallowest.pop(); // stale entry
  }
  return false;
}

// Drives `robot` up to `budget` segments. Returns true if the wreck was found.
bool Search::driveRobot(int robot, int budget, SearchResult &result)
{
  if (mothership.getActiveRobot() != robot)
  {
    mothership.switchToRobot(robot);
  }
  const int limit = lastSafeSegment(robot);
  int position = mothership.getRobotPosition(robot);

  while (budget > 0 && position < limit)
  {
    const int step = std::min({MAX_SEGMENTS_PER_DRIVE, limit - position, budget});
    const DriveResult drive = mothership.driveActiveRobot(step);
    position = mothership.getRobotPosition(robot);
    budget -= drive.segmentsMoved;
    totalExplored += drive.segmentsMoved;

    if (drive.reason == DriveStopReason::ShipwreckFound)
    {
      result = SearchResult{true, Location{robot, position}};
      return true;
    }
    if (drive.reason == DriveStopReason::DebrisFound)
    {
      ++totalDebris;
      seafloorSurvey.recordDebris({robot, position});
      // This debris also counts toward the neighbors' scores.
      for (int neighbor : seafloorSurvey.affectedRobots(robot))
      {
        if (neighbor != robot)
        {
          refresh(neighbor);
        }
      }
    }
    if (drive.segmentsMoved <= 0)
    {
      break; // safety: never loop forever
    }
  }

  refresh(robot);
  return false;
}

SearchResult Search::findShipwreck()
{
  robotCount = mothership.getRobotCount();
  seafloorSurvey.setRobotCount(robotCount);
  version.assign(robotCount, 0);
  finished.assign(robotCount, false);

  buildAbyssLimits();
  for (int robot = 0; robot < robotCount; ++robot)
  {
    refresh(robot);
  }

  SearchResult result{false, Location{}};
  while (true)
  {
    // 1. Follow the strongest lead, if there is one.
    Promise best{};
    if (topPromise(best))
    {
      // The background rate keeps changing, so make sure the stored score
      // is still accurate before acting on it.
      const double current = score(best.robot);
      if (current < best.score - 1e-9)
      {
        refresh(best.robot);
        continue;
      }
      if (driveRobot(best.robot, FOLLOW_CHUNK, result))
      {
        return result;
      }
      continue;
    }

    // 2. No lead: keep sweeping outward from the least-explored robot.
    Frontier next{};
    if (!topFrontier(next))
    {
      break; // every robot has reached the end of its safe path
    }
    if (driveRobot(next.robot, EXPLORE_CHUNK, result))
    {
      return result;
    }
  }

  return SearchResult{false, Location{}};
}