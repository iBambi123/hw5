/*
 * STUDENT CODE - EDIT THIS FILE
 * Keep the class name and required interface.
 * Otherwise, add or change any data members or
 * member functions.
 */

#pragma once

#include <queue>
#include <unordered_map>
#include <vector>

#include "mothership.h"
#include "seafloor_survey.h"

class Search
{
public:
  explicit Search(Mothership &mothership); // REQUIRED

  SearchResult findShipwreck(); // REQUIRED

private:
  // Entry in the "most promising robot" max-heap: higher score = more
  // unusual amount of debris around the robot.
  struct Promise
  {
    double score;
    int robot;
    int version;

    bool operator<(const Promise &other) const
    {
      if (score != other.score)
      {
        return score < other.score;
      }
      return robot > other.robot;
    }
  };

  // Entry in the "least explored robot" min-heap: the robot that has driven
  // the shortest distance comes out first.
  struct Frontier
  {
    int position;
    int robot;
    int version;

    bool operator<(const Frontier &other) const
    {
      if (position != other.position)
      {
        return position > other.position; // reversed: smallest on top
      }
      return robot > other.robot;
    }
  };

  // Tuning knobs, chosen by testing against the provided scenarios.
  static constexpr int WINDOW = 16'000;       // segments of history used to judge debris density
  static constexpr double THRESHOLD = 1.0;    // how far above background counts as "promising"
  static constexpr int EXPLORE_CHUNK = 8'000; // drive per visit while sweeping outward
  static constexpr int FOLLOW_CHUNK = 2'000;  // drive per visit while following a lead

  Mothership &mothership; // REQUIRED

  SeafloorSurvey seafloorSurvey;

  int robotCount = 0;

  // robot -> last safe segment before its nearest abyss ahead.
  std::unordered_map<int, int> abyssLimit;

  // version[r] changes whenever robot r's state changes; heap entries with an
  // older version are stale and skipped (lazy deletion).
  std::vector<int> version;
  std::vector<bool> finished;

  // Running totals used to estimate the background debris rate.
  long long totalExplored = 0;
  long long totalDebris = 0;

  std::priority_queue<Promise> promising;
  std::priority_queue<Frontier> shallowest;

  void buildAbyssLimits();
  int lastSafeSegment(int robot) const;
  double backgroundRate() const;
  double score(int robot) const;
  void refresh(int robot);
  bool topPromise(Promise &best);
  bool topFrontier(Frontier &best);
  bool driveRobot(int robot, int budget, SearchResult &result);
};