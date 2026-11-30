/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>

namespace
{
  constexpr int BASE_BATCH = 2000;
  constexpr int MAX_BATCH = 5000;

  constexpr int SIGNAL_WEIGHT = 1000;
  constexpr int MAX_SIGNAL_BONUS = 100000;
}

Search::Search(Mothership &mothership)
    : mothership(mothership), robotNum(0)
// , robotSelector(mothership, seafloorSurvey) /* EXAMPLE
{
}

int Search::leftNeighbor(int robot) const
{
  return (robot + robotNum - 1) % robotNum;
}

int Search::rightNeighbor(int robot) const
{
    return (robot + 1) % robotNum;
}

int Search::countDebris(int robot, int segment) const{
  const std::vector<int> &locations = debris[robot];

  auto first = std::lower_bound(
    locations.begin(), locations.end(), segment - SIGNAL_RANGE);

    auto last = std::upper_bound(locations.begin(), locations.end(), segment + SIGNAL_RANGE);

    return static_cast<int>(last - first);
}

int Search::getSignalStrength(int robot) const{
  int segment = positions[robot];

  int signal = countDebris(robot, segment);

  int left = leftNeighbor(robot);
  int right = rightNeighbor(robot);

  if(left != robot){
    signal += countDebris(left, segment);
  }

  if(right != robot && right != left){
    signal += countDebris(right, segment);
  }

  return signal;
}

int Search::calculateScore(int robot) const{
  int signal = getSignalStrength(robot);

  int bonus = std::min(signal * SIGNAL_WEIGHT, MAX_SIGNAL_BONUS);

  return positions[robot] - bonus;
}

void Search::updatePriority(int robot){
  if(positions[robot] >= lastSegments[robot]){
    return;
  }

  int newScore = calculateScore(robot);

  if(newScore == scores[robot]){
    return;
  }

  robotPriorities.erase(RobotPrio{robot, scores[robot]});

  scores[robot] = newScore;

  robotPriorities.insert(RobotPrio{robot, newScore});

}

void Search::initialize(){
  robotNum = mothership.getRobotCount();

  positions.resize(robotNum);
  lastSegments.assign(robotNum, TETHER_LENGTH);
  scores.assign(robotNum, 0);

  debris.clear();
  debris.resize(robotNum);

  robotPriorities.clear();

  for(const Location &abyss : mothership.getAbysses()){
    lastSegments[abyss.robot] = std::min(lastSegments[abyss.robot], abyss.segment - 1);
  }

  for(int robot = 0; robot < robotNum; ++robot){
    positions[robot] = mothership.getRobotPosition(robot);

    if(positions[robot] < lastSegments[robot]){
      scores[robot] = calculateScore(robot);

      robotPriorities.insert(RobotPrio{robot, scores[robot]});
    }
  }
}

SearchResult Search::findShipwreck()
{
  initialize();

  while(!robotPriorities.empty()){
    auto best = robotPriorities.begin();

    int robot = best->robot;
    int active = mothership.getActiveRobot();

    if(active >= 0 && active < robotNum && positions[active] < lastSegments[active]){
      int adjustedScore = scores[active] - SWITCH_COST;

      if(adjustedScore <= best->score){
        robot = active;
      }
    }

    robotPriorities.erase(RobotPrio{robot, scores[robot]});

    if(active != robot){
      mothership.switchToRobot(robot);
    }

    int startPosition = positions[robot];

    int batchEnd = std::min(startPosition + BASE_BATCH, lastSegments[robot]);

    int maxEnd = std::min(startPosition + MAX_BATCH, lastSegments[robot]);

    bool foundDebris = false;

    while(positions[robot] < batchEnd){
      int safeDistance = batchEnd - positions[robot];

      int driveDistance = std::min(MAX_SEGMENTS_PER_DRIVE, safeDistance);

      DriveResult result = mothership.driveActiveRobot(driveDistance);

      positions[robot] = mothership.getRobotPosition(robot);

      if(result.reason == DriveStopReason::ShipwreckFound){
        return SearchResult{true, Location{robot, positions[robot]}};
        }
      
      if(result.reason == DriveStopReason::DebrisFound){
        debris[robot].push_back(positions[robot]);

        foundDebris = true;

        batchEnd = std::min(maxEnd, std::max(batchEnd, positions[robot] + SIGNAL_RANGE));
      }

      if(positions[robot] >= batchEnd && batchEnd < maxEnd && getSignalStrength(robot) > 0){
        batchEnd = std::min(maxEnd, batchEnd + MAX_SEGMENTS_PER_DRIVE);
      }
    }

    if(foundDebris){
      int left = leftNeighbor(robot);
      int right = rightNeighbor(robot);

      if(left != robot){
        updatePriority(left);
      }

      if(right != robot && right != left){
        updatePriority(right);
      }
    }

    if(positions[robot] < lastSegments[robot]){
      scores[robot] = calculateScore(robot);

      robotPriorities.insert(RobotPrio{robot, scores[robot]});
    }
  }
  return SearchResult{false, Location{}};
}
