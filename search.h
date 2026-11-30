/*
 * STUDENT CODE - EDIT THIS FILE
 * Keep the class name and required interface.
 * Otherwise, add or change any data members or
 * member functions.
 */

#pragma once

#include "mothership.h"
#include "seafloor_survey.h"

#include <vector>
#include <set>


// #include "examples/robot_selector.h" // EXAMPLE

class Search
{
public:
  explicit Search(Mothership &mothership); // REQUIRED

  SearchResult findShipwreck(); // REQUIRED

private:
  Mothership &mothership; // REQUIRED

  struct RobotPrio{
    int robot;
    int score;

    bool operator<(const RobotPrio &subject) const{
      if(score != subject.score){
        return score < subject.score;
      }

      return robot < subject.robot;
    }
  };

  int robotNum;

  std::vector<int> positions;
  std::vector<int> lastSegments;
  std::vector<int> scores;

  std::vector<std::vector<int>> debris;

  std::set<RobotPrio> robotPriorities;

  int leftNeighbor(int robot) const;
  int rightNeighbor(int robot) const;

  int countDebris(int robot, int segment) const;
  int getSignalStrength(int robot) const;
  int calculateScore(int robot) const;

  void updatePriority(int robot);
  void initialize();


  // int robotsExplored = 0; // EXAMPLE
  // RobotSelector robotSelector; // EXAMPLE

  // bool isReachable(int robot) const; // EXAMPLE
};
