#include "rrtstar.h"
#include <iostream>
#include <ompl/base/SpaceInformation.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/config.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>

namespace ob = ompl::base;
namespace og = ompl::geometric;

void RRTstar::setResolution(const double& res)
{
  resolution_ = res;
}

void RRTstar::tuneConstants(double eta)
{

  eta_ = eta;
}

bool RRTstar::search(const Eigen::Vector3d& start_pt, const Eigen::Vector3d& end_pt)
{
  shortestPath_.clear();

  // Create 3D state space
  auto space = std::make_shared<ob::RealVectorStateSpace>(3);

  // Set bounds based on your map size
  ob::RealVectorBounds bounds(3);
  bounds.setLow(0, 0.0);
  bounds.setHigh(0, map_size_3d_(0));
  bounds.setLow(1, 0.0);
  bounds.setHigh(1, map_size_3d_(1));
  bounds.setLow(2, 0.0);
  bounds.setHigh(2, map_size_3d_(2));
  space->setBounds(bounds);

  // Create simple setup
  og::SimpleSetup ss(space);

  // Set state validity checker using your map
  ss.setStateValidityChecker([this](const ob::State* state) -> bool
                             {
                               const auto* state3D = state->as<ob::RealVectorStateSpace::StateType>();
                               Eigen::Vector3d pos((*state3D)[0], (*state3D)[1], (*state3D)[2]);
                               int occupancy = map_->getInflateOccupancy(pos);

                               // DEBUG: Print some validity checks
                               static int check_count = 0;
                               if (check_count < 10)
                               {
                                 std::cout << "Checking position: " << pos.transpose()
                                           << " -> occupancy: " << occupancy
                                           << " -> valid: " << (occupancy == 0) << std::endl;
                                 check_count++;
                               }

                               return occupancy == 0; // 0 = free, 1 = occupied, -1 = out of bounds
                             });

  // Set collision checking resolution
  ss.getSpaceInformation()->setStateValidityCheckingResolution(resolution_ / space->getMaximumExtent());

  // Set start and goal with fixed 0.05 tolerance
  ob::ScopedState<> start(space);
  start[0] = start_pt[0];
  start[1] = start_pt[1];
  start[2] = start_pt[2];

  ob::ScopedState<> goal(space);
  goal[0] = end_pt[0];
  goal[1] = end_pt[1];
  goal[2] = end_pt[2];

  ss.setStartAndGoalStates(start, goal, goal_radius_); // Fixed goal_radius_ unit tolerance

  // Create and configure RRT* planner
  auto planner = std::make_shared<og::RRTstar>(ss.getSpaceInformation());
  planner->setRange(eta_);
  // planner->setGoalBias(0.05);
  ss.setPlanner(planner);

  // Solve with maximum timeLimit_ seconds
  double planning_time = timeLimit_.count() / 1000.0;
  ob::PlannerStatus solved = ss.solve(planning_time);

  if (solved)
  {

    // ss.simplifySolution(); // uncomment if you want to simplify the path
    og::PathGeometric path = ss.getSolutionPath();

    // Convert to your format
    for (size_t i = 0; i < path.getStateCount(); ++i)
    {
      const auto* state = path.getState(i)->as<ob::RealVectorStateSpace::StateType>();
      shortestPath_.emplace_back((*state)[0], (*state)[1], (*state)[2]);
    }

    // Reverse if needed (OMPL might return goal->start)
    if (shortestPath_.size() > 1)
    {
      double dist_to_start = (shortestPath_.front() - start_pt).norm();
      double dist_to_goal = (shortestPath_.front() - end_pt).norm();
      if (dist_to_goal < dist_to_start)
      {
        std::reverse(shortestPath_.begin(), shortestPath_.end());
      }
    }

    // Get path cost using the default optimization objective (path length)

    // Mark as found
    return true;
  }

  // Mark as not found
  return false;
}
