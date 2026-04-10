#include "actor_trajectory.h"
#include <cmath>

ActorTrajectory::ActorTrajectory()
{
  // !!! Hard coded trajectories of walking persons. Have to update according to the world file bayland.sdf.
  // // Actor 1
  // trajectories_.push_back({{0.0, {2.0, 2.0, 1.0}},
  //                          {10.0, {-2.0, 2.0, 1.0}},
  //                          {20.0, {-2.0, -2.0, 1.0}},
  //                          {30.0, {-2.0, 2.0, 1.0}},
  //                          {40.0, {2.0, 2.0, 1.0}}});

  // // Actor 2
  // trajectories_.push_back({{0.0, {-2.5, -2.5, 1.0}},
  //                          {10.0, {-2.5, 2.5, 1.0}},
  //                          {20.0, {2.5, 2.5, 1.0}},
  //                          {30.0, {2.5, -2.5, 1.0}},
  //                          {40.0, {-2.5, -2.5, 1.0}}});

  // // Actor 3
  // trajectories_.push_back({{0.0, {-1.5, 1.5, 1.0}},
  //                          {10.0, {1.5, 1.5, 1.0}},
  //                          {20.0, {1.5, -1.5, 1.0}},
  //                          {30.0, {-1.5, -1.5, 1.0}},
  //                          {40.0, {-1.5, 1.5, 1.0}}});

  // // Actor 1
  // trajectories_.push_back({{0.0, {-2.0, -2.0, 1.0}},
  //                          {10.0, {-2.0, -2.0, 1.0}},
  //                          {20.0, {-2.0, -2.0, 1.0}}});
}

std::vector<Eigen::Vector3d> ActorTrajectory::getCurrentPositions(double time)
{
  std::vector<Eigen::Vector3d> positions;

  for (const auto& waypoints : trajectories_) {
    double total_time = waypoints.back().first;
    double t_loop = fmod(time, total_time);

    Eigen::Vector3d pos = waypoints.back().second;

    for (size_t i = 0; i < waypoints.size() - 1; ++i) {
      double t0 = waypoints[i].first;
      double t1 = waypoints[i + 1].first;
      auto p0 = waypoints[i].second;
      auto p1 = waypoints[i + 1].second;

      if (t_loop >= t0 && t_loop <= t1) {
        double alpha = (t_loop - t0) / (t1 - t0);
        for (int j = 0; j < 3; ++j)
          pos[j] = (1 - alpha) * p0[j] + alpha * p1[j];
        break;
      }
    }
    // Treat one dynamic obstacle as 3 points: center, upper, lower
    Eigen::Vector3d pos_upper = pos + Eigen::Vector3d{0.0, 0.0, 0.5};
    Eigen::Vector3d pos_lower = pos - Eigen::Vector3d{0.0, 0.0, 0.5};
    positions.push_back(pos);
    positions.push_back(pos_upper);
    positions.push_back(pos_lower);
  }

  return positions;
}

bool ActorTrajectory::anyActiveActor()
{
  return !trajectories_.empty();
}
