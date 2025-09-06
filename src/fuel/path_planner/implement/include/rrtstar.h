#ifndef RRTSTAR_H
#define RRTSTAR_H

#include "utilities/voxel_map.h"
#include <Eigen/Eigen>
#include <chrono>
#include <memory>
#include <vector>

// Minimal rrtNode for goal_node_ compatibility
// struct rrtNode {
//     Eigen::Vector3d position_;
//     int index_;
//     double cost_;
//     int parent_;
// };

class RRTstar{
public:
    std::vector<Eigen::Vector3d> shortestPath_;

    RRTstar(std::shared_ptr<VoxelMap> map) : map_(map) {
        map->getRegion(origin_, map_size_3d_);
        resolution_ = map->map_params_.resolution_;
    }

    void setGoalRadius(double radius) {
        goal_radius_ = radius;
    }
    
    double getGoalRadius() {
        return goal_radius_;
    }
    
    void setResolution(const double& res);
    void tuneConstants(double eta);
    bool search(const Eigen::Vector3d& start_pt, const Eigen::Vector3d& end_pt);

private:
    // Only functions actually used
    double distance(const Eigen::Vector3d& start, const Eigen::Vector3d& end);

    // Only necessary member variables
    double goal_radius_;
    double eta_;
    //double g_;
    //Eigen::Vector3d goal_node_;
    double resolution_;
    std::chrono::milliseconds timeLimit_{50};
    std::shared_ptr<VoxelMap> map_;
    Eigen::Vector3d map_size_3d_, origin_;
};

#endif