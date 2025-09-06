#include <iostream>
#include "controller/controller_api.h"

int main()
{
  std::cout << "LQR controller example is running\n";

  utilities::AllParams params;

  // discrete time matrices for the outer loop controller
  params.sys_params.A_matrix.resize(9, 9);
  params.sys_params.A_matrix << 1, 0, 0, 0, 0, 0, 0, 0.0491, 0, // the cpp-tools formatter insists on putting this on the same line
      0, 1, 0, 0, 0.1, 0, -0.0491, 0, 0,
      0, 0, 1, 0, 0, 0.1, 0, 0, 0,
      0, 0, 0, 1, 0, 0, 0, 0.981, 0,
      0, 0, 0, 0, 1, 0, -0.981, 0, 0,
      0, 0, 0, 0, 0, 1, 0, 0, 0,
      0, 0, 0, 0, 0, 0, 1, 0, 0,
      0, 0, 0, 0, 0, 0, 0, 1, 0,
      0, 0, 0, 0, 0, 0, 0, 0, 1;
  params.sys_params.B_matrix.resize(9, 4);
  params.sys_params.B_matrix << 0, 0, 0.0016, 0,
      0, -0.0016, 0, 0,
      0.1562, 0, 0, 0,
      0, 0, 0.0491, 0,
      0, -0.0491, 0, 0,
      3.1250, 0, 0, 0,
      0, 0.1000, 0, 0,
      0, 0, 0.1000, 0,
      0, 0, 0, 0.1000;

  VoxelMapParam voxel_map_params;

  // TODO

  VoxelMap voxel_map;
  voxel_map.mp_ = std::make_shared<VoxelMapParam>(voxel_map_params);
  std::shared_ptr<VoxelMap> voxel_map_ptr = std::make_shared<VoxelMap>(voxel_map);
  Controller LQR_controller(params, voxel_map_ptr);
  Eigen::VectorXd start_state = {-9, -9, -9, 0, 0, 0, 0, 0, 0};
  Eigen::VectorXd end_state = {9, 9, 9, 0, 0, 0, 0, 0, 0};

  // LQR_controller.getLQRCommand(start_state, end_state)

  return 0;
}
