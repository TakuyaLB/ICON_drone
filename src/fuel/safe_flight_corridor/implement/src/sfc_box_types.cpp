#include "sfc_box_types.h"
#include <algorithm>
#include <iostream>

namespace sfc_box
{

  Cube::Cube(const Eigen::MatrixXd& vertex_, const Eigen::Vector3d& center_)
  : vertex(vertex_), center(center_), valid(true), t(0.0)
  {
    box.resize(3);
    setBox();
  }

  Cube::Cube()
  {
    center = Eigen::Vector3d::Zero();
    vertex = Eigen::MatrixXd::Zero(8, 3);
    valid = true;
    t = 0.0;
    box.resize(3);
  }

  void Cube::setVertex(const Eigen::MatrixXd& vertex_, double resolution_)
  {
    vertex = vertex_;

    // Adjust vertices for resolution - shrink cube by half resolution on each side
    vertex(0, 1) -= resolution_ / 2.0; // P1 y
    vertex(3, 1) -= resolution_ / 2.0; // P4 y
    vertex(4, 1) -= resolution_ / 2.0; // P5 y
    vertex(7, 1) -= resolution_ / 2.0; // P8 y

    vertex(1, 1) += resolution_ / 2.0; // P2 y
    vertex(2, 1) += resolution_ / 2.0; // P3 y
    vertex(5, 1) += resolution_ / 2.0; // P6 y
    vertex(6, 1) += resolution_ / 2.0; // P7 y

    vertex(0, 0) += resolution_ / 2.0; // P1 x
    vertex(1, 0) += resolution_ / 2.0; // P2 x
    vertex(4, 0) += resolution_ / 2.0; // P5 x
    vertex(5, 0) += resolution_ / 2.0; // P6 x

    vertex(2, 0) -= resolution_ / 2.0; // P3 x
    vertex(3, 0) -= resolution_ / 2.0; // P4 x
    vertex(6, 0) -= resolution_ / 2.0; // P7 x
    vertex(7, 0) -= resolution_ / 2.0; // P8 x

    vertex(0, 2) += resolution_ / 2.0; // P1 z
    vertex(1, 2) += resolution_ / 2.0; // P2 z
    vertex(2, 2) += resolution_ / 2.0; // P3 z
    vertex(3, 2) += resolution_ / 2.0; // P4 z

    vertex(4, 2) -= resolution_ / 2.0; // P5 z
    vertex(5, 2) -= resolution_ / 2.0; // P6 z
    vertex(6, 2) -= resolution_ / 2.0; // P7 z
    vertex(7, 2) -= resolution_ / 2.0; // P8 z

    setBox();
  }

  void Cube::setBox()
  {
    box.clear();
    box.resize(3);
    box[0] = std::make_pair(vertex(3, 0), vertex(0, 0)); // x: [min, max]
    box[1] = std::make_pair(vertex(0, 1), vertex(1, 1)); // y: [min, max]
    box[2] = std::make_pair(vertex(4, 2), vertex(1, 2)); // z: [min, max]

    // Update center based on the actual box bounds (this is crucial for visualization!)
    center[0] = (box[0].first + box[0].second) / 2.0;
    center[1] = (box[1].first + box[1].second) / 2.0;
    center[2] = (box[2].first + box[2].second) / 2.0;
  }

  void Cube::printBox() const
  {
    std::cout << "Center of the cube:\n"
              << center << std::endl;
    std::cout << "Vertex of the cube:\n"
              << vertex << std::endl;
    std::cout << "Box bounds: x[" << box[0].first << ", " << box[0].second
              << "], y[" << box[1].first << ", " << box[1].second
              << "], z[" << box[2].first << ", " << box[2].second << "]" << std::endl;
  }

  Eigen::MatrixX4d Cube::toHRepresentation() const
  {
    // Convert cube to H-representation with 6 half-spaces: h0*x + h1*y + h2*z + h3 <= 0
    Eigen::MatrixX4d H(6, 4);

    // Face normals and distances for the 6 faces of the cube
    // x_min face: -x + box[0].first <= 0  =>  x >= box[0].first
    H.row(0) << -1.0, 0.0, 0.0, box[0].first;

    // x_max face: x - box[0].second <= 0  =>  x <= box[0].second
    H.row(1) << 1.0, 0.0, 0.0, -box[0].second;

    // y_min face: -y + box[1].first <= 0  =>  y >= box[1].first
    H.row(2) << 0.0, -1.0, 0.0, box[1].first;

    // y_max face: y - box[1].second <= 0  =>  y <= box[1].second
    H.row(3) << 0.0, 1.0, 0.0, -box[1].second;

    // z_min face: -z + box[2].first <= 0  =>  z >= box[2].first
    H.row(4) << 0.0, 0.0, -1.0, box[2].first;

    // z_max face: z - box[2].second <= 0  =>  z <= box[2].second
    H.row(5) << 0.0, 0.0, 1.0, -box[2].second;

    return H;
  }

  bool Cube::contains(const Eigen::Vector3d& point) const
  {
    return point[0] >= box[0].first && point[0] <= box[0].second &&
           point[1] >= box[1].first && point[1] <= box[1].second &&
           point[2] >= box[2].first && point[2] <= box[2].second;
  }

  double Cube::getVolume() const
  {
    double dx = box[0].second - box[0].first;
    double dy = box[1].second - box[1].first;
    double dz = box[2].second - box[2].first;
    return dx * dy * dz;
  }

} // namespace sfc_box
