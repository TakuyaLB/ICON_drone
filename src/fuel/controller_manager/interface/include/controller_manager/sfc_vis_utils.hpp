#pragma once

#include "controller_manager/quickhull.hpp"
#include <Eigen/Dense>
#include <cfloat>
#include <cstdint>
#include <functional>
#include <set>

namespace sfc_vis_utils
{
  // Vertex filtering (simplified version of GCOPTER's filterVs)
  inline void filterVs(const Eigen::Matrix3Xd& rV,
                       const double& epsilon,
                       Eigen::Matrix3Xd& fV)
  {
    const double mag = std::max(fabs(rV.maxCoeff()), fabs(rV.minCoeff()));
    const double res = mag * std::max(fabs(epsilon) / mag, DBL_EPSILON);
    std::set<Eigen::Vector3d, std::function<bool(const Eigen::Vector3d&, const Eigen::Vector3d&)>> filter(
      [](const Eigen::Vector3d& l, const Eigen::Vector3d& r) {
        return l(0) < r(0) ||
               (l(0) == r(0) &&
                (l(1) < r(1) ||
                 (l(1) == r(1) &&
                  l(2) < r(2))));
      });
    fV = rV;
    int offset = 0;
    Eigen::Vector3d quanti;
    for (int i = 0; i < rV.cols(); i++) {
      quanti = (rV.col(i) / res).array().round();
      if (filter.find(quanti) == filter.end()) {
        filter.insert(quanti);
        fV.col(offset) = rV.col(i);
        offset++;
      }
    }
    fV = fV.leftCols(offset).eval();
  }

  // EXACT GCOPTER algorithm for vertex enumeration
  inline void enumerateVs(const Eigen::MatrixX4d& hPoly,
                          const Eigen::Vector3d& inner,
                          Eigen::Matrix3Xd& vPoly,
                          const double epsilon = 1.0e-6)
  {
    const Eigen::VectorXd b = -hPoly.rightCols<1>() - hPoly.leftCols<3>() * inner;
    const Eigen::Matrix<double, 3, -1, Eigen::ColMajor> A =
      (hPoly.leftCols<3>().array().colwise() / b.array()).transpose();

    quickhull::QuickHull<double> qh;
    const double qhullEps = std::min(epsilon, quickhull::defaultEps<double>());
    // CCW is false because the normal in quickhull towards interior
    const auto cvxHull = qh.getConvexHull(A.data(), A.cols(), false, true, qhullEps);
    const auto& idBuffer = cvxHull.getIndexBuffer();
    const int hNum = idBuffer.size() / 3;
    Eigen::Matrix3Xd rV(3, hNum);
    Eigen::Vector3d normal, point, edge0, edge1;

    for (int i = 0; i < hNum; i++) {
      point = A.col(idBuffer[3 * i + 1]);
      edge0 = point - A.col(idBuffer[3 * i]);
      edge1 = A.col(idBuffer[3 * i + 2]) - point;
      normal = edge0.cross(edge1); // cross in CW gives an outter normal
      rV.col(i) = normal / normal.dot(point);
    }

    filterVs(rV, epsilon, vPoly);
    vPoly = (vPoly.array().colwise() + inner.array()).eval();
  }

} // namespace sfc_vis_utils