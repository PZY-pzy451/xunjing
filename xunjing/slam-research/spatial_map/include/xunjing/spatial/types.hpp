#pragma once
//
// Xunjing spatial-map engine -- shared value types (C++17, Eigen-only).
//
// The spatial engine is deliberately self-contained: its only third-party
// dependency is Eigen (headers), so it can be compiled for host research and
// for Android JNI without OpenCV / PCL / ROS.  Points are expressed in the
// VO world frame (monocular relative units unless an explicit gravity+height
// or known-grid-cell anchor establishes a metric scale).
//

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace xunjing::spatial {

using Scalar = double;

using Vec2 = Eigen::Matrix<Scalar, 2, 1>;
using Vec3 = Eigen::Matrix<Scalar, 3, 1>;
using Mat3 = Eigen::Matrix<Scalar, 3, 3>;
using Vec3f = Eigen::Matrix<float, 3, 1>;

inline Vec3 vec3(double x, double y, double z) { return Vec3(x, y, z); }

// Integer cell index in a 2D occupancy grid.
struct GridCell {
  int i = 0;  // column along grid u-axis
  int j = 0;  // row along grid v-axis

  GridCell() = default;
  GridCell(int ii, int jj) : i(ii), j(jj) {}

  bool operator==(const GridCell& o) const { return i == o.i && j == o.j; }
  bool operator!=(const GridCell& o) const { return !(*this == o); }
};

inline std::uint64_t gridCellKey(int i, int j) {
  return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(i)) << 32) |
         static_cast<std::uint32_t>(j);
}

inline bool isFinite(const Vec3& v) { return v.allFinite(); }

}  // namespace xunjing::spatial
