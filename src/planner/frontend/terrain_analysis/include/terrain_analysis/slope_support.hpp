#ifndef TERRAIN_ANALYSIS__SLOPE_SUPPORT_HPP_
#define TERRAIN_ANALYSIS__SLOPE_SUPPORT_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace terrain_analysis
{

// Upper bound on local ground elevation from lower, nearby returns.
// A continuous ramp can reach this bound. A vertical face beside a lower
// return still leaves a positive obstacle height, even on sloped ground.
class SlopeSupport
{
public:
  SlopeSupport(double max_slope_deg, double voxel_size, int voxel_width)
  : slope_(std::tan(max_slope_deg * std::acos(-1.0) / 180.0)),
    cell_size_(voxel_size / 2.0), width_(2 * voxel_width + 2),
    cells_(slope_ > 0.0 ? width_ * width_ : 0)
  {}

  void reset(float x, float y)
  {
    origin_x_ = x - width_ * cell_size_ / 2.0;
    origin_y_ = y - width_ * cell_size_ / 2.0;
    std::fill(cells_.begin(), cells_.end(), Sample{});
  }

  void add(float x, float y, float z)
  {
    if (cells_.empty()) {
      return;
    }
    const int ix = index(x, origin_x_);
    const int iy = index(y, origin_y_);
    if (ix >= 0 && iy >= 0 && ix < width_ && iy < width_) {
      auto & cell = cells_[iy * width_ + ix];
      if (z < cell.z) {
        cell = {x, y, z};
      }
    }
  }

  float obstacle_height(float x, float y, float z, float residual) const
  {
    if (cells_.empty() || residual <= 0.0f) {
      return residual;
    }
    const int ix = index(x, origin_x_);
    const int iy = index(y, origin_y_);
    const double radius = 3.0 * cell_size_;
    double upper = std::numeric_limits<double>::infinity();
    int slope_supports = 0;
    for (int row = std::max(0, iy - 3); row <= std::min(width_ - 1, iy + 3); ++row) {
      for (int col = std::max(0, ix - 3); col <= std::min(width_ - 1, ix + 3); ++col) {
        const auto & cell = cells_[row * width_ + col];
        if (cell.z >= z - 0.015f) {
          continue;
        }
        const double distance = std::hypot(x - cell.x, y - cell.y);
        if (distance > radius) {
          continue;
        }
        const double rise = slope_ * distance;
        const double height_difference = z - cell.z;
        // A plausible height bound alone is not evidence of a ramp. Require
        // intermediate returns along a grade, even when the step foot is occluded.
        if (distance <= 2.5 * cell_size_ &&
            height_difference >= 0.025 && height_difference <= rise + 0.015)
        {
          ++slope_supports;
        }
        upper = std::min(upper, cell.z + rise);
      }
    }
    return slope_supports < 2 ? residual : std::min(
      residual, static_cast<float>(std::max(0.0, z - upper)));
  }

private:
  struct Sample
  {
    float x = 0.0f;
    float y = 0.0f;
    float z = std::numeric_limits<float>::infinity();
  };

  int index(float coordinate, float origin) const
  {
    return static_cast<int>(std::floor((coordinate - origin) / cell_size_));
  }

  double slope_;
  double cell_size_;
  int width_;
  std::vector<Sample> cells_;
  float origin_x_ = 0.0f;
  float origin_y_ = 0.0f;
};

}  // namespace terrain_analysis

#endif  // TERRAIN_ANALYSIS__SLOPE_SUPPORT_HPP_
