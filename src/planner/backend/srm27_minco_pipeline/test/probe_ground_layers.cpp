// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#include <iostream>
#include <vector>

#include "terrain_analysis/ground_layers.hpp"

// One independent scan per row group. No prior, labels, ROS or costmap feedback.
int main()
{
  struct Point {float x, y, z;};
  int n;
  double t;
  while (std::cin >> t >> n) {
    if (n < 1 || n > 100000) {return 1;}
    terrain_analysis::GroundLayers layers(0.15f, 3.0f, 25.0, 3.0);
    layers.reset(0, 0, t);
    std::vector<Point> points(n);
    for (auto & p : points) {
      if (!(std::cin >> p.x >> p.y >> p.z)) {return 1;}
      layers.add(p.x, p.y, p.z, t);
    }
    layers.connect(0, 0, 0.4f, 0, 0.5f);
    for (const auto & p : points) {
      float h = 0;
      if (layers.height(p.x, p.y, p.z, h, t)) {
        std::cout << h << ' ';
      } else {
        std::cout << "nan ";
      }
    }
    std::cout << std::endl;
  }
  return std::cin.eof() ? 0 : 1;
}
