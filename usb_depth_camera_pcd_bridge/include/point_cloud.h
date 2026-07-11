#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace bridge {

struct PointXYZ {
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
};

struct PointCloud {
  std::vector<PointXYZ> points;
  std::string frame_id{"camera"};
  double timestamp_sec{0.0};

  [[nodiscard]] std::size_t size() const { return points.size(); }
  [[nodiscard]] bool empty() const { return points.empty(); }
};

}  // namespace bridge
