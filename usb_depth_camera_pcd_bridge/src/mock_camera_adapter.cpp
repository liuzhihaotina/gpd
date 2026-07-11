#include "camera_adapter.h"

#include <cmath>

namespace bridge {

MockCameraAdapter::MockCameraAdapter(double grid_spacing_m)
    : grid_spacing_m_(grid_spacing_m) {}

PointCloud MockCameraAdapter::capturePointCloud() {
  PointCloud cloud;
  cloud.frame_id = "mock_camera";
  cloud.timestamp_sec = 0.0;

  // Generate a simple synthetic cube-like surface so downstream code
  // can be tested without real hardware.
  const int rows = 24;
  const int cols = 24;
  const double half = (rows - 1) * grid_spacing_m_ * 0.5;

  cloud.points.reserve(static_cast<std::size_t>(rows * cols));
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      PointXYZ p;
      p.x = static_cast<float>(-half + c * grid_spacing_m_);
      p.y = static_cast<float>(-half + r * grid_spacing_m_);
      // Slightly warped plane to look more realistic.
      p.z = static_cast<float>(0.45 + 0.02 * std::sin(0.2 * r) * std::cos(0.2 * c));
      cloud.points.push_back(p);
    }
  }

  return cloud;
}

std::string MockCameraAdapter::name() const { return "mock_camera"; }

}  // namespace bridge
