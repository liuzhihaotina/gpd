#pragma once

#include <string>

#include "point_cloud.h"

namespace bridge {

class CameraAdapter {
 public:
  virtual ~CameraAdapter() = default;
  virtual PointCloud capturePointCloud() = 0;
  virtual std::string name() const = 0;
};

class MockCameraAdapter final : public CameraAdapter {
 public:
  explicit MockCameraAdapter(double grid_spacing_m = 0.02);
  PointCloud capturePointCloud() override;
  std::string name() const override;

 private:
  double grid_spacing_m_;
};

}  // namespace bridge
