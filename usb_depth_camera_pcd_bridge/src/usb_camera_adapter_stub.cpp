#include "camera_adapter.h"

#include <stdexcept>

namespace bridge {

// This file is a placeholder for the real USB camera SDK integration.
// Replace it with your vendor SDK implementation later.
class UsbCameraAdapterStub final : public CameraAdapter {
 public:
  PointCloud capturePointCloud() override {
    throw std::runtime_error(
        "UsbCameraAdapterStub is not implemented. Replace with your camera SDK.");
  }

  std::string name() const override { return "usb_camera_stub"; }
};

}  // namespace bridge
