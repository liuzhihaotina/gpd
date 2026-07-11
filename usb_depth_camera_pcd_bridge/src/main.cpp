#include <iostream>
#include <string>

#include "camera_adapter.h"
#include "pcd_writer.h"

int main(int argc, char **argv) {
  std::string output_path = "output/mock_capture.pcd";
  if (argc > 1) {
    output_path = argv[1];
  }

  bridge::MockCameraAdapter camera;
  const bridge::PointCloud cloud = camera.capturePointCloud();

  std::cout << "Camera: " << camera.name() << "\n";
  std::cout << "Captured points: " << cloud.size() << "\n";
  std::cout << "Writing PCD to: " << output_path << "\n";

  if (!bridge::writeAsciiPcd(cloud, output_path)) {
    std::cerr << "Failed to write PCD file.\n";
    return 1;
  }

  std::cout << "Done.\n";
  return 0;
}
