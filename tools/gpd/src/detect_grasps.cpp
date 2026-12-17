#include <cstdlib>
#include <fstream>
#include <string>

#include <gpd/grasp_detector.h>

namespace gpd {
namespace apps {
namespace detect_grasps {

bool checkFileExists(const std::string &file_name) {
  std::ifstream file;
  file.open(file_name.c_str());
  if (!file) {
    std::cout << "File " + file_name + " could not be found!\n";
    return false;
  }
  file.close();
  return true;
}

int DoMain(int argc, char *argv[]) {
  // Read arguments from command line.
  if (argc < 3) {
    std::cout << "Error: Not enough input arguments!\n\n";
    std::cout << "Usage: detect_grasps CONFIG_FILE PCD_FILE [NORMALS_FILE]\n\n";
    std::cout << "Detect grasp poses for a point cloud, PCD_FILE (*.pcd), "
                 "using parameters from CONFIG_FILE (*.cfg).\n\n";
    std::cout << "[NORMALS_FILE] (optional) contains a surface normal for each "
                 "point in the cloud (*.csv).\n";
    return (-1);
  }

  std::string config_filename = argv[1];
  std::string pcd_filename = argv[2];
  if (!checkFileExists(config_filename)) {
    printf("Error: config file not found!\n");
    return (-1);
  }
  if (!checkFileExists(pcd_filename)) {
    printf("Error: PCD file not found!\n");
    return (-1);
  }

  // Read parameters from configuration file.
  util::ConfigFile config_file(config_filename);
  config_file.ExtractKeys();

  // Set the camera position. Assumes a single camera view.
  std::vector<double> camera_position =
      config_file.getValueOfKeyAsStdVectorDouble("camera_position",
                                                 "0.0 0.0 0.0");
  Eigen::Matrix3Xd view_points(3, 1);
  view_points << camera_position[0], camera_position[1], camera_position[2];

  // Load point cloud from file.
  util::Cloud cloud(pcd_filename, view_points);
  if (cloud.getCloudOriginal()->size() == 0) {
    std::cout << "Error: Input point cloud is empty or does not exist!\n";
    return (-1);
  }

  // Load surface normals from file.
  if (argc > 3) {
    std::string normals_filename = argv[3];
    cloud.setNormalsFromFile(normals_filename);
    std::cout << "Loaded surface normals from file: " << normals_filename
              << "\n";
  }

  GraspDetector detector(config_filename);

  // Preprocess the point cloud.
  detector.preprocessPointCloud(cloud);

  // If the object is centered at the origin, reverse all surface normals.
  bool centered_at_origin =
      config_file.getValueOfKey<bool>("centered_at_origin", false);
  if (centered_at_origin) {
    printf("Reversing normal directions ...\n");
    cloud.setNormals(cloud.getNormals() * (-1.0));
  }

  // Detect grasp poses.
  std::vector<std::unique_ptr<candidate::Hand>> hands =
      detector.detectGrasps(cloud);

  // Optionally export the detected grasp poses to a CSV file. This is enabled
  // by setting the environment variable GPD_GRASP_CSV to the output path. It
  // provides the full 6-DOF pose (position + orientation axes) without needing
  // an interactive viewer, which is useful for headless machines and for
  // feeding downstream robot code / offline visualization.
  const char *csv_path = std::getenv("GPD_GRASP_CSV");
  if (csv_path != nullptr && csv_path[0] != '\0') {
    std::ofstream csv(csv_path);
    csv << "index,score,px,py,pz,"
           "approach_x,approach_y,approach_z,"
           "binormal_x,binormal_y,binormal_z,"
           "axis_x,axis_y,axis_z,grasp_width\n";
    for (size_t i = 0; i < hands.size(); i++) {
      const auto &h = *hands[i];
      const Eigen::Vector3d &p = h.getPosition();
      const Eigen::Vector3d a = h.getApproach();
      const Eigen::Vector3d b = h.getBinormal();
      const Eigen::Vector3d x = h.getAxis();
      csv << i << "," << h.getScore() << "," << p.x() << "," << p.y() << ","
          << p.z() << "," << a.x() << "," << a.y() << "," << a.z() << ","
          << b.x() << "," << b.y() << "," << b.z() << "," << x.x() << ","
          << x.y() << "," << x.z() << "," << h.getGraspWidth() << "\n";
    }
    csv.close();
    std::cout << "Wrote " << hands.size() << " grasp poses to " << csv_path
              << std::endl;
  }

  return 0;
}

}  // namespace detect_grasps
}  // namespace apps
}  // namespace gpd

int main(int argc, char *argv[]) {
  return gpd::apps::detect_grasps::DoMain(argc, argv);
}
