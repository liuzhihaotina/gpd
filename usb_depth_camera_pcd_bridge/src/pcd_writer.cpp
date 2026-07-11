#include "pcd_writer.h"

#include <filesystem>
#include <fstream>
#include <iomanip>

namespace bridge {
namespace {

bool ensureParentDir(const std::filesystem::path &path) {
  const auto parent = path.parent_path();
  if (parent.empty()) {
    return true;
  }
  std::error_code ec;
  std::filesystem::create_directories(parent, ec);
  return !ec;
}

}  // namespace

bool writeAsciiPcd(const PointCloud &cloud, const std::string &path) {
  std::filesystem::path out_path(path);
  if (!ensureParentDir(out_path)) {
    return false;
  }

  std::ofstream out(path, std::ios::out | std::ios::trunc);
  if (!out.is_open()) {
    return false;
  }

  out << "# .PCD v0.7 - Point Cloud Data file format\n";
  out << "VERSION 0.7\n";
  out << "FIELDS x y z\n";
  out << "SIZE 4 4 4\n";
  out << "TYPE F F F\n";
  out << "COUNT 1 1 1\n";
  out << "WIDTH " << cloud.size() << "\n";
  out << "HEIGHT 1\n";
  out << "VIEWPOINT 0 0 0 1 0 0 0\n";
  out << "POINTS " << cloud.size() << "\n";
  out << "DATA ascii\n";

  out << std::fixed << std::setprecision(6);
  for (const auto &p : cloud.points) {
    out << p.x << ' ' << p.y << ' ' << p.z << '\n';
  }

  return static_cast<bool>(out);
}

}  // namespace bridge
