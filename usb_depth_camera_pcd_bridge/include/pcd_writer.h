#pragma once

#include <string>

#include "point_cloud.h"

namespace bridge {

bool writeAsciiPcd(const PointCloud &cloud, const std::string &path);

}  // namespace bridge
