#pragma once

#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"

// waypoints_path as given in the config / on the command line:
//   "/abs/path/line.csv"  -> used as is
//   "crta_track1_path"    -> <pure_pursuit share>/racelines/crta_track1_path.csv  (".csv" optional)
//   "sub/line.csv"        -> <pure_pursuit share>/racelines/sub/line.csv
inline std::string resolve_raceline_path(const std::string &path) {
    if (path.empty() || path.front() == '/') return path;
    std::string name = path;
    if (name.size() < 4 || name.compare(name.size() - 4, 4, ".csv") != 0) name += ".csv";
    return ament_index_cpp::get_package_share_directory("pure_pursuit") + "/racelines/" + name;
}
