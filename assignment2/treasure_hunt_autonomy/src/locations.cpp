#include "treasure_hunt_autonomy/locations.hpp"

#include <map>
#include <string>

#include "yaml-cpp/yaml.h"

namespace treasure_hunt_autonomy
{

std::map<std::string, Waypoint> load_locations(const std::string & file)
{
  std::map<std::string, Waypoint> locations;
  for (const auto & entry : YAML::LoadFile(file)) {
    locations[entry.first.as<std::string>()] =
      {entry.second["x"].as<double>(), entry.second["y"].as<double>()};
  }
  return locations;
}

}  // namespace treasure_hunt_autonomy
