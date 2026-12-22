#ifndef TREASURE_HUNT_AUTONOMY__LOCATIONS_HPP_
#define TREASURE_HUNT_AUTONOMY__LOCATIONS_HPP_

#include <map>
#include <string>

namespace treasure_hunt_autonomy
{

struct Waypoint
{
  double x;
  double y;
};

/// Read a locations.yaml (name: {x, y}). The names are also the PDDL location objects.
std::map<std::string, Waypoint> load_locations(const std::string & file);

}  // namespace treasure_hunt_autonomy

#endif  // TREASURE_HUNT_AUTONOMY__LOCATIONS_HPP_
