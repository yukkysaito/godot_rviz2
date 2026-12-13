#pragma once
#include "map_rules.hpp"

#include <autoware_lanelet2_extension/regulatory_elements/autoware_traffic_light.hpp>

#include <lanelet2_core/LaneletMap.h>

#include <unordered_set>

// The desktop query library also depends on routing, PCL and ROS utilities.
// Only these three read-only queries are needed by VectorMap.
namespace mobile::map_queries
{
inline lanelet::ConstLanelets laneletLayer(const lanelet::LaneletMapConstPtr & map)
{
  return {map->laneletLayer.begin(), map->laneletLayer.end()};
}

inline lanelet::ConstLineStrings3d stopLinesLanelets(const lanelet::ConstLanelets & lanes)
{
  lanelet::ConstLineStrings3d lines;
  for (const auto & lane : lanes) {
    for (const auto & rule : lane.regulatoryElements()) {
      const auto type = rule->attributeOr("subtype", std::string());
      if (type == "right_of_way") {
        const auto yield = rule->getParameters<lanelet::ConstLanelet>("yield");
        if (std::find(yield.begin(), yield.end(), lane) == yield.end()) continue;
      } else if (type != "traffic_light" && type != "traffic_sign") {
        continue;
      }
      const auto refs = rule->getParameters<lanelet::ConstLineString3d>("ref_line");
      if (!refs.empty()) lines.push_back(refs.front());
    }
  }
  return lines;
}

inline std::vector<lanelet::AutowareTrafficLightConstPtr> autowareTrafficLights(
  const lanelet::ConstLanelets & lanes)
{
  std::vector<lanelet::AutowareTrafficLightConstPtr> lights;
  std::unordered_set<lanelet::Id> seen;
  for (const auto & lane : lanes) {
    for (const auto & light : lane.regulatoryElementsAs<const lanelet::autoware::AutowareTrafficLight>()) {
      if (seen.insert(light->id()).second) lights.push_back(light);
    }
  }
  return lights;
}
}  // namespace mobile::map_queries
