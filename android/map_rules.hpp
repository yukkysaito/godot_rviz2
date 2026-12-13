#pragma once
#include <lanelet2_core/primitives/RegulatoryElement.h>

// The renderer needs the original attributes and references, not routing semantics.
inline void register_map_rules()
{
  static const bool initialized = [] {
    auto & factory = lanelet::RegulatoryElementFactory::instance();
    for (auto rule :
         {"bus_stop_area", "crosswalk", "detection_area", "no_parking_area", "no_stopping_area",
          "road_marking", "roundabout", "speed_bump", "virtual_traffic_light",
          "pedestrian_crossing", "traffic_sign", "right_of_way", "all_way_stop"}) {
      factory.registerStrategy(rule, [](const lanelet::RegulatoryElementDataPtr & data) {
        return std::make_shared<lanelet::GenericRegulatoryElement>(data);
      });
    }
    return true;
  }();
  (void)initialized;
}
