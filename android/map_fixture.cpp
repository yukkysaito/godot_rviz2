// Jazzy-side test tool. Convert an OSM with Autoware local_x/local_y tags to
// the binary payload produced by the LaneletMapBin publisher.
#include "map_rules.hpp"

#include <boost/archive/binary_oarchive.hpp>

#include <lanelet2_io/Io.h>
#include <lanelet2_io/io_handlers/Serialize.h>

#include <fstream>
#include <iostream>

int main(int argc, char ** argv)
try {
  if (argc != 3) return 2;
  register_map_rules();
  auto map = lanelet::load(argv[1], lanelet::Origin({35.22886, 138.80666}));
  for (auto & p : map->pointLayer) {
    p.x() = std::stod(p.attribute("local_x").value());
    p.y() = std::stod(p.attribute("local_y").value());
  }
  std::ofstream stream(argv[2], std::ios::binary);
  stream.exceptions(std::ios::badbit | std::ios::failbit);
  boost::archive::binary_oarchive archive(stream);
  archive << *map << lanelet::utils::getId();
  std::cout << map->laneletLayer.size() << " lanelets, " << map->lineStringLayer.size()
            << " lines\n";
} catch (const std::exception & e) {
  std::cerr << e.what() << '\n';
  return 1;
}
