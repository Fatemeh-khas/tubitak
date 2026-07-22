#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace tubitak {

enum class NodeType { Depot, Supplier, Customer, CrossDock };
enum class VehicleRole { Pickup, Delivery, Both };

struct Node {
  int id = -1;
  NodeType type = NodeType::Depot;
  double x = 0.0;
  double y = 0.0;
  std::string name;
};

struct Vehicle {
  int id = -1;
  double length = 0.0;
  double width = 0.0;
  double height = 0.0;
  double max_weight = 0.0;
  VehicleRole role = VehicleRole::Both;
};

struct Item {
  int id = -1;
  double length = 0.0;
  double width = 0.0;
  double height = 0.0;
  double weight = 0.0;
  bool fragile = false;
  bool stackable = true;
  int supplier_id = -1;
  int customer_id = -1;
};

struct Placement {
  int item_id = -1;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double length = 0.0;
  double width = 0.0;
  double height = 0.0;
};

inline double euclidean(double x1, double y1, double x2, double y2) {
  const double dx = x1 - x2;
  const double dy = y1 - y2;
  return std::sqrt(dx * dx + dy * dy);
}

}  // namespace tubitak
