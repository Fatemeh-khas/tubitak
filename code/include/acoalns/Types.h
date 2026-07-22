// =============================================================================
// acoalns/Types.h — Core data types for the 3L-MVRPCD solver
// -----------------------------------------------------------------------------
// Phase 1 introduces the structs that travel through every later phase.
// Heavier objects (Route, Solution, LoadingPlan, ExtremePoint, PackedItem)
// arrive in later phases; we keep only what the parser, the Problem container
// and the distance/time matrices need.
// =============================================================================
#ifndef ACOALNS_TYPES_H
#define ACOALNS_TYPES_H

#include <cstdint>
#include <string>
#include <vector>

namespace acoalns {

// ----- Stage --------------------------------------------------------------
// Two stages of the cross-docking flow. The depot does not belong to either
// stage in a semantic sense, but we tag depot-adjacent computations with
// Pickup by convention so that an enum is always available.
enum class Stage : uint8_t {
    Pickup   = 0,
    Delivery = 1
};

inline const char* to_string(Stage s) {
    return s == Stage::Pickup ? "pickup" : "delivery";
}

// ----- Coord --------------------------------------------------------------
struct Coord {
    double x = 0.0;
    double y = 0.0;
};

// ----- Node ---------------------------------------------------------------
// id == 0  ->  cross-dock (depot)
// 1..nP    ->  pickup nodes
// nP+1..nP+nD -> delivery nodes
struct Node {
    int    id            = -1;
    Coord  pos;
    double service_time  = 0.0;
    double a             = 0.0;       // earliest service start (time window lo)
    double b             = 0.0;       // latest   service start (time window hi)
    Stage  stage         = Stage::Pickup;  // depot tagged Pickup by convention
};

// ----- BoxType ------------------------------------------------------------
struct BoxType {
    int    id      = -1;
    double L       = 0.0;     // length  (along truck X axis)
    double W       = 0.0;     // width   (along truck Y axis - depth)
    double H       = 0.0;     // height  (along truck Z axis)
    double weight  = 0.0;
    bool   fragile = false;
};

// ----- VehicleType --------------------------------------------------------
struct VehicleType {
    int    id     = -1;
    double L_int  = 0.0;      // interior length
    double W_int  = 0.0;      // interior width  (depth — LIFO axis)
    double H_int  = 0.0;      // interior height
    double Q      = 0.0;      // weight capacity
    double f_cost = 0.0;      // fixed cost when used
    double v_cost = 0.0;      // variable cost per unit distance
};

// ----- Vehicle (concrete instance from the fleet) -------------------------
struct Vehicle {
    int   id       = -1;      // unique within the fleet
    Stage stage    = Stage::Pickup;
    int   type_id  = -1;      // index into Problem::vehicle_types()
};

// ----- Item ---------------------------------------------------------------
// One physical box that must move from a pickup node to a delivery node.
// The Item list is the unrolled R-tensor: every (p, d, btype, count) entry
// in the .dat file produces `count` Item records.
struct Item {
    int id        = -1;       // sequential 0..n_items-1
    int box_type  = -1;       // index into Problem::box_types()
    int from_node = -1;       // pickup node id
    int to_node   = -1;       // delivery node id
};

// ----- FleetEntry ---------------------------------------------------------
// A row in the [FLEET] section: stage / vehicle_type / count.
struct FleetEntry {
    Stage stage   = Stage::Pickup;
    int   type_id = -1;
    int   count   = 0;
};

// =============================================================================
// Forward declarations
// =============================================================================
class Problem;

}  // namespace acoalns

#endif  // ACOALNS_TYPES_H
