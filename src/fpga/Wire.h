#pragma once

#include "Inst.h"
#include "debug.h"
#include "referable.h"
#include "Pin.h"
#include "Crossbar.h"
#include "Net.h"
#include "InternedString.h"

#include <functional>
#include <string>
#include <array>
#include <iosfwd>
#include <memory>
#include <string_view>
#include <vector>
#include <unordered_map>
#include <unordered_set>

namespace fpga {

// Handoff distance for tracing and maximum range for the ensuing full search.
inline constexpr int FULL_SEARCH_START_RADIUS = 5;
inline constexpr int FULL_SEARCH_RADIUS = 8;

struct Tile;

// The physical resource pin at routing time, even if the cell later moves.
struct WireEndpoint
{
    Coord resource;
    int resource_node = -1;
    int pin_dir = -1;
    InternedString cell_type;
    InternedString port;
};

// std::vector<Wire> is the only storage for route steps and their geometry.
// Each Wire records a step actually used by a net, including its node locations.
// Available fabric nodes stay in the device topology until a route uses them.
struct Wire
{
    enum Type {
      WIRE_CROSSBAR,
      WIRE_TILE_PIN,
      // One directed edge between numeric nodes in a loaded routing graph.
      WIRE_ROUTE_EDGE,
      // No physical resources. Both sides remain leased, but the source and
      // sink are disconnected until this DST-to-DST (or terminal DST-to-LOCAL)
      // gap is repaired. A LOCAL endpoint stays owned while its arrival changes.
      WIRE_GAP,
    } type = WIRE_CROSSBAR;

    // must have
    Coord from;
    Coord to;

    // optional metadata for local crossbar node to tile resource pin hops
    int local = -1;
    int pos = -1;
    int jump = -1;
    int route_jump = -1;
    int dst = -1;
    int joint = -1;
    // First joint in a two-joint path; joint remains the joint adjacent to src/local.
    int joint2 = -1;
    int from_node_type = -1;
    int from_node = -1;
    int to_node_type = -1;
    int to_node = -1;
    // Exact source-side node name for this fragment; transit fragments need this
    // separately from dst_wire_name, which names the landing node on the next tile.
    InternedString from_wire_name;
    InternedString src_wire_name;
    InternedString dst_wire_name;
    // Shared fragments document a reused route-tree trunk for export/readback.
    bool shared = false;
    // Compact jumps use this for the departure Tile's DST. Typed edges use
    // it for their destination node. A jump may describe an unleased landing.
    bool owns_dst = true;
    // A typed edge beginning a retained island can own its incoming node.
    bool owns_from = false;
    // A compact jump can carry the lease of its destination.
    bool owns_landing = false;
    // The jump identifies the next CB, whose visit has been removed.
    bool landing_unrouted = false;

    // Copies of a route step can share the immutable pin description.
    const WireEndpoint &endpoint() const
    {
        static const WireEndpoint unknown;
        return pin_endpoint ? *pin_endpoint : unknown;
    }

    void setEndpoint(WireEndpoint endpoint);
    void setPinDirection(int direction);

    void assign(rtl::Net* net);

private:
    std::shared_ptr<const WireEndpoint> pin_endpoint;
};

// A completed physical route joins two endpoint pins and crosses fabric when
// those endpoints belong to different tiles.
bool isRouteComplete(const std::vector<Wire>& route);
enum class RouteState { Unrouted, PartiallyRouted, Routed };
RouteState routeState(const std::vector<Wire>& route);
bool hasRouteGaps(const std::vector<Wire>& route);

// A physical landing can describe a next visit even when its DST is free.
int routeLandingDst(const Wire &wire);

// Resolve the binding's route vector without inspecting ownership or leases.
std::vector<Wire> *routeBindingStorage(rtl::NetRouteBinding &binding);

}
