#pragma once

#include "TileType.h"
#include "Tile.h"
#include "Wire.h"
#include "Pin.h"
#include "DeviceFormat.h"
#include "debug.h"

#include "referable.h"

#include <absl/functional/function_ref.h>
#include <optional>
#include <set>
#include <span>
#include <unordered_map>

namespace fpga {

struct TileJumpTarget
{
    Tile* tile = nullptr;
    int dst_node = -1;
    int jump_node = -1;
    std::string dst_wire;
};

struct TileLocalTarget
{
    Tile* tile = nullptr;
    CBNodeNameType node_type = CB_NODE_LOCAL;
    int node = -1;
};

struct RoutingTileNeighbors
{
    std::span<const Tile* const> jumps;
    std::span<const Tile* const> locals;
};

// Dedicated LOCAL transitions can land on any node kind. Keep the kind in
// the key: a LOCAL and a SRC with the same numeric id are different resources.
struct BackwardLocalKey
{
    int x = 0, y = 0;
    CBNodeNameType type = CB_NODE_LOCAL;
    int node = -1;
    // Compare the coordinates, node namespace and number of two reverse LOCAL keys.
    // Used for key equality in the backward local-source index.
    bool operator==(const BackwardLocalKey &) const = default;
};

struct BackwardLocalKeyHash
{
    // Hash the coordinates and typed node for a reverse LOCAL lookup.
    // Used by the backward local-source index keyed by BackwardLocalKey.
    // Each multiplication mixes the preceding hash with the next coordinate or node field.
    size_t operator()(const BackwardLocalKey &key) const
    {
        size_t hash = static_cast<uint32_t>(key.x);
        for (int value : {key.y, int(key.type), key.node})
            hash = hash * 0x9e3779b1U + static_cast<uint32_t>(value);
        return hash;
    }

};

struct BackwardLocalSource
{
    Tile *tile = nullptr;
    int local = -1;
};

using BackwardLocalSources =
    std::unordered_map<BackwardLocalKey, std::vector<BackwardLocalSource>,
                       BackwardLocalKeyHash>;

struct LocalRouteWireMapping
{
    std::string route_type;
    std::string route_wire;
    Coord delta;
};

struct RouteWireGraphEdge
{
    std::string tile_type;
    std::string wire;
    Coord delta;
    bool tileconn = false;
    bool routable = true;
};

struct ParsedTileConnPair
{
    std::string from_wire;
    std::string to_wire;
};

struct ParsedTileConnRule
{
    std::string from_tile_type;
    std::string to_tile_type;
    Coord delta;
    std::vector<ParsedTileConnPair> wire_pairs;
};

// Records subtype size and phase costs so database regressions are testable.
struct SubtypeBuildStats
{
    size_t initial_types = 0;
    size_t final_types = 0;
    size_t created_subtypes = 0;
    size_t incoming_subtypes = 0;
    size_t specialized_tiles = 0;
    size_t signature_hits = 0;
    size_t signature_misses = 0;
    size_t target_calls = 0;
    size_t target_success = 0;
    size_t target_failed = 0;
    size_t target_search_pops = 0;
    size_t edge_calls = 0;
    size_t edge_results = 0;
    double signature_seconds = 0.0;
    double candidate_copy_seconds = 0.0;
    double mapping_seconds = 0.0;
    double target_search_seconds = 0.0;
    double dedup_seconds = 0.0;
    double elapsed_seconds = 0.0;
};

struct Device
{
    Device()
    {
        cb_types.reserve(256);
        tile_types.reserve(256);
    }

    TileGridSpec grid_spec;
    TileTypesSpec types_spec;
    std::vector<TileType> tile_types;
    std::vector<CBType> cb_types;
    std::vector<ParsedTileConnRule> tileconn_rules;
    SubtypeBuildStats last_subtype_build;
    std::vector<Referable<Tile>> tile_grid;
    std::map<Coord,Wire> wires;

    std::map<int,int> x_to_grid;
    std::map<int,int> y_to_grid;
    std::vector<Pin> pins;
    std::unordered_map<std::string, std::vector<LocalRouteWireMapping>> local_route_wire_mappings;
    std::unordered_map<std::string, std::vector<RouteWireGraphEdge>> route_wire_graph;
    std::set<std::string> deferred_cb_types;
    bool deferred_cb_types_pending = false;
    int size_width = 0;
    int size_height = 0;
    int cnt_regs = 0;
    int cnt_luts = 0;
    BackwardLocalSources incoming_local_sources;
    Coord maximum_jump_span{0, 0};
    bool jumps_stay_on_routing_tiles = true;
    bool reverse_topology_ready = false;
    std::vector<std::vector<Referable<Wire>>> wire_grid;
//tilegrid.json
    void loadFromSpec(const std::string& spec_name, const std::string& pins_spec_name);
    void loadTypeFromSpec(const std::string& spec_name, TechMap& map);
    void loadCBFromSpec(const std::string& spec_name, TechMap& map,
                        bool local_fabric = false,
                        const std::vector<std::string>& constant_one_nodes = {},
                        const std::vector<std::string>& constant_zero_nodes = {});
    void loadTileConnFromSpec(const std::string& spec_name);
    void rebuildLocalTransitions();
    void activateDeferredCBTypes();
    void applyTileConnSubtypes();
    void rebuildIncomingDstMasks(bool reclassify_internal_jumps = false);
    // Classify physical crossbar neighborhoods and propagate to attached resource tiles.
    void rebuildSparseRoutingMap();
    Tile* getTile(int x, int y);
    Tile* getTile(Coord coord) const;
    // Check whether both directions have exact Tile offsets for the current grid.
    // Called by nextJumpTarget() and visitAllForwardJumpTargets().
    bool hasResolvedJumpTables() const
    {
        return reverse_topology_ready && !deferred_cb_types_pending && neighbor_grid == tile_grid.data();
    }

    // Return the unique grid tile that owns this tile's crossbar state.
    Tile* routeTile(const Tile& tile);
    TileJumpTarget resolveJump(const Tile& from, int src_node) const;
    // Enumerate loaded physical anchors without allocating a target vector.
    struct JumpTargetCursor
    {
        size_t entry = 0;
    };

    bool nextJumpTarget(const Tile& from, int src_node,
                        JumpTargetCursor& cursor, TileJumpTarget& target) const;

    std::vector<TileJumpTarget> resolveJumpTargets(const Tile& from, int src_node) const;
    TileJumpTarget resolveJumpToward(const Tile& from, int src_node, const Coord& target) const;
    // Stream resolved numeric LOCAL links for source repair and its vector callers.
    bool visitLocalTargets(const Tile& from, int local_node,
                           absl::FunctionRef<bool(const TileLocalTarget&)> visit) const;
    std::vector<TileLocalTarget> resolveLocalTargets(const Tile& from, int local_node) const;
    std::optional<RoutingTileNeighbors> routingTileNeighbors(const Tile& from) const;

    // Populate both JUMP tables after resolving Crossbar topology.
    // Called by TileType population, deferred type activation and the captured fanout fixture.
    size_t populateReverseRoutingTopology();

    static Device& current();

private:
    void filterAmbiguousJumpTargets();
    void populateIncomingLocalSources();
    std::vector<size_t> jump_neighbor_offsets, local_neighbor_offsets;
    std::vector<const Tile*> jump_neighbors, local_neighbors;
    const Referable<Tile>* neighbor_grid = nullptr;
};

int testRouteSrcNodeByPhysicalWireName(CBType& cb_type, const std::string& wire);
int testRouteDstNodeByPhysicalWireName(CBType& cb_type, const std::string& wire);
std::string testRouteWireFamilyKey(const std::string& wire);

}
