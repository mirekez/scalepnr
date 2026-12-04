#include "Mesh.h"
#include "FullSearch.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <format>
#include <map>
#include <sstream>

namespace routing_engines
{
namespace
{

using namespace fpga;

struct Node
{
    Coord tile;
    CBNodeNameType kind;
    int id;
    bool operator==(const Node &) const = default;
};

struct CrossbarState
{
    CBState crossbar{};
    NodeMask pins;
};

struct DetourCapture
{
    Coord aim{};
    NodeMask reserved;
    std::vector<Node> detour;
    std::vector<Node> alternate_detour;
    std::vector<Node> short_path;
    Route expected_detour;
    Route expected_alternate;
    std::vector<std::pair<Node, Node>> blocked_arcs;
    std::map<std::pair<int, int>, CrossbarState> tiles;
};

// Decode the capture's named node namespace.
// Called by readCaptureNode().
CBNodeNameType nodeKind(std::string_view name)
{
    if (name == "LOCAL")
        return CB_NODE_LOCAL;
    if (name == "JOINT")
        return CB_NODE_JOINT;
    if (name == "SRC")
        return CB_NODE_SRC;
    require(name == "DST", "unknown node namespace in detour capture");
    return CB_NODE_DST;
}

// Select the captured occupancy or deadend bitmap by its record label.
// Called by readCapture().
NodeMask &captureMask(CrossbarState &state, std::string_view name)
{
    if (name == "PIN")
        return state.pins;
    if (name == "SRC_DEADEND")
        return state.crossbar.src_deadend.nodes;
    if (name == "DST_DEADEND")
        return state.crossbar.dst_deadend.nodes;
    return pnr::Docking::terminalMask(state.crossbar, nodeKind(name));
}

// Read a node and translate its wire namespace for the router.
// Called by readCapture().
Node readCaptureNode(std::istream &row)
{
    Node node{};
    std::string kind;
    require(bool(row >> node.tile.x >> node.tile.y >> kind >> node.id) &&
                node.id >= 0 && node.id < CB_MAX_NODES &&
                node.tile.x >= 0 && node.tile.y >= 0,
            "invalid node in detour capture");
    node.kind = nodeKind(kind);
    return node;
}

// Read the numeric paths, captured masks and placement aim.
// Called by case12Detour().
DetourCapture readCapture()
{
    const auto path = std::filesystem::path(__FILE__).replace_extension(".txt");
    std::ifstream input(path);
    require(bool(input), "cannot open backward detour capture");
    DetourCapture capture;
    for (std::string line; std::getline(input, line);)
    {
        std::istringstream row(line);
        std::string record;
        if (!(row >> record) || record.starts_with('#'))
            continue;
        if (record == "aim")
        {
            require(bool(row >> capture.aim.x >> capture.aim.y), "missing detour aim");
            continue;
        }

        if (record == "expected_hop" || record == "expected_alternate_hop")
        {
            Wire hop;
            hop.type = Wire::WIRE_ROUTE_EDGE;
            hop.from_node_type = CB_NODE_SRC;
            hop.to_node_type = CB_NODE_DST;
            require(bool(row >> hop.from.x >> hop.from.y >> hop.from_node >>
                         hop.to.x >> hop.to.y >> hop.to_node) && hop.from != hop.to,
                    "invalid expected inter-Tile jump");
            auto &expected = record == "expected_hop" ? capture.expected_detour : capture.expected_alternate;
            expected.push_back(hop);
            continue;
        }

        if (record == "detour" || record == "alternate" || record == "short")
        {
            const Node node = readCaptureNode(row);
            auto &route = record == "detour" ? capture.detour :
                record == "alternate" ? capture.alternate_detour : capture.short_path;
            route.push_back(node);
            capture.tiles.try_emplace(std::pair{node.tile.x, node.tile.y});
            continue;
        }

        if (record == "blocked")
        {
            const Node from = readCaptureNode(row);
            const Node to = readCaptureNode(row);
            capture.blocked_arcs.emplace_back(from, to);
            capture.tiles.try_emplace(std::pair{from.tile.x, from.tile.y});
            capture.tiles.try_emplace(std::pair{to.tile.x, to.tile.y});
            continue;
        }

        NodeMask *mask = &capture.reserved;
        if (record == "state")
        {
            int x, y;
            std::string kind;
            require(bool(row >> x >> y >> kind), "invalid detour state header");
            mask = &captureMask(capture.tiles.at({x, y}), kind);
        }
        else
            require(record == "reserved", "unknown record in detour capture");

        for (int id; row >> id;)
        {
            require(id >= 0 && id < CB_MAX_NODES, "invalid detour mask bit");
            mask->setBit(id);
        }

        require(row.eof(), "invalid detour mask");
    }

    return capture;
}
// Load numeric fabric records and the independently stored expected jumps.
// Called by case12Detour().

// Replace free zero-displacement SRC/DST pairs with same-Crossbar JOINTs for replay.
// Called by case12Detour() on the long paths while the stored capture remains intact.
// Each path must be scanned in order to preserve its physical inter-Tile hops.
size_t normalizeSameTileJumps(std::vector<Node> &path, const DetourCapture &capture)
{
    constexpr int synthetic_joint = CB_MAX_NODES - 1;
    size_t normalized = 0;
    for (size_t i = 1; i + 2 < path.size(); ++i)
    {
        const auto src = path[i], dst = path[i + 1];
        if (src.kind != CB_NODE_SRC || dst.kind != CB_NODE_DST || src.tile != dst.tile)
            continue;

        const auto &cb = capture.tiles.at({src.tile.x, src.tile.y}).crossbar;
        require(path[i - 1].kind == CB_NODE_DST && path[i - 1].tile == src.tile &&
                    path[i + 2].kind == CB_NODE_SRC && path[i + 2].tile == src.tile &&
                    !cb.src_busy.nodes.testBit(src.id) && !cb.dst_busy.nodes.testBit(dst.id) &&
                    !cb.src_deadend.nodes.testBit(src.id) && !cb.dst_deadend.nodes.testBit(dst.id),
                "cannot normalize an occupied or disconnected same-Tile jump");
        const Node joint{src.tile, CB_NODE_JOINT, synthetic_joint};
        require(!cb.joint_busy.nodes.testBit(synthetic_joint) &&
                    std::ranges::find(capture.detour, joint) == capture.detour.end() &&
                    std::ranges::find(capture.alternate_detour, joint) == capture.alternate_detour.end() &&
                    std::ranges::find(capture.short_path, joint) == capture.short_path.end(),
                "synthetic JOINT collides with a captured Crossbar node");
        path[i] = joint;
        path.erase(path.begin() + i + 1);
        ++normalized;
    }
    return normalized;
}

// Install one captured arc or resolved jump with generated numeric names.
// Called by loadCrossbars().
void connect(Device &device, const Node &from, const Node &to)
{
    auto &departure = *device.getTile(from.tile.x, from.tile.y)->cb_type;
    auto &landing = *device.getTile(to.tile.x, to.tile.y)->cb_type;
    departure.rememberNodeName(from.kind, from.id, std::format("node_{}_{}", int(from.kind), from.id));
    landing.rememberNodeName(to.kind, to.id, std::format("node_{}_{}", int(to.kind), to.id));
    if (from.kind == CB_NODE_SRC && to.kind == CB_NODE_DST)
    {
        require(from.tile != to.tile, "captured physical jump must cross Tiles");
        CBType::ResolvedJump jump{};
        jump.delta = to.tile - from.tile;
        jump.target_tile_coord = true;
        jump.target_cb_type_id = landing.type_id;
        jump.dsts.nodes.setBit(to.id);
        auto &mappings = departure.dst_by_src[from.id];
        if (std::ranges::find(mappings, jump) == mappings.end())
            mappings.push_back(std::move(jump));
        return;
    }

    require(from.tile == to.tile, "invalid captured Crossbar arc");
    if (to.kind == CB_NODE_SRC)
    {
        if (from.kind == CB_NODE_LOCAL)
            departure.local_src[from.id].nodes.setBit(to.id);
        else if (from.kind == CB_NODE_DST)
            departure.dst_src[from.id].nodes.setBit(to.id);
        else
        {
            require(from.kind == CB_NODE_JOINT, "invalid captured SRC arc");
            departure.joint_src[from.id].nodes.setBit(to.id);
        }
    }
    else if (to.kind == CB_NODE_LOCAL)
    {
        if (from.kind == CB_NODE_DST)
            departure.dst_local[from.id].nodes.setBit(to.id);
        else
        {
            require(from.kind == CB_NODE_JOINT, "invalid captured LOCAL arc");
            departure.joint_local[from.id].nodes.setBit(to.id);
        }
    }
    else
    {
        require(to.kind == CB_NODE_JOINT, "invalid captured JOINT arc");
        if (from.kind == CB_NODE_DST)
            departure.dst_joint[from.id].nodes.setBit(to.id);
        else
        {
            require(from.kind == CB_NODE_JOINT, "invalid captured JOINT predecessor");
            departure.joint_joint[from.id].nodes.setBit(to.id);
        }
    }
}

// Reapply the captured lease, pin, and deadend masks before an independent replay.
// Called by loadCrossbars() and case12Detour().
// Each Crossbar has independent captured occupancy and an existing type pointer.
void loadStates(Device &device, const DetourCapture &capture)
{
    for (const auto &[at, state] : capture.tiles)
    {
        auto &tile = *device.getTile(at.first, at.second);
        tile.cb = state.crossbar;
        tile.cb.type = tile.cb_type;
        tile.pin_state.leased_nodes = state.pins;
    }

}

// Build the sparse captured mesh and install the retained connectivity.
// Called by case12Detour().
// Each retained Crossbar has its own coordinate, arc rows, and physical jump mappings.
void loadCrossbars(Device &device, const DetourCapture &capture)
{
    device.tile_grid.clear();
    device.cb_types.clear();
    device.tile_types.clear();
    device.local_route_wire_mappings.clear();
    device.route_wire_graph.clear();
    device.size_width = device.size_height = 0;
    for (const auto &[at, state] : capture.tiles)
    {
        device.size_width = std::max(device.size_width, at.first + 1);
        device.size_height = std::max(device.size_height, at.second + 1);
    }

    device.grid_spec.size = {device.size_width, device.size_height};
    device.tile_grid.resize(device.size_width * device.size_height);
    device.cb_types.reserve(capture.tiles.size());
    for (const auto &[at, state] : capture.tiles)
    {
        auto &tile = *device.getTile(at.first, at.second);
        tile.coord = tile.cb_coord = {at.first, at.second};
        tile.name = tile.coord;
        auto &type = device.cb_types.emplace_back();
        type.type_id = type.base_type_id = device.cb_types.size() - 1;
        type.name = std::format("crossbar_{}", type.type_id);
        tile.cb_type = &type;
    }

    for (const auto *path : {&capture.detour, &capture.alternate_detour, &capture.short_path})
        for (size_t i = 1; i < path->size(); ++i)
            connect(device, (*path)[i - 1], (*path)[i]);
    for (const auto &[from, to] : capture.blocked_arcs)
        connect(device, from, to);
    const auto &driver = capture.detour.front();
    const auto &sink = capture.detour.back();
    device.getTile(driver.tile.x, driver.tile.y)->cb_type->local_output_nodes.setBit(driver.id);
    device.getTile(sink.tile.x, sink.tile.y)->cb_type->local_input_nodes.setBit(sink.id);
    for (auto &type : device.cb_types)
        type.rebuildOutgoingSrcs();
    device.rebuildIncomingDstMasks();
    loadStates(device, capture);
}

// Verify the independent short witness against loaded topology and captured leases.
// Called by case12Detour() before the trace can learn any deadends.
// Each consecutive pair needs its own directed arc or physical landing check.
void checkFreePath(Device &device, const DetourCapture &capture)
{
    const auto &path = capture.short_path;
    for (size_t i = 0; i < path.size(); ++i)
    {
        const auto &node = path[i];
        const auto &tile = *device.getTile(node.tile.x, node.tile.y);
        const auto &cb = tile.cb;
        bool free = false;
        switch (node.kind)
        {
        case CB_NODE_LOCAL:
            free = !cb.local_busy.nodes.testBit(node.id) && !tile.isPinNodeLeased(node.id);
            break;
        case CB_NODE_JOINT:
            free = !cb.joint_busy.nodes.testBit(node.id) &&
                   (node.tile != path.back().tile || !capture.reserved.testBit(node.id));
            break;
        case CB_NODE_SRC:
            free = !cb.src_busy.nodes.testBit(node.id) && !cb.src_deadend.nodes.testBit(node.id);
            break;
        case CB_NODE_DST:
            free = !cb.dst_busy.nodes.testBit(node.id) && !cb.dst_deadend.nodes.testBit(node.id);
            break;
        default:
            break;
        }

        require(free, "nine-jump witness uses a busy, reserved or marked node");
        if (i + 1 == path.size())
            break;
        const auto &next = path[i + 1];
        if (node.kind != CB_NODE_SRC || next.kind != CB_NODE_DST)
        {
            const bool connected = pnr::FullSearch::visitSuccessors(
                *tile.cb_type, node.kind, node.id,
                [&](CBNodeNameType kind, int id) { return kind == next.kind && id == next.id; });
            require(connected, "nine-jump witness has a disconnected Crossbar arc");
        }
        else
        {
            const auto landings = device.resolveJumpTargets(tile, node.id);
            require(std::ranges::any_of(landings, [&](const auto &target)
            {
                return target.tile->coord == next.tile && target.dst_node == next.id;
            }), "nine-jump witness has a disconnected physical jump");
        }
    }

}

// Keep the resolved physical jumps in path order for expectPath().
// Called by case12Detour() for the captured long and short paths.
// Every jump must preserve its place in the source-to-sink sequence.
Route expectedRoute(const std::vector<Node> &path)
{
    Route expected;
    for (size_t i = 1; i < path.size(); ++i)
        if (path[i - 1].kind == CB_NODE_SRC && path[i].kind == CB_NODE_DST)
        {
            auto &wire = expected.emplace_back();
            wire.type = Wire::WIRE_ROUTE_EDGE;
            wire.from = path[i - 1].tile;
            wire.to = path[i].tile;
            wire.from_node_type = CB_NODE_SRC;
            wire.from_node = path[i - 1].id;
            wire.to_node_type = CB_NODE_DST;
            wire.to_node = path[i].id;
        }

    auto &terminal = expected.emplace_back();
    terminal.type = Wire::WIRE_TILE_PIN;
    terminal.from = terminal.to = path.back().tile;
    terminal.local = path.back().id;
    return expected;
}

} // namespace

// Reproduce the captured first-success detour and prove the free alternate path.
// Called by runRoutingEngineRegression() for 1.2_trace_backward_detour.
void case12Detour()
{
    auto capture = readCapture();
    require(!capture.detour.empty() && !capture.alternate_detour.empty() &&
                !capture.short_path.empty(),
            "detour capture must contain all three paths");
    require(normalizeSameTileJumps(capture.detour, capture) == 2 &&
                normalizeSameTileJumps(capture.alternate_detour, capture) == 1,
            "unexpected same-Tile jumps in the raw capture");
    auto &device = Device::current();
    const auto &driver = capture.detour.front();
    const auto &sink = capture.detour.back();
    require(driver.kind == CB_NODE_LOCAL && sink.kind == CB_NODE_LOCAL &&
                capture.short_path.front() == driver && capture.short_path.back() == sink &&
                capture.alternate_detour.front() == driver && capture.alternate_detour.back() == sink,
            "all captured paths must connect the same LOCAL endpoints");
    loadCrossbars(device, capture);
    checkFreePath(device, capture);
    const auto detour = expectedRoute(capture.detour);
    const auto alternate_detour = expectedRoute(capture.alternate_detour);
    const auto short_path = expectedRoute(capture.short_path);
    const auto crosses_tile = [](const Wire &wire) { return wire.from != wire.to; };
    require(std::ranges::count_if(detour, crosses_tile) == 481 &&
                std::ranges::count_if(alternate_detour, crosses_tile) == 472 &&
                std::ranges::count_if(short_path, crosses_tile) == 9,
            "captured paths must have 481, 472, and nine jumps between Tiles");

    auto index = pnr::buildBackwardResolveIndex(device, sink.tile, device.size_height);
    auto &destination = *device.getTile(sink.tile.x, sink.tile.y);
    const auto trace = [&]
    {
        return pnr::traceBackwardToTakeoff(destination, NodeMask{0, 1} << sink.id,
            capture.aim, index, [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
            {
                if (tile.coord != driver.tile ||
                    !tile.cb_type->local_src.get(driver.id).nodes.testBit(src))
                    return false;
                choice.local = driver.id;
                return true;
            }, {}, nullptr, nullptr, 32768,
            [&](Tile &tile) { return tile.coord == driver.tile; },
            Engine::moving_trunk, {}, {}, {}, nullptr, capture.reserved);
    };
    const auto result = trace();
    require(result.success && !result.takeoff_needs_preemption,
            "backward trace did not finish through the captured free resources");
    capture.expected_detour.push_back(detour.back());
    require(result.fragments.size() == 343 && pnr::combinatorialRouteVisitsValid(result.fragments),
            std::format("expected a legal 343-fragment trace before adding the driver pin, got {}",
                        result.fragments.size()));
    expectPath(result.fragments, capture.expected_detour);

    loadStates(device, capture);
    auto &split = *device.getTile(22, 59);
    require(!split.cb.dst_busy.nodes.testBit(3842) && !split.cb.dst_busy.nodes.testBit(3845),
            "captured lanes must both be free before the forced-choice control");
    split.cb.dst_busy.nodes.setBit(3842);
    checkFreePath(device, capture);
    const auto alternate = trace();
    require(alternate.success, "forcing the second lane did not complete the backward trace");
    capture.expected_alternate.push_back(alternate_detour.back());
    require(alternate.fragments.size() == 392 && pnr::combinatorialRouteVisitsValid(alternate.fragments),
            std::format("expected a legal 392-fragment trace after forcing the alternate lane, got {}",
                        alternate.fragments.size()));
    expectPath(alternate.fragments, capture.expected_alternate);
}
// Compare both three-visit traces against their exact jumps and retained endpoint.
// Called by runRoutingEngineRegression() for 1.2_trace_backward_detour.

} // namespace routing_engines
