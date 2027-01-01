#include "ElapsedClock.h"
#include "Mesh.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <format>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>

namespace routing_engines
{
namespace
{
using namespace fpga;
using namespace pnr::route_detail;

constexpr Coord source{7, 12}, sink{7, 5}, sibling{7, 14};
constexpr int sink_local = 123, sibling_local = 511, sibling_dst = 32;

struct TileMasks
{
    NodeMask locals, joints, sources, destinations, pins;
    NodeMask reserved_joints, reserved_locals, incoming;
    NodeMask dst_deadend, src_deadend, joint_dst_deadend;
};

struct Capture
{
    std::map<std::pair<int, int>, TileMasks> masks;
    Route sibling_prefix;
};

// Read the numeric node indices for one captured mask.
// Called by loadFabric() for Crossbar topology and Tile masks.
// Each listed index sets a different bit.
NodeMask readMask(std::istream &row)
{
    NodeMask mask;
    for (int node; row >> node;)
        mask.setBit(node);
    return mask;
}

// Install intra-Crossbar arcs with the same source node and destination type.
// Called by loadFabric() when reading captured Crossbar topology.
void addArcs(CBType &shape, int from_type, int from, int to_type, const NodeMask &destinations)
{
    using Table = CBType::StateTable CBType::*;
    static constexpr auto tables = []
    {
        std::array<std::array<Table, 5>, 5> result{};
        result[CB_NODE_LOCAL][CB_NODE_LOCAL] = &CBType::local_local;
        result[CB_NODE_LOCAL][CB_NODE_JOINT] = &CBType::local_joint;
        result[CB_NODE_LOCAL][CB_NODE_SRC] = &CBType::local_src;
        result[CB_NODE_JOINT][CB_NODE_LOCAL] = &CBType::joint_local;
        result[CB_NODE_JOINT][CB_NODE_JOINT] = &CBType::joint_joint;
        result[CB_NODE_JOINT][CB_NODE_SRC] = &CBType::joint_src;
        result[CB_NODE_SRC][CB_NODE_JOINT] = &CBType::src_joint;
        result[CB_NODE_DST][CB_NODE_LOCAL] = &CBType::dst_local;
        result[CB_NODE_DST][CB_NODE_JOINT] = &CBType::dst_joint;
        result[CB_NODE_DST][CB_NODE_SRC] = &CBType::dst_src;
        return result;
    }();
    const auto table = tables.at(from_type).at(to_type);
    require(table, "unsupported captured Crossbar arc");
    (shape.*table)[from].nodes |= destinations;
}

// Load abstract Crossbar templates, resolved connections, masks and the sibling prefix.
// Called by case886() before rebuilding the production routing indexes.
Capture loadFabric(Mesh &mesh)
{
    auto path = std::filesystem::path(__FILE__).replace_extension("fabric");
    std::ifstream input(path);
    require(input.good(), "cannot read captured fanout fabric");
    std::map<int, CBType> templates;
    Capture capture;
    Tile *tile = nullptr;
    CBType *shape = nullptr;
    for (std::string line; std::getline(input, line);)
    {
        if (line.empty() || line.front() == '#')
            continue;
        std::istringstream row(line);
        char record;
        row >> record;
        if (record == 'C')
        {
            int id, size;
            require(bool(row >> id >> size), "invalid captured Crossbar template");
            shape = &templates[id];
            shape->size = size;
        }
        else if (record == 'T')
        {
            Coord coord;
            int id;
            require(bool(row >> coord.x >> coord.y >> id), "invalid captured Tile");
            tile = &mesh.tile(coord);
            auto &crossbar = *tile->cb_type;
            const auto type_id = crossbar.type_id;
            const auto name = crossbar.name;
            crossbar = templates.at(id);
            crossbar.type_id = crossbar.base_type_id = type_id;
            crossbar.name = name;
            shape = nullptr;
        }
        else if (record == 'W')
        {
            Wire wire;
            int type;
            require(bool(row >> type >> wire.from.x >> wire.from.y >> wire.to.x >> wire.to.y >>
                         wire.local >> wire.jump >> wire.dst >> wire.joint >> wire.joint2 >> wire.pos >>
                         wire.from_node_type >> wire.from_node >> wire.to_node_type >> wire.to_node >>
                         wire.route_jump), "invalid captured sibling fragment");
            wire.type = static_cast<Wire::Type>(type);
            wire.owns_anchor = wire.jump >= 0;
            capture.sibling_prefix.push_back(std::move(wire));
        }
        else if (shape)
        {
            if (record == 'O')
                shape->local_output_nodes = readMask(row);
            else if (record == 'N')
                shape->local_input_nodes = readMask(row);
            else if (record == 'V')
            {
                int kind, node;
                require(bool(row >> kind >> node), "invalid captured node");
                shape->rememberNodeName(CBNodeNameType(kind), node, std::format("node_{}_{}", kind, node));
            }
            else if (record == 'A')
            {
                int from_type, from, to_type;
                require(bool(row >> from_type >> from >> to_type), "invalid captured arcs");
                addArcs(*shape, from_type, from, to_type, readMask(row));
            }
            else if (record == 'H')
            {
                int src;
                Coord delta;
                require(bool(row >> src >> delta.x >> delta.y), "invalid captured SRC priority");
                shape->src_priority_deltas[src].push_back(delta);
            }
            else
                require(false, "unknown Crossbar template record");
        }
        else if (record == 'J' || record == 'K')
        {
            require(tile, "connection appeared before its Tile");
            int node, target_node;
            Coord to;
            require(bool(row >> node >> to.x >> to.y), "invalid captured resolved connection");
            Tile &target = mesh.tile(to);
            if (record == 'J')
            {
                int jump;
                require(bool(row >> target_node >> jump) && jump == node, "invalid captured JUMP");
                auto &mapping = tile->cb_type->dst_by_src[node].emplace_back();
                mapping.delta = to - tile->coord;
                mapping.target_cb_type_id = target.cb_type->type_id;
                mapping.target_tile_coord = true;
                mapping.node = target_node;
            }
            else
            {
                int target_type;
                require(bool(row >> target_type >> target_node), "invalid captured LOCAL link");
                auto &mapping = tile->cb_type->local_by_local[node].emplace_back();
                mapping.delta = to - tile->coord;
                mapping.target_cb_type_id = target.cb_type->type_id;
                mapping.target_node_type = CBNodeNameType(target_type);
                mapping.target_nodes.setBit(target_node);
            }
        }
        else
        {
            require(tile, "mask appeared before its Tile");
            auto &masks = capture.masks[{tile->coord.x, tile->coord.y}];
            switch (record)
            {
            case 'L': masks.locals = readMask(row); break;
            case 'Q': masks.joints = readMask(row); break;
            case 'S': masks.sources = readMask(row); break;
            case 'D': masks.destinations = readMask(row); break;
            case 'P': masks.pins = readMask(row); break;
            case 'R': masks.reserved_joints = readMask(row); break;
            case 'U': masks.reserved_locals = readMask(row); break;
            case 'I': masks.incoming = readMask(row); break;
            case 'E': masks.dst_deadend = readMask(row); break;
            case 'F': masks.src_deadend = readMask(row); break;
            case 'G': masks.joint_dst_deadend = readMask(row); break;
            default: require(false, "unknown captured Tile mask"); break;
            }
        }
    }
    return capture;
}

// Restore live occupancy, packed reservations and search deadends after registering the sibling.
// Called by case886() immediately before checking the free path and running Moving.
// Each Tile has separate masks and each reserved LOCAL needs its own owner entry.
void restoreMasks(Mesh &mesh, const Capture &capture, Task &task)
{
    for (const auto &[position, masks] : capture.masks)
    {
        const Coord coord{position.first, position.second};
        auto &tile = mesh.tile(coord);
        tile.cb.local_busy.nodes |= masks.locals;
        tile.cb.joint_busy.nodes |= masks.joints;
        tile.cb.src_busy.nodes |= masks.sources;
        tile.cb.dst_busy.nodes |= masks.destinations;
        tile.pin_state.leased_nodes |= masks.pins;
        tile.incoming_dst_nodes = masks.incoming;
        tile.cb.dst_deadend.nodes = masks.dst_deadend;
        tile.cb.src_deadend.nodes = masks.src_deadend;
        tile.cb.joint_dst_deadend.nodes = masks.joint_dst_deadend;
        tile.input_joint_reservations_initialized = true;
        if (masks.reserved_joints != NodeMask{})
            tile.input_joint_reservations.emplace_back(nullptr, masks.reserved_joints);
        masks.reserved_locals.for_each_set_bit([&](int node)
        {
            tile.input_local_reservations[node] = nullptr;
            return false;
        });
        if (coord == sink && masks.reserved_locals.testBit(sink_local))
            tile.input_local_reservations[sink_local] = task.to->conns.front().follow();
    }
}

// Confirm the captured seven-JUMP path using only physical arcs, live masks and packed reservations.
// Called by case886() independently of the production search.
// Check each consecutive pair because it can use a different Crossbar or resolved JUMP.
void checkFreePath(Mesh &mesh)
{
    struct Node { Coord tile; CBNodeNameType kind; int number; };
    constexpr std::array path{
        Node{source, CB_NODE_LOCAL, 164}, Node{source, CB_NODE_SRC, 225},
        Node{{7, 10}, CB_NODE_DST, 225}, Node{{7, 10}, CB_NODE_SRC, 161},
        Node{{7, 4}, CB_NODE_DST, 161}, Node{{7, 4}, CB_NODE_SRC, 4082},
        Node{{6, 2}, CB_NODE_DST, 4081}, Node{{6, 2}, CB_NODE_SRC, 3136},
        Node{{0, 7}, CB_NODE_DST, 3136}, Node{{0, 7}, CB_NODE_LOCAL, 196},
        Node{{0, 7}, CB_NODE_SRC, 163}, Node{{0, 0}, CB_NODE_DST, 163},
        Node{{0, 0}, CB_NODE_SRC, 1091}, Node{{6, 5}, CB_NODE_DST, 1091},
        Node{{6, 5}, CB_NODE_SRC, 261}, Node{sink, CB_NODE_DST, 258},
        Node{sink, CB_NODE_LOCAL, sink_local},
    };
    for (size_t i = 0; i < path.size(); ++i)
    {
        const auto node = path[i];
        auto &tile = mesh.tile(node.tile);
        require(!congestionNodeMask(tile.cb, node.kind).testBit(node.number) &&
                (node.kind != CB_NODE_LOCAL || !tile.isPinNodeLeased(node.number)),
                "the captured free path contains a leased node");
        require((node.kind != CB_NODE_SRC || !tile.cb.src_deadend.nodes.testBit(node.number)) &&
                (node.kind != CB_NODE_DST || !tile.cb.dst_deadend.nodes.testBit(node.number)),
                "the captured free path contains a JUMP marked as a deadend");
        if (node.kind == CB_NODE_LOCAL && node.tile != sink && node.tile != source)
            require(!tile.input_local_reservations.contains(node.number), "the captured relay is reserved");
        if (i + 1 == path.size())
            continue;
        const auto next = path[i + 1];
        if (node.tile == next.tile)
        {
            require(pnr::CrossbarTraversal::visitAllSuccessors(*tile.cb_type, node.kind, node.number,
                [&](CBNodeNameType kind, int number)
                { return kind == next.kind && number == next.number; }), "missing captured Crossbar arc");
        }
        else
        {
            const auto jumps = mesh.device.resolveJumpTargets(tile, node.number);
            require(node.kind == CB_NODE_SRC && next.kind == CB_NODE_DST &&
                std::ranges::any_of(jumps, [&](const auto &jump)
                { return jump.tile->coord == next.tile && jump.dst_node == next.number; }),
                "missing captured inter-Tile JUMP");
            const auto &incoming = mesh.tile(next.tile).cb_type->src_by_dst.get(next.number);
            require(std::ranges::any_of(incoming, [&](const auto &jump)
                { return jump.delta == node.tile - next.tile && jump.node == node.number; }),
                "missing reverse entry for a captured inter-Tile JUMP");
        }
    }
}

} // namespace

// Route the displaced fanout through the captured fabric while retaining the driver's nearby branch.
// Called by runRoutingEngineRegression() for 8.86_moving_retraces_captured_displaced_fanout.
// Each search engine's expansion count is reported separately to diagnose a change in the search.
void case886()
{
    Mesh mesh(11, 15, false);
    auto capture = loadFabric(mesh);
    require(capture.masks.size() == 109 && capture.sibling_prefix.size() == 2,
            "the pre-fanout capture is incomplete");
    auto &driver = mesh.cell(source, "driver", {{"O", true}}, false, "LUT2", 15);
    auto &load = mesh.cell(sink, "target", {{"I5", false}}, false, "LUT6", 15);
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    auto &signal = mesh.net(driver, "O", load, "I5", "displaced_fanout");
    mesh.net(driver, "O", other, "I0", "displaced_fanout");
    auto task = mesh.task(signal, driver, load, "I5");
    task.fanout = true;
    auto seed = mesh.task(signal, driver, other);
    auto &outputs = mesh.tile(source).tile_type->pin_map.output_nodes[
        mesh.tile(source).getNodeNum("LUT2", "O", 15)];
    outputs.setBit(156);
    outputs.setBit(164);
    mesh.tile(sink).tile_type->pin_map.nodes[{"LUT6", "I5", 15}].setBit(sink_local);
    auto &sibling_pin = mesh.tile(sibling).tile_type->pin_map.nodes[{"LUT6", "I0", 3}];
    sibling_pin = {};
    sibling_pin.setBit(sibling_local);
    mesh.ground(capture.sibling_prefix, sibling, sibling_dst, sibling_local);
    mesh.finalize(false);
    const auto table_start = scalepnr::ElapsedClock::now();
    mesh.device.populateReverseRoutingTopology();
    std::cout << "captured reverse table " << std::chrono::duration<double, std::milli>(
        scalepnr::ElapsedClock::now() - table_start).count() << " ms wall\n";
    mesh.store(seed, capture.sibling_prefix);
    restoreMasks(mesh, capture, task);
    checkFreePath(mesh);

    auto &router = mesh.router;
    router.moving_stage = router.moving_trunks_stage = true;
    router.fanout_preemption_enabled = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(&driver);
    // The earlier Example 1 connections have already initialized these direction orders.
    fpga::CBType::angleOrder(sink - source);
    const auto start = scalepnr::ElapsedClock::now();
    const auto before = pnr::routeSearchCounts();
    const auto cpu_start = scalepnr::processCpuMicroseconds();
    const bool connected = router.routeNetTask(task, 0, MovingForwardProbe::before_endpoint_relocation);
    const auto cpu_ms = (scalepnr::processCpuMicroseconds() - cpu_start) / 1000.0;
    const auto after = pnr::routeSearchCounts();
    std::cout << "captured fanout " << std::chrono::duration<double, std::milli>(
        scalepnr::ElapsedClock::now() - start).count() << " ms wall " << cpu_ms << " ms CPU";
    for (size_t i = 0; i < before.size(); ++i)
        std::cout << ' ' << pnr::route_search_engine_names[i] << '=' << after[i] - before[i];
    std::cout << '\n';
    require(connected && router.routeTaskIsComplete(task), "the captured fanout did not reconnect");
    require(driver.coord == source && load.coord == sink && router.route_stats.preempt_success == 0,
            "the captured fanout changed placement or preempted a route");
    // Compare engine work independently of the wall-clock time spent loading indexes.
    // Called by the work limits below for both join directions.
    const auto expanded = [&](Engine engine)
    {
        const auto slot = static_cast<size_t>(engine);
        return after[slot] - before[slot];
    };
    require(expanded(Engine::forward_join) + expanded(Engine::backward_join) <= 6500,
            "the captured fanout expanded too many join states");
    expectPath(mesh.route(seed), capture.sibling_prefix);
}

} // namespace routing_engines
