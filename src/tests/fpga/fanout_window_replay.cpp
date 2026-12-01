#include "Device.h"
#include "RouteDesign.h"
#include "Tech.h"
#include "Wire.h"

#include <array>
#include <filesystem>
#include <fstream>
#include <json/json.h>
#include <list>
#include <stdexcept>

namespace
{
using namespace fpga;

void require(bool condition, const char *message)
{
    if (!condition)
        throw std::runtime_error(message);
}
// Stop the replay at the first inconsistent input or result.
// Called by capture decoding and replay verification.

int number(const Json::Value &row, unsigned i)
{
    return row[i].asInt();
}
// Read a numeric field from a captured row.
// Called by the shape and route decoders.

Coord coord(const Json::Value &row, unsigned i = 0)
{
    return {number(row, i), number(row, i + 1)};
}
// Decode two adjacent grid coordinates.
// Called by topology, endpoint and wire decoding.

NodeMask mask(const Json::Value &nodes)
{
    NodeMask result;
    for (const auto &node : nodes)
    {
        require(node.asInt() >= 0 && node.asInt() < CB_MAX_NODES, "invalid captured node");
        result.setBit(node.asInt());
    }
    return result;
}
// Restore the recorded node IDs as a bitmap.
// Called by topology, lease and endpoint decoding.
// Each recorded ID contributes one bit at its original position.

void loadType(CBType &type, const Json::Value &snapshot)
{
    static constexpr CBNodeNameType from[] = {
        CB_NODE_LOCAL, CB_NODE_LOCAL, CB_NODE_LOCAL, CB_NODE_DST, CB_NODE_DST,
        CB_NODE_DST, CB_NODE_JOINT, CB_NODE_JOINT, CB_NODE_JOINT, CB_NODE_SRC};
    static constexpr CBNodeNameType to[] = {
        CB_NODE_SRC, CB_NODE_JOINT, CB_NODE_LOCAL, CB_NODE_SRC, CB_NODE_JOINT,
        CB_NODE_LOCAL, CB_NODE_SRC, CB_NODE_JOINT, CB_NODE_LOCAL, CB_NODE_JOINT};
    static constexpr std::array labels{"local_", "joint_", "unused_", "src_", "dst_"};
    const auto name = [&](CBNodeNameType kind, int node)
    {
        type.rememberNodeName(kind, node, labels.at(kind) + std::to_string(node));
    };
    for (const auto &row : snapshot["arcs"])
    {
        const int kind = number(row, 0);
        require(kind >= 0 && kind < int(std::size(from)), "unknown Crossbar arc type");
        const int id = number(row, 1);
        const auto bits = mask(row[2]);
        name(from[kind], id);
        for (const auto &target : row[2])
            name(to[kind], target.asInt());
        switch (kind)
        {
        case 0: type.local_src[id].nodes = bits; break;
        case 1: type.local_joint[id].nodes = bits; break;
        case 2: type.local_local[id].nodes = bits; break;
        case 3: type.dst_src[id].nodes = bits; break;
        case 4: type.dst_joint[id].nodes = bits; break;
        case 5: type.dst_local[id].nodes = bits; break;
        case 6: type.joint_src[id].nodes = bits; break;
        case 7: type.joint_joint[id].nodes = bits; break;
        case 8: type.joint_local[id].nodes = bits; break;
        case 9: type.src_joint[id].nodes = bits; break;
        default: throw std::runtime_error("unknown Crossbar arc type");
        }
    }
    const auto &ports = snapshot["ports"];
    type.local_input_nodes = mask(ports[0]);
    type.local_output_nodes = mask(ports[1]);
    type.valid_src_nodes = mask(ports[2]);
    type.valid_dst_nodes = mask(ports[3]);
}
// Load a Crossbar's original numeric arcs and generate its node labels.
// Called when the replay builds the region's Crossbar types.
// Each row selects a sparse matrix, and each endpoint needs its own label.

Wire wire(const Json::Value &row)
{
    Wire result;
    result.type = Wire::Type(number(row, 0));
    result.from = coord(row, 1);
    result.to = coord(row, 3);
    result.local = number(row, 5);
    result.jump = number(row, 6);
    result.route_jump = number(row, 7);
    result.dst = number(row, 8);
    result.joint = number(row, 9);
    result.joint2 = number(row, 10);
    result.pos = number(row, 11);
    result.from_node_type = number(row, 12);
    result.from_node = number(row, 13);
    result.to_node_type = number(row, 14);
    result.to_node = number(row, 15);
    result.shared = number(row, 16);
    result.owns_dst = number(row, 17);
    result.owns_landing = number(row, 18);
    result.owns_from = number(row, 19);
    result.landing_unrouted = number(row, 20);
    if (result.type == Wire::WIRE_TILE_PIN)
        result.setEndpoint({.resource = coord(row, 21), .resource_node = number(row, 23),
                            .pin_dir = number(row, 24)});
    return result;
}
// Restore the numeric route fragment and its ownership flags.
// Called by the retained route loader.

void loadTiles(Device &device, const Json::Value &capture)
{
    const auto &tiles = capture["tiles"];
    const auto &types = capture["types"];
    const auto [width, height] = coord(capture["size"]);
    require(width == 10 && height == 10 && tiles.size() == 100,
            "the capture must contain a 10×10 Tile window");
    device.tile_grid.clear();
    device.tile_types.clear();
    device.cb_types.clear();
    device.size_width = width;
    device.size_height = height;
    device.grid_spec.size = {width, height};
    device.tile_grid.resize(width * height);
    device.tile_types.resize(device.tile_grid.size());
    device.cb_types.reserve(types.size() + tiles.size());
    for (const auto &row : types)
        loadType(device.cb_types.emplace_back(), row);
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
        {
            auto &tile = *device.getTile(x, y);
            tile.coord = tile.cb_coord = tile.name = {x, y};
            tile.full_name = "tile_" + std::to_string(x) + "_" + std::to_string(y);
            tile.tile_type = &device.tile_types[y * width + x];
            tile.tile_type->name = tile.full_name;
            tile.type = Tile::TILE_LUTS;
            tile.tile_type->type = tile.type;
        }
    for (const auto &row : tiles)
    {
        const auto at = coord(row["coord"]);
        auto &tile = *device.getTile(at.x, at.y);
        tile.cb_coord = coord(row["crossbar_coord"]);
        const int original_type = row["type"].asInt();
        if (original_type < 0)
            continue;
        const auto id = device.cb_types.size();
        auto &type = device.cb_types.emplace_back(device.cb_types[original_type]);
        type.type_id = type.base_type_id = id;
        type.name = "crossbar_" + std::to_string(id);
        tile.cb_type = tile.cb.type = &type;
        const auto &state = row["state"];
        tile.cb.local_busy.nodes = mask(state["local_busy"]);
        tile.cb.joint_busy.nodes = mask(state["joint_busy"]);
        tile.cb.src_busy.nodes = mask(state["src_busy"]);
        tile.cb.dst_busy.nodes = mask(state["dst_busy"]);
        tile.pin_state.leased_nodes = mask(state["pin_leases"]);
        tile.cb.src_deadend.nodes = mask(state["src_deadend"]);
        tile.cb.dst_deadend.nodes = mask(state["dst_deadend"]);
        tile.incoming_dst_nodes = mask(state["incoming_dst"]);
        tile.input_joint_reservations_initialized = true;
        if (const auto joints = mask(state["reserved_joints"]); joints != NodeMask{})
            tile.input_joint_reservations.emplace_back(nullptr, joints);
    }
    for (const auto &row : tiles)
    {
        const auto at = coord(row["coord"]);
        auto &tile = *device.getTile(at.x, at.y);
        auto *owner = device.getTile(tile.cb_coord.x, tile.cb_coord.y);
        if (owner && owner != &tile && owner->cb_type && tile.cb_type)
            tile.cb_type->base_type_id = owner->cb_type->base_type_id;
    }
    for (const auto &row : tiles)
    {
        const auto at = coord(row["coord"]);
        auto &tile = *device.getTile(at.x, at.y);
        if (!tile.cb_type)
            continue;
        auto &cb = *tile.cb_type;
        for (const auto &link : row["jumps"])
        {
            const auto landed = coord(link);
            auto *target = device.getTile(landed.x, landed.y);
            if (!target || !target->cb_type)
                continue;
            auto &jump = cb.dst_by_src[number(link, 2)].emplace_back();
            jump.delta = landed - at;
            jump.target_cb_type_id = target->cb_type->type_id;
            jump.target_tile_coord = true;
            jump.dsts.nodes.setBit(number(link, 3));
        }
        for (const auto &link : row["local_links"])
        {
            const auto landed = coord(link);
            auto *target = device.getTile(landed.x, landed.y);
            if (!target || !target->cb_type)
                continue;
            auto &local = cb.local_by_local[number(link, 2)].emplace_back();
            local.delta = landed - at;
            local.target_cb_type_id = target->cb_type->base_type_id;
            local.target_node_type = CBNodeNameType(number(link, 3));
            local.target_nodes.setBit(number(link, 4));
        }
        for (const auto &priority : row["priorities"])
            cb.src_priority_deltas[number(priority, 2)].push_back(coord(priority));
        cb.rebuildOutgoingSrcs();
    }
}
// Restore the captured 10×10 window and route links that stay in it.
// Called once by the Fanouts replay before installing any route bindings.

// Run the same placed Fanout with the captured landing occupied or with the jump free.
// Called by fanoutWindowReplay() for the blocked snapshot and its positive control.
void replayFanout(const Json::Value &capture, bool free_ingress)
{
    auto &device = Device::current();
    loadTiles(device, capture);
    std::list<Referable<rtl::Cell>> cells;
    technology::Tech tech;
    tech.init();
    auto &module = tech.design.modules.emplace_back();
    tech.design.top_cell.module_ref.set(&module);
    tech.design.top.cell_ref.set(&tech.design.top_cell);
    auto &router = tech.route;
    router.fanout_stage = true;
    router.complete_routes_only = true;
    router.route_preemption_enabled = false;
    router.route_recursion_budget = 5;
    router.iteration_limit = 64;

    const auto makeEndpoint = [&](const Json::Value &endpoint, bool output)
        -> Referable<rtl::Inst> &
    {
        auto &cell = cells.emplace_back();
        cell.name = endpoint["name"].asString();
        cell.type = endpoint["type"].asString();
        auto &port = cell.ports.emplace_back();
        port.name = endpoint["port"].asString();
        port.type = output ? rtl::Port::PORT_OUT : rtl::Port::PORT_IN;
        auto &inst = tech.design.top.insts.emplace_back();
        inst.cell_ref.set(&cell);
        inst.parent_ref.set(&tech.design.top);
        inst.coord = coord(endpoint["tile"]);
        inst.pos = endpoint["position"].asInt();
        auto *tile = device.getTile(inst.coord.x, inst.coord.y);
        require(tile, "endpoint outside restored grid");
        inst.tile.set(static_cast<Referable<Tile> *>(tile));
        tile->cb_coord = coord(endpoint["crossbar"]);
        auto &conn = inst.conns.emplace_back();
        conn.port_ref.set(&port);
        conn.inst_ref.set(&inst);
        const auto pins = mask(endpoint["locals"]);
        auto &pin_map = tile->tile_type->pin_map;
        if (output)
            pin_map.output_nodes[tile->getNodeNum(cell.type, port.name, inst.pos)] = pins;
        else
            pin_map.nodes[{cell.type, port.name, inst.pos}] = pins;
        return inst;
    };
    // Restore endpoint placement and the captured resource-to-Crossbar pin mapping.
    // Called for the requesting endpoints and the retained sibling sink.

    auto &source = makeEndpoint(capture["source"], true);
    auto &sink = makeEndpoint(capture["sink"], false);
    auto &sibling = makeEndpoint(capture["sibling"], false);
    auto &output = source.conns.front();
    sink.conns.front().set(&output);
    sibling.conns.front().set(&output);
    for (const auto &row : capture["tiles"])
    {
        if (row["type"].asInt() < 0)
            continue;
        const auto at = coord(row["coord"]);
        auto &tile = *device.getTile(at.x, at.y);
        const auto &owners = row["state"]["reserved_locals"];
        for (const auto &id : owners.getMemberNames())
            tile.input_local_reservations.emplace(std::stoi(id),
                owners[id].asBool() ? &output : nullptr);
    }

    const auto from_port = output.port_ref->name;
    const auto to_port = sink.conns.front().port_ref->name;
    auto &net = module.nets.emplace_back();
    net.name = "fanout";
    router.indexSourceRoute(&net, &source, from_port);
    auto &seed = sibling.wires.emplace_back();
    for (const auto &row : capture["seed"])
        seed.push_back(wire(row));
    const auto seed_route = fpga::attachNetRoute(net, sibling, 0, &source, &sibling,
        from_port, sibling.conns.front().port_ref->name, "seed");
    fpga::registerNetRouteTiles(net, seed, seed_route);
    sink.wires.emplace_back();
    fpga::attachNetRoute(net, sink, 0, &source, &sink, from_port, to_port, net.name);

    constexpr int exit_src = 3858, ingress_dst = 3857, sink_local = 119, retained_dst = 259;
    constexpr Coord exit_coord{5, 3}, landing_coord{4, 4}, retained_coord{9, 4};
    auto &exit = *device.getTile(exit_coord.x, exit_coord.y);
    auto &landing = *device.getTile(landing_coord.x, landing_coord.y);
    require(exit.cb.src_busy.nodes.testBit(exit_src) &&
                landing.cb.dst_busy.nodes.testBit(ingress_dst) &&
                !landing.isPinNodeLeased(sink_local) &&
                landing.input_local_reservations.at(sink_local) == &output,
            "the replay lost the captured occupancy or the mapped sink LOCAL");
    if (free_ingress)
    {
        exit.cb.src_busy.nodes.clearBit(exit_src);
        landing.cb.dst_busy.nodes.clearBit(ingress_dst);
    }

    pnr::RouteDesign::RouteTask task{.from = &source, .to = &sink, .net = &net,
        .from_port = from_port, .to_port = to_port, .net_name = net.name,
        .fanout = true, .endpoints_prepared = true};
    const bool routed = router.routeFanoutTask(task, 0, pnr::route_detail::MovingForwardProbe::normal);
    require(routed == free_ingress && router.routeTaskIsComplete(task) == free_ingress,
            "the placed Fanout did not respect the captured physical obstruction");
    require(source.coord == coord(capture["source"]["tile"]) &&
                source.pos == capture["source"]["position"].asInt() &&
                sink.coord == coord(capture["sink"]["tile"]) &&
                sink.pos == capture["sink"]["position"].asInt(),
            "Fanouts changed the captured placements");
    require(net.routes.size() == 2 && fpga::isRouteComplete(seed) &&
                seed.size() == capture["seed"].size() &&
                seed[1].to == retained_coord && seed[1].dst == retained_dst,
            "the Fanout changed its source-connected seed");
    require(landing.isPinNodeLeased(sink_local) == free_ingress &&
                exit.cb.src_busy.nodes.testBit(exit_src) &&
                landing.cb.dst_busy.nodes.testBit(ingress_dst),
            "the physical jump or sink pin has incorrect occupancy");

    const auto &route = sink.wires.front();
    if (!free_ingress)
    {
        require(route.empty(), "the failed Fanout installed a partial route");
        return;
    }
    require(route.size() == 7 && route[2].from == retained_coord && route[2].local == retained_dst &&
                route[4].from == exit_coord && route[4].to == landing_coord &&
                route[4].jump == exit_src && route[4].dst == ingress_dst &&
                route[5].joint2 == 19 && route[5].joint == 5 &&
                route.back().from == landing_coord && route.back().local == sink_local,
            "the free control did not reuse the retained branch and its two-JOINT Grounding");
}
}

// Verify both outcomes on the same numeric 10×10 Fanouts snapshot.
// Called by the grounding_preemption dispatcher for fpga.fanout_window_replay.
void fanoutWindowReplay()
{
    std::ifstream input(std::filesystem::path(__FILE__).parent_path() / "fanout_window_replay.json");
    Json::Value capture;
    Json::Reader reader;
    require(input && reader.parse(input, capture), "cannot read the numeric 10×10 Fanouts snapshot");
    replayFanout(capture, false);
    replayFanout(capture, true);
}
