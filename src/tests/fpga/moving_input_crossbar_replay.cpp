#include "Device.h"
#include "RouteEndpoints.h"
#include "Module.h"
#include "RegBunch.h"
#include "RouteDesign.h"
#include "RouteDiagnostic.h"
#include "TimingPath.h"

#include <array>
#include <charconv>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <json/json.h>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace
{
using fpga::Coord;
using fpga::Tile;
using pnr::RouteSearchEngine;
using LeaseMasks = std::array<NodeMask, 8>;

// Check numeric data and outcomes for this replay.
// Used by the fixture loader and the Moving connection check.
void require(bool valid, const char *message)
{
    if (!valid)
        throw std::runtime_error(message);
}

// Read one coordinate from a numeric fixture row.
// Used by the mesh and placed endpoint loaders.
Coord coord(const Json::Value &row, Json::ArrayIndex index = 0)
{
    return {row[index].asInt(), row[index + 1].asInt()};
}

// Restore the set of captured node bits from their numeric IDs.
// Used by the mesh, mask and endpoint loaders.
// Each recorded ID sets an individual bit.
NodeMask mask(const Json::Value &nodes)
{
    NodeMask result;
    for (const auto &node : nodes)
    {
        require(node.asInt() >= 0 && node.asInt() < CB_MAX_NODES,
                "invalid captured node ID");
        result.setBit(node.asInt());
    }

    return result;
}

// Load one row of a typed crossbar matrix.
// Used by the captured-mesh constructor.
void loadArc(fpga::CBType &cb, const Json::Value &arc)
{
    const int node = arc[1].asInt();
    const NodeMask bits = mask(arc[2]);
    switch (arc[0].asInt())
    {
    case 0: cb.local_src[node].nodes = bits; break;
    case 1: cb.local_joint[node].nodes = bits; break;
    case 2: cb.local_local[node].nodes = bits; break;
    case 3: cb.dst_src[node].nodes = bits; break;
    case 4: cb.dst_joint[node].nodes = bits; break;
    case 5: cb.dst_local[node].nodes = bits; break;
    case 6: cb.joint_src[node].nodes = bits; break;
    case 7: cb.joint_joint[node].nodes = bits; break;
    case 8: cb.joint_local[node].nodes = bits; break;
    case 9: cb.src_joint[node].nodes = bits; break;
    default: throw std::runtime_error("invalid crossbar matrix");
    }

}

// Restore one Tile's busy, deadend and packing-reservation masks.
// Used by ReplayMesh::restoreBeforeProbe before each placement probe.
// LOCAL reservations use a map, so each reserved bit needs its own entry.
void installMasks(Tile &tile, const LeaseMasks &bits)
{
    tile.cb.src_busy.nodes = bits[0];
    tile.cb.dst_busy.nodes = bits[1];
    tile.cb.local_busy.nodes = bits[2];
    tile.cb.joint_busy.nodes = bits[3];
    tile.cb.src_deadend.nodes = bits[4];
    tile.cb.dst_deadend.nodes = bits[5];
    tile.pin_state.leased_nodes = bits[6];
    tile.input_local_reservations.clear();
    tile.input_joint_reservations.clear();
    tile.input_joint_reservations_initialized = true;
    bits[7].for_each_set_bit([&](int node)
    {
        tile.input_local_reservations.emplace(node, nullptr);
        return false;
    });
}

// Read one counter from the production connection summary.
// Used by ReplayMesh::replayPlacement for its search and Grounding counters.
uint64_t traceCounter(std::string_view event, std::string_view label)
{
    const auto position = event.find(label);
    require(position != std::string_view::npos, "missing Moving trace counter");
    const auto value = event.substr(position + label.size());
    uint64_t count = 0;
    const auto result = std::from_chars(value.data(), value.data() + value.size(), count);
    require(result.ec == std::errc{}, "invalid Moving trace counter");
    return count;
}

struct ReplayMesh
{
    fpga::Device &device = fpga::Device::current();
    std::array<LeaseMasks, 100> before_probe{};

    // Restore the numeric topology, incoming nodes and physical CB mapping.
    // Used by movingInputCrossbarReplay to construct the captured routing mesh.
    explicit ReplayMesh(const Json::Value &capture)
    {
        require(coord(capture["size"]) == Coord{10, 10} &&
                    capture["tiles"].size() == 100,
                "invalid 10x10 capture");
        device.grid_spec.size = {10, 10};
        device.size_width = device.size_height = 10;
        device.tile_grid.clear();
        device.tile_grid.resize(100);
        device.cb_types.clear();
        device.cb_types.resize(capture["crossbars"].size());
        device.tile_types.clear();
        device.tile_types.resize(device.tile_grid.size());

        for (Json::ArrayIndex id = 0; id < capture["crossbars"].size(); ++id)
        {
            const auto &entry = capture["crossbars"][id];
            auto &cb = device.cb_types[id];
            cb.type_id = id;
            cb.base_type_id = entry[0].asUInt();
            for (const auto &arc : capture["arcs"][entry[1].asUInt()])
                loadArc(cb, arc);
            for (const auto &row : entry[2])
            {
                fpga::CBType::ResolvedJump jump{};
                jump.delta = coord(row, 1);
                jump.target_cb_type_id = row[3].asUInt();
                jump.target_tile_coord = row[4].asInt() != 0;
                auto& entries = cb.dst_by_src[row[0].asInt()];
                mask(row[5]).for_each_set_bit([&](int node) {
                    jump.node = node;
                    entries.push_back(jump);
                    return false;
                });
            }

            for (const auto &row : capture["links"][entry[3].asUInt()])
            {
                fpga::CBType::ResolvedLocal link{};
                link.delta = coord(row, 1);
                link.target_cb_type_id = row[3].asUInt();
                link.target_node_type = fpga::CBNodeNameType(row[4].asInt());
                link.target_nodes = mask(row[5]);
                cb.local_by_local[row[0].asInt()].push_back(std::move(link));
            }

            for (const auto &row : capture["priorities"][entry[4].asUInt()])
                cb.src_priority_deltas[row[0].asInt()].push_back(coord(row, 1));
            const auto &masks = capture["masks"][entry[5].asUInt()];
            if (masks.empty())
                continue;
            cb.rebuildOutgoingSrcs();
            cb.local_input_nodes = mask(masks[0]);
            cb.local_output_nodes = mask(masks[1]);
            cb.valid_src_nodes = mask(masks[2]);
            cb.valid_dst_nodes = mask(masks[3]);
            cb.constant_one_nodes = mask(masks[4]);
            cb.constant_zero_nodes = mask(masks[5]);
        }

        for (const auto &row : capture["tiles"])
        {
            auto &current = tileAt(coord(row));
            current.coord = coord(row);
            current.cb_coord = coord(row, 3);
            if (const int id = row[2].asInt(); id >= 0)
                current.cb.type = current.cb_type = &device.cb_types.at(id);
            current.incoming_dst_nodes = mask(row[5]);
        }

    }

    // Resolve the fixture's local coordinates within its 100 Tiles.
    // Used by the mesh and placed endpoint loaders.
    Tile &tileAt(Coord point)
    {
        auto *tile = device.getTile(point.x, point.y);
        require(tile != nullptr, "captured Tile outside fixture");
        return *tile;
    }

    // Apply the captured mask deltas before beginning another placement probe.
    // Used by replayPlacement.
    // Each changed row updates an independent Tile's masks and reservations.
    void restoreBeforeProbe(const Json::Value &changes)
    {
        for (const auto &row : changes)
        {
            const auto &tile = tileAt(coord(row));
            auto &bits = before_probe.at(tile.coord.y * 10 + tile.coord.x);
            for (Json::ArrayIndex i = 0; i < bits.size(); ++i)
                bits[i] = mask(row[i + 2]);
        }

        for (size_t i = 0; i < before_probe.size(); ++i)
            if (auto &tile = device.tile_grid[i]; tile.cb_type)
                installMasks(tile, before_probe[i]);
    }

    // Recreate a placed endpoint and its resource-to-LOCAL pin mapping.
    // Used by replayPlacement for both the driver and sink.
    void placeEndpoint(rtl::Inst &inst, const Json::Value &placement, Referable<rtl::Cell> &cell,
                       const char *port, fpga::TilePinNameType direction, NodeMask locals)
    {
        auto &resource = tileAt(coord(placement));
        inst.cell_ref.set(&cell);
        inst.tile.set(static_cast<Referable<Tile> *>(&resource));
        inst.coord = resource.coord;
        inst.pos = placement[2].asInt();
        auto &resource_type = device.tile_types[resource.coord.y * 10 + resource.coord.x];
        resource.tile_type = &resource_type;
        const int pin = resource.getNodeNum(cell.type, port, inst.pos);
        require(pin >= 0, "captured endpoint needs a modeled resource pin");
        auto &nodes = direction == fpga::TILE_PIN_OUTPUT ? resource_type.pin_map.output_nodes
                                                       : resource_type.pin_map.input_nodes;
        nodes[pin] = locals;
    }

    void replayPlacement(const Json::Value &sample)
    {
        restoreBeforeProbe(sample["state"]);
        auto &takeoff = tileAt(coord(sample["takeoff"]));
        auto &grounding = tileAt(coord(sample["grounding"]));
        require(pnr::routeSquareDistance(takeoff.coord, grounding.coord) >
                    fpga::ROUTE_DIRECTION_SWITCH_DISTANCE,
                "captured Takeoff must start outside the five-Tile handoff");
        const auto source_locals = mask(sample["takeoff"][2]);
        const auto sink_locals = mask(sample["grounding"][2]);
        const int sink_local = sink_locals.firstSetBit();

        Referable<rtl::Module> primitive;
        primitive.is_blackbox = true;
        Referable<rtl::Cell> driver_cell, sink_cell;
        driver_cell.name = "replay_driver";
        driver_cell.type = "LUT1";
        driver_cell.module_ref.set(&primitive);
        sink_cell.name = "replay_sink";
        sink_cell.type = "FD";
        sink_cell.module_ref.set(&primitive);
        auto &output_port = driver_cell.ports.emplace_back();
        output_port.name = "O";
        output_port.type = rtl::Port::PORT_OUT;
        auto &input_port = sink_cell.ports.emplace_back();
        input_port.name = "D";
        input_port.type = rtl::Port::PORT_IN;

        Referable<rtl::Inst> driver, sink;
        placeEndpoint(driver, sample["driver"], driver_cell, "O",
                      fpga::TILE_PIN_OUTPUT, source_locals);
        placeEndpoint(sink, sample["input"], sink_cell, "D",
                      fpga::TILE_PIN_INPUT, sink_locals);
        auto &output = driver.conns.emplace_back();
        output.port_ref.set(&output_port);
        output.inst_ref.set(&driver);
        auto &input = sink.conns.emplace_back();
        input.port_ref.set(&input_port);
        input.inst_ref.set(&sink);
        input.set(&output);
        // The snapshot includes the feedback driver's own packed input reservation.
        auto reserved = grounding.input_local_reservations.find(sink_local);
        require(reserved != grounding.input_local_reservations.end(),
                "captured sink is missing its packed input reservation");
        reserved->second = &output;

        Referable<rtl::Net> net;
        net.name = "replay_feedback";
        pnr::RouteDesign router;
        router.fpga = &device;
        router.moving_trunks_stage = true;
        router.route_preemption_enabled = false;
        pnr::RouteDesign::RouteTask task{
            .from = &driver, .to = &sink, .net = &net,
            .from_port = "O", .to_port = "D", .net_name = net.name};
        require(device.routeTile(*driver.tile) == &takeoff &&
                    device.routeTile(*sink.tile) == &grounding,
                "placed endpoint lost its captured routing Tile");

        const auto before = pnr::routeSearchCounts();
        const bool routed = pnr::route_detail::traceMovingConnection(router, task);
        const auto after = pnr::routeSearchCounts();
        if (const auto reservation = grounding.input_local_reservations.find(sink_local);
            reservation != grounding.input_local_reservations.end())
            reservation->second = nullptr;
        if (routed)
        {
            require(router.routeTaskIsComplete(task), "Moving returned an incomplete route");
            fpga::unrouteNet(net);
        }

        // Read the existing engine summary to separate bounded Grounding from
        // any independent full search counted by the forward trace.
        std::ostringstream decisions;
        router.dumpFailureDecisions(decisions);
        const auto history = decisions.str();
        constexpr std::string_view source_exit = "CONNECTION_END phase=source_exit ";
        const auto start = history.find(source_exit);
        require(start != std::string::npos, "Moving skipped the source-exit trace");
        const auto tail = std::string_view(history).substr(start);
        const auto event = tail.substr(0, tail.find('\n'));
        const auto forward = traceCounter(event, " forward_join=");
        const auto backward = traceCounter(event, " backward_join=");
        const auto typed = traceCounter(event, " typed_grounding=");
        const auto spent = [&](RouteSearchEngine engine)
        {
            const auto index = static_cast<size_t>(engine);
            return after[index] - before[index];
        };
        std::cout << "placement " << sample["sample"].asUInt() << ' ' << event << '\n';
        require(traceCounter(event, " anchors=") == 2 &&
                    spent(RouteSearchEngine::moving_destination) > 2 &&
                    forward + backward > 0,
                "Moving must map both Takeoffs and reach bounded Grounding");
        require(spent(RouteSearchEngine::forward_join) == forward &&
                    spent(RouteSearchEngine::backward_join) == backward + typed,
                "forward transit performed full search outside production Grounding");
    }
    // Replay one placed connection and verify that all full-search work belongs to Grounding.
    // Called by movingInputCrossbarReplay() for each captured placement.

};
}

// Verify that the captured Moving placements use only bounded Grounding.
// Used by the moving_test command dispatcher.
// Each probe runs the router from its own captured state, so the checks run in sequence.
void movingInputCrossbarReplay()
{
    std::ifstream input(std::filesystem::path(__FILE__).parent_path() /
                        "moving_input_crossbar_replay.json");
    Json::Value capture;
    Json::Reader reader;
    require(input && reader.parse(input, capture), "cannot load numeric Moving capture");
    require(capture["probes"].size() == 4,
            "captured search cases changed");
    ReplayMesh mesh(capture);
    for (const auto &probe : capture["probes"])
        mesh.replayPlacement(probe);
}
