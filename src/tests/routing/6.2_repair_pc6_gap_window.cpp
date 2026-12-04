#include "../NumericGapWindow.h"
#include "RouteDesign.h"
#include "RoutePreemption.h"
#include "RouteTaskTiming.h"
#include "TimingPath.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <list>
#include <set>

namespace routing_engines
{
namespace
{
using namespace fpga;
using namespace fpga::numeric_window_replay;

void checkFreePath(Device &device, const std::vector<Wire> &route)
{
    struct Step { Coord tile; int dst, src; };
    constexpr std::array<Step, 8> path{{
        {{70, 82}, 226, 162}, {{70, 75}, 162, 226}, {{70, 73}, 226, 2306},
        {{62, 73}, 2306, 3073}, {{57, 73}, 3073, 3858}, {{54, 74}, 3857, 97},
        {{54, 81}, 97, 1793}, {{63, 81}, 1793, 33}
    }};
    require(route[4].to == path.front().tile && route[4].dst == path.front().dst &&
                route[8].to == path.back().tile && route[8].to_node == path.back().src,
            "the free path must start on the retained prefix and end at the original sink-side SRC");
    for (size_t i = 0; i < path.size(); ++i)
    {
        const auto &[at, dst, src] = path[i];
        const auto &tile = *device.getTile(at.x, at.y);
        require(tile.cb_type && tile.cb_type->dst_src.get(dst).nodes.testBit(src),
                "the captured DST cannot reach the proposed SRC inside its Crossbar");
        if (i)
            require(!tile.cb.dst_busy.nodes.testBit(dst) && !tile.cb.dst_deadend.nodes.testBit(dst),
                    "an intermediate DST of the alternative path is occupied or marked deadend");
        if (i + 1 == path.size())
            break;
        require(!tile.cb.src_busy.nodes.testBit(src) && !tile.cb.src_deadend.nodes.testBit(src),
                "an intermediate SRC of the alternative path is occupied or marked deadend");
        const auto &next = path[i + 1];
        require(std::ranges::any_of(device.resolveJumpTargets(tile, src), [&](const TileJumpTarget &target)
                { return target.tile->coord == next.tile && target.dst_node == next.dst; }),
                "a JUMP on the seven-JUMP alternative is missing from the capture");
    }
}
// Check every internal connection, JUMP and intermediate lease on the known free path.
// Called by case62Pc6GapWindow() before repair changes any lease.
// Consecutive steps belong to distinct Crossbars with their own connection and occupancy masks.

void placeEndpoint(Device &device, rtl::Inst &inst, const Json::Value &endpoint)
{
    inst.coord = coord(endpoint);
    inst.pos = number(endpoint, 2);
    auto *tile = device.getTile(inst.coord.x, inst.coord.y);
    require(tile, "placed endpoint outside the captured grid");
    inst.tile.set(static_cast<Referable<Tile> *>(tile));
}
// Restore an endpoint at its original resource Tile and placement position.
// Called by case62Pc6GapWindow() for the source and each sink.

} // namespace

void case62Pc6GapWindow()
{
    std::ifstream input(std::filesystem::path(__FILE__).parent_path() / "6.2_repair_pc6_gap_window.json");
    Json::Value capture;
    Json::Reader reader;
    require(input && reader.parse(input, capture), "cannot read the numeric pc[6] GAP snapshot");
    require(coord(capture["origin"]) == Coord{62, 75} && coord(capture["size"]) == Coord{10, 10},
            "unexpected pc[6] capture window");
    std::set<std::pair<int, int>> locations;
    Coord grid_size{};
    for (const auto &tile : capture["tiles"])
    {
        const auto [x, y] = coord(tile["coord"]);
        require(locations.emplace(x, y).second, "duplicate Tile in the capture");
        grid_size.x = std::max(grid_size.x, x + 1);
        grid_size.y = std::max(grid_size.y, y + 1);
    }
    for (int y = 75; y < 85; ++y)
        for (int x = 62; x < 72; ++x)
            require(locations.contains({x, y}), "a Tile is missing from the requested 10x10 window");
    auto &device = Device::current();
    loadGapTiles(device, capture, grid_size, {0, 0});
    Referable<rtl::Net> net;
    Referable<rtl::Inst> source;
    Referable<rtl::Cell> source_cell;
    std::list<Referable<rtl::Cell>> sink_cells;
    std::list<Referable<rtl::Inst>> sinks;
    size_t focus = capture["bindings"].size();
    net.name = "pc[6]";
    for (const auto &binding : capture["bindings"])
    {
        auto &sink = sinks.emplace_back();
        auto &cell = sink_cells.emplace_back();
        source_cell.type = binding["source_cell"].asString();
        source_cell.name = "pc6_driver";
        source.cell_ref.set(&source_cell);
        cell.type = binding["sink_cell"].asString();
        cell.name = "cell_" + std::to_string(binding["sink_id"].asInt());
        sink.cell_ref.set(&cell);
        placeEndpoint(device, source, binding["source"]);
        placeEndpoint(device, sink, binding["sink"]);
        auto &route = sink.wires.emplace_back();
        for (const auto &row : binding["route"])
        {
            auto &fragment = route.emplace_back(wire(row));
            if (fragment.type == Wire::WIRE_TILE_PIN)
            {
                auto pin = fragment.endpoint();
                const bool output = pin.pin_dir == TILE_PIN_OUTPUT;
                pin.cell_type = output ? source_cell.type : cell.type;
                pin.port = binding[output ? "from_port" : "to_port"].asString();
                fragment.setEndpoint(pin);
            }
        }
        const auto index = attachNetRoute(net, sink, 0, &source, &sink,
                                          binding["from_port"].asString(), binding["to_port"].asString(),
                                          std::to_string(binding["sink_id"].asInt()) + ".pc[6]");
        registerNetRouteTiles(net, route, index);
        if (binding["focus"].asBool())
            focus = index;
    }
    require(net.routes.size() == 5 && focus == 2, "missing pc[6] binding or sibling");
    auto &route = *routeBindingStorage(net.routes[focus]);
    require(route.size() == 27 && route[8].type == Wire::WIRE_GAP &&
                route[8].from == Coord{54, 79} && route[8].from_node_type == CB_NODE_DST &&
                route[8].from_node == 3857 && route[8].to == Coord{63, 81} &&
                route[8].to_node_type == CB_NODE_SRC && route[8].to_node == 33,
            "the replay did not start at the reported pc[6] GAP");
    const auto &start = *device.getTile(54, 79);
    const auto &finish = *device.getTile(63, 81);
    require(start.cb.dst_busy.nodes.testBit(3857) && finish.cb.src_busy.nodes.testBit(33),
            "the original pc[6] boundary leases are missing");
    require(start.cb.src_busy.nodes.testBit(33) && device.getTile(54, 81)->cb.dst_busy.nodes.testBit(33),
            "the replay lost the requester's lease on the direct connection");
    checkFreePath(device, route);

    pnr::RouteDesign router;
    router.fpga = &device;
    router.moving_stage = router.preserve_routes = true;
    router.route_progress_stage = pnr::route_detail::MOVING_DESTINATIONS_STAGE_INDEX;
    router.route_progress_stage_name = "Moving destinations";
    const auto &binding = net.routes[focus];
    pnr::RouteDesign::RouteTask task{.from = &source, .to = binding.to, .net = &net,
                                     .from_port = binding.from_port, .to_port = binding.to_port,
                                     .net_name = binding.route_name, .fanout = true};
    const bool repaired = router.repairCutRoute(task, focus, true);
    require(repaired && isRouteComplete(route) && !hasRouteGaps(route),
            "Moving Fanouts left a GAP on 30840.pc[6] despite the verified seven-JUMP path");
    require(isRouteComplete(*routeBindingStorage(net.routes[0])) && isRouteComplete(*routeBindingStorage(net.routes[1])),
            "repair broke a completed sibling of 30840.pc[6]");
}
// Exercise production Moving Fanouts GAP Repair with the captured shared source tree.
// Called by runRoutingEngineRegression() for 6.2_repair_pc6_gap_window.

} // namespace routing_engines
