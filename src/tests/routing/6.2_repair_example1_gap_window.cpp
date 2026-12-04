#include "../NumericWindowReplay.h"
#include "Docking.h"
#include "RouteDesign.h"
#include "RouteDump.h"
#include "FullSearch.h"
#include "RouteRepair.h"
#include "TimingPath.h"
#include "TraceRouteCommon.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <ranges>
#include <span>
#include <sstream>
#include <string_view>
#include <vector>

namespace routing_engines
{
namespace
{
using namespace fpga;
using namespace fpga::numeric_window_replay;

constexpr Coord retention_margin{1, 8};
constexpr int window_size = 10;

bool inWindow(Coord at)
{
    return at.x >= 0 && at.x < window_size && at.y >= 0 && at.y < window_size;
}
// Check whether a saved coordinate belongs to the captured square.
// Called by topology decoding and the repaired-bridge assertions.

void loadTiles(Device &device, const Json::Value &capture)
{
    const auto &tiles = capture["tiles"];
    const auto &types = capture["types"];
    const auto [width, height] = coord(capture["size"]);
    require(width == window_size && height == window_size && tiles.size() == 100,
            "the capture must contain a 10×10 Tile window");
    device.tile_grid.clear();
    device.tile_types.clear();
    device.cb_types.clear();
    device.size_width = retention_margin.x + width;
    device.size_height = retention_margin.y + height;
    device.grid_spec.size = {device.size_width, device.size_height};
    device.tile_grid.resize(device.size_width * device.size_height);
    device.tile_types.resize(device.tile_grid.size());
    device.cb_types.reserve(types.size() + tiles.size());
    for (const auto &row : types)
        loadType(device.cb_types.emplace_back(), row);
    for (int y = 0; y < device.size_height; ++y)
        for (int x = 0; x < device.size_width; ++x)
        {
            auto &tile = *device.getTile(x, y);
            tile.coord = tile.cb_coord = tile.name = {x, y};
            tile.full_name = "tile_" + std::to_string(x) + "_" + std::to_string(y);
            tile.tile_type = &device.tile_types[y * device.size_width + x];
            tile.tile_type->name = tile.full_name;
            tile.type = Tile::TILE_LUTS;
            tile.tile_type->type = tile.type;
        }
    for (const auto &row : tiles)
    {
        const auto at = coord(row["coord"]) + retention_margin;
        auto &tile = *device.getTile(at.x, at.y);
        tile.cb_coord = coord(row["crossbar_coord"]) + retention_margin;
        const int original_type = row["type"].asInt();
        if (original_type < 0)
            continue;
        const auto id = device.cb_types.size();
        auto &type = device.cb_types.emplace_back(device.cb_types[original_type]);
        type.type_id = type.base_type_id = id;
        type.name = "crossbar_" + std::to_string(id);
        tile.cb_type = tile.cb.type = &type;
        const auto &state = row["state"];
        loadCrossbarState(tile, state);
        tile.input_joint_reservations_initialized = true;
        for (const auto &id : state["reserved_locals"].getMemberNames())
            tile.input_local_reservations.emplace(std::stoi(id), nullptr);
        for (const auto &id : state["placement_input_candidates"])
            tile.input_local_reservations.emplace(id.asInt(), nullptr);
        if (const auto joints = mask(state["reserved_joints"]); joints != NodeMask{})
            tile.input_joint_reservations.emplace_back(nullptr, joints);
    }
    for (const auto &row : tiles)
    {
        const auto at = coord(row["coord"]) + retention_margin;
        auto &tile = *device.getTile(at.x, at.y);
        auto *owner = device.getTile(tile.cb_coord.x, tile.cb_coord.y);
        if (owner && owner != &tile && owner->cb_type && tile.cb_type)
            tile.cb_type->base_type_id = owner->cb_type->base_type_id;
    }
    for (const auto &row : tiles)
    {
        const auto at = coord(row["coord"]) + retention_margin;
        auto &tile = *device.getTile(at.x, at.y);
        if (!tile.cb_type)
            continue;
        auto &cb = *tile.cb_type;
        for (const auto &link : row["jumps"])
        {
            if (!inWindow(coord(link)))
                continue;
            const auto landed = coord(link) + retention_margin;
            auto *target = device.getTile(landed.x, landed.y);
            if (!target || !target->cb_type)
                continue;
            auto &jumps = cb.dst_by_src[number(link, 2)];
            const auto entry_index = size_t(number(link, 4));
            if (jumps.size() <= entry_index)
                jumps.resize(entry_index + 1);
            auto &jump = jumps[entry_index];
            require(jump.dsts.nodes == NodeMask{} || jump.delta == landed - at,
                    "captured jump entries must share a resolved target Tile");
            jump.delta = landed - at;
            jump.target_cb_type_id = target->cb_type->type_id;
            jump.target_tile_coord = true;
            jump.dsts.nodes.setBit(number(link, 3));
        }
        for (const auto &link : row["local_links"])
        {
            if (!inWindow(coord(link)))
                continue;
            const auto landed = coord(link) + retention_margin;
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
// Restore the captured topology and physically close its 10×10 square.
// Called by replayGap() for both independent test runs.


bool belongsToBinding(Tile &tile, CBNodeNameType kind, int node, const rtl::Net &net,
                      size_t binding)
{
    const auto owners = findNetOwnersByNode(tile, kind, node);
    return owners.size() == 1 && owners.front().net == &net &&
           owners.front().binding_index == binding;
}
// Verify that the boundary has a registered requester lease.
// Called before and after the exact GAP repair.

bool sameFragment(const Wire &left, const Wire &right)
{
    return left.type == right.type && left.from == right.from && left.to == right.to &&
           left.local == right.local && left.pos == right.pos && left.jump == right.jump &&
           left.route_jump == right.route_jump && left.dst == right.dst &&
           left.joint == right.joint && left.joint2 == right.joint2 &&
           left.from_node_type == right.from_node_type && left.from_node == right.from_node &&
           left.to_node_type == right.to_node_type && left.to_node == right.to_node &&
           left.shared == right.shared && left.owns_dst == right.owns_dst &&
           left.owns_from == right.owns_from && left.owns_landing == right.owns_landing &&
           left.landing_unrouted == right.landing_unrouted;
}
// Compare the captured fragment's physical description and lease flags.
// Called when checking retained route preservation.

void verifyClosedBridge(Device &device, std::span<const Wire> bridge)
{
    int jumps = 0;
    int local_relays = 0;
    for (const auto &fragment : bridge)
    {
        require(inWindow(fragment.from - retention_margin) && inWindow(fragment.to - retention_margin),
                "a replacement fragment exits the closed 10×10 window");
        auto &from = *device.getTile(fragment.from.x, fragment.from.y);
        if (fragment.from == fragment.to)
        {
            if (fragment.type == Wire::WIRE_ROUTE_EDGE && fragment.to_node_type == CB_NODE_LOCAL)
            {
                const int local = fragment.to_node;
                require(!from.isPinNodeLeased(local) && !pnr::inputLocalReserved(from, local),
                        "a bridge LOCAL is a leased or packed input pin");
                ++local_relays;
            }
            continue;
        }
        const int src = fragment.type == Wire::WIRE_CROSSBAR ? fragment.jump : fragment.from_node;
        const int dst = fragment.type == Wire::WIRE_CROSSBAR ? fragment.dst : fragment.to_node;
        require(std::ranges::any_of(device.resolveJumpTargets(from, src), [&](const auto &target)
                { return target.tile->coord == fragment.to && target.dst_node == dst; }),
                "a bridge jump is missing from the captured resolved topology");
        ++jumps;
    }
    require(jumps > 1 && local_relays > 0, "the bridge must exercise physical routing and a LOCAL relay");
}
// Verify the installed bridge stays inside the window and uses admissible resources.
// Called after successful GAP Repair.
// Each bridge fragment identifies its own physical jump or intermediate relay.

void blockWindowExit(Device &device, Tile &start, int start_dst, int src, int dst,
                     rtl::Net &net, rtl::Inst &driver, rtl::Inst &sink)
{
    NodeMask available_exits;
    pnr::fullSearch(start, start_dst, {}, [&](pnr::CrossbarExit exit)
    {
        const auto landings = device.resolveJumpTargets(start, exit.src);
        if (std::ranges::any_of(landings, [](const TileJumpTarget &target)
                { return !target.tile->cb.dst_busy.nodes.testBit(target.dst_node); }))
            available_exits.setBit(exit.src);
        return false;
    });
    // Check every available first departure before installing the sole blocker.
    // Called by the Crossbar full search at the control's driver boundary.
    NodeMask sole_exit;
    sole_exit.setBit(src);
    require(available_exits == sole_exit, "the control must block the only available in-window SRC");
    const auto targets = device.resolveJumpTargets(start, src);
    require(targets.size() == 1 && targets.front().dst_node == dst,
            "the control must block the captured in-window landing");
    auto &landing = *targets.front().tile;
    require(!start.cb.src_busy.nodes.testBit(src) && !landing.cb.dst_busy.nodes.testBit(dst),
            "the control must lease a free physical jump");
    auto &wire = sink.wires.emplace_back().emplace_back();
    wire.type = Wire::WIRE_ROUTE_EDGE;
    wire.from = start.coord;
    wire.from_node_type = CB_NODE_SRC;
    wire.from_node = src;
    wire.owns_from = true;
    wire.to = landing.coord;
    wire.to_node_type = CB_NODE_DST;
    wire.to_node = dst;
    const auto binding = attachNetRoute(net, sink, 0, &driver, &sink, "O", "I", net.name);
    start.cb.src_busy.nodes.setBit(src);
    landing.cb.dst_busy.nodes.setBit(dst);
    registerNetRouteTiles(net, sink.wires.front(), binding);
    require(belongsToBinding(start, CB_NODE_SRC, src, net, binding) &&
                belongsToBinding(landing, CB_NODE_DST, dst, net, binding),
            "the control must establish a registered foreign owner");
}
// Install a foreign lease on the captured opening jump.
// Called by the closed-window blocked control.

void verifyWindowDump(Device &device, const std::vector<Wire> &route)
{
    std::ostringstream out;
    pnr::dumpGapWindowState(device, route, out);
    const auto dump = out.str();
    require(dump.starts_with("GAP_WINDOW origin=(1,8) width=10 height=10\n"),
            "the dump must use the exact closed window at the driver-side origin");
    require(dump.contains("GAP_ROUTE index=11 type=3 from=(1,8) to=(4,10) local=-1 pos=-1 "
                          "src=-1 route_jump=-1 dst=-1 joint=-1 joint2=-1 from_node=4:277 "
                          "to_node=4:277 shared=0 owns_dst=1 owns_from=0 owns_landing=0 "
                          "landing_unrouted=0\n") &&
                dump.contains("GAP_ROUTE index=10 type=0 from=(0,7) to=(1,8) local=3859 pos=1 "
                              "src=276 route_jump=276 dst=277 joint=-1 joint2=-1 from_node=-1:-1 "
                              "to_node=-1:-1 shared=0 owns_dst=1 owns_from=0 owns_landing=0 "
                              "landing_unrouted=1\n"),
            "the dump must preserve the raw GAP nodes and detached landing flags");
    const std::string_view window_dump{dump};
    const auto sink_start = window_dump.find("CANDIDATE_CB tile=(4,10)\n");
    require(sink_start != std::string_view::npos, "the dump is missing the retained sink-side Tile");
    const auto next_tile = window_dump.find("CANDIDATE_CB tile=", sink_start + 1);
    const auto sink_dump = window_dump.substr(sink_start, next_tile - sink_start);
    require(sink_dump.contains("PACKED_INPUT_LOCALS=[23,31,33,64,80,81,82,83,84,85,86,87,88,89,"
                               "90,91,92,95,97,98,102,104,107,109,112,118,120,125] "
                               "PACKED_INPUT_JOINTS=[15,56]\n"),
            "the dump must emit the captured sink-side packing masks");
}
// Verify the production failure dump exposes the route and packing state needed by a replay.
// Called by replayGap() before production normalizes and repairs the captured binding.

void replayGap(const Json::Value &capture, bool block_exit)
{
    auto &device = Device::current();
    loadTiles(device, capture);
    Referable<rtl::Net> net;
    Referable<rtl::Inst> source, sink;
    net.name = "example1_gap_window";
    auto &route = sink.wires.emplace_back();
    for (const auto &row : capture["route"])
        route.push_back(wire(row, retention_margin));
    require(route.size() >= 5, "missing the retained route around the GAP");
    const auto found = std::ranges::find(route, Wire::WIRE_GAP, &Wire::type);
    require(found != route.end() && std::ranges::count(route, Wire::WIRE_GAP, &Wire::type) == 1,
            "the captured binding must have exactly one GAP");

    const Coord start_coord = Coord{0, 0} + retention_margin;
    const Coord finish_coord = Coord{3, 2} + retention_margin;
    constexpr int start_dst = 277, raw_finish_dst = 277, finish_src = 163;
    const auto gap_index = size_t(found - route.begin());
    require(found->from == start_coord && found->from_node_type == CB_NODE_DST &&
                found->from_node == start_dst && found->to == finish_coord &&
                found->to_node_type == CB_NODE_DST && found->to_node == raw_finish_dst,
            "the fixture must preserve the raw captured GAP");
    require(gap_index + 1 < route.size() && route[gap_index + 1].from == finish_coord &&
                route[gap_index + 1].local == found->to_node && route[gap_index + 1].jump == finish_src,
            "the retained sink-side JUMP must resolve the GAP boundary to SRC163");
    auto original = route;
    source.coord = route.front().from;
    source.pos = route.front().pos;
    source.tile.set(static_cast<Referable<Tile> *>(device.getTile(source.coord.x, source.coord.y)));
    sink.coord = route.back().to;
    sink.pos = route.back().pos;
    sink.tile.set(static_cast<Referable<Tile> *>(device.getTile(sink.coord.x, sink.coord.y)));
    const size_t binding = attachNetRoute(net, sink, 0, &source, &sink, "O", "I5", net.name);
    registerNetRouteTiles(net, route, binding);
    if (!block_exit)
        verifyWindowDump(device, route);
    auto &start = *device.getTile(start_coord.x, start_coord.y);
    auto &finish = *device.getTile(finish_coord.x, finish_coord.y);
    require(gap_index > 0 && original[gap_index - 1].landing_unrouted &&
                !original[gap_index - 1].owns_landing &&
                !start.cb.dst_busy.nodes.testBit(start_dst) &&
                finish.cb.src_busy.nodes.testBit(finish_src) &&
                belongsToBinding(finish, CB_NODE_SRC, finish_src, net, binding),
            "the capture must start with an unleased driver landing and an owned sink SRC");
    original[gap_index - 1].landing_unrouted = false;
    original[gap_index - 1].owns_landing = true;
    auto &retained_jump = original[gap_index + 1];
    retained_jump.type = Wire::WIRE_ROUTE_EDGE;
    retained_jump.from_node_type = CB_NODE_SRC;
    retained_jump.from_node = retained_jump.jump;
    retained_jump.to_node_type = CB_NODE_DST;
    retained_jump.to_node = retained_jump.dst;
    retained_jump.owns_dst = retained_jump.owns_landing;
    retained_jump.owns_from = true;
    retained_jump.owns_landing = false;
    retained_jump.local = retained_jump.jump = retained_jump.dst = retained_jump.pos = -1;

    Referable<rtl::Net> blocker;
    Referable<rtl::Inst> blocker_driver, blocker_sink;
    blocker.name = "example1_window_foreign_exit";
    constexpr int exit_src = 1091, exit_dst = 1091;
    if (block_exit)
        blockWindowExit(device, start, start_dst, exit_src, exit_dst, blocker, blocker_driver, blocker_sink);

    pnr::RouteDesign router;
    router.fpga = &device;
    auto reverse = router.backwardDockingIndex(finish_coord, window_size);
    const RepairIncomingSources incoming = [&](Coord at, CBNodeNameType kind, int node,
                                                const RepairIncomingSourceVisitor &visit)
    {
        pnr::visitBackwardPhysicalSources(reverse, at, kind, node, visit);
    };
    // Read resolved predecessors from production's index of the closed window.
    // Called by RouteRepair during backward joins.

    const std::function<bool()> cancel;
    const std::function<void(Tile &)> audit;
    const RepairGroundingPreemption preempt;
    RouteRepair repair(net, binding, cancel, DEFAULT_ROUTE_REPAIR_STATES, 200, audit, preempt, incoming);
    const bool repaired = repair.run(reverse.shared_cache->trace.prepared ? &reverse.shared_cache->trace : nullptr,
                                     true);
    const bool expected = !block_exit;
    require(repaired == expected && isRouteComplete(route) == expected &&
                hasRouteGaps(route) != expected,
            "GAP Repair disagrees with the captured closed-window reachability");
    if (block_exit)
    {
        const auto &blocked_jump = blocker_sink.wires.front().front();
        auto &blocked_landing = *device.getTile(blocked_jump.to.x, blocked_jump.to.y);
        require(start.cb.src_busy.nodes.testBit(exit_src) &&
                    blocked_landing.cb.dst_busy.nodes.testBit(exit_dst) &&
                    belongsToBinding(start, CB_NODE_SRC, exit_src, blocker, 0) &&
                    belongsToBinding(blocked_landing, CB_NODE_DST, exit_dst, blocker, 0),
                "failed GAP Repair disturbed the foreign control lease");
        return;
    }
    require(start.cb.dst_busy.nodes.testBit(start_dst) && finish.cb.src_busy.nodes.testBit(finish_src) &&
                belongsToBinding(start, CB_NODE_DST, start_dst, net, binding) &&
                belongsToBinding(finish, CB_NODE_SRC, finish_src, net, binding),
            "repair changed the retained boundary leases");
    const auto prefix = std::span(original).first(gap_index);
    const auto suffix = std::span(original).subspan(gap_index + 1);
    require(route.size() > prefix.size() + suffix.size() &&
                std::ranges::equal(prefix, std::span(route).first(prefix.size()), sameFragment) &&
                std::ranges::equal(suffix, std::span(route).last(suffix.size()), sameFragment),
            "repair changed the retained fragments around the typed GAP");
    const auto bridge = std::span(route).subspan(prefix.size(), route.size() - prefix.size() - suffix.size());
    require(bridge.front().from == start_coord && bridge.back().to == finish_coord &&
                bridge.back().type == Wire::WIRE_ROUTE_EDGE &&
                bridge.back().to_node_type == CB_NODE_SRC && bridge.back().to_node == finish_src,
            "the replacement bridge must terminate on the exact retained SRC");
    const auto reverse_bridge = std::views::reverse(bridge);
    const auto sink_arrival = std::ranges::find_if(reverse_bridge, [&](const Wire &fragment)
    {
        return fragment.to == finish_coord && fragment.from != finish_coord;
    });
    // Identify the last physical landing in the sink-side Crossbar.
    // Called by the repaired-bridge verification.
    require(sink_arrival != reverse_bridge.end() &&
                (sink_arrival->type == Wire::WIRE_CROSSBAR ? sink_arrival->dst : sink_arrival->to_node) != raw_finish_dst,
            "repair must reach the retained SRC through a new sink-side DST");
    verifyClosedBridge(device, bridge);
}
// Restore the captured binding, run production GAP Repair and check its route and claims.
// Called by case62Example1GapWindow().

} // namespace

void case62Example1GapWindow()
{
    const auto path = std::filesystem::path(__FILE__).parent_path() / "6.2_repair_example1_gap_window.json";
    std::ifstream input(path);
    Json::Value capture;
    Json::Reader reader;
    require(input && reader.parse(input, capture), "cannot read the numeric 10×10 GAP snapshot");
    require(coord(capture["origin"]) == Coord{22, 93} && capture["closed_window_reachable"].isBool() &&
                capture["closed_window_reachable"].asBool(),
            "unexpected GAP snapshot origin or missing expected reachability");
    replayGap(capture, false);
    replayGap(capture, true);
}
// Read the vendor-neutral Example 1 GAP replay snapshot.
// Called by runRoutingEngineRegression() for 6.2_repair_example1_gap_window.

} // namespace routing_engines
