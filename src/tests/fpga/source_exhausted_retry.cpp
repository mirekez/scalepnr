#include "route/RouteDump.h"
#include "RoutePreemption.h"
#include "SourceInputFixture.h"

#include <iostream>

namespace {
using routing_tests::SourceInputFixture;
using routing_tests::require;

// Publish each revision of the fixture's physical connectivity before routing.
// Called by the fixed-sink and opened-continuation cases in this regression.
// Each fixture Crossbar has independent forward arcs to finalize.
void finalize(SourceInputFixture& f) {
    for (auto& cb : f.device.cb_types) cb.rebuildOutgoingSrcs();
    f.device.rebuildIncomingDstMasks();
    f.device.populateReverseRoutingTopology();
}

// Verify Moving Trunks fails at a blocked fixed sink and prove its alternate site.
// Used by source_exhausted_budget_retry_regression().
void source_failure_keeps_blocked_fixed_sink_placed()
{
    SourceInputFixture f(false);
    auto &router = f.tech.route;
    router.moving_stage = router.moving_trunks_stage = true;
    router.complete_routes_only = true;
    router.route_preemption_enabled = false;
    router.route_recursion_budget = 100;
    router.iteration_limit = router.route_suffix_depth_limit = 200;
    auto &old_sink = f.tile({0, 0});
    auto &new_sink = f.tile({5, 0});
    new_sink.tile_type->elements = old_sink.tile_type->elements;
    f.tile({3, 2}).tile_type->elements = old_sink.tile_type->elements;
    auto *owner = f.cell("ingress_owner", "LUT6", {{"I0", false}}, {3, 2});
    auto &owner_input = SourceInputFixture::port(*owner, "I0");
    auto &owner_output = SourceInputFixture::port(*f.control, "O");
    owner_input.port_ref->designator = owner_output.port_ref->designator;
    owner_input.set(&rtl::Conn::fromBase(owner_output));

    old_sink.cb_type->dst_local.clear();
    f.edge({7, 0}, old_sink.coord, 141, 3504, 3500, true);
    f.terminal(old_sink.coord, 3500, 87);
    f.edge({7, 0}, new_sink.coord, 141, 3600, 3601, true);
    f.terminal(new_sink.coord, 3601, 87);
    std::vector<fpga::Wire> owner_route{
        f.pin({6, 0}, 169, true), f.edge({6, 0}, old_sink.coord, 169, 3503, 3500, true),
        f.edge(old_sink.coord, {3, 2}, 3500, 3501, 3502),
        f.terminal({3, 2}, 3502, 87), f.pin({3, 2}, 87, false)};
    finalize(f);
    require(pnr::commitPreparedRoute(owner_route), "cannot install occupied sink ingress");
    owner->wires.push_back(std::move(owner_route));
    const size_t binding = fpga::attachNetRoute(
        *f.enable, *owner, 0, f.control, owner, "O", "I0", owner_input.makeNetName());
    fpga::registerNetRouteTiles(*f.enable, owner->wires.front(), binding);
    f.auditAll();

    pnr::RouteDesign::RouteTask task{f.source, f.sink, f.signal, "Q", "I0",
        SourceInputFixture::port(*f.sink, "I0").makeNetName()};
    task.endpoints_prepared = true;
    std::string reason;
    const bool completed = router.routeWithDriverMoving(task, nullptr, &reason, nullptr, nullptr,
                                                        nullptr, nullptr, /*fixed_endpoints=*/true);
    require(!completed &&
                reason.find("free_sink_ingress=0") != std::string::npos &&
                f.sink->tile.peer == &old_sink && f.source->tile.peer == &f.tile({7, 0}) &&
                f.sink->wires.empty() && router.pending_route_todo.empty() &&
                fpga::isRouteComplete(owner->wires.front()),
            std::format("blocked ingress completed={} source=({},{}) sink=({},{}) paths={} reason={}",
                        completed, f.source->coord.x, f.source->coord.y, f.sink->coord.x, f.sink->coord.y,
                        f.sink->wires.size(), reason));
    f.auditAll();

    router.moving_trunks_stage = false;
    require(router.moveUnfinishedDestination(task, nullptr, &reason, false) &&
                f.sink->tile.peer == &new_sink && router.routeTaskIsComplete(task),
            "Destination Moving could not use the fixture's free sink placement: " + reason);
    f.auditAll();
}
// Check failure at the occupied fixed sink and success after allowing the sink to move.
// Called by source_exhausted_budget_retry_regression().

} // namespace

// Verify failure at a blocked sink and retry after opening a disconnected trunk.
// Used by fpga.source_exhausted_budget_retry.
void source_exhausted_budget_retry_regression() {
    source_failure_keeps_blocked_fixed_sink_placed();
    SourceInputFixture f(false);
    // This checks a failed trace, not an input failure after a committed move.
    // Retain all transit resources but provide no alternate packing location.
    for (auto at : {fpga::Coord{1,0}, fpga::Coord{2,0}})
        f.tile(at).tile_type->elements.clear();
    auto& router = f.tech.route;
    router.moving_stage = router.moving_trunks_stage = true;
    router.complete_routes_only = true;
    router.route_recursion_budget = 100;
    router.route_preemption_enabled = false;
    router.iteration_limit = router.route_suffix_depth_limit = 200;

    // Original source has a free, nonempty but disconnected forward component.
    // The sink has physically incoming alternatives, not a sealed LOCAL pin.
    f.edge({7,0}, {7,1}, 141, 3300, 3301, true);
    SourceInputFixture::name(f.tile({7,1}), fpga::CB_NODE_JOINT, 3302);
    f.tile({7,1}).cb_type->dst_joint[3301].nodes.setBit(3302);
    // The alternate register placements cannot receive CE from its driver.
    // Keep the old, fully routed CE tree untouched at the current placement.
    f.tile({6,0}).cb_type->local_src[169].nodes.clearBit(900);
    finalize(f);
    f.auditAll();

    std::vector<fpga::CBState> before;
    std::vector<NodeMask> pins_before;
    for (auto& tile : f.device.tile_grid) {
        before.push_back(tile.cb);
        pins_before.push_back(tile.pin_state.leased_nodes);
    }
    std::ostringstream control_before;
    fpga::dumpNetRouteHistory(*f.enable, control_before);
    auto unchanged = [&] {
        for (size_t i = 0; i < before.size(); ++i) {
            auto& tile = f.device.tile_grid[i];
            auto& cb = tile.cb;
            auto& old = before[i];
            require(cb.src_busy.nodes == old.src_busy.nodes && cb.dst_busy.nodes == old.dst_busy.nodes &&
                    cb.joint_busy.nodes == old.joint_busy.nodes && cb.local_busy.nodes == old.local_busy.nodes &&
                    tile.pin_state.leased_nodes == pins_before[i],
                    "failed source move changed leases at (" +
                        std::to_string(tile.coord.x) + "," + std::to_string(tile.coord.y) + ")");
            auto expected = old.src_deadend.nodes;
            if (tile.coord == fpga::Coord{7,0})
                expected.setBit(3300);
            require(cb.src_deadend.nodes == expected,
                    "failed source move changed persistent deadends at (" +
                        std::to_string(tile.coord.x) + "," + std::to_string(tile.coord.y) + ")");
        }
        std::ostringstream control_after;
        fpga::dumpNetRouteHistory(*f.enable, control_after);
        require(control_after.str() == control_before.str() && f.sink->wires.empty() &&
                f.source->tile.peer == &f.tile({7,0}) && f.source->pos == 0,
                "failed source probe changed CE ownership, placement or output routes");
        f.auditAll();
    };
    pnr::RouteDesign::RouteTask task{f.source, f.sink, f.signal, "Q", "I0",
                                    "exhausted_source_signal_83"};
    task.endpoints_prepared = true;
    bool moved = false;
    std::string reason;
    require(!router.moveUnfinishedTrunk(task, nullptr, &reason, nullptr, &moved),
            "disconnected source unexpectedly found a CE-compatible relocation");
    unchanged();

    // Real occupancy/topology change: the old forward component now reaches
    // the input. The same task must use the new continuation.
    // The fixture changes the fabric, invalidating the previous deadend proof.
    f.tile({7,0}).cb.src_deadend.nodes.clearBit(3300);
    f.edge({7,1}, {0,0}, 3301, 3303, 3304);
    f.terminal({0,0}, 3304, 87);
    finalize(f);
    require(router.moveUnfinishedTrunk(task, nullptr, &reason, nullptr, &moved) && !moved &&
            f.source->tile.peer == &f.tile({7,0}) && f.sink->wires.size() == 1 &&
            fpga::isRouteComplete(f.sink->wires.front()),
            "new physical continuation did not complete at the current placement");
    f.auditAll();
    std::ostringstream control_opened;
    fpga::dumpNetRouteHistory(*f.enable, control_opened);
    require(control_opened.str() == control_before.str(),
            "opened-path wire routing changed the retained CE route");

    std::cout << "Source continuation: failed attempt unchanged, opened path complete\n";
}
// Check held endpoints, a proven disconnected exit and the topology change that opens it.
// Called by landing_preemption for fpga.source_exhausted_budget_retry.
