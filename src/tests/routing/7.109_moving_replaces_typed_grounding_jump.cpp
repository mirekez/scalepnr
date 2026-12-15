#include "Mesh.h"

#include <algorithm>
#include <optional>

namespace routing_engines
{
namespace
{
void checkHeldGroundingJump(bool bypass_available, bool owner_held)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(24, 24);
    constexpr Coord driver{12, 8}, sink{12, 4}, departure{8, 5}, first_arrival{10, 8};
    constexpr Coord owner_source{8, 6}, owner_sink{12, 2}, bypass{8, 3}, sibling_sink{13, 8};
    constexpr int owner_ingress = 70, alternate_terminal = 71, input_mux = 63, alternate_output = 11;
    auto request = connection(mesh, driver, sink);
    auto &sibling_cell = mesh.cell(sibling_sink, "request_sibling", {{"I0", false}});
    mesh.net(*request.from, "O", sibling_cell, "I0", "request");
    const auto sibling = mesh.task(*request.net, *request.from, sibling_cell);
    const auto sibling_path = mesh.line({driver, sibling_sink});
    auto &source = mesh.tile(driver);
    source.tile_type->pin_map.output_nodes[source.getNodeNum("LUT6", "O", request.from->pos)]
        .setBit(alternate_output);
    source.cb_type->local_output_nodes.setBit(alternate_output);
    request.fanout = true;

    Route expected{mesh.pin(driver, alternate_output, true),
        mesh.jump(driver, first_arrival, alternate_output, landing_node, 0, true),
        mesh.jump(first_arrival, departure, landing_node), mesh.jump(departure, sink, landing_node)};
    expected.push_back(mesh.pin(sink, input_local, false));
    mesh.arc(sink, CB_NODE_DST, landing_node, CB_NODE_LOCAL, input_mux);
    mesh.arc(sink, CB_NODE_LOCAL, input_mux, CB_NODE_LOCAL, input_local);

    auto owner = connection(mesh, owner_source, owner_sink);
    const auto retained = mesh.jump(owner_source, departure, output_local, owner_ingress, 0, true);
    Route original{mesh.pin(owner_source, output_local, true), retained,
        mesh.jump(departure, sink, owner_ingress), mesh.jump(sink, owner_sink, landing_node)};
    mesh.ground(original, owner_sink, landing_node);
    Route replacement{original.front(), retained};
    if (bypass_available)
    {
        replacement.push_back(mesh.jump(departure, bypass, owner_ingress));
        replacement.push_back(mesh.jump(bypass, owner_sink, landing_node, alternate_terminal));
        mesh.ground(replacement, owner_sink, alternate_terminal);
    }
    mesh.finalize();
    mesh.store(owner, original);
    mesh.store(sibling, sibling_path);
    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_trunks_stage = true;
    router.moving_input_cells.insert(request.to);
    std::optional<pnr::RouteDesign::ActiveRouteRequest> enclosing;
    if (owner_held)
        enclosing.emplace(router, owner, true);

    const bool should_complete = bypass_available && !owner_held;
    const bool completed = router.reconnectPlacedConnection(request, MovingForwardProbe::protected_endpoint);
    require(completed == should_complete,
        should_complete ? "the held Fanout missed a replaceable JUMP into a typed Grounding"
                        : "the held Fanout displaced an incumbent without a permitted replacement");
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
    {
        return event.contains("phase=source_wider_grounding_jump") &&
            event.contains(should_complete ? "success=true" : "success=false");
    }), "the fixture did not reach the paired Grounding JUMP proof");
    if (completed)
    {
        const auto &route = mesh.route(request);
        expectPath(route, expected);
        require(routeUsesNode(route, mesh.tile(sink), CB_NODE_LOCAL, input_mux, false, false),
                "the request must use the exact typed input multiplexer");
    }
    expectPath(mesh.route(owner), should_complete ? replacement : original);
    expectPath(mesh.route(sibling), sibling_path);
    require(request.from->coord == driver && request.to->coord == sink &&
            owner.from->coord == owner_source && owner.to->coord == owner_sink,
            "Grounding replacement must keep all placements");
    if (enclosing)
        require(enclosing->finish(true), "the held incumbent route did not remain complete");
    mesh.audit();
}
// Exercise an occupied final JUMP whose arrival reaches a held pin through a typed local input mux.
// Called by case7109() for a replaceable, trapped and protected incumbent.
}

void case7109()
{
    checkHeldGroundingJump(true, false);
    checkHeldGroundingJump(false, false);
    checkHeldGroundingJump(true, true);
}
// Check that transferring a Grounding JUMP requires a complete replacement for its owner.
// Called by runRoutingEngineRegression() for 7.109_moving_replaces_typed_grounding_jump.
}
