#include "Mesh.h"

#include <algorithm>
#include <optional>

namespace routing_engines
{
namespace
{

enum class TransitOwner { detour, trapped, protected_by_parent };

void checkHeldTransitJump(TransitOwner arrangement, bool fanout = false, bool nearby = false,
                          bool protected_source = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(24, 76);
    const Coord driver = nearby ? Coord{12, 13} : Coord{12, 73};
    constexpr Coord sink{12, 4};
    const Coord departure = nearby ? Coord{7, 10} : Coord{5, 28};
    const Coord arrival = nearby ? Coord{7, 9} : Coord{5, 24};
    auto request = connection(mesh, driver, sink);
    std::optional<Task> sibling;
    Route sibling_path;
    int request_local = output_local;
    if (fanout)
    {
        const Coord sibling_site = driver + Coord{1, 0};
        constexpr int alternate_output = 11;
        auto &other = mesh.cell(sibling_site, "request_sibling", {{"I0", false}});
        mesh.net(*request.from, "O", other, "I0", "request");
        sibling = mesh.task(*request.net, *request.from, other);
        sibling_path = mesh.line({driver, sibling_site});
        auto &source = mesh.tile(driver);
        source.tile_type->pin_map.output_nodes[source.getNodeNum("LUT6", "O", request.from->pos)]
            .setBit(alternate_output);
        source.cb_type->local_output_nodes.setBit(alternate_output);
        request.fanout = true;
        request_local = alternate_output;
    }
    const auto path = nearby
        ? mesh.line({driver, {12, 12}, {10, 11}, departure, arrival,
                     {8, 7}, {10, 6}, {12, 5}, sink}, request_local)
        : mesh.line({driver, {12, 69}, {12, 65}, {12, 61}, {12, 57},
        {12, 53}, {12, 49}, {12, 45}, {12, 41}, {5, 40}, {5, 36}, {5, 32}, departure,
        arrival, {5, 20}, {11, 16}, {12, 12}, {12, 8}, sink}, request_local);
    const auto wanted = std::ranges::find_if(path,
        [&](const Wire &wire) { return wire.from == departure && wire.to == arrival; });
    require(wanted != path.end(), "the request must cross the incumbent's transit JUMP");

    const Coord owner_source = nearby ? Coord{6, 10} : Coord{7, 29};
    const Coord owner_sink = nearby ? Coord{6, 8} : Coord{6, 22};
    const Coord bypass = nearby ? Coord{6, 9} : Coord{6, 26};
    constexpr int owner_entry = 70, alternate_terminal = 71;
    auto owner = connection(mesh, owner_source, owner_sink);
    const auto first = mesh.jump(owner_source, departure, output_local, owner_entry, 0, true);
    const auto occupied = mesh.jump(departure, arrival, owner_entry, landing_node, wanted->jump & 15);
    Route incumbent{mesh.pin(owner_source, output_local, true), first, occupied,
                    mesh.jump(arrival, owner_sink, landing_node)};
    mesh.ground(incumbent, owner_sink, landing_node);
    Route replacement{incumbent[0], first};
    if (arrangement != TransitOwner::trapped)
    {
        replacement.push_back(mesh.jump(departure, bypass, owner_entry));
        replacement.push_back(mesh.jump(bypass, owner_sink, landing_node, alternate_terminal));
        mesh.ground(replacement, owner_sink, alternate_terminal);
    }
    mesh.finalize();
    mesh.store(owner, incumbent);
    if (sibling)
        mesh.store(*sibling, sibling_path);
    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    std::optional<pnr::RouteDesign::ActiveRouteRequest> enclosing;
    if (arrangement == TransitOwner::protected_by_parent)
        enclosing.emplace(router, owner, true);

    const bool should_complete = arrangement == TransitOwner::detour;
    const auto probe = fanout && !protected_source ? MovingForwardProbe::before_endpoint_relocation
                                                  : MovingForwardProbe::protected_endpoint;
    require(router.reconnectPlacedConnection(request, probe) == should_complete,
            should_complete ? "the held connection missed its replaceable interior JUMP"
                            : "the held connection displaced an incumbent without a permitted replacement");
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
    {
        return event.contains("phase=source_wider_transit_jump") &&
            event.contains(should_complete ? "success=true" : "success=false");
    }), "the fixture did not reach the paired transit JUMP proof");
    if (should_complete)
        expectPath(mesh.route(request), path);
    if (sibling)
        expectPath(mesh.route(*sibling), sibling_path);
    expectPath(mesh.route(owner), should_complete ? replacement : incumbent);
    require(router.route_stats.preempt_success == (should_complete ? 1 : 0) &&
            request.from->coord == driver && request.to->coord == sink &&
            owner.from->coord == owner_source && owner.to->coord == owner_sink,
            "the paired proof changed a placement or replaced an unexpected route");
    if (enclosing)
        require(enclosing->finish(true), "the held trunk invalidated an enclosing connection");
    mesh.audit();
}
// Check a held trunk or Fanout that needs a transit JUMP owned by another live route.
// Called by case7107() for nearby, remote, and protected endpoint probes with eligible and ineligible incumbents.

} // namespace

void case7107()
{
    checkHeldTransitJump(TransitOwner::detour);
    checkHeldTransitJump(TransitOwner::trapped);
    checkHeldTransitJump(TransitOwner::protected_by_parent);
    checkHeldTransitJump(TransitOwner::detour, true);
    checkHeldTransitJump(TransitOwner::trapped, true);
    checkHeldTransitJump(TransitOwner::detour, true, true);
    checkHeldTransitJump(TransitOwner::trapped, true, true);
    checkHeldTransitJump(TransitOwner::detour, true, true, true);
    checkHeldTransitJump(TransitOwner::trapped, true, true, true);
}
// Accept one paired transit cut only after a legal incumbent replacement is proved.
// Called by runRoutingEngineRegression() for 7.107_moving_replaces_one_transit_jump_in_held_trunk.

} // namespace routing_engines
