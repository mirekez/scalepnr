#include "Mesh.h"

#include <algorithm>
#include <optional>

namespace routing_engines
{
namespace
{

enum class TransitOwner { detour, trapped, protected_by_parent };

void checkHeldTransitJump(TransitOwner arrangement)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(24, 76);
    constexpr Coord driver{12, 73}, sink{12, 4};
    constexpr Coord departure{5, 28}, arrival{5, 24};
    auto request = connection(mesh, driver, sink);
    const auto path = mesh.line({driver, {12, 69}, {12, 65}, {12, 61}, {12, 57},
        {12, 53}, {12, 49}, {12, 45}, {12, 41}, {5, 40}, {5, 36}, {5, 32}, departure,
        arrival, {5, 20}, {11, 16}, {12, 12}, {12, 8}, sink});
    const auto wanted = std::ranges::find_if(path,
        [&](const Wire &wire) { return wire.from == departure && wire.to == arrival; });
    require(wanted != path.end(), "the request must cross the incumbent's transit JUMP");

    constexpr Coord owner_source{7, 29}, owner_sink{6, 22}, bypass{6, 26};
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
    auto &router = mesh.router;
    router.moving_stage = router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    router.moving_input_cells.insert(request.to);
    std::optional<pnr::RouteDesign::ActiveRouteRequest> enclosing;
    if (arrangement == TransitOwner::protected_by_parent)
        enclosing.emplace(router, owner, true);

    const bool should_complete = arrangement == TransitOwner::detour;
    require(router.reconnectPlacedConnection(request, MovingForwardProbe::protected_endpoint) == should_complete,
            should_complete ? "the held trunk missed its replaceable interior JUMP"
                            : "the held trunk displaced an incumbent without a permitted replacement");
    require(std::ranges::any_of(router.failure_decisions, [&](const auto &event)
    {
        return event.contains("phase=source_wider_transit_jump") &&
            event.contains(should_complete ? "success=true" : "success=false");
    }), "the fixture did not reach the paired transit JUMP proof");
    if (should_complete)
        expectPath(mesh.route(request), path);
    expectPath(mesh.route(owner), should_complete ? replacement : incumbent);
    require(router.route_stats.preempt_success == (should_complete ? 1 : 0) &&
            request.from->coord == driver && request.to->coord == sink &&
            owner.from->coord == owner_source && owner.to->coord == owner_sink,
            "the paired proof changed a placement or replaced an unexpected route");
    if (enclosing)
        require(enclosing->finish(true), "the held trunk invalidated an enclosing connection");
    mesh.audit();
}
// Check a held trunk that needs a transit JUMP owned by another live route.
// Called by case7107() with a free detour, a trapped incumbent and a protected incumbent.

} // namespace

void case7107()
{
    checkHeldTransitJump(TransitOwner::detour);
    checkHeldTransitJump(TransitOwner::trapped);
    checkHeldTransitJump(TransitOwner::protected_by_parent);
}
// Accept one paired transit cut only after a legal incumbent replacement is proved.
// Called by runRoutingEngineRegression() for 7.107_moving_replaces_one_transit_jump_in_held_trunk.

} // namespace routing_engines
