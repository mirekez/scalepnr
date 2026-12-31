#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <optional>
#include <utility>

namespace routing_engines
{
// Verify placement selection when the control input would need an occupied transit DST.
// Called by case8126() with free and occupied sink Landings.
static void checkDriverInputLanding(bool protected_transit, bool occupied_landing = false)
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh;
    constexpr Coord origin{1, 4}, sink_at{8, 4}, crowded{7, 4}, clear{3, 4};
    constexpr Coord control_at{2, 2}, owner_at{9, 0}, owner_relay{7, 2}, owner_sink{8, 6};
    constexpr int control_local = 60, free_arrival = 76, occupied_arrival = 78;

    for (const Coord at : {origin, crowded, clear})
    {
        auto &tile = mesh.tile(at);
        auto &type = *tile.tile_type;
        const int slots = at == crowded ? 4 : 1;
        for (uint8_t slot = 0; slot < slots; ++slot)
        {
            const int position = 4 * slot;
            type.elements.push_back({.name = "register", .type = ELEMENT_FD, .bitmap_pos = slot});
            type.pin_map.nodes[{"FDRE", "CE", position}].setBit(control_local);
            type.pin_map.output_nodes[tile.getNodeNum("FDRE", "Q", position)].setBit(output_local);
        }
    }
    auto &driver = mesh.cell(origin, "driver", {{"CE", false}, {"Q", true}}, true, "FDRE", 0);
    auto &sink = mesh.cell(sink_at, "sink", {{"I0", false}});
    auto &control = mesh.cell(control_at, "control", {{"O", true}});
    auto &owner = mesh.cell(owner_at, "owner", {{"O", true}});
    auto &owner_load = mesh.cell(owner_sink, "owner_load", {{"I0", false}});
    sink.outline.fixed = control.outline.fixed = owner.outline.fixed = owner_load.outline.fixed = true;

    auto &signal = mesh.net(driver, "Q", sink, "I0", "trigger");
    auto &enable = mesh.net(control, "O", driver, "CE", "enable");
    auto &transit = mesh.net(owner, "O", owner_load, "I0", "transit");
    auto trigger = mesh.task(signal, driver, sink, "I0", "Q");
    const auto input = mesh.task(enable, control, driver, "CE");
    const auto occupied = mesh.task(transit, owner, owner_load);

    const auto direct = mesh.line({crowded, sink_at});
    Route output;
    std::optional<Transit> landing_owner;
    if (occupied_landing)
    {
        landing_owner = occupyJump(mesh, direct[1], true);
        output = mesh.line({clear, {3, 5}, {4, 5}, {5, 5}, {6, 5}, crowded, sink_at});
    }

    else if (!protected_transit)
        output = mesh.line({clear, {3, 5}, {4, 5}, {5, 5}, {6, 5}, {7, 5}, sink_at},
                           output_local, input_local, 2);
    Route control_path{mesh.pin(control_at, output_local, true),
                       mesh.jump(control_at, clear, output_local, free_arrival, 4, true)};
    mesh.ground(control_path, clear, free_arrival, control_local);

    Route transit_path{mesh.pin(owner_at, output_local, true),
                       mesh.jump(owner_at, owner_relay, output_local, anchor_node, 5, true),
                       mesh.jump(owner_relay, crowded, anchor_node, occupied_arrival, 5),
                       mesh.jump(crowded, owner_sink, occupied_arrival, anchor_node, 5)};
    mesh.ground(transit_path, owner_sink, anchor_node);
    mesh.arc(crowded, CB_NODE_DST, occupied_arrival, CB_NODE_LOCAL, control_local);
    mesh.finalize();
    mesh.store(occupied, transit_path);
    require(canPreemptNetRouteFromNodes(transit, 0, {{crowded, CB_NODE_DST, occupied_arrival}}),
            "the occupied arrival must be eligible for a replacement proof");

    auto &router = mesh.router;
    router.route_preemption_enabled = true;
    router.route_progress_stage = MOVING_TRUNKS_STAGE_INDEX;
    router.moving_stage = router.moving_trunks_stage = true;
    if (protected_transit)
        router.preemption_protected_source_keys.insert(pnr::sourceRouteKey(&owner, "O"));
    startMovingStageTimers(router);
    bool published_crowded_site = false;
    // Observe whether driver Moving published any of the positions sharing the occupied input Landing.
    // Called by TaskCongestionDiagnostic when the reached placement exits driverMoving().
    const auto observe = [&](const Task &task, std::string_view operation, bool entering)
    {
        published_crowded_site |= !entering && task.from == &driver &&
                                  operation == "driverMoving" && driver.coord == crowded;
    };
    const RouteTaskObserver::Callback callback(observe);
    const auto previous = std::exchange(RouteTaskObserver::current, &callback);
    const on_return restore([&] { RouteTaskObserver::current = previous; });

    std::string reason;
    pnr::RouteDesign::MovingConnectionFailure failure;
    const bool complete = router.routeWithDriverMoving(trigger, nullptr, &reason, nullptr, nullptr, nullptr, &failure);
    require(!published_crowded_site, "Moving published a driver position with a blocked control input");
    if (protected_transit)
    {
        require(!complete, "the only placement requires cutting protected transit");
        expectPath(mesh.route(occupied), transit_path);
        mesh.audit();
        return;
    }

    require(complete, reason);
    require(driver.coord == clear && router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(input),
            "Moving did not finish the output trunk and its control input at the free site");
    expectPath(mesh.route(trigger), output);
    expectPath(mesh.route(input), control_path);
    if (landing_owner)
        expectPath(mesh.route(landing_owner->task), landing_owner->bypass);
    expectPath(mesh.route(occupied), transit_path);
    mesh.audit();
}

// Check free driver inputs with a free or occupied sink Landing and protect existing transit.
// Called by runRoutingEngineRegression() for 8.126.
void case8126()
{
    checkDriverInputLanding(false);
    checkDriverInputLanding(true);
    checkDriverInputLanding(false, true);
}
}
