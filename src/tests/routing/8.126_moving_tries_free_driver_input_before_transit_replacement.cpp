#include "Mesh.h"
#include "MovingLimits.h"
#include "RouteTaskObserver.h"
#include "on_return.h"

#include <optional>
#include <utility>

namespace routing_engines
{
enum class SinkLanding
{
    free,
    occupied_jump,
    occupied_joint,
    occupied_jump_and_control
};

// Connect two different arrivals to a single contested Landing JOINT and give its owner a bypass.
// Called by checkDriverInputLanding() to exercise the first full-depth scan across sink entries.
static Transit occupyInputJoint(Mesh &mesh, fpga::Coord sink, fpga::Coord crowded, fpga::Coord clear, Route &output)
{
    constexpr int joint = 61;
    constexpr fpga::Coord start{7, 6}, bypass{8, 7};
    auto &source = mesh.cell(start, "other_driver", {{"O", true}});
    auto &load = mesh.cell(sink, "other_input", {{"I1", false}});
    auto &signal = mesh.net(source, "O", load, "I1", "other_landing");
    const auto task = mesh.task(signal, source, load, "I1");
    Route original{mesh.pin(start, output_local, true),
                   mesh.jump(start, sink, output_local, 43, 0, true)};
    mesh.ground(original, sink, 43, secondary_local, joint);
    Route replacement{original[0], original[1], mesh.jump(sink, bypass, 43, 44, 0),
                      mesh.jump(bypass, sink, 44, 44)};
    mesh.ground(replacement, sink, 44, secondary_local);

    mesh.jump(crowded, {7, 3}, output_local, anchor_node, 0, true);
    mesh.jump({7, 3}, {8, 3}, anchor_node);
    mesh.jump({8, 3}, {9, 3}, anchor_node);
    mesh.jump({9, 3}, sink, anchor_node, 41, 2);
    mesh.arc(sink, fpga::CB_NODE_DST, 41, fpga::CB_NODE_JOINT, joint);

    output = {mesh.pin(clear, output_local, true),
              mesh.jump(clear, {3, 5}, output_local, anchor_node, 0, true),
              mesh.jump({3, 5}, {4, 5}, anchor_node),
              mesh.jump({4, 5}, {5, 5}, anchor_node),
              mesh.jump({5, 5}, {6, 5}, anchor_node),
              mesh.jump({6, 5}, {7, 5}, anchor_node),
              mesh.jump({7, 5}, sink, anchor_node, 42, 2)};
    mesh.ground(output, sink, 42, input_local, joint);
    return {task, original, replacement, mesh.store(task, original)};
}

// Check driver selection when the crowded site requires a control input replacement.
// Called by case8126() with free and occupied sink Landings.
static void checkDriverInputLanding(bool protected_transit, SinkLanding landing = SinkLanding::free)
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

    const bool replace_control = landing == SinkLanding::occupied_jump_and_control;
    Route output;
    std::optional<Transit> landing_owner;
    if (landing == SinkLanding::occupied_joint)
        landing_owner = occupyInputJoint(mesh, sink_at, crowded, clear, output);
    else
    {
        const auto direct = mesh.line({crowded, sink_at});
        if (landing == SinkLanding::occupied_jump || replace_control)
        {
            landing_owner = occupyJump(mesh, direct[1], true);
            output = replace_control ? direct : mesh.line({clear, {3, 5}, {4, 5}, {5, 5}, {6, 5}, crowded, sink_at});
        }

        else if (!protected_transit)
            output = mesh.line({clear, {3, 5}, {4, 5}, {5, 5}, {6, 5}, {7, 5}, sink_at},
                               output_local, input_local, 2);
    }

    const auto site = replace_control ? crowded : clear;
    const int arrival = replace_control ? occupied_arrival : free_arrival;
    Route control_path{mesh.pin(control_at, output_local, true),
                       mesh.jump(control_at, site, output_local, arrival, 4, true)};
    mesh.ground(control_path, site, arrival, control_local);

    Route transit_path{mesh.pin(owner_at, output_local, true),
                       mesh.jump(owner_at, owner_relay, output_local, anchor_node, 5, true),
                       mesh.jump(owner_relay, crowded, anchor_node, occupied_arrival, 5),
                       mesh.jump(crowded, owner_sink, occupied_arrival, anchor_node, 5)};
    mesh.ground(transit_path, owner_sink, anchor_node);
    mesh.arc(crowded, CB_NODE_DST, occupied_arrival, CB_NODE_LOCAL, control_local);
    Route control_bypass;
    if (replace_control)
    {
        control_bypass = {transit_path[0], transit_path[1],
                          mesh.jump(owner_relay, owner_sink, anchor_node, anchor_node, 6)};
        mesh.ground(control_bypass, owner_sink, anchor_node);
    }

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
    require(published_crowded_site == replace_control, "Moving should publish the crowded site only when its control owner has a bypass");
    if (protected_transit)
    {
        require(!complete, "the only placement requires cutting protected transit");
        expectPath(mesh.route(occupied), transit_path);
        mesh.audit();
        return;
    }

    require(complete, reason);
    require(driver.coord == site && router.routeTaskIsComplete(trigger) && router.routeTaskIsComplete(input),
            "Moving did not finish the output trunk and its control input at the selected site");
    expectPath(mesh.route(trigger), output);
    expectPath(mesh.route(input), control_path);
    if (landing_owner)
        expectPath(mesh.route(landing_owner->task), landing_owner->bypass);
    expectPath(mesh.route(occupied), replace_control ? control_bypass : transit_path);
    mesh.audit();
}

// Check free input priority, protected transit and a necessary control replacement.
// Called by runRoutingEngineRegression() for 8.126.
void case8126()
{
    checkDriverInputLanding(false);
    checkDriverInputLanding(true);
    checkDriverInputLanding(false, SinkLanding::occupied_jump);
    checkDriverInputLanding(false, SinkLanding::occupied_joint);
    checkDriverInputLanding(false, SinkLanding::occupied_jump_and_control);
}
}
