#include "Mesh.h"

#include <array>
#include <optional>
#include <string>

namespace routing_engines
{
namespace
{

// Check one typed Landing with an absent, occupied or usable physical ingress.
// Called by case12UnusableIngress() for the three ingress states.
// Each JOINT adds a distinct typed path that the disconnected cases must skip.
void checkIngress(bool incoming, bool busy)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{3, 4}, sink{7, 4};
    constexpr int arrival = 81, relay_local = 131, first_joint = 70;
    auto task = connection(mesh, source, sink);
    int source_exit = -1;
    if (incoming)
        source_exit = mesh.jump(source, sink, output_local, arrival, 0, true).jump;
    mesh.arc(sink, CB_NODE_DST, arrival, CB_NODE_LOCAL, relay_local);
    mesh.arc(sink, CB_NODE_LOCAL, relay_local, CB_NODE_JOINT, first_joint);
    for (int joint = 100; joint < 1300; ++joint)
    {
        mesh.arc(sink, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, joint);
        mesh.arc(sink, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    }
    mesh.finalize();
    if (busy)
        mesh.tile(sink).cb.dst_busy.nodes.setBit(arrival);
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const auto trace = pnr::visitBackwardTraceToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        source, index, [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == source && src == source_exit;
        }, {}, nullptr, nullptr);
    const bool usable_ingress = incoming && !busy;
    require(trace.success == usable_ingress, "the terminal walk used the wrong physical ingress");
    require(trace.expansions_used < 20, "unusable ingress spent " +
                                        std::to_string(trace.expansions_used) + " Landing states");
    if (usable_ingress)
    {
        Route routed{mesh.pin(source, output_local, true)};
        routed.insert(routed.end(), trace.fragments.begin(), trace.fragments.end());
        mesh.store(task, std::move(routed));
        mesh.audit();
    }
}

// Check a resolved LOCAL arriving from a Crossbar whose shared typed paths may lack a physical ingress.
// Called by case12UnusableIngress() with and without a physical JUMP, including Moving on disconnection.
void checkDedicatedLocalIngress(bool incoming)
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{3, 4}, relay{6, 4}, sink{7, 4};
    constexpr int arrival = 81, exit_local = 131, first_joint = 70, lanes = 4, layers = 5;
    auto task = connection(mesh, source, sink);
    int source_exit = -1;
    std::optional<Task> incumbent;
    Route incumbent_route;
    if (incoming)
        source_exit = mesh.jump(source, relay, output_local, arrival, 0, true).jump;
    else
    {
        mesh.jump(source, {4, 3}, output_local, arrival, 0, true);
        constexpr Coord other_source{8, 4}, other_sink{8, 5};
        auto &driver = mesh.cell(other_source, "transit_driver", {{"O", true}});
        auto &load = mesh.cell(other_sink, "transit_sink", {{"I0", false}});
        auto &net = mesh.net(driver, "O", load, "I0", "transit");
        incumbent = mesh.task(net, driver, load);
        incumbent_route = mesh.line({other_source, sink, other_sink});
        mesh.arc(sink, CB_NODE_DST, incumbent_route[1].dst, CB_NODE_LOCAL, input_local);
    }
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.arc(relay, CB_NODE_DST, arrival, CB_NODE_JOINT, first_joint + lane);
        for (int layer = 1; layer < layers; ++layer)
            for (int previous = 0; previous < lanes; ++previous)
                mesh.arc(relay, CB_NODE_JOINT, first_joint + (layer - 1) * lanes + previous,
                         CB_NODE_JOINT, first_joint + layer * lanes + lane);
        mesh.arc(relay, CB_NODE_JOINT, first_joint + (layers - 1) * lanes + lane,
                 CB_NODE_LOCAL, exit_local);
    }
    CBType::ResolvedLocal link;
    link.delta = sink - relay;
    link.target_cb_type_id = mesh.tile(sink).cb_type->type_id;
    link.target_node_type = CB_NODE_LOCAL;
    link.target_nodes.setBit(input_local);
    mesh.tile(relay).cb_type->local_by_local[exit_local].push_back(link);
    mesh.finalize();
    if (incumbent)
        mesh.store(*incumbent, incumbent_route);
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const auto trace = pnr::visitBackwardTraceToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        source, index, [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == source && src == source_exit;
        }, {}, nullptr, nullptr);
    require(trace.success == incoming, "the trace used the wrong side of the dedicated LOCAL");
    require(trace.free_terminal_ingress_disconnected == !incoming,
            "the terminal scan did not classify the dedicated LOCAL");
    require(trace.expansions_used < 65, "a dedicated LOCAL spent " +
                                        std::to_string(trace.expansions_used) + " states without an ingress");
    if (incoming)
    {
        Route routed{mesh.pin(source, output_local, true)};
        routed.insert(routed.end(), trace.fragments.begin(), trace.fragments.end());
        mesh.store(task, std::move(routed));
        mesh.audit();
    }
    else
    {
        task.to->outline.fixed = true;
        std::string reason;
        const auto before = work(Engine::backward_join);
        require(!mesh.router.routeWithDriverMoving(task, nullptr, &reason),
                "Moving found a trunk without a physical Landing ingress");
        const auto moving_work = work(Engine::backward_join) - before;
        require(moving_work > 0, "the blocked driver fixture never checked Landing (" + reason + ")");
        require(moving_work <= trace.expansions_used,
                "Moving repeated the disconnected Landing check, using " +
                    std::to_string(moving_work) + " states for a " +
                    std::to_string(trace.expansions_used) + "-state component");
        mesh.audit();
    }
}

// Check that one bounded scan can classify a large disconnected dedicated LOCAL component.
// Called by case12UnusableIngress().
void checkLargeDisconnectedLocalIngress()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{3, 4}, sink{7, 4};
    constexpr int output = 131, first = 240, lanes = 680;
    auto task = connection(mesh, source, sink);
    for (const Coord relay : {Coord{6, 4}, Coord{7, 5}})
    {
        for (int local = first; local < first + lanes; ++local)
            mesh.arc(relay, CB_NODE_LOCAL, local, CB_NODE_LOCAL, output);
        CBType::ResolvedLocal link;
        link.delta = sink - relay;
        link.target_cb_type_id = mesh.tile(sink).cb_type->type_id;
        link.target_node_type = CB_NODE_LOCAL;
        link.target_nodes.setBit(input_local);
        mesh.tile(relay).cb_type->local_by_local[output].push_back(link);
    }
    mesh.finalize();
    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const auto trace = pnr::visitBackwardTraceToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        source, index, [](Tile &, int, pnr::BackwardTakeoffChoice &) { return false; },
        {}, nullptr, nullptr, 2000);
    require(!trace.success && trace.free_terminal_ingress_disconnected && trace.expanded == 0,
            "the dedicated LOCAL scan left a disconnected component unresolved after " +
                std::to_string(trace.expansions_used) + " states");
    require(trace.expansions_used <= 2 * (lanes + 1) + 1,
            "the dedicated LOCAL scan walked the same isolated nodes twice");
    require(task.net->routes.empty(), "the disconnected scan published a route");
    mesh.audit();
}

// Check mixed Landing and bound the fixed-driver STEP passes when a physical arrival exists.
// Called by case12UnusableIngress() with and without a physical arrival behind the LOCAL link.
void checkMixedPhysicalAndDedicatedIngress(bool dedicated_arrival)
{
    using namespace fpga;
    Mesh mesh(10, 10);
    constexpr Coord source{3, 4}, relay{6, 5}, sink{7, 4};
    constexpr int sink_dst = 80, relay_dst = 81, relay_local = 131;
    constexpr int first_joint = 100, lanes = 5, layers = 6;
    const auto task = connection(mesh, source, sink);
    mesh.jump({8, 4}, sink, 190, sink_dst, 0, true);
    mesh.arc(sink, CB_NODE_DST, sink_dst, CB_NODE_LOCAL, input_local);
    std::optional<Wire> takeoff;
    if (dedicated_arrival)
        takeoff = mesh.jump(source, relay, output_local, relay_dst, 0, true);

    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.arc(relay, CB_NODE_DST, relay_dst, CB_NODE_JOINT, first_joint + lane);
        for (int layer = 1; layer < layers; ++layer)
            for (int previous = 0; previous < lanes; ++previous)
                mesh.arc(relay, CB_NODE_JOINT, first_joint + (layer - 1) * lanes + previous,
                         CB_NODE_JOINT, first_joint + layer * lanes + lane);
        mesh.arc(relay, CB_NODE_JOINT, first_joint + (layers - 1) * lanes + lane,
                 CB_NODE_LOCAL, relay_local);
    }

    CBType::ResolvedLocal link;
    link.delta = sink - relay;
    link.target_cb_type_id = mesh.tile(sink).cb_type->type_id;
    link.target_node_type = CB_NODE_LOCAL;
    link.target_nodes.setBit(input_local);
    mesh.tile(relay).cb_type->local_by_local[relay_local].push_back(link);
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    const auto trace = pnr::visitBackwardTraceToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        source, index, [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return takeoff && tile.coord == source && src == takeoff->jump;
        }, {}, nullptr, nullptr, 256);
    require(trace.success == dedicated_arrival, "the trace used the wrong mixed Landing ingress");
    require(!trace.free_terminal_ingress_disconnected,
            "the sink's same-Tile physical arrival was lost");
    require(trace.expansions_used < 100,
            "mixed ingress spent " + std::to_string(trace.expansions_used) + " states");
    if (takeoff)
    {
        constexpr size_t fixed_root_limit = 16;
        constexpr size_t scan_allowance = 256;
        size_t scan_remaining = scan_allowance;
        const std::array fixed_takeoff{pnr::FixedDriverTakeoff{
            &mesh.tile(source), NodeMask{0, 1} << output_local}};
        pnr::RouteEndpoints endpoints;
        pnr::TraceRouteBackward fixed_trace;
        fixed_trace.docking = &endpoints;
        fixed_trace.fixed_driver_tiles = fixed_takeoff;
        fixed_trace.fixed_driver_position = source;
        fixed_trace.fixed_driver_retrace = true;
        fixed_trace.max_expansions = fixed_root_limit;
        fixed_trace.moving_work_left = &scan_remaining;
        const auto limited = fixed_trace.visitBackward(mesh.tile(sink), NodeMask{0, 1} << input_local,
                                             source, index, nullptr, nullptr, {}, nullptr);
        const auto spent = scan_allowance - scan_remaining;
        require(!limited.success && limited.expansion_limit_reached && spent == fixed_root_limit,
                "fixed retrace used " + std::to_string(spent) + " of " +
                std::to_string(fixed_root_limit) + " states");

        Route routed{mesh.pin(source, output_local, true)};
        routed.insert(routed.end(), trace.fragments.begin(), trace.fragments.end());
        mesh.store(task, std::move(routed));
        expectPath(mesh.route(task), {*takeoff, mesh.pin(sink, input_local, false)});
        mesh.audit();
    }
}

} // namespace

// Check that the terminal filter saves work and keeps a reachable typed route.
// Called by runRoutingEngineRegression() for 1.2_trace_backward_skips_unusable_ingress.
void case12UnusableIngress()
{
    checkIngress(false, false);
    checkIngress(true, true);
    checkIngress(true, false);
    checkDedicatedLocalIngress(false);
    checkDedicatedLocalIngress(true);
    checkLargeDisconnectedLocalIngress();
    checkMixedPhysicalAndDedicatedIngress(false);
    checkMixedPhysicalAndDedicatedIngress(true);
}

} // namespace routing_engines
