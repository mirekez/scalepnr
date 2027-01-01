#include "Mesh.h"

#include <array>
#include <stdexcept>

namespace routing_engines
{

// Pass a leased DST with several equivalent internal paths and route through a free arrival.
// Called by case12() after checking the ordinary direct and typed reverse transit.
// Each test JOINT requires a pair of directed arcs to the common departure SRC.
static void checkOccupiedReverseArrival()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, occupied_source{4, 4}, relay{6, 4}, sink{8, 4};
    constexpr int occupied_dst = 70, free_dst = 71, first_joint = 72, last_joint = 80;
    const auto task = connection(mesh, source, sink);
    const auto owner = connection(mesh, occupied_source, relay);
    Route owner_route{mesh.pin(occupied_source, output_local, true),
                      mesh.jump(occupied_source, relay, output_local, occupied_dst, 0, true)};
    mesh.ground(owner_route, relay, occupied_dst);

    const auto onward = mesh.jump(relay, sink, occupied_dst, anchor_node, 0, false, first_joint);
    for (int joint = first_joint + 1; joint <= last_joint; ++joint)
    {
        mesh.arc(relay, CB_NODE_DST, joint == last_joint ? free_dst : occupied_dst, CB_NODE_JOINT, joint);
        mesh.arc(relay, CB_NODE_JOINT, joint, CB_NODE_SRC, onward.jump);
    }
    Route expected{mesh.pin(source, output_local, true),
                   mesh.jump(source, relay, output_local, free_dst, 0, true), onward};
    expected.back().local = free_dst;
    expected.back().joint = last_joint;
    mesh.ground(expected, sink, anchor_node);
    mesh.finalize();
    mesh.store(owner, owner_route);

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    size_t blocked_probes = 0;
    auto traced = pnr::visitBackwardTraceToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        source, index, [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == source && src == expected[1].jump;
        }, {}, nullptr, nullptr, 32768, [&](Tile &tile)
        {
            if (tile.coord == occupied_source)
                ++blocked_probes;
            return true;
        });
    require(traced.success, "the leased reverse DST hid the available route");
    require(blocked_probes == 1, "checked the same leased reverse arrival through " +
            std::to_string(blocked_probes) + " JOINT chains");
    traced.fragments.insert(traced.fragments.begin(), expected.front());
    mesh.store(task, std::move(traced.fragments));
    expectPath(mesh.route(task), expected);
    expectPath(mesh.route(owner), owner_route);
    mesh.audit();
}

// Report incomplete work when an early ingress hits its limit and a later ingress exhausts naturally.
// Called by case12().
static void checkEarlierIngressLimit()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 4}, sink{9, 4}, isolated{9, 5};
    constexpr int long_arrival = 70, short_arrival = 71;
    const auto long_path = mesh.line({source, {1, 4}, {2, 4}, {3, 4}, {4, 4},
                                      {5, 4}, {6, 4}, {7, 4}, {8, 4}});
    mesh.jump({8, 4}, sink, anchor_node, long_arrival);
    mesh.jump(isolated, sink, output_local, short_arrival, 0, true);
    mesh.arc(sink, CB_NODE_DST, long_arrival, CB_NODE_LOCAL, input_local);
    mesh.arc(sink, CB_NODE_DST, short_arrival, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    constexpr size_t ingress_limit = 6;
    size_t scan_work = 64;
    // Accept Takeoff only at the exact original driver.
    // Passed by checkEarlierIngressLimit() to visitBackwardTraceToTakeoff().
    const auto result = pnr::visitBackwardTraceToTakeoff(mesh.tile(sink), NodeMask{0, 1} << input_local,
        source, index, [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == source && src == long_path[1].jump;
        }, {}, nullptr, nullptr, ingress_limit, {}, Engine::trace_backward, {}, {}, {},
        nullptr, {}, nullptr, {}, &scan_work);
    require(!result.success && scan_work > 0 && result.expanded > ingress_limit,
            "the trace did not spend one ingress limit and try the later ingress");
    require(result.expansion_limit_reached,
            "the later ingress hid the earlier unfinished reverse search");
    mesh.audit();
}

// Keep the mapped driver after refusal and offer each Takeoff once during either search.
// Called by case12() after the reverse transit cases.
static void checkRejectedTakeoffKeepsFixedDriver()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord driver{2, 4}, sink{3, 4};
    const auto owner = connection(mesh, driver, sink);
    const auto takeoff = mesh.jump(driver, sink, output_local, anchor_node, 0, true);
    Route landing;
    mesh.ground(landing, sink, anchor_node);
    mesh.finalize();
    Route owner_route{mesh.pin(driver, output_local, true), takeoff};
    owner_route.insert(owner_route.end(), landing.begin(), landing.end());
    mesh.store(owner, owner_route);

    auto index = pnr::buildBackwardResolveIndex(mesh.device, sink, 10);
    pnr::RouteEndpoints endpoints;
    endpoints.blocked_driver_probe = [&](Tile &site, int src, Tile &arrival, int dst,
                                         pnr::BackwardTakeoffChoice &choice)
    {
        if (site.coord != driver || src != takeoff.jump || arrival.coord != sink || dst != anchor_node)
            return false;
        choice.local = output_local;
        return true;
    };
    const std::array starts{pnr::FixedDriverTakeoff{&mesh.tile(driver), NodeMask{0, 1} << output_local}};
    pnr::TraceRouteBackward trace;
    trace.docking = &endpoints;
    trace.fixed_driver_tiles = starts;
    trace.fixed_driver_position = driver;

    unsigned checked_paths = 0;
    const pnr::TakeoffPathAccept reject = [&](std::span<const Wire> route)
    {
        ++checked_paths;
        require(!route.empty() && route.front().jump == takeoff.jump, "expected the exact first JUMP");
        return false;
    };
    const auto finish = [](const pnr::BackwardTakeoffRoute &) -> bool
    {
        throw std::runtime_error("a rejected path reached the placement callback");
    };
    const pnr::TraceRouteBackward::ReachedDriver finish_driver{finish};
    trace.accept_route = &reject;
    trace.try_reached_driver = &finish_driver;
    const pnr::BackwardTerminalIngress ingress{&mesh.tile(sink), anchor_node, input_local, {}, landing};
    const auto incoming = pnr::resolveBackwardSources(index, {sink.x, sink.y, anchor_node}, true);
    require(incoming && !incoming->empty() && incoming.front().tile == &mesh.tile(driver) &&
                incoming.front().src == takeoff.jump,
            "the test must resolve the modeled first JUMP");
    pnr::BackwardTakeoffRoute result;
    require(!trace.tryBlockedTakeoff(mesh.tile(sink), anchor_node, driver, index, result,
                                    ingress, nullptr, nullptr, &incoming.front(), nullptr) &&
                checked_paths == 1,
            "the blocked Takeoff must reach the path filter and be rejected");
    require(trace.fixed_driver_position == driver && trace.fixed_driver_tiles.size() == starts.size(),
            "rejecting the path discarded the fixed driver before a placement attempt");

    unsigned refused_replacements = 0;
    const auto refuse_replacement = [&](const pnr::BackwardTakeoffRoute &route)
    {
        require(route.source_tile == &mesh.tile(driver) && route.takeoff_needs_preemption,
                "the reached path must require a replacement at the fixed driver");
        require(++refused_replacements == 1, "retried the same rejected Takeoff at a fixed site");
        return false;
    };
    const pnr::TraceRouteBackward::ReachedDriver refuse_driver{refuse_replacement};
    const pnr::TracePathLeases leases{nullptr, [] {}, [] { return true; }};
    trace.accept_route = nullptr;
    trace.try_reached_driver = &refuse_driver;
    trace.fixed_driver_retrace = true;
    const std::array other_outputs{pnr::FixedDriverTakeoff{&mesh.tile(sink), starts[0].output_locals}};
    trace.fixed_driver_tiles = other_outputs;
    unsigned placement_checks = 0;
    endpoints.placement_allowed = [&](Tile &) { ++placement_checks; return false; };
    require(!trace.tryBlockedTakeoff(mesh.tile(sink), anchor_node, driver, index, result,
                                    ingress, nullptr, nullptr, nullptr, &leases) && placement_checks == 0,
            "a fixed retrace probed placement outside the mapped output Tiles");
    trace.fixed_driver_tiles = starts;
    require(!trace.tryBlockedTakeoff(mesh.tile(sink), anchor_node, driver, index, result,
                                    ingress, nullptr, nullptr, nullptr, &leases) && placement_checks == 1,
            "a mapped Takeoff must still check the site");
    endpoints.placement_allowed = {};
    require(!trace.tryBlockedTakeoff(mesh.tile(sink), anchor_node, driver, index, result,
                                    ingress, nullptr, nullptr, &incoming.front(), &leases) &&
                refused_replacements == 1,
            "the fixed Takeoff must reach its replacement proof and be rejected");
    require(trace.fixed_driver_position == driver && trace.fixed_driver_tiles.size() == starts.size(),
            "rejecting the fixed driver's replacement discarded its placement and corridor");

    unsigned placement_attempts = 0;
    // A duplicate offer of this same Takeoff would turn rejection into success.
    // Called by acceptReachedDriver() through the open Takeoff callback.
    const auto accept_second_offer = [&](const pnr::BackwardTakeoffRoute &)
    {
        return ++placement_attempts == 2;
    };
    const pnr::TraceRouteBackward::ReachedDriver open_driver{accept_second_offer};
    trace.fixed_driver_retrace = false;
    trace.try_reached_driver = &open_driver;
    require(!trace.tryBlockedTakeoff(mesh.tile(sink), anchor_node, driver, index, result,
                                     ingress, nullptr, nullptr, &incoming.front(), &leases) &&
                placement_attempts == 1,
            "the open search retried a rejected Takeoff at another slot");
    expectPath(mesh.route(owner), owner_route);
    mesh.audit();
}

// Verify angle-ranked ingress and bounded handling of busy reverse arrivals.
// Used by 1.2_trace_backward.
void case12()
{
    using namespace fpga;
    Mesh m;
    const Coord source{0, 3}, sink{9, 3};
    Route proposed{m.pin(source, output_local, true),
                   m.jump(source, {2, 3}, output_local, anchor_node, 0, true),
                   m.jump({2, 3}, {4, 3}, anchor_node, anchor_node, 0, false, 305),
                   m.jump({4, 3}, {6, 3}, anchor_node),
                   m.jump({6, 3}, sink, anchor_node)};
    auto &relay = m.tile({4, 3});
    relay.cb_type->dst_src[anchor_node].nodes.clearBit(proposed[3].jump);
    m.arc({4, 3}, CB_NODE_DST, anchor_node, CB_NODE_LOCAL, 306);
    m.arc({4, 3}, CB_NODE_LOCAL, 306, CB_NODE_SRC, proposed[3].jump);
    m.ground(proposed, sink, anchor_node);
    constexpr int off_angle_dst = 1;
    m.jump({9, 4}, sink, output_local, off_angle_dst, 0, true);
    m.arc(sink, CB_NODE_DST, off_angle_dst, CB_NODE_LOCAL, input_local);
    m.finalize();
    auto index = pnr::buildBackwardResolveIndex(m.device, sink, 10);
    const auto traced = pnr::visitBackwardTraceToTakeoff(
        m.tile(sink), NodeMask{0, 1} << input_local, source, index,
        [&](Tile &tile, int src, pnr::BackwardTakeoffChoice &choice)
        {
            choice.local = output_local;
            return tile.coord == source && src == proposed[1].jump;
        });
    require(traced.success && traced.expanded == 4,
            "reverse trace must try the aimed ingress before the lower-numbered detour");
    expectPath(traced.fragments, proposed);
    require(std::ranges::any_of(traced.fragments, [](const Wire &wire)
    {
        return wire.type == Wire::WIRE_ROUTE_EDGE && wire.to_node_type == CB_NODE_LOCAL &&
               wire.to_node == 306;
    }), "backward trace lost the LOCAL relay");
    m.audit();
    checkOccupiedReverseArrival();
    checkEarlierIngressLimit();
    checkRejectedTakeoffKeepsFixedDriver();
}

} // namespace routing_engines
