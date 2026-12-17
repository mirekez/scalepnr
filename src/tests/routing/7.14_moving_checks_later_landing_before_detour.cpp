#include "Mesh.h"
#include "RouteDesign.h"

#include <array>

namespace routing_engines
{
namespace
{

constexpr std::array landing_joints{15, 16, 17, 18, 19};

void addTypedLanding(Mesh &mesh, Route &expected, Coord target, int dst)
{
    using namespace fpga;
    mesh.arc(target, CB_NODE_DST, dst, CB_NODE_JOINT, landing_joints.front());
    for (size_t i = 1; i < landing_joints.size(); ++i)
        mesh.arc(target, CB_NODE_JOINT, landing_joints[i - 1],
                 CB_NODE_JOINT, landing_joints[i]);
    mesh.arc(target, CB_NODE_JOINT, landing_joints.back(), CB_NODE_LOCAL, input_local);
    expected.push_back(mesh.pin(target, input_local, false));
}
// Give the reached DST one typed Landing into the mapped input LOCAL.
// Called by checkLaterLanding() and checkNearbySourceExit() for the typed variants.
// The loop adds consecutive directed arcs. A mask alone cannot specify their order.

void checkLaterLanding(bool direct, bool relocate, bool typed = false)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{5, 5}, target{8, 8}, relay{8, 9}, stable{9, 9}, old{9, 8};
    constexpr std::array<Coord, 17> corridor{{
        {7, 8}, {6, 8}, {5, 8}, {4, 8}, {3, 8}, {2, 8}, {1, 8}, {0, 8},
        {0, 7}, {1, 7}, {2, 7}, {3, 7}, {4, 7}, {5, 7}, {6, 7}, {7, 7}, {8, 7}}};
    constexpr int later_anchor = 33;
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &healthy = mesh.cell(stable, "healthy", {{"I0", false}});
    auto &load = mesh.cell(relocate ? old : target, "load", {{"I0", false}}, relocate);
    driver.outline.fixed = healthy.outline.fixed = true;
    load.outline.fixed = !relocate;
    if (relocate)
        mesh.packable(target);
    auto &net = mesh.net(driver, "O", healthy, "I0", "signal");
    mesh.net(driver, "O", load, "I0", "signal");
    const auto retained = mesh.task(net, driver, healthy);
    auto pending = mesh.task(net, driver, load);
    pending.fanout = true;

    Route trunk{mesh.pin(source, output_local, true),
                mesh.jump(source, target, output_local, anchor_node, 0, true),
                mesh.jump(target, relay, anchor_node),
                mesh.jump(relay, target, anchor_node, later_anchor),
                mesh.jump(target, stable, later_anchor)};
    mesh.ground(trunk, stable, anchor_node);
    Route expected(trunk.begin(), trunk.begin() + (direct ? 4 : 3));
    constexpr int nearby_anchor = 34;
    if (!direct)
        expected.push_back(mesh.jump(relay, target, anchor_node, nearby_anchor, 1));
    if (typed)
        addTypedLanding(mesh, expected, target, later_anchor);
    else
        mesh.ground(expected, target, direct ? later_anchor : nearby_anchor);

    mesh.jump(target, corridor.front(), anchor_node, anchor_node, 0);
    mesh.jump(target, corridor.front(), anchor_node, later_anchor, 1);
    for (size_t i = 0; i + 1 < corridor.size(); ++i)
        for (int arrival : {anchor_node, later_anchor})
        {
            mesh.jump(corridor[i], corridor[i + 1], arrival, anchor_node, 0);
            mesh.jump(corridor[i], corridor[i + 1], arrival, later_anchor, 1);
        }
    mesh.finalize();
    mesh.store(retained, trunk);

    mesh.router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool complete = relocate
        ? mesh.router.moveSinkAndReconnect(pending, nullptr, &pending, &reason)
        : pnr::route_detail::traceMovingConnection(mesh.router, pending);
    require(complete, "the retained tree already reaches the input's Landing entry: " + reason);
    require(load.coord == target, "Moving selected a different destination placement");
    const auto expanded = work(Engine::moving_destination) - before;
    const auto expansion_limit = (direct ? 8 : 32) * (relocate ? 2 : 1);
    require(expanded <= expansion_limit,
            "the reachable Landing entry took " + std::to_string(expanded) + " forward expansions");
    expectPath(mesh.route(pending), expected);
    expectPath(mesh.route(retained), trunk);
    if (typed)
        for (int joint : landing_joints)
            require(mesh.tile(target).cb.joint_busy.nodes.testBit(joint),
                    "the new Fanout branch must lease every typed Landing JOINT");
    mesh.audit();
}
// Ground a Fanout at a later retained anchor before tracing the earlier anchor's disconnected corridor.
// Called by case714() for placed and relocated sinks with compact or typed Landing.

void checkNearbySourceExit(bool typed)
{
    Mesh mesh;
    const Coord source{4, 4}, target{8, 4};
    constexpr std::array<Coord, 17> corridor{{
        {5, 4}, {6, 4}, {7, 4}, {7, 5}, {6, 5}, {5, 5}, {4, 5}, {3, 5},
        {2, 5}, {1, 5}, {0, 5}, {0, 6}, {1, 6}, {2, 6}, {3, 6}, {4, 6}, {5, 6}}};
    constexpr int alternate_anchor = 33;
    auto task = connection(mesh, source, target);
    task.from->outline.fixed = task.to->outline.fixed = true;
    Route expected;
    if (typed)
    {
        expected.push_back(mesh.jump(source, target, output_local, anchor_node, 0, true));
        addTypedLanding(mesh, expected, target, anchor_node);
    }
    else
        expected = mesh.line({source, target});
    mesh.jump(source, corridor.front(), output_local, anchor_node, 0, true);
    mesh.jump(source, corridor.front(), output_local, alternate_anchor, 1, true);
    for (size_t i = 0; i + 1 < corridor.size(); ++i)
        for (int arrival : {anchor_node, alternate_anchor})
        {
            mesh.jump(corridor[i], corridor[i + 1], arrival, anchor_node, 0);
            mesh.jump(corridor[i], corridor[i + 1], arrival, alternate_anchor, 1);
        }
    mesh.finalize();

    mesh.router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    require(pnr::route_detail::traceMovingConnection(mesh.router, task),
            "the mapped source has a Takeoff that grounds in one physical hop");
    const auto expanded = work(Engine::moving_destination) - before;
    require(expanded <= 8, "the source's nearby exit took " +
                          std::to_string(expanded) + " forward expansions");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Check physical exits of a mapped driver before following a disconnected corridor.
// Called by case714() for compact and typed Landing from Moving's Generic source-exit fallback.

} // namespace

void case714()
{
    checkLaterLanding(true, false);
    checkLaterLanding(false, false);
    checkLaterLanding(true, true);
    checkLaterLanding(false, true);
    checkLaterLanding(true, false, true);
    checkNearbySourceExit(false);
    checkNearbySourceExit(true);
}
// Prefer direct or one-hop Landing ahead of a disconnected retained branch.
// Called by runRoutingEngineRegression() for 7.14_moving_checks_later_landing_before_detour.

} // namespace routing_engines
