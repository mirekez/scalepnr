#include "Mesh.h"

#include <array>

namespace routing_engines
{
namespace
{

void checkSingleAnchorExit(bool retained_branch)
{
    Mesh mesh;
    const Coord anchor{4, 4}, driver_tile{4, 5}, old{8, 4}, selected{4, 3};
    constexpr std::array<Coord, 16> corridor{{
        {5, 4}, {6, 4}, {7, 4}, {7, 5}, {6, 5}, {5, 5}, {5, 6}, {4, 6},
        {3, 6}, {2, 6}, {1, 6}, {0, 6}, {0, 7}, {1, 7}, {2, 7}, {3, 7}}};
    constexpr int alternate_anchor = 33;
    auto &driver = mesh.cell(retained_branch ? driver_tile : anchor,
                             "driver", {{"O", true}});
    auto &sink = mesh.cell(old, "movable_sink", {{"I0", false}}, true);
    driver.outline.fixed = true;
    auto &net = mesh.net(driver, "O", sink, "I0", "request");
    auto request = mesh.task(net, driver, sink);
    request.fanout = retained_branch;
    mesh.packable(selected);

    Task trunk;
    Route trunk_path;
    Route expected;
    if (retained_branch)
    {
        auto &stable = mesh.cell(anchor, "stable_sink", {{"I0", false}});
        stable.outline.fixed = true;
        mesh.net(driver, "O", stable, "I0", "request");
        trunk = mesh.task(net, driver, stable);
        trunk_path = mesh.line({driver_tile, anchor});
        expected.assign(trunk_path.begin(), trunk_path.begin() + 2);
    }
    else
    {
        expected.push_back(mesh.pin(anchor, output_local, true));
    }

    const int entry = retained_branch ? anchor_node : output_local;
    const bool takeoff = !retained_branch;
    expected.push_back(mesh.jump(anchor, selected, entry, anchor_node, 0, takeoff));
    mesh.ground(expected, selected, anchor_node);
    mesh.jump(anchor, corridor.front(), entry, anchor_node, 0, takeoff);
    mesh.jump(anchor, corridor.front(), entry, alternate_anchor, 1, takeoff);
    for (size_t i = 0; i + 1 < corridor.size(); ++i)
        for (int arrival : {anchor_node, alternate_anchor})
        {
            mesh.jump(corridor[i], corridor[i + 1], arrival, anchor_node, 0);
            mesh.jump(corridor[i], corridor[i + 1], arrival, alternate_anchor, 1);
        }
    mesh.finalize();
    if (retained_branch)
        mesh.store(trunk, trunk_path);

    mesh.router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool complete = mesh.router.moveSinkAndReconnect(request, nullptr, &request, &reason);
    require(complete, "the later free exit can Ground at a legal placement: " + reason);
    const auto expanded = work(Engine::moving_destination) - before;
    require(expanded <= 8, std::string(retained_branch ? "retained DST" : "driver LOCAL") +
                          " explored " + std::to_string(expanded) +
                          " states before its one-hop Landing");
    require(sink.coord == selected, "Moving did not use the one-hop placement");
    expectPath(mesh.route(request), expected);
    if (retained_branch)
    {
        const auto &fork = mesh.route(request).front();
        require(fork.type == fpga::Wire::WIRE_FORK && fork.to == anchor &&
                fork.to_node_type == fpga::CB_NODE_DST && fork.to_node == anchor_node,
                "Moving must branch at the existing arrival");
        expectPath(mesh.route(trunk), trunk_path);
    }
    mesh.audit();
}
// Offer a one-hop Landing after an angle-preferred disconnected corridor.
// Called by case717() for a driver LOCAL and for a retained Fanout DST.

void checkDriverDocking()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{2, 4}, first_relay{3, 4}, second_relay{4, 4}, sink{6, 4};
    constexpr int first_joint = 36, last_joint = 37;
    auto request = connection(mesh, source, sink);
    auto expected = mesh.line({source, first_relay, second_relay, sink});
    auto &takeoff = expected[1];
    mesh.tile(source).cb_type->local_src[output_local].nodes.clearBit(takeoff.jump);
    mesh.arc(source, CB_NODE_LOCAL, output_local, CB_NODE_JOINT, first_joint);
    mesh.arc(source, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, last_joint);
    mesh.arc(source, CB_NODE_JOINT, last_joint, CB_NODE_SRC, takeoff.jump);
    takeoff.joint = last_joint;
    takeoff.joint2 = first_joint;
    mesh.finalize();

    mesh.router.moving_stage = true;
    const auto before = work(Engine::backward_join);
    require(pnr::route_detail::traceMovingConnection(mesh.router, request),
            "a placed Moving driver could not Ground through its two-JOINT Takeoff");
    require(work(Engine::backward_join) > before,
            "the placed driver completed without bounded Landing");
    expectPath(mesh.route(request), expected);
    require(mesh.tile(source).cb.joint_busy.nodes.testBit(first_joint) &&
                mesh.tile(source).cb.joint_busy.nodes.testBit(last_joint),
            "the driver Takeoff omitted one of its JOINT leases");
    mesh.audit();
}
// Complete a placed connection whose driver LOCAL needs bounded full Landing.
// Called by case717().

} // namespace

void case717()
{
    checkSingleAnchorExit(false);
    checkSingleAnchorExit(true);
    checkDriverDocking();
}
// Check bounded Landing before forward detours from a single anchor.
// Called by runRoutingEngineRegression() for 7.17_moving_checks_single_anchor_exits.

} // namespace routing_engines
