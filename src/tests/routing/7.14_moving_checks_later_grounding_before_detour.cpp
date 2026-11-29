#include "Mesh.h"
#include "RouteDesign.h"

#include <array>

namespace routing_engines
{
namespace
{

// Ground a Fanout at a later retained landing before expanding an earlier landing's disconnected corridor.
// Called by case714() for placed and relocated sinks with Grounding in the same Crossbar or one hop away.
// Each corridor hop needs two distinct physical successors to expose repeated forward exploration.
void checkLaterGrounding(bool direct, bool relocate)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{5, 5}, target{8, 8}, relay{8, 9}, stable{9, 9}, old{9, 8};
    constexpr std::array<Coord, 17> corridor{{
        {7, 8}, {6, 8}, {5, 8}, {4, 8}, {3, 8}, {2, 8}, {1, 8}, {0, 8},
        {0, 7}, {1, 7}, {2, 7}, {3, 7}, {4, 7}, {5, 7}, {6, 7}, {7, 7}, {8, 7}}};
    constexpr int later_landing = 33;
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
                mesh.jump(source, target, output_local, landing_node, 0, true),
                mesh.jump(target, relay, landing_node),
                mesh.jump(relay, target, landing_node, later_landing),
                mesh.jump(target, stable, later_landing)};
    mesh.ground(trunk, stable, landing_node);
    Route expected(trunk.begin(), trunk.begin() + (direct ? 4 : 3));
    constexpr int nearby_landing = 34;
    if (!direct)
        expected.push_back(mesh.jump(relay, target, landing_node, nearby_landing, 1));
    mesh.ground(expected, target, direct ? later_landing : nearby_landing);

    mesh.jump(target, corridor.front(), landing_node, landing_node, 0);
    mesh.jump(target, corridor.front(), landing_node, later_landing, 1);
    for (size_t i = 0; i + 1 < corridor.size(); ++i)
        for (int arrival : {landing_node, later_landing})
        {
            mesh.jump(corridor[i], corridor[i + 1], arrival, landing_node, 0);
            mesh.jump(corridor[i], corridor[i + 1], arrival, later_landing, 1);
        }
    mesh.finalize();
    mesh.store(retained, trunk);

    mesh.router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool complete = relocate
        ? mesh.router.moveUnfinishedCell(pending, nullptr, &pending, &reason)
        : pnr::route_detail::traceMovingConnection(mesh.router, pending);
    require(complete, "the retained tree already reaches the input's Grounding entry: " + reason);
    require(load.coord == target, "Moving selected a different destination placement");
    const auto expanded = work(Engine::moving_destination) - before;
    require(expanded <= (direct ? 8 : 32),
            "the reachable Grounding entry took " + std::to_string(expanded) + " forward expansions");
    expectPath(mesh.route(pending), expected);
    expectPath(mesh.route(retained), trunk);
    mesh.audit();
}

} // namespace

// Prefer direct or one-hop Grounding ahead of a disconnected retained branch.
// Called by runRoutingEngineRegression() for 7.14_moving_checks_later_grounding_before_detour.
void case714()
{
    checkLaterGrounding(true, false);
    checkLaterGrounding(false, false);
    checkLaterGrounding(true, true);
    checkLaterGrounding(false, true);
}

} // namespace routing_engines
