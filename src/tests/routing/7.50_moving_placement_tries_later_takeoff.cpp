#include "Mesh.h"

#include <array>

namespace routing_engines
{
namespace
{

void checkOpenPlacement()
{
    using namespace fpga;
    Mesh mesh(30, 12);
    constexpr Coord source{4, 3}, old_sink{24, 9}, selected{7, 7};
    constexpr int decoy_a = 90, decoy_b = 91;
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old_sink, "sink", {{"I0", false}}, true);
    driver.outline.fixed = true;
    mesh.packable(selected);
    mesh.packable({5, 3});
    auto &net = mesh.net(driver, "O", sink, "I0", "placement_trigger");
    auto task = mesh.task(net, driver, sink);
    const auto expected = mesh.line({source, {4, 4}, selected});

    constexpr Coord corridor_end{24, 3};
    mesh.jump(source, {5, 3}, output_local, decoy_a, 0, true);
    mesh.jump(source, {5, 3}, output_local, decoy_b, 1, true);
    for (int x = 5; x < corridor_end.x; ++x)
        for (int entry : {decoy_a, decoy_b})
        {
            mesh.jump({x, 3}, {x + 1, 3}, entry, decoy_a);
            mesh.jump({x, 3}, {x + 1, 3}, entry, decoy_b, 1);
        }
    mesh.arc(corridor_end, CB_NODE_DST, decoy_a, CB_NODE_LOCAL, 181);
    mesh.arc(corridor_end, CB_NODE_DST, decoy_b, CB_NODE_LOCAL, 182);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(complete, reason);
    require(work(Engine::moving_destination) - before <= pnr::route_detail::full_search_states_per_hop + 40,
            "the placement scan spent more than one landing's allowance before trying the usable Takeoff");
    require(driver.coord == source && sink.coord == selected && router.routeTaskIsComplete(task),
            "the placement scan missed the sink reached by the later Takeoff");
    const auto scan = std::ranges::find_if(router.failure_decisions, [](const auto &decision)
    {
        return decision.contains("SCAN phase=source_exit") && decision.contains("success=true");
    });
    // Read the packing work of the successful open placement scan.
    // Called for each recorded decision by find_if().
    require(scan != router.failure_decisions.end() && scan->contains("packing_previews=1 "),
            scan == router.failure_decisions.end() ? "no successful source scan" : *scan);
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Try a later Takeoff after the first open-placement landing enters an unplaceable corridor.
// Called by case750() before the fixed sink control.
// Two distinct lanes at each hop exercise many routes across the same sequence of Tiles.


void checkFixedPlacement()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 2}, old_sink{1, 9}, selected{4, 2};
    constexpr int decoy_dst = 90;
    auto &driver = mesh.cell(source, "fixed_driver", {{"O", true}});
    auto &sink = mesh.cell(old_sink, "fixed_sink_retrace", {{"I0", false}}, true);
    driver.outline.fixed = true;
    mesh.packable(selected);
    auto &net = mesh.net(driver, "O", sink, "I0", "fixed_placement_trigger");
    auto task = mesh.task(net, driver, sink);
    const auto expected = mesh.line({source, {1, 3}, {1, 4}, {1, 5}, {2, 5},
        {3, 5}, {4, 5}, {4, 4}, {4, 3}, selected});

    constexpr std::array corridor{Coord{2, 2}, Coord{3, 2}, Coord{4, 1},
        Coord{5, 1}, Coord{6, 1}, Coord{7, 1}, Coord{8, 1}, Coord{9, 1}};
    mesh.jump(source, corridor.front(), output_local, decoy_dst, 0, true);
    for (size_t index = 0; index + 1 < corridor.size(); ++index)
        for (int input = 0; input < 4; ++input)
            for (int lane = 0; lane < 4; ++lane)
                mesh.jump(corridor[index], corridor[index + 1], decoy_dst + input,
                    decoy_dst + lane, lane);
    for (int lane = 0; lane < 4; ++lane)
        mesh.arc(corridor.back(), CB_NODE_DST, decoy_dst + lane, CB_NODE_LOCAL, 181 + lane);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    const auto expanded = work(Engine::moving_destination) - before;
    require(complete, reason);
    constexpr auto landing_allowance = pnr::route_detail::full_search_states_per_hop;
    require(expanded <= landing_allowance + landing_allowance / 4,
            "fixed sink retrace exhausted the allowance before trying another landing");
    require(driver.coord == source && sink.coord == selected && router.routeTaskIsComplete(task),
            "fixed sink retrace missed the selected placement");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Keep the fixed sink retrace free to try its later Takeoff.
// Called by case750() after the open placement control.
// Each decoy Tile has four distinct physical lanes before an unrelated LOCAL.

void checkExhaustedLandingDoesNotDeepen()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 1}, old_sink{5, 1}, selected{1, 3};
    constexpr int alternate_output = 11, decoy_dst = 90, lanes = 6;
    auto &driver = mesh.cell(source, "aliased_driver", {{"O", true}});
    auto &sink = mesh.cell(old_sink, "aliased_sink", {{"I0", false}}, true);
    driver.outline.fixed = true;
    auto &source_tile = mesh.tile(source);
    source_tile.tile_type->pin_map.output_nodes[
        source_tile.getNodeNum("LUT6", "O", 3)].setBit(alternate_output);
    mesh.packable(selected);
    auto &net = mesh.net(driver, "O", sink, "I0", "two_takeoff_locals");
    auto task = mesh.task(net, driver, sink);
    const auto expected = mesh.line({source, {1, 2}, selected}, alternate_output);

    mesh.jump(source, {2, 1}, output_local, decoy_dst, 0, true);
    for (int x = 2; x < 9; ++x)
        for (int entry = 0; entry < lanes; ++entry)
            for (int lane = 0; lane < lanes; ++lane)
                mesh.jump({x, 1}, {x + 1, 1}, decoy_dst + entry, decoy_dst + lane, lane);
    for (int lane = 0; lane < lanes; ++lane)
        mesh.arc({9, 1}, CB_NODE_DST, decoy_dst + lane, CB_NODE_LOCAL, 181 + lane);
    mesh.finalize();

    auto &router = mesh.router;
    router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool complete = router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    const auto expanded = work(Engine::moving_destination) - before;
    require(complete, reason);
    constexpr auto allowance = pnr::route_detail::full_search_states_per_hop;
    require(expanded >= allowance && expanded < 2 * allowance,
            "the spent Takeoff landing reopened at a deeper pass before the second output LOCAL");
    require(driver.coord == source && sink.coord == selected && router.routeTaskIsComplete(task),
            "the second output LOCAL did not reach the packable sink");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Advance to a second output LOCAL after the first one's only landing spends its allowance.
// Called by case750() after the fixed sink retrace control.
// Six distinct JUMP lanes reach the first depth boundary before spending the landing's allowance.

} // namespace

void case750()
{
    checkOpenPlacement();
    checkFixedPlacement();
    checkExhaustedLandingDoesNotDeepen();
}
// Bound the work spent on a first landing during open placement and fixed sink routing.
// Called by runRoutingEngineRegression() for 7.50_moving_placement_tries_later_takeoff.

} // namespace routing_engines
