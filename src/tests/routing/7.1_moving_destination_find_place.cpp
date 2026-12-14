#include "Mesh.h"
#include "TraceRouteForward.h"

#include <array>

namespace routing_engines
{

// Route a moved sink whose only Grounding goes through multiple typed relays.
// Used by case71() to exercise the production Moving destination probe.
static void checkFullSinkGrounding()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{3, 3}, selected{4, 3}, old{9, 3};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}}, true);
    auto &net = mesh.net(driver, "O", sink, "I0", "moving_sink");
    auto task = mesh.task(net, driver, sink);
    mesh.packable(selected);
    auto proposed = mesh.line({source, selected});
    auto &tile = mesh.tile(selected);
    tile.cb_type->dst_local[landing_node].nodes.clearBit(input_local);
    constexpr int first = 72, relay = 73, last = 74;
    mesh.arc(selected, CB_NODE_DST, landing_node, CB_NODE_JOINT, first);
    mesh.arc(selected, CB_NODE_JOINT, first, CB_NODE_LOCAL, relay);
    mesh.arc(selected, CB_NODE_LOCAL, relay, CB_NODE_JOINT, last);
    mesh.arc(selected, CB_NODE_JOINT, last, CB_NODE_LOCAL, input_local);
    mesh.finalize();
    mesh.router.moving_stage = true;
    std::string reason;
    require(mesh.router.moveSinkAndReconnect(task, nullptr, &task, &reason), reason);
    const auto &route = mesh.route(task);
    expectPath(route, proposed);
    require(sink.coord == selected && route.size() >= 7 &&
                route[route.size() - 5].to_node == first &&
                route[route.size() - 4].to_node == relay &&
                route[route.size() - 3].to_node == last &&
                route[route.size() - 2].to_node == input_local,
            "Moving destination omitted the typed sink LOCAL chain");
    mesh.audit();
}

static void checkGroundingThroughReconvergingCrossbar()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{3, 3}, rejected{4, 3}, selected{5, 3}, old{9, 3};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}}, true);
    auto &net = mesh.net(driver, "O", sink, "I0", "moving_sink");
    auto task = mesh.task(net, driver, sink);
    mesh.packable(rejected);
    mesh.packable(selected);
    const auto expected = mesh.line({source, rejected, selected});
    constexpr int other_arrival = 45;
    Route unrelated{mesh.jump({4, 4}, rejected, landing_node, other_arrival)};
    mesh.ground(unrelated, rejected, other_arrival);

    constexpr int first_joint = 72, layers = 13;
    for (int layer = 0; layer + 1 < layers; ++layer)
        for (int from : {0, 1})
            for (int to : {0, 1})
                mesh.arc(rejected, CB_NODE_JOINT, first_joint + 2 * layer + from,
                         CB_NODE_JOINT, first_joint + 2 * (layer + 1) + to);
    const int last_joint = first_joint + 2 * (layers - 1);
    for (int joint : {last_joint, last_joint + 1})
        mesh.arc(rejected, CB_NODE_JOINT, joint, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    mesh.router.moving_stage = true;
    const auto before = work(Engine::backward_join);
    std::string reason;
    require(mesh.router.moveSinkAndReconnect(task, nullptr, &task, &reason), reason);
    const auto expanded = work(Engine::backward_join) - before;
    require(expanded > 2 * layers && expanded <= 96,
            "Grounding visited " + std::to_string(expanded) + " nodes on the reconverging input");
    require(sink.coord == selected, "Moving lost the second landing after the Grounding rejection");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Check that an unreachable arrival through reconverging JOINTs leaves time for a legal landing.
// Called by case71() to exercise exact Grounding for the reached DST.
// Each JOINT layer needs separate directed arcs to both JOINTs of the next layer.

// Keep the chosen sink placement and rebuild the trigger from the fixed target direction.
// Called by case71().
static void checkPlacedSinkReroutesTrigger()
{
    Mesh mesh;
    const Coord source{1, 3}, old{1, 8}, selected{4, 3};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}}, true);
    auto &net = mesh.net(driver, "O", sink, "I0", "moving_sink_fixed_second_trace");
    auto task = mesh.task(net, driver, sink);
    mesh.packable(selected);
    const auto detour = mesh.line({source, {1, 4}, {1, 5}, {4, 5}, selected});
    auto shorter = mesh.line({source, {2, 3}, selected});
    mesh.finalize();

    mesh.router.moving_stage = true;
    std::string reason;
    require(mesh.router.moveSinkAndReconnect(task, nullptr, &task, &reason), reason);
    require(sink.coord == selected, "the fixed sink search changed the selected placement");
    expectPath(mesh.route(task), shorter);
    require(!mesh.tile(source).cb.src_busy.nodes.testBit(detour[1].jump) &&
                !mesh.tile({1, 4}).cb.dst_busy.nodes.testBit(detour[1].dst),
            "the placement trace kept its detour leased");
    mesh.audit();
}

static void checkPlacedSinkTriesOtherExitsBeforeDeepening()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{0, 4}, selected{4, 4}, old{0, 9};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}}, true);
    auto &net = mesh.net(driver, "O", sink, "I0", "moving_sink_later_exit");
    auto task = mesh.task(net, driver, sink);
    mesh.packable(selected);
    mesh.line({source, {0, 5}, {0, 6}, {0, 7}, {4, 7}, {4, 6}, {4, 5}, selected});
    const auto expected = mesh.line({source, {3, 4}, selected});

    constexpr int alternate_dst = 33;
    const Coord detour[]{{1, 4}, {2, 4}, {2, 5}, {3, 5}, {4, 5}, {5, 5},
                         {6, 5}, {7, 5}, {7, 4}, {7, 3}, {6, 3}, {5, 3}};
    mesh.jump(source, detour[0], output_local, alternate_dst, 0, true);
    for (size_t i = 1; i < std::size(detour); ++i)
        for (int entry : {alternate_dst, alternate_dst + 1})
        {
            mesh.jump(detour[i - 1], detour[i], entry, alternate_dst);
            mesh.jump(detour[i - 1], detour[i], entry, alternate_dst + 1, 1);
        }
    for (int entry : {alternate_dst, alternate_dst + 1})
        mesh.arc(detour[std::size(detour) - 1], CB_NODE_DST, entry, CB_NODE_LOCAL, 180);
    mesh.finalize();

    mesh.router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    require(mesh.router.moveSinkAndReconnect(task, nullptr, &task, &reason), reason);
    require(sink.coord == selected, "the fixed trace changed the selected sink placement");
    require(work(Engine::moving_destination) - before <= 128,
            "the fixed search explored the first exit's deep detours before trying the short route");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Check that the fixed sink trace checks other exits before exploring a long detour.
// Called by case71().
// Each Tile in the detour has distinct physical lanes that cause repeated downstream work.

static void checkPlacementTriesOtherExitsBeforeDeepening()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 4}, old{4, 4}, selected{3, 6};
    auto task = connection(mesh, source, old);
    task.from->outline.fixed = true;
    mesh.packable(selected);
    const auto expected = mesh.line({source, {1, 5}, selected});

    constexpr int alternate = 40;
    constexpr Coord detour[]{{2, 4}, {2, 3}, {3, 3}, {4, 3}, {5, 3}, {6, 3},
                             {6, 4}, {6, 5}, {5, 5}, {4, 5}, {4, 6}, {5, 6}};
    mesh.jump(source, detour[0], output_local, alternate, 0, true);
    for (size_t i = 1; i < std::size(detour); ++i)
        for (int arrival : {alternate, alternate + 1})
        {
            mesh.jump(detour[i - 1], detour[i], arrival, alternate);
            mesh.jump(detour[i - 1], detour[i], arrival, alternate + 1, 1);
        }
    for (int arrival : {alternate, alternate + 1})
        mesh.arc(detour[std::size(detour) - 1], CB_NODE_DST, arrival, CB_NODE_LOCAL, 180);
    mesh.finalize();

    mesh.router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    require(mesh.router.moveSinkAndReconnect(task, nullptr, &task, &reason), reason);
    require(task.to->coord == selected, "Moving skipped the placeable sink on the later exit");
    require(work(Engine::moving_destination) - before <= 128,
            "the placement search exhausted the first exit before trying the short alternative");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Find a short route to a packable sink before following the first exit's deep detours.
// Called by case71().
// Each detour Tile needs separate physical lanes to reproduce the depth-first work.

// Reach the only routable sink position, which is on the original resource Tile.
// Called by case71() to check a forward move between two physical input mappings.
static void checkMovingTriesAnotherPositionOnOriginalTile()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{2, 4}, target{4, 4};
    constexpr int other_position = 11;
    mesh.packable(target);
    auto &tile = mesh.tile(target);
    tile.tile_type->elements.push_back({.name = "logic3", .type = ELEMENT_LUT5, .bitmap_pos = 2});
    tile.tile_type->elements.push_back({.name = "extension3", .type = ELEMENT_LUT1, .bitmap_pos = 2});
    tile.tile_type->pin_map.nodes[{"LUT6", "I0", other_position}].setBit(secondary_local);
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(target, "sink", {{"I0", false}}, true);
    auto &net = mesh.net(driver, "O", sink, "I0", "moving_sink_second_position");
    auto task = mesh.task(net, driver, sink);
    const auto expected = mesh.line({source, target}, output_local, secondary_local);
    mesh.finalize();

    mesh.router.moving_stage = true;
    std::string reason;
    const bool moved = mesh.router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(moved, reason);
    require(sink.coord == target && sink.pos == other_position,
            "Moving lost the reachable position on the original resource Tile");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}

static void checkFixedSinkBoundsRetrace()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord source{1, 3}, relay{1, 4}, selected{4, 3}, old{1, 8};
    constexpr std::array decoy{Coord{2, 3}, Coord{3, 3}, Coord{3, 2}, Coord{4, 2},
                               Coord{5, 2}, Coord{5, 1}, Coord{6, 1}};
    constexpr int first_decoy_dst = 100;
    constexpr int lanes = 3;
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(old, "sink", {{"I0", false}}, true);
    auto &net = mesh.net(driver, "O", sink, "I0", "moving_sink_bounded_retrace");
    auto task = mesh.task(net, driver, sink);
    mesh.packable(selected);
    const auto expected = mesh.line({source, relay, selected});
    for (int lane = 0; lane < lanes; ++lane)
    {
        mesh.jump(source, decoy.front(), output_local, first_decoy_dst + lane, lane, true);
        for (size_t hop = 1; hop < decoy.size(); ++hop)
            for (int incoming = 0; incoming < lanes; ++incoming)
                mesh.jump(decoy[hop - 1], decoy[hop], first_decoy_dst + incoming,
                          first_decoy_dst + lane, lane);
    }

    mesh.finalize();
    mesh.router.moving_stage = true;
    const auto before = work(Engine::moving_destination);
    std::string reason;
    const bool routed = mesh.router.moveSinkAndReconnect(task, nullptr, &task, &reason);
    require(routed, reason);
    const auto expanded = work(Engine::moving_destination) - before;
    require(expanded <= 80, "fixed sink retrace explored " + std::to_string(expanded) +
            " states after finding a two-JUMP placement path");
    require(sink.coord == selected, "fixed sink retrace changed the selected placement");
    expectPath(mesh.route(task), expected);
    mesh.audit();
}
// Keep the second trace within the hop count already proved to the selected sink.
// Called by case71() with a deeper corridor ordered ahead of the useful Takeoff.
// Each disconnected corridor lane has its own physical JUMP mapping.

void case71()
{
    checkFullSinkGrounding();
    checkGroundingThroughReconvergingCrossbar();
    checkPlacedSinkReroutesTrigger();
    checkPlacedSinkTriesOtherExitsBeforeDeepening();
    checkPlacementTriesOtherExitsBeforeDeepening();
    checkFixedSinkBoundsRetrace();
    checkMovingTriesAnotherPositionOnOriginalTile();
    Mesh m;
    const Coord source{0, 3}, branch{2, 3}, trunk_sink{2, 6};
    const Coord rejected{4, 3}, selected{6, 4}, old{9, 3};
    auto trunk = connection(m, source, trunk_sink);
    const auto trunk_path = m.line({source, branch, trunk_sink});
    m.store(trunk, trunk_path);
    auto &sink = m.cell(old, "sink", {{"I0", false}}, true);
    m.net(*trunk.from, "O", sink, "I0", "request");
    m.packable(rejected);
    m.packable(selected);
    Route proposed{m.jump(branch, rejected, landing_node),
                   m.jump(rejected, selected, landing_node)};
    m.ground(proposed, selected, landing_node);
    m.finalize();
    require(m.tile(old).unassign(&sink), "could not release the old placement");

    std::vector<Coord> packed;
    const pnr::RouteEndpoints placement{[&](fpga::Tile &tile, int dst, bool reuse_dst, Route &terminal)
    {
        constexpr int pos = 3;
        if (tile.coord == old || tile.tile_type->elements.empty() ||
            tile.tryAddAt(&sink, pos) != pos)
            return false;

        packed.push_back(tile.coord);
        const int pin = tile.getPinNodes(sink.cell_ref->type, "I0", pos).firstSetBit();
        const auto path = pnr::localSearch(*tile.cb_type, pnr::LocalSearchDirection::input,
                                          pin, dst, tile.cb.joint_busy.nodes);
        if (!path || !pnr::canUseLocalInput(tile.cb, dst, pin, *path, reuse_dst))
        {
            require(tile.unassign(&sink), "rejected arrival kept the sink packed");
            return false;
        }

        Wire grounding;
        grounding.from = grounding.to = tile.coord;
        grounding.local = dst;
        grounding.joint = path->joint;
        grounding.joint2 = path->joint2;
        grounding.pos = 1;
        Wire endpoint;
        endpoint.type = Wire::WIRE_TILE_PIN;
        endpoint.from = endpoint.to = tile.coord;
        endpoint.local = pin;
        endpoint.setPinDirection(fpga::TILE_PIN_INPUT);
        terminal = {grounding, endpoint};
        return true;
    }};
    const auto before = work(Engine::moving_destination);
    const auto trace = pnr::routeForwardToPlacement(
        {{&m.tile(branch), landing_node, fpga::CB_NODE_DST}}, placement,
        0, nullptr, {}, old, nullptr, nullptr, {}, Engine::moving_destination);
    require(trace.success && trace.anchor == 0 && work(Engine::moving_destination) > before,
            "the selected Fanout branch did not reach a new placement");
    require(packed == std::vector<Coord>{rejected, selected} &&
                sink.tile.peer == &m.tile(selected),
            "the trace did not continue from the packable arrival without Grounding");
    expectPath(trace.fragments, proposed);
    expectPath(m.route(trunk), trunk_path);
    m.audit();
}
// Exercise local Grounding and continue the forward trace beyond an ungroundable placement.
// Called by runRoutingEngineRegression() for 7.1_moving_destination_find_place.

} // namespace routing_engines
