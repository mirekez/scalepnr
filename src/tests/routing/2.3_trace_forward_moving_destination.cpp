#include "ElapsedClock.h"
#include "Mesh.h"
#include "TraceRouteForward.h"

#include <sstream>

namespace routing_engines
{

// Reach an alternate mapped Grounding Tile through a terminal-only jump.
// Used by case23() for a fixed sink with multiple mapped Crossbars.
static void checkMarkedJumpToAlternateGrounding()
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{1, 4}, preferred{7, 4}, alternate{6, 6};
    constexpr int arrival = 43;
    Route expected{mesh.jump(source, alternate, output_local, arrival, 0, true)};
    mesh.ground(expected, alternate, arrival);
    mesh.finalize();
    auto &driver = mesh.tile(source);
    driver.cb.src_deadend.nodes.setBit(expected.front().jump);

    Tile *mapped[] = {&mesh.tile(preferred), &mesh.tile(alternate)};
    pnr::RouteEndpoints docking{[&](Tile &tile, int dst, bool owns_dst, Route &terminal)
    {
        if (&tile != mapped[1] || dst != arrival ||
            !pnr::targetDstCanEnterPin(tile, dst, NodeMask{0, 1} << input_local, owns_dst))
            return false;
        terminal.assign(expected.end() - 2, expected.end());
        return true;
    }};
    docking.terminal_tiles = mapped;
    const auto traced = pnr::routeForwardToPlacement(
        {{&driver, output_local, CB_NODE_LOCAL}}, docking, 0, nullptr, {},
        preferred, nullptr, nullptr, {}, Engine::moving_destination);
    require(traced.success, "learned transit mark blocked Grounding on the alternate mapped Crossbar");
    expectPath(traced.fragments, expected);
    require(driver.cb.src_deadend.nodes.testBit(expected.front().jump),
            "Grounding changed the learned transit mark");
    mesh.audit();
}

// Expire the stage during forward transit and keep its active net available to deadline reporting.
// Used by case23() for the fixed-endpoint Moving trace.
// Each physical pair of lanes must be registered independently at its departure Tile.
static void checkForwardDeadline()
{
    Mesh mesh;
    const Coord source{0, 4}, sink{0, 5};
    auto task = connection(mesh, source, sink);
    for (int x = 0; x < 9; ++x)
        for (int lane : {0, 1})
            mesh.jump({x, 4}, {x + 1, 4}, x ? landing_node : output_local,
                      landing_node, lane, x == 0);
    mesh.jump(source, sink, secondary_local, 44, 2, true);
    Route grounding;
    mesh.ground(grounding, sink, 44);
    mesh.finalize();

    size_t arrivals = 0;
    pnr::RouteEndpoints docking{[&](fpga::Tile &tile, int, bool, Route &terminal)
    {
        if (++arrivals == 1)
        {
            mesh.router.route_stage_deadline_enabled = true;
            mesh.router.route_stage_deadline = scalepnr::ElapsedClock::now();
        }
        if (tile.coord != sink)
            return false;
        terminal = grounding;
        return true;
    }};
    const std::function<bool()> stop = [&] { return mesh.router.routeStageSearchCancelled(); };
    docking.search_cancel = &stop;
    const pnr::RouteStartNodes starts{
        {&mesh.tile(source), output_local, fpga::CB_NODE_LOCAL},
        {&mesh.tile(source), secondary_local, fpga::CB_NODE_LOCAL}};
    pnr::route_detail::TaskCongestionDiagnostic active(mesh.router, task, "fixed input trace");
    const auto result = pnr::routeForwardToPlacement(starts, docking, 4096, nullptr, {}, sink,
        nullptr, nullptr, {}, Engine::moving_destination, 200, true);
    require(mesh.router.route_stage_deadline_expired && result.cancelled && !result.success,
            "the stage deadline was missed inside forward transit");
    require(result.anchor == 0 && result.expanded < 512 && result.fragments.empty(),
            "cancellation continued into another source or left a partial path");
    std::ostringstream history;
    mesh.router.dumpFailureDecisions(history);
    const auto report = history.str();
    require(report.find("DEADLINE_TASK") != std::string::npos &&
                report.find("operation='fixed input trace'") != std::string::npos &&
                report.find("process_cpu_ms=") != std::string::npos,
            "failure history lost the active connection and CPU time at cancellation");
    mesh.audit();
}

// Try the best angle first, then resume the parent branch after an exhausted candidate.
// Used by 2.3_trace_forward_moving_destination.
void case23()
{
    checkMarkedJumpToAlternateGrounding();
    checkForwardDeadline();
    Mesh m;
    const Coord branch{3, 3}, rejected{6, 3}, detour{5, 5}, selected{7, 5}, old{9, 3};
    auto trunk = connection(m, {0, 3}, {3, 6});
    const auto trunk_path = m.line({{0, 3}, branch, {3, 6}});
    m.store(trunk, trunk_path);
    auto &sink = m.cell(old, "moving_fanout", {{"I0", false}}, true);
    m.net(*trunk.from, "O", sink, "I0", "request");
    m.packable(selected);

    constexpr int selected_dst = 37;
    const auto preferred = m.jump(branch, rejected, landing_node);
    const int occupied_exit = m.tile(rejected).cb.src_busy.nodes.firstSetBit();
    require(occupied_exit >= 0, "the rejected Crossbar needs an occupied exit");
    m.arc(rejected, fpga::CB_NODE_DST, landing_node, fpga::CB_NODE_SRC, occupied_exit);
    Route proposed{m.jump(branch, detour, landing_node),
                   m.jump(detour, selected, landing_node, selected_dst)};
    m.ground(proposed, selected, selected_dst);
    require(preferred.jump > proposed.front().jump,
            "numeric SRC order must differ from the angle order");
    m.finalize();

    std::vector<Coord> arrivals;
    const pnr::RouteEndpoints placement{[&](fpga::Tile &tile, int dst, bool reuse_dst, Route &terminal)
    {
        arrivals.push_back(tile.coord);
        if (tile.coord != selected)
            return false;

        const NodeMask pins = tile.getPinNodes(sink.cell_ref->type, "I0", sink.pos);
        if (!pnr::targetDstCanEnterPin(tile, dst, pins, reuse_dst))
            return false;

        terminal.assign(proposed.end() - 2, proposed.end());
        return true;
    }};
    const auto before = work(Engine::moving_destination);
    std::ostringstream decisions;
    const auto trace = pnr::routeForwardToPlacement(
        {{&m.tile(branch), landing_node, fpga::CB_NODE_DST}}, placement,
        0, &decisions, {}, old, nullptr, nullptr, {}, Engine::moving_destination);
    require(trace.success && trace.anchor == 0,
            "Moving destination trace did not complete from its retained anchor\n" + decisions.str());
    require(arrivals == std::vector<Coord>{branch, rejected, detour, selected},
            "Moving destination trace did not resume the parent cursor after its first exit failed\n" +
                decisions.str());
    require(work(Engine::moving_destination) - before == 4,
            "Moving destination counter did not record all four reached Crossbars");
    expectPath(trace.fragments, proposed);
    expectPath(m.route(trunk), trunk_path);
    m.audit();
}

} // namespace routing_engines
