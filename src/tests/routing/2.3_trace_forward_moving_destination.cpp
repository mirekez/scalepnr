#include "Mesh.h"
#include "TraceRouteForward.h"

#include <sstream>

namespace routing_engines
{

// Try the best angle first, then resume the parent branch after an exhausted candidate.
// Used by 2.3_trace_forward_moving_destination.
void case23()
{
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
    const int occupied_exit = m.tile(rejected).cb.src_busy.jump.firstSetBit();
    require(occupied_exit >= 0, "the rejected Crossbar needs an occupied exit");
    m.arc(rejected, fpga::CB_NODE_DST, landing_node, fpga::CB_NODE_SRC, occupied_exit);
    Route proposed{m.jump(branch, detour, landing_node),
                   m.jump(detour, selected, landing_node, selected_dst)};
    m.ground(proposed, selected, selected_dst);
    require(preferred.jump > proposed.front().jump,
            "numeric SRC order must differ from the angle order");
    m.finalize();

    std::vector<Coord> arrivals;
    const pnr::Docking placement{[&](fpga::Tile &tile, int dst, bool reuse_dst, Route &terminal)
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
