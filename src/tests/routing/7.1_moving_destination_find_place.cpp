#include "Mesh.h"
#include "TraceRouteForward.h"

namespace routing_engines
{

// Trace from one selected Fanout branch through an ungroundable Tile to a new sink site.
// Used by 7.1_moving_destination_find_place.
void case71()
{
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
    const pnr::Docking placement{[&](fpga::Tile &tile, int dst, bool reuse_dst, Route &terminal)
    {
        constexpr int pos = 3;
        if (tile.coord == old || tile.tile_type->elements.empty() ||
            tile.tryAddAt(&sink, pos) != pos)
            return false;

        packed.push_back(tile.coord);
        const int pin = tile.getPinNodes(sink.cell_ref->type, "I0", pos).firstSetBit();
        const auto path = pnr::localSearch(*tile.cb_type, pnr::LocalSearchDirection::input,
                                          pin, dst, tile.cb.joint_busy.jump);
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

} // namespace routing_engines
