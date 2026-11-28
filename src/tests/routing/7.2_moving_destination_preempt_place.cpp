#include "Mesh.h"

namespace routing_engines
{

// Prove Grounding at the occupied first jump's physical landing before cutting.
// Used by 7.2_moving_destination_preempt_place.
void case72()
{
    Mesh m;
    const Coord source{3, 3}, selected{4, 3}, old{9, 3};
    auto &driver = m.cell(source, "driver", {{"O", true}});
    auto &sink = m.cell(old, "sink", {{"I0", false}}, true);
    auto &net = m.net(driver, "O", sink, "I0", "moving_sink");
    auto task = m.task(net, driver, sink);
    m.packable(selected);
    const auto proposed = m.line({source, selected});
    const auto owner = occupyJump(m, proposed[1]);
    m.finalize();
    m.router.moving_stage = true;
    m.router.route_preemption_enabled = true;
    std::string reason;
    const bool completed = m.router.moveUnfinishedCell(task, nullptr, &task, &reason);
    require(completed, reason);
    require(sink.coord == selected && m.router.route_stats.preempt_success == 1,
            "occupied Takeoff did not lead to the proposed placement");
    expectPath(m.route(task), proposed);
    expectPath(m.route(owner.task), owner.bypass);
    require(m.router.pending_route_todo.empty(), "Destination Moving deferred a Takeoff victim");
    m.audit();
}

} // namespace routing_engines
