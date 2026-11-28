#include "Mesh.h"

namespace routing_engines
{

// Route the exact reached SRC from the new driver's mapped output LOCAL.
// Used by 1.3_trace_backward_moving_source.
void case13()
{
    Mesh m;
    const Coord old{0, 5}, moved{3, 5}, sink{9, 5};
    auto &driver = m.cell(old, "driver", {{"O", true}}, true);
    auto &load = m.cell(sink, "sink", {{"I0", false}});
    auto &net = m.net(driver, "O", load, "I0", "moved_driver");
    auto task = m.task(net, driver, load);
    m.packable(moved);
    Route proposed{m.pin(moved, output_local, true),
                   m.jump(moved, {6, 5}, output_local, landing_node, 0, true, 310),
                   m.jump({6, 5}, sink, landing_node)};
    m.ground(proposed, sink, landing_node);
    m.finalize();
    std::string reason;
    const bool completed = m.router.moveUnfinishedSource(task, nullptr, &reason);
    require(completed, reason);
    require(driver.coord == moved && load.coord == sink, "Source Moving chose the wrong placement");
    expectPath(m.route(task), proposed);
    require(m.route(task)[1].joint == 310, "driver did not use the proposed output JOINT");
    m.audit();
}

} // namespace routing_engines
