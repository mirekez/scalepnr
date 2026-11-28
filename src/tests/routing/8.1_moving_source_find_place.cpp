#include "Mesh.h"

namespace routing_engines
{

// Find and route a new driver placement reached by the backward fast trace.
// Used by 8.1_moving_source_find_place.
void case81()
{
    Mesh m;
    const Coord old{0, 4}, selected{2, 4}, transit{6, 4}, sink{9, 4};
    auto &driver = m.cell(old, "driver", {{"O", true}}, true);
    auto &load = m.cell(sink, "sink", {{"I0", false}});
    auto &net = m.net(driver, "O", load, "I0", "source_move");
    auto task = m.task(net, driver, load);
    m.packable(selected);
    m.packable(transit);
    const auto proposed = m.line({selected, {4, 5}, transit, sink});
    m.finalize();
    const auto before = work(Engine::moving_source);
    std::string reason;
    const bool completed = m.router.moveUnfinishedSource(task, nullptr, &reason);
    require(completed, reason);
    require(driver.coord == selected && load.coord == sink && work(Engine::moving_source) > before,
            "Source Moving accepted a transit Tile without output Takeoff");
    expectPath(m.route(task), proposed);
    m.audit();
}

} // namespace routing_engines
