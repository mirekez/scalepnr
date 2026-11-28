#include "Mesh.h"

namespace routing_engines
{

// Hand an angle-guided arrival to bounded Grounding at the five-Tile boundary.
// Used by 2.4_trace_forward_docking_5x5.
void case24()
{
    Mesh m;
    auto task = connection(m, {0, 5}, {9, 5});
    const auto proposed = m.line({{0, 5}, {2, 5}, {4, 5}, {6, 6}, {8, 6}, {9, 5}});
    m.finalize();
    const auto fast_before = work(Engine::trace_forward);
    const auto docking_before = work(Engine::docking_backward);
    require(m.router.routeNetTask(task), "forward trace did not hand a landing to Grounding");
    expectPath(m.route(task), proposed);
    require(work(Engine::trace_forward) - fast_before == 3 &&
                work(Engine::docking_backward) > docking_before,
            "the forward trace did not stop at the first in-range landing");
    m.audit();
}

} // namespace routing_engines
