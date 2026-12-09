#include "Mesh.h"

#include <algorithm>
#include <array>

namespace routing_engines
{

void case778()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(10, 10);
    constexpr Coord driver{1, 4}, approach{5, 4}, sink{8, 4};
    constexpr int retained = 34, lane_dst = 80, lanes = 8;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &sibling = mesh.cell(sink, "sibling", {{"I1", false}});
    mesh.net(*request.from, "O", sibling, "I1", "request");
    const auto stable = mesh.task(*request.net, *request.from, sibling, "I1");
    Route trunk{mesh.pin(driver, output_local, true),
                mesh.jump(driver, sink, output_local, retained, 0, true)};
    mesh.ground(trunk, sink, retained, secondary_local);
    const auto alternative = mesh.line({driver, approach, sink});

    constexpr std::array corridor{Coord{3, 6}, Coord{4, 6}, Coord{5, 6},
        Coord{6, 6}, Coord{7, 6}, Coord{8, 6}, Coord{8, 5}};
    for (size_t step = 1; step < corridor.size(); ++step)
        for (int out = 0; out < lanes; ++out)
        {
            const auto jump = mesh.jump(corridor[step - 1], corridor[step], lane_dst, lane_dst + out, out);
            for (int in = 1; in < lanes; ++in)
                mesh.arc(corridor[step - 1], CB_NODE_DST, lane_dst + in, CB_NODE_SRC, jump.jump);
        }
    const auto decoy = mesh.jump(corridor.back(), sink, lane_dst, landing_node);
    for (int in = 1; in < lanes; ++in)
        mesh.arc(corridor.back(), CB_NODE_DST, lane_dst + in, CB_NODE_SRC, decoy.jump);
    mesh.finalize();
    mesh.store(stable, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    require(traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "the free route from the placed driver was missed");
    require(std::ranges::none_of(router.failure_decisions, [](const auto &event)
    {
        return event.contains("phase=retained_crossbar_grounding");
    }), "the deep return to the retained DST ran before the free driver proof");
    expectPath(mesh.route(request), alternative);
    expectPath(mesh.route(stable), trunk);
    mesh.audit();
}
// Route a placed Fanout before deepening a return to a retained DST on its sink Crossbar.
// Called by runRoutingEngineRegression() for 7.78_moving_tries_driver_before_deep_crossbar_return.

} // namespace routing_engines
