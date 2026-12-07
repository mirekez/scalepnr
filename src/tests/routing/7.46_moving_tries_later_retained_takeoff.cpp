#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case746()
{
    using namespace fpga;
    using namespace pnr::route_detail;
    Mesh mesh(30, 12);
    constexpr Coord driver{1, 3}, fork{4, 3}, sibling{4, 2}, sink{24, 9};
    constexpr Coord first_relay{4, 4}, second_relay{10, 5}, third_relay{16, 6},
        last_relay{22, 7};
    constexpr int decoy_a = 90, decoy_b = 91;
    auto request = connection(mesh, driver, sink);
    request.fanout = true;
    auto &other = mesh.cell(sibling, "sibling", {{"I0", false}});
    mesh.net(*request.from, "O", other, "I0", "request");
    const auto trunk_task = mesh.task(*request.net, *request.from, other);
    const auto trunk = mesh.line({driver, fork, sibling});
    Route expected{trunk[0], trunk[1], mesh.jump(fork, first_relay, landing_node),
                   mesh.jump(first_relay, second_relay, landing_node),
                   mesh.jump(second_relay, third_relay, landing_node),
                   mesh.jump(third_relay, last_relay, landing_node),
                   mesh.jump(last_relay, sink, landing_node)};
    mesh.ground(expected, sink, landing_node);

    constexpr std::array corridor{
        Coord{5, 3}, Coord{6, 3}, Coord{7, 3}, Coord{8, 3}, Coord{9, 3},
        Coord{10, 3}, Coord{11, 3}, Coord{12, 3}, Coord{13, 3}, Coord{14, 3},
        Coord{15, 3}, Coord{16, 3}, Coord{17, 3}, Coord{18, 3}, Coord{19, 3},
        Coord{20, 3}, Coord{21, 3}, Coord{22, 3}, Coord{23, 3}, Coord{24, 3},
    };
    mesh.jump(fork, corridor.front(), landing_node, decoy_a);
    for (size_t i = 1; i < corridor.size(); ++i)
        for (int entry : {decoy_a, decoy_b})
        {
            mesh.jump(corridor[i - 1], corridor[i], entry, decoy_a);
            mesh.jump(corridor[i - 1], corridor[i], entry, decoy_b, 1);
        }
    mesh.arc(corridor.back(), CB_NODE_DST, decoy_a, CB_NODE_LOCAL, 181);
    mesh.arc(corridor.back(), CB_NODE_DST, decoy_b, CB_NODE_LOCAL, 182);
    mesh.finalize();
    mesh.store(trunk_task, trunk);

    auto &router = mesh.router;
    router.moving_stage = true;
    router.route_progress_stage = MOVING_DESTINATIONS_STAGE_INDEX;
    const auto before = work(Engine::moving_destination);
    require(traceMovingConnection(router, request, true, MovingForwardProbe::before_endpoint_relocation),
            "the first retained Takeoff used all work for the placed Fanout");
    require(work(Engine::moving_destination) - before <= full_search_states_per_hop + 40,
            "Moving destinations exhausted the corridor before trying the later retained exit");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(trunk_task), trunk);
    mesh.audit();
}
// Route a Fanout by trying the next exit from a retained DST after a large dead branch.
// Called by runRoutingEngineRegression() for 7.46_moving_tries_later_retained_takeoff.

} // namespace routing_engines
