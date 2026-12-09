#include "Mesh.h"

#include <array>

namespace routing_engines
{

void case867()
{
    using namespace fpga;
    Mesh mesh(20, 18);
    constexpr Coord driver{12, 10}, outside{5, 6}, turn{5, 7}, relay{5, 13};
    constexpr Coord approach{12, 9}, previous{5, 5}, sink{11, 4};
    constexpr int arrival = 70, terminal_arrival = 71, dead_end_arrival = 73, occupied_joint = 63;
    auto request = connection(mesh, driver, sink);
    Route expected{mesh.pin(driver, output_local, true),
                   mesh.jump(driver, outside, output_local, arrival, 0, true),
                   mesh.jump(outside, {5, 8}, arrival, arrival),
                   mesh.jump({5, 8}, {6, 8}, arrival, arrival),
                   mesh.jump({6, 8}, turn, arrival, arrival),
                   mesh.jump(turn, relay, arrival, arrival),
                   mesh.jump(relay, approach, arrival, arrival),
                   mesh.jump(approach, previous, arrival, arrival),
                   mesh.jump(previous, sink, arrival, terminal_arrival)};
    mesh.ground(expected, sink, terminal_arrival, input_local, occupied_joint);
    constexpr Coord owner_driver{11, 7}, owner_anchor{11, 6}, owner_sink{12, 4};
    constexpr int owner_anchor_dst = 74, owner_cut_dst = 75, owner_sink_dst = 76;
    auto owner = connection(mesh, owner_driver, owner_sink);
    Route original{mesh.pin(owner_driver, output_local, true),
                   mesh.jump(owner_driver, owner_anchor, output_local, owner_anchor_dst, 0, true),
                   mesh.jump(owner_anchor, sink, owner_anchor_dst, owner_cut_dst),
                   mesh.jump(sink, owner_sink, owner_cut_dst, owner_sink_dst, 0, false, occupied_joint)};
    mesh.ground(original, owner_sink, owner_sink_dst);
    Route bypass{original[0], original[1],
                 mesh.jump(owner_anchor, {13, 6}, owner_anchor_dst, owner_cut_dst),
                 mesh.jump({13, 6}, owner_sink, owner_cut_dst, owner_sink_dst, 1)};
    mesh.ground(bypass, owner_sink, owner_sink_dst);

    constexpr std::array corridors{
        std::array{Coord{10, 5}, Coord{10, 6}, Coord{10, 7}, Coord{10, 8}, Coord{10, 9}, Coord{10, 10}},
        std::array{Coord{12, 5}, Coord{13, 6}, Coord{13, 7}, Coord{13, 8}, Coord{13, 9}, Coord{13, 10}},
    };
    constexpr int first_dead_end = 92, lanes = 14;
    mesh.arc(sink, CB_NODE_DST, dead_end_arrival, CB_NODE_LOCAL, input_local);
    for (const auto &corridor : corridors)
    {
        const auto into_sink = mesh.jump(corridor.front(), sink, first_dead_end, dead_end_arrival);
        for (int lane = 0; lane < lanes; ++lane)
        {
            mesh.arc(corridor.front(), CB_NODE_DST, first_dead_end + lane, CB_NODE_SRC, into_sink.jump);
            for (size_t hop = 1; hop < corridor.size(); ++hop)
            {
                const auto edge = mesh.jump(corridor[hop], corridor[hop - 1], first_dead_end,
                                            first_dead_end + lane, lane);
                for (int input = 1; input < lanes; ++input)
                    mesh.arc(corridor[hop], CB_NODE_DST, first_dead_end + input, CB_NODE_SRC, edge.jump);
            }
        }
    }
    mesh.finalize();
    mesh.store(owner, original);
    mesh.router.route_preemption_enabled = true;
    const auto before = work(Engine::moving_trunk);
    std::string reason;
    const bool connected = mesh.router.routeWithDriverMoving(request, nullptr, &reason);
    require(connected, reason);
    const auto states = work(Engine::moving_trunk) - before;
    require(states < 512, "Moving spent " + std::to_string(states) + " states on the occupied Grounding fixture");
    require(request.from->coord == driver && request.to->coord == sink,
            "Moving changed a placed endpoint during the occupied Grounding proof");
    require(mesh.router.route_stats.preempt_success == 1 && mesh.router.pending_route_todo.empty(),
            "Moving must publish the single replacement while completing the requester");
    expectPath(mesh.route(request), expected);
    expectPath(mesh.route(owner), bypass);
    mesh.audit();
}
// Route a wider placed Takeoff through one occupied Grounding with a proved incumbent replacement.
// Called by runRoutingEngineRegression() for 8.67_moving_checks_wider_occupied_grounding_at_placed_driver.

}
