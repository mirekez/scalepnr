#include "Mesh.h"

namespace routing_engines
{
namespace
{

// Complete a retained trace and branch a new Fanout from its connected DST.
// Used by case22() for the successful trace and Fanout.
void checkConnectedBranch()
{
    Mesh m;
    const Coord source{0, 5}, branch{3, 5}, first_sink{8, 5}, second_sink{9, 7};
    auto task = connection(m, source, first_sink);
    const auto proposed = m.line({source, branch, {6, 5}, first_sink});
    Route retained{proposed[0], proposed[1]};
    m.store(task, std::move(retained));
    auto &load = m.cell(second_sink, "fanout_sink", {{"I0", false}});
    m.net(*task.from, "O", load, "I0", "request");
    auto fanout = m.task(*task.net, *task.from, load);
    fanout.fanout = true;
    Route expected{proposed[0], proposed[1], m.jump(branch, {6, 7}, landing_node),
                   m.jump({6, 7}, second_sink, landing_node)};
    m.ground(expected, second_sink, landing_node);
    m.finalize();

    require(m.router.routeNetTask(task), "retained continuation did not finish");
    expectPath(m.route(task), proposed);
    m.router.fanout_stage = true;
    require(m.router.routeFanoutTask(fanout), "Fanout did not use a connected branch");
    expectPath(m.route(fanout), expected);
    expectPath(m.route(task), proposed);
    m.audit();
}

// Check that an exhausted fast trace outside Grounding range returns failure.
// Used by case22() for Basic and Fanouts on a two-LOCAL relay.
void checkExhaustedTrace(bool fanout)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{0, 4}, relay{2, 4}, near_sink{6, 4}, sink{9, 4};
    auto task = connection(mesh, source, sink);
    const auto path = mesh.line({source, relay, near_sink, sink});
    mesh.tile(relay).cb_type->dst_src[landing_node].jump.clearBit(path[2].jump);
    mesh.arc(relay, CB_NODE_DST, landing_node, CB_NODE_LOCAL, 306);
    mesh.arc(relay, CB_NODE_LOCAL, 306, CB_NODE_LOCAL, 307);
    mesh.arc(relay, CB_NODE_LOCAL, 307, CB_NODE_SRC, path[2].jump);
    if (fanout)
    {
        const Coord trunk_sink{2, 3};
        auto &load = mesh.cell(trunk_sink, "trunk_sink", {{"I0", false}});
        auto &net = mesh.net(*task.from, "O", load, "I0", "request");
        mesh.store(mesh.task(net, *task.from, load),
                   mesh.line({source, relay, trunk_sink}));
        mesh.router.fanout_stage = task.fanout = true;
    }

    mesh.finalize();
    const auto trace_before = work(Engine::trace_forward);
    const auto docking_before = work(Engine::docking_backward);
    const auto repair_before = work(Engine::repair_fast) + work(Engine::repair_full);
    const bool routed = fanout ? mesh.router.routeFanoutTask(task)
                               : mesh.router.routeNetTask(task);
    require(work(Engine::trace_forward) > trace_before &&
                !routed && !mesh.router.routeTaskIsComplete(task),
            "ordinary trace crossed the two-LOCAL relay outside Grounding range");
    require(work(Engine::docking_backward) == docking_before &&
                work(Engine::repair_fast) + work(Engine::repair_full) == repair_before,
            "exhausted fast trace started another search");
    mesh.audit();
}

} // namespace

// Exercise successful forward routing and stage failure on a remote blocked relay.
// Used by runRoutingEngineRegression() for 2.2_trace_forward.
void case22()
{
    checkConnectedBranch();
    checkExhaustedTrace(false);
    checkExhaustedTrace(true);
}

} // namespace routing_engines
