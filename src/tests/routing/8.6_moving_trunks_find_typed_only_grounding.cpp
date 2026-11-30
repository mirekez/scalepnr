#include "Mesh.h"

namespace routing_engines
{
namespace
{

// Route a fixed input whose only terminal uses more JOINTs than a compact entry.
// Called by case86() for connected and disconnected Grounding.
void checkTypedOnlyGrounding(bool connected)
{
    using namespace fpga;
    Mesh mesh;
    const Coord source{4, 3}, target{5, 4};
    auto &driver = mesh.cell(source, "driver", {{"O", true}});
    auto &sink = mesh.cell(target, "sink", {{"I0", false}});
    driver.outline.fixed = sink.outline.fixed = true;
    auto &net = mesh.net(driver, "O", sink, "I0", "data");
    auto task = mesh.task(net, driver, sink);

    constexpr int entry = 32, disconnected_entry = 33;
    constexpr int first_joint = 15, middle_joint = 16, last_joint = 17;
    const auto arrival = mesh.jump(source, target, output_local, entry, 0, true);
    mesh.arc(target, CB_NODE_DST, connected ? entry : disconnected_entry,
             CB_NODE_JOINT, first_joint);
    mesh.arc(target, CB_NODE_JOINT, first_joint, CB_NODE_JOINT, middle_joint);
    mesh.arc(target, CB_NODE_JOINT, middle_joint, CB_NODE_JOINT, last_joint);
    mesh.arc(target, CB_NODE_JOINT, last_joint, CB_NODE_JOINT, first_joint);
    mesh.arc(target, CB_NODE_JOINT, last_joint, CB_NODE_LOCAL, input_local);
    mesh.finalize();

    std::string failure;
    const auto before = work(Engine::moving_trunk);
    const bool complete = mesh.router.moveUnfinishedTrunk(task, nullptr, &failure);
    if (connected)
    {
        require(complete, "Moving Trunks rejected a mapped typed Grounding: " + failure);
        expectPath(mesh.route(task), {arrival, mesh.pin(target, input_local, false)});
        const auto &busy = mesh.tile(target).cb.joint_busy.nodes;
        require(busy.testBit(first_joint) && busy.testBit(middle_joint) &&
                    busy.testBit(last_joint),
                "the route did not own all three terminal JOINTs");
    }
    else
    {
        require(!complete && work(Engine::moving_trunk) == before,
                "a typed chain with no physical arrival started a trunk trace");
    }
    mesh.audit();
}

} // namespace

// Verify that endpoint selection preserves longer physical Grounding paths.
// Called by runRoutingEngineRegression() for 8.6_moving_trunks_find_typed_only_grounding.
void case86()
{
    checkTypedOnlyGrounding(false);
    checkTypedOnlyGrounding(true);
}

} // namespace routing_engines
