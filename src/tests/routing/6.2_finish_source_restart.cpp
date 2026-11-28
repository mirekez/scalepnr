#include "Mesh.h"

namespace routing_engines
{

namespace
{

// Restart at the output LOCAL when the retained prefix cannot reach its GAP.
// Used by case62() for the out-of-range restart.
void checkAngleGuidedRestart()
{
    Mesh m;
    auto task = connection(m, {0, 3}, {9, 3});
    const auto original = m.line({{0, 3}, {1, 3}, {3, 3}, {7, 3}, {9, 3}});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, {3, 3}, original[3].jump);
    m.tile({3, 3}).cb_type->dst_src[landing_node].jump.clearBit(original[3].jump);
    Route proposed{original.front(),
                   m.jump({0, 3}, {2, 5}, output_local, landing_node, 1, true),
                   m.jump({2, 5}, {5, 5}, landing_node),
                   m.jump({5, 5}, {7, 3}, landing_node)};
    proposed.insert(proposed.end(), original.end() - 3, original.end());
    m.finalize();
    const auto before = work(Engine::repair_fast);
    require(fpga::repairNetRouteGaps(*task.net, binding, {}, 512, 30, {}),
            "source restart did not replace the disconnected prefix");
    require(work(Engine::repair_fast) > before, "source restart never used angle-guided successors");
    expectPath(m.route(task), proposed);
    m.audit();
}

// Finish a source restart with full successors through a two-LOCAL relay.
// Used by case62() for the in-range restart.
void checkFullSearchRestart()
{
    using namespace fpga;
    Mesh m;
    auto task = connection(m, {3, 4}, {8, 4});
    const auto original = m.line({{3, 4}, {4, 4}, {5, 4}, {7, 4}, {8, 4}});
    const size_t binding = m.store(task, original);
    m.cut(task, binding, {5, 4}, original[3].jump);
    m.tile({4, 4}).cb_type->dst_src[landing_node].jump.clearBit(original[2].jump);
    Route proposed{original.front(),
                   m.jump({3, 4}, {5, 6}, output_local, landing_node, 1, true),
                   m.jump({5, 6}, {7, 4}, landing_node)};
    proposed.insert(proposed.end(), original.end() - 3, original.end());
    m.tile({5, 6}).cb_type->dst_src[landing_node].jump.clearBit(proposed[2].jump);
    m.arc({5, 6}, CB_NODE_DST, landing_node, CB_NODE_LOCAL, 307);
    m.arc({5, 6}, CB_NODE_LOCAL, 307, CB_NODE_LOCAL, 308);
    m.arc({5, 6}, CB_NODE_LOCAL, 308, CB_NODE_SRC, proposed[2].jump);
    m.finalize();
    const auto before = work(Engine::repair_full);
    require(fpga::completeNetRouteFromSource(*task.net, binding, {}, 512, 30, {}),
            "full source restart could not cross the longer relay");
    expectPath(m.route(task), proposed);
    require(work(Engine::repair_full) > before, "source restart skipped its full-search window");
    m.audit();
}

} // namespace

// Verify that a cut route can restart from the driver and reconnect its retained tail.
// Used by runRoutingEngineRegression() for 6.2_finish_source_restart.
void case62()
{
    checkAngleGuidedRestart();
    checkFullSearchRestart();
}

} // namespace routing_engines
