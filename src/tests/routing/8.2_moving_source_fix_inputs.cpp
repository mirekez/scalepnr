#include "Mesh.h"

namespace routing_engines
{

// Route a local constant and recursively move the driver of an ordinary input.
// Used by 8.2_moving_source_fix_inputs.
void case82()
{
    Mesh m;
    const Coord old{0, 5}, selected{3, 5}, parent{9, 5};
    auto &driver = m.cell(old, "ordinary_driver", {{"I0", false}, {"O", true}}, true);
    auto &control = m.cell({1, 2}, "upstream_driver", {{"O", true}});
    auto &load = m.cell(parent, "parent", {{"I0", false}, {"I1", false}}, true);
    auto &constant = m.cell({9, 6}, "constant_root", {{"O", true}});
    m.packable(selected);
    auto &signal = m.net(driver, "O", load, "I0", "ordinary");
    auto &upstream = m.net(control, "O", driver, "I0", "upstream");
    auto &local = m.net(constant, "O", load, "I1", "local_constant");
    local.route_protected = true;
    local.distributed_source = true;
    local.distributed_one = false;
    const auto proposed = m.line({selected, {6, 5}, parent});
    const auto before_driver = m.line({{1, 2}, {2, 3}, selected});
    const int root = 310;
    m.tile(parent).cb_type->constant_zero_nodes.setBit(root);
    m.arc(parent, fpga::CB_NODE_LOCAL, root, fpga::CB_NODE_LOCAL, secondary_local);
    m.finalize();
    m.router.moving_stage = true;
    auto ordinary = m.task(signal, driver, load);
    auto constant_task = m.task(local, constant, load, "I1");
    std::vector<Task> inputs{ordinary, constant_task};
    std::string reason;
    const bool completed = m.router.moveInputSources(inputs, &reason);
    require(completed, reason);
    require(driver.coord == selected && inputs.size() == 1,
            "recursive inputs did not finish the constant and move the ordinary driver");
    expectPath(m.route(ordinary), proposed);
    expectPath(m.route(m.task(upstream, control, driver)), before_driver);
    const auto &local_route = m.route(constant_task);
    require(local_route.size() == 2 && local_route.front().from_node == root &&
                local_route.back().local == secondary_local && m.router.pending_route_todo.empty(),
            "distributed input did not finish locally in the same stack");
    m.audit();
}

} // namespace routing_engines
