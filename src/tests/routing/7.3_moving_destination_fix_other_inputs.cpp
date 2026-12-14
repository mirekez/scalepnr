#include "Mesh.h"

namespace routing_engines
{

// Route all inputs and the output tree before returning from destination relocation.
// Used by 7.3_moving_destination_fix_other_inputs.
void case73()
{
    Mesh m;
    const Coord old{9, 3}, selected{4, 3}, output_old{9, 8}, output_new{7, 6};
    auto &driver = m.cell({0, 3}, "trigger_driver", {{"O", true}});
    auto &control = m.cell({0, 6}, "control_driver", {{"O", true}});
    auto &sink = m.cell(old, "sink", {{"I0", false}, {"I1", false}, {"O", true}}, true);
    auto &load = m.cell(output_old, "output_sink", {{"I0", false}}, true);
    m.packable(selected);
    m.packable(output_new);
    auto &trigger_net = m.net(driver, "O", sink, "I0", "trigger");
    auto &control_net = m.net(control, "O", sink, "I1", "other_input");
    auto &output_net = m.net(sink, "O", load, "I0", "output");
    auto trigger = m.task(trigger_net, driver, sink);
    auto input = m.task(control_net, control, sink, "I1");
    auto output = m.task(output_net, sink, load);
    m.store(input, m.line({{0, 6}, {4, 6}, old}, output_local, secondary_local, 2));
    m.store(output, m.line({old, {9, 6}, output_old}));
    const auto proposed = m.line({{0, 3}, {2, 3}, selected});
    constexpr int other_input_dst = 33;
    Route other{m.pin({0, 6}, output_local, true),
                m.jump({0, 6}, {2, 6}, output_local, landing_node, 3, true),
                m.jump({2, 6}, selected, landing_node, other_input_dst, 3)};
    m.ground(other, selected, other_input_dst, secondary_local);
    const auto downstream = m.line({selected, {6, 5}, output_new});
    m.finalize();
    m.router.moving_stage = true;
    std::string reason;
    const bool completed = m.router.moveSinkAndReconnect(trigger, nullptr, &trigger, &reason);
    require(completed, reason);
    require(sink.coord == selected && load.coord == output_new,
            "Destination Moving returned before routing its output recursively");
    expectPath(m.route(trigger), proposed);
    expectPath(m.route(input), other);
    expectPath(m.route(output), downstream);
    require(m.router.pending_route_todo.empty(), "relocation deferred incident routing");
    m.audit();
}

} // namespace routing_engines
