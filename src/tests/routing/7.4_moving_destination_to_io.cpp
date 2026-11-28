#include "Mesh.h"

#include <stdexcept>

namespace routing_engines
{
namespace
{

// Check the fixed I/O sink with and without a legal Takeoff for the moved driver.
// Used by case74().
void routeToIo(bool has_takeoff)
{
    Mesh m;
    const Coord old{0, 2}, selected{3, 2}, io{9, 2};
    auto &driver = m.cell(old, "driver", {{"O", true}}, true);
    auto &sink = m.cell(io, "io_sink", {{"I", false}}, false, "OBUF", 0);
    m.tile(io).type = fpga::Tile::TILE_IO;
    m.tile(io).tile_type->type = fpga::Tile::TILE_IO;
    m.tile(io).tile_type->pin_map.nodes[{"OBUF", "I", 0}].setBit(input_local);
    m.packable(selected);
    auto &net = m.net(driver, "O", sink, "I", "io_signal");
    auto task = m.task(net, driver, sink, "I");
    const auto proposed = m.line({selected, {6, 2}, io});
    if (!has_takeoff)
        m.tile(selected).cb_type->local_src[output_local].jump.clearBit(proposed[1].jump);
    m.finalize();
    m.router.moving_stage = true;
    const auto before = work(Engine::moving_source);
    if (!has_takeoff)
    {
        m.router.preserve_routes = true;
        bool threw = false;
        try
        {
            m.router.routeTaskOrFail(task, "Moving destinations", 80, true, true);
        }
        catch (const std::runtime_error &error)
        {
            threw = std::string_view(error.what()).starts_with("routing failed:");
        }

        require(threw && m.router.route_stage_failed && !m.router.routeTaskIsComplete(task) &&
                    sink.coord == io && m.router.pending_route_todo.empty() &&
                    work(Engine::moving_source) > before,
                "unreachable I/O sink did not fail in the fast trace's task");
        m.audit();
        return;
    }

    std::string reason;
    const bool completed = m.router.moveUnfinishedDestination(task, nullptr, &reason);
    require(completed, reason);
    require(driver.coord == selected && sink.coord == io && work(Engine::moving_source) > before,
            "the I/O case did not use backward source relocation");
    expectPath(m.route(task), proposed);
    m.audit();
}

} // namespace

// Reach the unchanged I/O sink through a moved driver and stop when Takeoff is unavailable.
// Used by 7.4_moving_destination_to_io.
void case74()
{
    routeToIo(true);
    routeToIo(false);
}

} // namespace routing_engines
