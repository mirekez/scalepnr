#include "Mesh.h"

namespace routing_engines
{

void case101()
{
    using namespace fpga;
    Mesh mesh;
    const Coord at{4, 4};
    constexpr int vcc = 100, gnd = 101, bypass = 80, detour = 81, direct = 87;
    auto &tile = mesh.tile(at);
    tile.cb_type->constant_one_nodes.setBit(vcc);
    tile.cb_type->constant_zero_nodes.setBit(gnd);
    mesh.arc(at, CB_NODE_LOCAL, vcc, CB_NODE_JOINT, bypass);
    mesh.arc(at, CB_NODE_JOINT, bypass, CB_NODE_JOINT, detour);
    mesh.arc(at, CB_NODE_JOINT, detour, CB_NODE_LOCAL, input_local);
    mesh.arc(at, CB_NODE_LOCAL, vcc, CB_NODE_JOINT, direct);
    mesh.arc(at, CB_NODE_JOINT, direct, CB_NODE_LOCAL, input_local);
    mesh.arc(at, CB_NODE_LOCAL, gnd, CB_NODE_JOINT, bypass);
    mesh.arc(at, CB_NODE_JOINT, bypass, CB_NODE_LOCAL, secondary_local);
    auto &power = mesh.cell(at, "vcc", {{"O", true}});
    auto &ground = mesh.cell(at, "gnd", {{"O", true}});
    auto &load = mesh.cell(at, "load", {{"I0", false}, {"I1", false}});
    auto &one = mesh.net(power, "O", load, "I0", "one");
    auto &zero = mesh.net(ground, "O", load, "I1", "zero");
    auto high = mesh.task(one, power, load);
    auto low = mesh.task(zero, ground, load, "I1");
    one.distributed_source = one.distributed_one = one.route_protected = true;
    zero.distributed_source = zero.route_protected = true;
    zero.distributed_one = false;
    mesh.finalize();

    require(mesh.router.routeDistributedLocalTask(high), "VCC load is unreachable");
    require(mesh.route(high).front().to_node == direct,
            "VCC took a longer path through the only GND bypass");
    require(mesh.router.routeDistributedLocalTask(low), "GND lost its only local path");
    require(mesh.route(low).front().from_node == gnd && mesh.route(low).front().to_node == bypass, "GND did not use the free bypass");
    require(mesh.router.routeTaskIsComplete(high) && mesh.router.routeTaskIsComplete(low),
            "one of the Const loads lost its completed route");
    mesh.audit();
}
// Verify that a short VCC branch leaves the only GND connection available.
// Called by runRoutingEngineRegression for 10.1_const_competing_local_paths.

} // namespace routing_engines
