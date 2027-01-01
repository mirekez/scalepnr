#include "Mesh.h"

namespace routing_engines
{
void checkMovedFanoutTree(bool allow_child_moves);

// Force visitAllLocalPinPaths() to extend the shared prefix even when Moving retained both remote branches.
// Called by case8163() independently of the placement selected by the full replay.
static void checkLocalFanouts()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord at{3, 4};
    auto &tile = mesh.tile(at);
    auto &driver = mesh.cell(at, "output", {{"O", true}});
    auto &first = mesh.cell(at, "existing", {{"I0", false}});
    auto &second = mesh.cell(at, "new", {{"I1", false}});
    auto &net = mesh.net(driver, "O", first, "I0", "shared");
    mesh.net(driver, "O", second, "I1", "shared");
    const auto owned = mesh.task(net, driver, first);
    auto added = mesh.task(net, driver, second, "I1");
    auto &pins = tile.tile_type->pin_map;
    pins.output_nodes[tile.getNodeNum("LUT6", "O", 3)] = NodeMask{0, 1} << 163;
    pins.nodes[{"LUT6", "I0", 3}] = NodeMask{0, 1} << 84;
    pins.nodes[{"LUT6", "I1", 3}] = NodeMask{0, 1} << 113;
    tile.cb_type->local_output_nodes.setBit(163);
    tile.cb_type->local_input_nodes.setBit(84);
    tile.cb_type->local_input_nodes.setBit(113);
    // Build one leased typed edge from the shared output.
    // Called by checkLocalFanouts() for the original connection.
    const auto arc = [&](CBNodeNameType from_type, int from, CBNodeNameType to_type, int to)
    {
        mesh.arc(at, from_type, from, to_type, to);
        Wire wire;
        wire.type = Wire::WIRE_ROUTE_EDGE;
        wire.from = wire.to = at;
        wire.from_node_type = from_type;
        wire.from_node = from;
        wire.to_node_type = to_type;
        wire.to_node = to;
        return wire;
    };
    Route path{mesh.pin(at, 163, true), arc(CB_NODE_LOCAL, 163, CB_NODE_JOINT, 14),
               arc(CB_NODE_JOINT, 14, CB_NODE_JOINT, 0), arc(CB_NODE_JOINT, 0, CB_NODE_LOCAL, 84),
               mesh.pin(at, 84, false)};
    mesh.arc(at, CB_NODE_JOINT, 0, CB_NODE_JOINT, 19);
    mesh.arc(at, CB_NODE_JOINT, 19, CB_NODE_JOINT, 5);
    mesh.arc(at, CB_NODE_JOINT, 5, CB_NODE_JOINT, 17);
    mesh.arc(at, CB_NODE_JOINT, 17, CB_NODE_LOCAL, 113);
    mesh.arc(at, CB_NODE_DST, anchor_node, CB_NODE_JOINT, 14);
    pins.input_nodes[tile.getNodeNum("LUT6", "I1", 3)].setBit(113);
    mesh.finalize();
    const auto id = mesh.store(owned, path);
    pnr::RouteDesign::FanoutBranchIndex branches;
    branches.endpoints_by_tile[&tile].push_back({&first, net.routes[id].route_index, path.size() - 1});
    added.fanout = true;
    require(pnr::route_detail::routeTileInputNodes(tile, second, "I1").testBit(113), "LOCAL_113 missing");
    require(tile.cb.joint_busy.nodes.testBit(0), "JOINT_0 not leased");
    require(pnr::attachSharedDestinationLocalFanout(added, branches, {&tile}), "cannot extend the shared local branch");
    const auto &original = mesh.route(owned);
    const auto &branch = mesh.route(added);
    require(branch.size() >= 3 && branch.front().type == Wire::WIRE_FORK &&
            branch.front().to_node_type == CB_NODE_JOINT && branch.front().to_node == 0,
            "the new branch must start directly at JOINT_0");
    require(original.size() == 5 && original.back().local == 84 && tile.isPinNodeLeased(84) &&
                branch.back().local == 113 && tile.isPinNodeLeased(113) &&
                !branch[1].shared,
            "the sibling must retain LOCAL_84 while the new branch leases LOCAL_113");
    unsigned new_joints = 0;
    for (size_t i = 1; i + 1 < branch.size(); ++i)
    {
        const auto &edge = branch[i];
        require(edge.type == fpga::Wire::WIRE_ROUTE_EDGE && !edge.shared &&
                    edge.from == tile.coord && edge.to == tile.coord &&
                    edge.from_node_type == branch[i - 1].to_node_type &&
                    edge.from_node == branch[i - 1].to_node &&
                    fpga::congestionNodeMask(tile.cb, static_cast<fpga::CBNodeNameType>(edge.to_node_type))
                        .testBit(edge.to_node),
                "the new local path must be contiguous and leased");
        new_joints += edge.to_node_type == fpga::CB_NODE_JOINT;
    }
    require(new_joints > 2, "the shared branch must extend beyond the compact two-JOINT path");
    mesh.audit();
}

// Check preserved branches with child moves and the separate local extension.
// Called by runRoutingEngineRegression() for 8.163_moving_extends_shared_branch_with_child_moves.
void case8163()
{
    checkMovedFanoutTree(true);
    checkLocalFanouts();
}
} // namespace routing_engines
