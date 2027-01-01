#include "FastSearch.h"
#include "Device.h"

#include <memory>
#include <stdexcept>
#include <string>

namespace {

struct Failure : std::runtime_error
{
    using std::runtime_error::runtime_error;
};

void require(bool condition, const std::string& message)
{
    if (!condition) {
        throw Failure(message);
    }
}

NodeMask bit(int index)
{
    return NodeMask{0, 1} << index;
}

int jumpIndex(int dx, int dy, int lane)
{
    auto encode = [](int value) {
        return value & 0xf;
    };
    return (encode(dx) << 8) | (encode(dy) << 4) | (lane & 0xf);
}

void runSegmentWireDoesNotResolveBeforeSwitchableEndpointRegression()
{
    auto cb_storage = std::make_unique<fpga::CBType>();
    fpga::CBType& cb = *cb_storage;
    cb.name = "ABC_ROUTE_BOX";

    constexpr int src_beg = 1906;
    constexpr int dst_end = 1907;

    cb.rememberNodeName(fpga::CB_NODE_SRC, src_beg, "ABC2BEG2");
    cb.rememberNodeName(fpga::CB_NODE_JUMP, src_beg, "ABC2BEG2");
    cb.rememberNodeName(fpga::CB_NODE_DST, dst_end, "ABC2END2");
    cb.dst_src[dst_end].nodes |= bit(src_beg);

    // Intermediate segment names must be followed through tileconn, not
    // aliased to the endpoint before the switchbox is reached.
    cb.rememberNodeName(fpga::CB_NODE_DST, src_beg, "ABC2BEG2");

    int resolved_dst = fpga::testRouteDstNodeByPhysicalWireName(cb, "ABC2A2");
    require(resolved_dst == -1,
        "segment wire ABC2A2 must not resolve before switchable endpoint, got node "
            + std::to_string(resolved_dst));

    int endpoint_dst = fpga::testRouteDstNodeByPhysicalWireName(cb, "ABC2END2");
    require(endpoint_dst == dst_end,
        "switchable endpoint ABC2END2 must resolve to endpoint node, got node "
            + std::to_string(endpoint_dst));

    int resolved_src = fpga::testRouteSrcNodeByPhysicalWireName(cb, "ABC2A2");
    require(resolved_src == -1,
        "segment wire ABC2A2 must not be accepted as a source, got node "
            + std::to_string(resolved_src));

    int exact_src = fpga::testRouteSrcNodeByPhysicalWireName(cb, "ABC2BEG2");
    require(exact_src == src_beg,
        "exact source endpoint ABC2BEG2 must still resolve to its source node, got node "
            + std::to_string(exact_src));
}

void runLocalEndpointIsNotTransitDstRegression()
{
    auto cb_storage = std::make_unique<fpga::CBType>();
    fpga::CBType& cb = *cb_storage;
    cb.name = "ABC_ROUTE_BOX";

    constexpr int shared_id = 114;
    constexpr int src_id = 512;
    constexpr int local_neighbor = 33;

    cb.rememberNodeName(fpga::CB_NODE_DST, shared_id, "ABC_REAL_END0");
    cb.rememberNodeName(fpga::CB_NODE_SRC, src_id, "ABC_REAL_BEG0");
    cb.rememberNodeName(fpga::CB_NODE_JUMP, src_id, "ABC_REAL_BEG0");
    cb.dst_src[shared_id].nodes |= NodeMask{0, 1} << src_id;

    cb.rememberNodeName(fpga::CB_NODE_LOCAL, shared_id, "ABC_INPUT_MUX32");
    cb.rememberNodeName(fpga::CB_NODE_LOCAL, local_neighbor, "ABC_INPUT_PIN33");
    cb.local_src[shared_id].nodes |= NodeMask{0, 1} << src_id;
    cb.local_local[shared_id].nodes |= NodeMask{0, 1} << local_neighbor;

    int resolved_dst = fpga::testRouteDstNodeByPhysicalWireName(cb, "ABC_INPUT_MUX32");
    require(resolved_dst == -1,
        "local-only endpoint ABC_INPUT_MUX32 must not resolve as a route DST, got node "
            + std::to_string(resolved_dst));

    const std::string* dst_name = cb.nodeName(fpga::CB_NODE_DST, shared_id);
    require(dst_name != nullptr && *dst_name == "ABC_REAL_END0",
        std::string("local endpoint overwrote existing DST name, got '")
            + (dst_name ? *dst_name : std::string{}) + "'");

    require((cb.dst_src[shared_id].nodes & (NodeMask{0, 1} << src_id)) != NodeMask{},
        "existing real dst_src route was unexpectedly removed");
    require((cb.dst_local[shared_id].nodes & (NodeMask{0, 1} << local_neighbor)) == NodeMask{},
        "local endpoint leaked local_local into dst_local");
}

void runWideResolvedDeltaDoesNotDropSourceRegression()
{
    fpga::CBType cb;
    cb.name = "ABC_ROUTE_BOX";
    cb.type_id = 3;

    constexpr int src = 527; // encoded source bucket is east, lane 15.
    constexpr int dst = 512;

    cb.rememberNodeName(fpga::CB_NODE_SRC, src, "ABC_EAST_BEGIN0");
    cb.rememberNodeName(fpga::CB_NODE_JUMP, src, "ABC_EAST_BEGIN0");
    cb.rememberNodeName(fpga::CB_NODE_DST, dst, "ABC_EAST_ARRIVE0");
    cb.dst_src[dst].nodes |= bit(src);

    cb.dst_by_src[src].push_back(fpga::CBType::ResolvedJump{{2, 0}, cb.type_id, uint16_t(dst), {}, false});
    cb.rebuildOutgoingSrcs();
    cb.ensureDerivedMasks();

    require((cb.dstMaskForSrc(src) & bit(dst)) != NodeMask{},
        "lane-15 resolved delta was dropped from dst_by_src");
    require((cb.priority_srcs_by_delta[jumpIndex(2, 0, 0)].nodes & bit(src)) != NodeMask{},
        "lane-15 resolved delta did not keep the source in its encoded priority bucket");
}

void runPrefixedWireFamilyRegression()
{
    require(fpga::testRouteWireFamilyKey("QQ_N6BEG3") == "N6|3",
        "plain begin wire did not produce the expected route family");
    require(fpga::testRouteWireFamilyKey("QQ_CLOCK_N6A3") == "N6|3",
        "prefixed intermediate segment did not keep the plain route family");
    require(fpga::testRouteWireFamilyKey("QQ_TERM_ALIAS_N6END3") == "N6|3",
        "prefixed endpoint segment did not keep the plain route family");
    require(fpga::testRouteWireFamilyKey("QQ_OTHER5A3") != "N6|3",
        "unrelated route family matched the source family");
}

// Check that sparse resolution preserves the only reachable SRC without adding map entries.
// Called by main().
// Each missing ID and each angle exercises a separate lookup or search.
void runSparseRoutingLookupsRegression()
{
    fpga::Device device;
    device.size_width = 2;
    device.size_height = 1;
    device.tile_grid.resize(2);
    device.cb_types.emplace_back();
    auto& cb = device.cb_types.back();
    cb.name = "ABC_SPARSE_BOX";
    cb.type_id = cb.base_type_id = 0;
    for (int x = 0; x < 2; ++x) {
        auto& tile = device.tile_grid[x];
        tile.coord = {x, 0};
        tile.cb_coord = tile.coord;
        tile.cb_type = tile.cb.type = &cb;
    }
    const int src = jumpIndex(1, 0, 0);
    const int dst = jumpIndex(-1, 0, 0);
    cb.dst_by_src[src].push_back({{1, 0}, 0, uint16_t(dst), {}, true});
    cb.local_src[5].nodes = bit(src);
    cb.dst_src[dst].nodes = bit(src);
    cb.rebuildOutgoingSrcs();

    // Failed lookups must not allocate thousands of empty mappings in each subtype.
    for (int node = 0; node < CB_MAX_NODES; ++node) {
        if (node == src) continue;
        require(!device.resolveJump(device.tile_grid[0], node).tile, "absent jump resolved");
        require(device.resolveJumpTargets(device.tile_grid[0], node).empty(), "absent targets resolved");
        require(!device.resolveJumpToward(device.tile_grid[0], node, {1, 0}).tile,
            "absent directed jump resolved");
        require(device.resolveLocalTargets(device.tile_grid[0], node).empty(), "absent local resolved");
    }
    require(cb.dst_by_src.values.size() == 1, "read-only jump lookups inserted empty mappings");
    require(cb.local_by_local.values.empty(), "read-only local lookups inserted empty mappings");

    // Rebuilding ignores an empty loader entry instead of multiplying it into priority caches.
    cb.dst_by_src[17];
    cb.rebuildOutgoingSrcs();
    require(cb.src_priority_deltas.size() == 1, "empty mapping created a priority entry");
    const auto priority_size = cb.priority_srcs_by_delta.values.size();
    for (int dx = -7; dx <= 7; ++dx) {
        for (int dy = -7; dy <= 7; ++dy) {
            int visits = 0;
            pnr::visitAllSourcesByAngle(cb, {dx, dy}, cb.local_src.get(5).nodes, [&](int candidate) {
                require(candidate == src, "sparse lookup selected the wrong SRC");
                ++visits;
                return false;
            }, [] { return false; });
            require(visits == 1, "sparse lookup skipped or repeated the only SRC");
        }
    }
    require(cb.priority_srcs_by_delta.values.size() == priority_size,
        "angle iteration inserted empty priority masks");
    auto target = device.resolveJumpTargets(device.tile_grid[0], src);
    require(target.size() == 1 && target[0].tile == &device.tile_grid[1] && target[0].dst_node == dst,
        "sparse lookup changed the resolved destination");
}

// Verify exact forward rows for two source Tiles attached to one Crossbar.
// Called by main() for the fpga.dst_by_src regression.
void checkResolvedForwardRows()
{
    using namespace fpga;
    Device device;
    device.grid_spec.size = {4, 1};
    device.size_width = 4;
    device.size_height = 1;
    device.tile_grid.resize(4);
    device.cb_types.resize(2);
    auto& source = device.cb_types[0];
    auto& target = device.cb_types[1];
    source.type_id = source.base_type_id = 0;
    target.type_id = target.base_type_id = 1;
    for (int x = 0; x < 4; ++x) {
        auto& tile = device.tile_grid[x];
        tile.coord = {x, 0};
        tile.cb_coord = x == 1 ? Coord{0, 0} : tile.coord;
        tile.cb_type = tile.cb.type = x < 2 ? &source : &target;
    }
    source.local_src[1].nodes = bit(12);
    target.dst_local[7].nodes = bit(2);
    target.rememberNodeName(CB_NODE_DST, 7, "input_7");
    source.dst_by_src[12] = {
        {{2, 0}, 1, 7, "first", false},
        {{2, 0}, 1, 7, "second", true},
        {{3, 0}, 1, 7, {}, false},
        {{2, 0}, 1, 9, "unavailable", true},
        {{5, 0}, 1, 7, "outside", true}};
    source.rebuildOutgoingSrcs();
    target.rebuildOutgoingSrcs();

    auto& physical = device.tile_grid[0];
    auto& attached = device.tile_grid[1];
    const auto physical_targets = device.resolveJumpTargets(physical, 12);
    const auto attached_targets = device.resolveJumpTargets(attached, 12);
    require(physical_targets.size() == 2 && attached_targets.size() == 2 &&
            physical_targets[1].dst_wire == "input_7" && attached_targets[1].dst_wire == "second",
            "raw aliases did not retain their first annotation");
    device.populateReverseRoutingTopology();
    require(device.hasResolvedJumpTables() && physical.cb_type != attached.cb_type,
            "the attached view needs distinct Tile-relative offsets");
    // Compare complete traversal and cancellation for one source Tile.
    // Called by checkResolvedForwardRows() for both views of the same Crossbar.
    const auto check = [&](const Tile& from, const std::vector<TileJumpTarget>& expected) {
        const auto& row = from.cb_type->dst_by_src.get(12);
        require(row.size() == expected.size(), "invalid or duplicate destination survived population");
        size_t visited = 0;
        // Compare a forward continuation against the original Crossbar-relative lookup.
        // Called by visitAllForwardJumpTargets() for each destination in check().
        const auto visit = [&](const TileJumpTarget& jump) {
            require(visited < expected.size(), "forward search repeated a destination");
            const auto& original = expected[visited];
            const auto& entry = row[visited++];
            require(entry.target_tile_coord && entry.delta == original.tile->coord - from.coord &&
                    jump.tile == original.tile && jump.dst_node == original.dst_node &&
                    jump.jump_node == 12 && jump.dst_wire == original.dst_wire,
                    "forward search changed a resolved Tile, DST, wire or traversal order");
            return false;
        };
        require(!pnr::visitAllForwardJumpTargets(device, from, 12, visit, [] { return false; }) &&
                visited == expected.size(), "forward search skipped a resolved destination");
        visited = 0;
        require(!pnr::visitAllForwardJumpTargets(device, from, 12, visit, [&] { return visited == 1; }) &&
                visited == 1, "forward search ignored cancellation between destinations");
    };
    check(physical, physical_targets);
    check(attached, attached_targets);
    require(device.populateReverseRoutingTopology() == 0, "reloading the same topology split more types");
    check(attached, attached_targets);
}

// Verify that an internal wire remains usable as a JOINT at a boundary Tile.
// Called by main for the fpga.dst_by_src regression.
void runInternalWireBecomesJointRegression()
{
    fpga::Device device;
    device.size_width = device.grid_spec.size.x = 1;
    device.size_height = device.grid_spec.size.y = 1;
    device.tile_grid.resize(1);
    device.cb_types.emplace_back();
    auto& cb = device.cb_types.front();
    cb.name = "QBOX";
    cb.type_id = cb.base_type_id = 0;
    cb.rememberNodeName(fpga::CB_NODE_SRC, 17, "relay_q");
    cb.rememberNodeName(fpga::CB_NODE_DST, 23, "relay_q");
    cb.local_src[0].nodes = bit(17);
    cb.dst_local[23].nodes = bit(1);
    cb.dst_by_src[17].push_back({{0, 0}, 0, 23, {}, true});
    // Equal numeric IDs alone must NOT create a physical connection.
    cb.rememberNodeName(fpga::CB_NODE_SRC, 41, "separate_r");
    cb.rememberNodeName(fpga::CB_NODE_DST, 41, "separate_s");
    cb.local_src[0].nodes |= bit(41);
    cb.dst_local[41].nodes = bit(1);
    cb.dst_by_src[41].push_back({{1, 0}, 0, 41, {}, true});
    cb.rebuildOutgoingSrcs();
    auto& tile = device.tile_grid[0];
    tile.coord = tile.cb_coord = {0, 0};
    tile.cb_type = tile.cb.type = &cb;
    require(device.resolveJumpTargets(tile, 17).empty() && !device.resolveJump(tile, 17).tile,
            "raw intra-Crossbar jump escaped the target lookup");
    fpga::Device::JumpTargetCursor cursor;
    fpga::TileJumpTarget target;
    require(!device.nextJumpTarget(tile, 17, cursor, target),
            "raw intra-Crossbar jump escaped the target cursor");

    // Enter the regular importer with an internal wire at a boundary Tile.
    device.tileconn_rules.push_back({"QBOX", "QBOX", {1, 0}, {}});
    device.applyTileConnSubtypes();
    const auto& type = *tile.cb_type;
    const int joint = type.nodeNum(fpga::CB_NODE_JOINT, "relay_q");
    require(joint >= 0 && type.local_joint[0].nodes.testBit(joint) && type.joint_local[joint].nodes.testBit(1),
            "the internal wire lost its local path during JOINT conversion");
    require(type.dst_by_src[17].empty() && !tile.incoming_dst_nodes.testBit(23),
            "the internal wire remained in the forward or incoming jump tables");
    require(device.resolveJumpTargets(tile, 41).empty() &&
                !tile.incoming_dst_nodes.testBit(41),
            "unrelated same-number roles were joined");
    const auto directed = device.resolveJumpToward(tile, 17, {1, 0});
    require(!directed.tile, "direction-driven jump lookup returned an internal wire");
}

}

// Run the jump import and lookup regressions.
// Called by the fpga.dst_by_src CTest entry.
int main()
{
    runSegmentWireDoesNotResolveBeforeSwitchableEndpointRegression();
    runLocalEndpointIsNotTransitDstRegression();
    runWideResolvedDeltaDoesNotDropSourceRegression();
    runPrefixedWireFamilyRegression();
    runSparseRoutingLookupsRegression();
    checkResolvedForwardRows();
    runInternalWireBecomesJointRegression();
    return 0;
}
