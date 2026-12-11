#pragma once

#include "Device.h"
#include "Wire.h"

#include <array>
#include <json/json.h>
#include <stdexcept>

namespace fpga::numeric_window_replay
{
inline void require(bool condition, const char *message)
{
    if (!condition)
        throw std::runtime_error(message);
}
// Stop the replay at the first inconsistent input or result.
// Called by capture decoding and replay verification.

inline int number(const Json::Value &row, unsigned i)
{
    return row[i].asInt();
}
// Read a numeric field from a captured row.
// Called by the shape and route decoders.

inline Coord coord(const Json::Value &row, unsigned i = 0)
{
    return {number(row, i), number(row, i + 1)};
}
// Decode two adjacent grid coordinates.
// Called by topology, endpoint and wire decoding.

inline NodeMask mask(const Json::Value &nodes)
{
    NodeMask result;
    for (const auto &node : nodes)
    {
        require(node.asInt() >= 0 && node.asInt() < CB_MAX_NODES, "invalid captured node");
        result.setBit(node.asInt());
    }
    return result;
}
// Restore the recorded node IDs as a bitmap.
// Called by topology, lease and endpoint decoding.
// Each recorded ID contributes one bit at its original position.

inline void loadType(CBType &type, const Json::Value &snapshot)
{
    type.size = snapshot.get("size", 0).asUInt();
    static constexpr std::array tables{
        &CBType::local_src, &CBType::local_joint, &CBType::local_local,
        &CBType::dst_src, &CBType::dst_joint, &CBType::dst_local,
        &CBType::joint_src, &CBType::joint_joint, &CBType::joint_local, &CBType::src_joint};
    static constexpr CBNodeNameType from[] = {
        CB_NODE_LOCAL, CB_NODE_LOCAL, CB_NODE_LOCAL, CB_NODE_DST, CB_NODE_DST,
        CB_NODE_DST, CB_NODE_JOINT, CB_NODE_JOINT, CB_NODE_JOINT, CB_NODE_SRC};
    static constexpr CBNodeNameType to[] = {
        CB_NODE_SRC, CB_NODE_JOINT, CB_NODE_LOCAL, CB_NODE_SRC, CB_NODE_JOINT,
        CB_NODE_LOCAL, CB_NODE_SRC, CB_NODE_JOINT, CB_NODE_LOCAL, CB_NODE_JOINT};
    static constexpr std::array labels{"local_", "joint_", "unused_", "src_", "dst_"};
    const auto name = [&](CBNodeNameType kind, int node)
    {
        type.rememberNodeName(kind, node, labels.at(kind) + std::to_string(node));
    };
    const auto &buckets = snapshot["arc_buckets"];
    require(buckets.empty() || buckets.size() == tables.size(), "invalid captured arc bucket counts");
    for (Json::ArrayIndex kind = 0; kind < buckets.size(); ++kind)
        if (const auto count = buckets[kind].asUInt(); count)
            (type.*tables[kind]).values.write().rehash(count);
    for (const auto &row : snapshot["arcs"])
    {
        const int kind = number(row, 0);
        require(kind >= 0 && kind < int(std::size(from)), "unknown Crossbar arc type");
        const int id = number(row, 1);
        const auto bits = mask(row[2]);
        name(from[kind], id);
        for (const auto &target : row[2])
            name(to[kind], target.asInt());
        (type.*tables[kind])[id].nodes = bits;
    }
    const auto &ports = snapshot["ports"];
    type.local_input_nodes = mask(ports[0]);
    type.local_output_nodes = mask(ports[1]);
    type.valid_src_nodes = mask(ports[2]);
    type.valid_dst_nodes = mask(ports[3]);
}
// Load a Crossbar's original numeric arcs and generate its node labels.
// Called by the numeric routing window loaders.
// Each row selects a sparse matrix, and its insertion order can affect backward traversal.

inline Wire wire(const Json::Value &row, Coord offset = {0, 0})
{
    Wire result;
    result.type = Wire::Type(number(row, 0));
    result.from = coord(row, 1) + offset;
    result.to = coord(row, 3) + offset;
    result.local = number(row, 5);
    result.jump = number(row, 6);
    result.route_jump = number(row, 7);
    result.dst = number(row, 8);
    result.joint = number(row, 9);
    result.joint2 = number(row, 10);
    result.pos = number(row, 11);
    result.from_node_type = number(row, 12);
    result.from_node = number(row, 13);
    result.to_node_type = number(row, 14);
    result.to_node = number(row, 15);
    result.shared = number(row, 16);
    result.owns_dst = number(row, 17);
    result.owns_landing = number(row, 18);
    result.owns_from = number(row, 19);
    result.landing_unrouted = number(row, 20);
    if (result.type == Wire::WIRE_TILE_PIN)
        result.setEndpoint({.resource = coord(row, 21) + offset, .resource_node = number(row, 23),
                            .pin_dir = number(row, 24)});
    return result;
}
// Restore the numeric route fragment and its ownership flags.
// Called by the GAP and Fanout retained route loaders.

inline void loadCrossbarState(Tile &tile, const Json::Value &state)
{
    tile.cb.local_busy.nodes = mask(state["local_busy"]);
    tile.cb.joint_busy.nodes = mask(state["joint_busy"]);
    tile.cb.src_busy.nodes = mask(state["src_busy"]);
    tile.cb.dst_busy.nodes = mask(state["dst_busy"]);
    tile.pin_state.leased_nodes = mask(state["pin_leases"]);
    tile.cb.src_deadend.nodes = mask(state["src_deadend"]);
    tile.cb.dst_deadend.nodes = mask(state["dst_deadend"]);
    tile.cb.joint_dst_deadend.nodes = mask(state["joint_dst_deadend"]);
    tile.incoming_dst_nodes = mask(state["incoming_dst"]);
}
// Restore the recorded ownership masks, deadends and incoming DSTs.
// Called by the GAP and Fanout window loaders.

} // namespace fpga::numeric_window_replay
