#pragma once

#include "NumericWindowReplay.h"

#include <algorithm>

namespace fpga::numeric_window_replay
{
inline void restoreLocalPredecessorOrder(Device &device, const Json::Value &rows)
{
    for (const auto &row : rows)
    {
        const auto at = coord(row);
        const BackwardLocalKey key{at.x, at.y, CBNodeNameType(number(row, 2)), number(row, 3)};
        auto &sources = device.incoming_local_sources.at(key);
        const auto &ordered = row[4];
        require(sources.size() == ordered.size(), "captured LOCAL predecessor count changed");
        for (Json::ArrayIndex i = 0; i < ordered.size(); ++i)
        {
            const auto from = coord(ordered[i]);
            const int local = number(ordered[i], 2);
            const auto match = std::ranges::find_if(sources.begin() + i, sources.end(),
                [&](const BackwardLocalSource &source)
                { return source.tile->coord == from && source.local == local; });
            require(match != sources.end(), "captured LOCAL predecessor is absent from the replay");
            std::iter_swap(sources.begin() + i, match);
        }
    }
}
// Restore and verify the captured visitation order of the physical LOCAL predecessors.
// Called by the fixed-driver routing replays after populating reverse topology.
// Each landing has an ordered list of source Tiles and node IDs that a mask cannot represent.

inline void loadFabricWindow(Device &device, const Json::Value &capture, Coord grid_size, Coord offset)
{
    const auto &tiles = capture["tiles"];
    const auto &types = capture["types"];
    device.tile_grid.clear();
    device.tile_types.clear();
    device.cb_types.clear();
    device.size_width = grid_size.x;
    device.size_height = grid_size.y;
    device.grid_spec.size = {device.size_width, device.size_height};
    device.tile_grid.resize(device.size_width * device.size_height);
    device.tile_types.resize(device.tile_grid.size());
    device.cb_types.reserve(types.size() + tiles.size());
    for (const auto &row : types)
        loadType(device.cb_types.emplace_back(), row);
    for (int y = 0; y < device.size_height; ++y)
        for (int x = 0; x < device.size_width; ++x)
        {
            auto &tile = *device.getTile(x, y);
            tile.coord = tile.cb_coord = tile.name = {x, y};
            tile.full_name = "tile_" + std::to_string(x) + "_" + std::to_string(y);
            tile.tile_type = &device.tile_types[y * device.size_width + x];
            tile.tile_type->name = tile.full_name;
            tile.type = Tile::TILE_LUTS;
            tile.tile_type->type = tile.type;
        }
    for (const auto &row : tiles)
    {
        const auto at = coord(row["coord"]) + offset;
        require(device.getTile(at.x, at.y), "capture Tile outside replay grid");
        auto &tile = *device.getTile(at.x, at.y);
        tile.cb_coord = coord(row["crossbar_coord"]) + offset;
        if (row.isMember("tile_kind"))
        {
            tile.type = decltype(tile.type)(row["tile_kind"].asInt());
            tile.tile_type->type = tile.type;
            tile.sparse = row["sparse"].asBool();
            tile.elements_initialized = row["elements_initialized"].asBool();
            for (const auto &element : row["elements"])
            {
                tile.elements_pos.at(number(element, 0)) = number(element, 1);
                tile.elements_free.at(number(element, 0)) = number(element, 2);
            }
        }
        const int original_type = row["type"].asInt();
        if (original_type < 0)
            continue;
        const auto id = device.cb_types.size();
        auto &type = device.cb_types.emplace_back(device.cb_types[original_type]);
        type.type_id = type.base_type_id = id;
        type.name = "crossbar_" + std::to_string(id);
        tile.cb_type = tile.cb.type = &type;
        const auto &state = row["state"];
        loadCrossbarState(tile, state);
        tile.input_joint_reservations_initialized = true;
        for (const auto &id : state["reserved_locals"].getMemberNames())
            tile.input_local_reservations.emplace(std::stoi(id), nullptr);
        for (const auto &id : state["reserved_local_nodes"])
            tile.input_local_reservations.emplace(id.asInt(), nullptr);
        for (const auto &id : state["placement_input_candidates"])
            tile.input_local_reservations.emplace(id.asInt(), nullptr);
        if (const auto joints = mask(state["reserved_joints"]); joints != NodeMask{})
            tile.input_joint_reservations.emplace_back(nullptr, joints);
    }
    for (const auto &row : tiles)
    {
        const auto at = coord(row["coord"]) + offset;
        auto &tile = *device.getTile(at.x, at.y);
        auto *owner = device.getTile(tile.cb_coord.x, tile.cb_coord.y);
        if (owner && owner != &tile && owner->cb_type && tile.cb_type)
            tile.cb_type->base_type_id = owner->cb_type->base_type_id;
    }
    for (const auto &row : tiles)
    {
        const auto at = coord(row["coord"]) + offset;
        auto &tile = *device.getTile(at.x, at.y);
        if (!tile.cb_type)
            continue;
        auto &cb = *tile.cb_type;
        const bool relative = row.isMember("link_table");
        const auto &links = relative ? capture["link_tables"][row["link_table"].asUInt()] : row;
        const Coord link_origin = relative ? at : offset;
        for (const auto &link : links["jumps"])
        {
            const auto landed = coord(link) + link_origin;
            auto *target = device.getTile(landed.x, landed.y);
            if (!target || !target->cb_type)
                continue;
            auto &jumps = cb.dst_by_src[number(link, 2)];
            CBType::ResolvedJumpTable::insert(jumps,
                {landed - at, target->cb_type->type_id, uint16_t(number(link, 3)), {}, true});
        }
        for (const auto &link : links["local_links"])
        {
            const auto landed = coord(link) + link_origin;
            auto *target = device.getTile(landed.x, landed.y);
            if (!target || !target->cb_type)
                continue;
            auto &local = cb.local_by_local[number(link, 2)].emplace_back();
            local.delta = landed - at;
            local.target_cb_type_id = target->cb_type->base_type_id;
            local.target_node_type = CBNodeNameType(number(link, 3));
            local.target_nodes.setBit(number(link, 4));
        }
        for (const auto &priority : links["priorities"])
            cb.src_priority_deltas[number(priority, 2)].push_back(coord(priority));
        cb.rebuildOutgoingSrcs();
    }
}
// Restore the numeric Crossbars, leases and resolved links between captured Tiles.
// Called by case887() and case897() to restore the fixed-driver captures.
} // namespace fpga::numeric_window_replay
