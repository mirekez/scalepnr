#pragma once

#include "NumericWindowReplay.h"

namespace fpga::numeric_window_replay
{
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
            const auto entry_index = size_t(number(link, 4));
            if (jumps.size() <= entry_index)
                jumps.resize(entry_index + 1);
            auto &jump = jumps[entry_index];
            require(jump.dsts.nodes == NodeMask{} || jump.delta == landed - at,
                    "captured jump entries must share a resolved target Tile");
            jump.delta = landed - at;
            jump.target_cb_type_id = target->cb_type->type_id;
            jump.target_tile_coord = true;
            jump.dsts.nodes.setBit(number(link, 3));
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
// Called by case887() to restore the Example 1 fixed-driver capture.
} // namespace fpga::numeric_window_replay
