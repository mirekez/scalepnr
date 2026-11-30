#include "Device.h"
#include "Docking.h"
#include "JumpEncoding.h"

#include <json/json.h>

#include <algorithm>
#include <chrono>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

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

// Measure actual shared mask payloads rather than counting subtype IDs as copies.
void checkSharedSubtypeData(const fpga::Device& device)
{
    size_t copied_payload = 0, shared_payload = 0, tables = 0;
    std::unordered_set<const void*> storage;
    std::unordered_set<const void*> annotations;
    size_t annotation_tables = 0;
    auto record = [&](const auto& table) {
        const auto& values = table.values.read();
        using Value = typename std::remove_cvref_t<decltype(values)>::value_type;
        size_t bytes = values.size() * sizeof(Value);
        copied_payload += bytes;
        if (storage.insert(&values).second) shared_payload += bytes;
        if (!values.empty()) ++tables;
    };
    for (const auto& type : device.cb_types) {
        record(type.local_src);
        record(type.local_joint);
        record(type.local_local);
        record(type.src_joint);
        record(type.joint_src);
        record(type.joint_local);
        record(type.joint_joint);
        record(type.dst_src);
        record(type.dst_local);
        record(type.dst_joint);
        record(type.priority_srcs_by_delta);
        record(type.joint_reachable_srcs);
        record(type.src_reachable_joints);
        record(type.local_reachable_joints);
        record(type.dsts_reaching_src);
        record(type.dsts_reaching_local);
        if (!type.conn_names.empty()) {
            ++annotation_tables;
            annotations.insert(&type.conn_names.read());
        }
    }
    std::cout << "Subtype shared data: mask_tables=" << tables
              << " logical_mask_payload_bytes=" << copied_payload
              << " unique_mask_payload_bytes=" << shared_payload
              << " annotation_tables=" << annotation_tables
              << " unique_annotation_tables=" << annotations.size() << '\n';
    require(shared_payload < copied_payload / 2, "common mask tables are no longer shared");
    require(annotations.size() < annotation_tables / 2, "common annotation containers are no longer shared");
}

std::string graphKey(const std::string& tile_type, const std::string& wire)
{
    return tile_type + "\n" + wire;
}

std::string stateKey(fpga::Coord coord, const std::string& tile_type, const std::string& wire)
{
    return std::to_string(coord.x) + "," + std::to_string(coord.y)
        + "\n" + tile_type + "\n" + wire;
}

uint16_t baseTypeId(const fpga::CBType& type)
{
    return type.base_type_id != CB_INVALID_TYPE_ID ? type.base_type_id : type.type_id;
}

void readTechMap(const std::string& text, fpga::TechMap& map)
{
    map.clear();
    std::stringstream lines(text);
    std::string line;
    while (std::getline(lines, line, '\n')) {
        map.emplace_back();
        std::stringstream expressions(line);
        std::string expression;
        while (std::getline(expressions, expression, ';')) {
            map.back().emplace_back();
            std::stringstream equals(expression);
            std::string equal;
            while (std::getline(equals, equal, '=')) {
                map.back().back().emplace_back();
                std::stringstream tokens(equal);
                std::string token;
                while (std::getline(tokens, token, ':')) {
                    map.back().back().back().emplace_back();
                    std::stringstream parts(token);
                    std::string part;
                    while (std::getline(parts, part, ',')) {
                        map.back().back().back().back().push_back(part);
                    }
                }
            }
        }
    }
}

// Load the technology offset rules for the real-device fixture.
// Used by the subtype database loader and deferred-type checks.
fpga::TechMap makeCbMap()
{
    fpga::TechMap map;
    readTechMap(
        "BEG=SRC;END=DST;_S0=_SA;_S3=_SD;_N3=_ND;_S1_=_SD_;_N1_=_ND_;BOUNCE=JOINTA;ALT=JOINTB\n"
        "WL=6:1,1,1,1:3,1;WR=6:1,1,1,1:0,-1;EL=2:1,1,1,1:3,1;ER=2:1,1,1,1:0,-1;"
        "NL=0:1,1,1,1;NR=0:1,1,1,1;SL=4:1,1,1,1;SR=4:1,1,1,1;"
        "W=6:1,2,4,6,7;E=2:1,2,4,6,7;NW=7:1,1,1,4;NE=1:1,1,1,4;"
        "N=0:1,2,2,6;SW=5:1,2,1,4;SE=3:1,2,1,4;S=4:1,2,2,6\n"
        "LOGIC_OUTS=0;IMUX=1;BYP=2;GFAN=2",
        map);
    return map;
}

fpga::TechMap makeTileMap()
{
    fpga::TechMap map;
    readTechMap(
        "39WE,17AI,16A,17A1,18A2,19A3,20A4,21A5,22A6,17AMUX,1AQ,31AX,"
        "80B,81B1,82B2,83B3,84B4,85B5,86B6,81BMUX,65BQ,95BX,"
        "144C,145C1,146C2,147C3,148C4,149C5,150C6,1CE,9CIN,0CLK,145CMUX,63COUT,129CQ,130CX,"
        "212D,213D1,214D2,215D3,216D4,217D5,218D6,213DMUX,197DQ,198DX,199SR,"
        "240I,241O,242T",
        map);
    return map;
}

const std::vector<std::string>& routeCbTypes()
{
    static const std::vector<std::string> names = {
        "BRAM_INT_INTERFACE_L", "BRAM_INT_INTERFACE_R", "BRKH_INT", "CFG_CENTER_BOT",
        "CFG_CENTER_MID", "CFG_CENTER_TOP", "HCLK_BRAM", "HCLK_CLB", "HCLK_CMT",
        "HCLK_CMT_L", "HCLK_DSP_L", "HCLK_DSP_R", "HCLK_FEEDTHRU_1",
        "HCLK_FEEDTHRU_2", "HCLK_FIFO_L", "HCLK_GTX", "HCLK_INT_INTERFACE",
        "HCLK_IOB", "HCLK_IOI3", "HCLK_L", "HCLK_L_BOT_UTURN", "HCLK_R",
        "HCLK_R_BOT_UTURN", "HCLK_TERM", "HCLK_TERM_GTX", "HCLK_VBRK",
        "HCLK_VFRAME", "INT_FEEDTHRU_1", "INT_FEEDTHRU_2", "INT_INTERFACE_L",
        "INT_INTERFACE_R", "INT_L", "INT_R", "IO_INT_INTERFACE_L",
        "IO_INT_INTERFACE_R", "LIOI3", "LIOI3_SING", "LIOI3_TBYTESRC",
        "LIOI3_TBYTETERM", "L_TERM_INT", "MONITOR_BOT", "MONITOR_MID",
        "MONITOR_TOP", "PCIE_INT_INTERFACE_L", "PCIE_INT_INTERFACE_R", "RIOI3",
        "RIOI3_SING", "RIOI3_TBYTESRC", "RIOI3_TBYTETERM", "R_TERM_INT",
        "R_TERM_INT_GTX", "T_TERM_INT", "VBRK", "VBRK_EXT", "VFRAME",
    };
    return names;
}

struct RawEdge
{
    std::string to_type;
    std::string to_wire;
    fpga::Coord delta;
    size_t line = 0;
};

struct RawTileConn
{
    std::unordered_map<std::string, std::vector<RawEdge>> edges;
    std::unordered_map<std::string, std::vector<std::string>> wires_by_type;
};

size_t findJsonStringLine(const std::vector<std::string>& lines, const std::string& value,
                          size_t& cursor)
{
    const std::string needle = "\"" + value + "\"";
    for (; cursor < lines.size(); ++cursor) {
        if (lines[cursor].find(needle) != std::string::npos) {
            return ++cursor;
        }
    }
    throw Failure("could not locate JSON value '" + value + "' in tileconn source text");
}

RawTileConn loadRawTileConn(const std::filesystem::path& filename)
{
    std::ifstream text_input(filename);
    require(static_cast<bool>(text_input), "cannot open " + filename.string());
    std::vector<std::string> lines;
    for (std::string line; std::getline(text_input, line);) {
        lines.push_back(std::move(line));
    }

    std::ifstream json_input(filename);
    Json::Value root;
    Json::Reader reader;
    require(reader.parse(json_input, root), "cannot parse " + filename.string());

    RawTileConn result;
    size_t cursor = 0;
    for (const Json::Value& item : root) {
        const Json::Value& types = item["tile_types"];
        const Json::Value& delta = item["grid_deltas"];
        const std::string from_type = types[0].asString();
        const std::string to_type = types[1].asString();
        (void)findJsonStringLine(lines, from_type, cursor);
        (void)findJsonStringLine(lines, to_type, cursor);
        fpga::Coord forward{delta[0].asInt(), delta[1].asInt()};
        for (const Json::Value& pair : item["wire_pairs"]) {
            const std::string from_wire = pair[0].asString();
            const std::string to_wire = pair[1].asString();
            size_t line = findJsonStringLine(lines, from_wire, cursor);
            (void)findJsonStringLine(lines, to_wire, cursor);
            result.edges[graphKey(from_type, from_wire)].push_back(
                RawEdge{to_type, to_wire, forward, line});
            result.edges[graphKey(to_type, to_wire)].push_back(
                RawEdge{from_type, from_wire, fpga::Coord{-forward.x, -forward.y}, line});
            result.wires_by_type[from_type].push_back(from_wire);
            result.wires_by_type[to_type].push_back(to_wire);
        }
    }
    for (auto& [type, wires] : result.wires_by_type) {
        (void)type;
        std::sort(wires.begin(), wires.end());
        wires.erase(std::unique(wires.begin(), wires.end()), wires.end());
    }
    return result;
}

bool sameEntry(const fpga::CBType::ResolvedJump& left,
               const fpga::CBType::ResolvedJump& right)
{
    return left.delta.x == right.delta.x && left.delta.y == right.delta.y
        && left.target_cb_type_id == right.target_cb_type_id
        && left.dsts.jump == right.dsts.jump
        && left.dst_wires == right.dst_wires
        && left.target_tile_coord == right.target_tile_coord;
}

bool sameEntries(const std::vector<fpga::CBType::ResolvedJump>& left,
                 const std::vector<fpga::CBType::ResolvedJump>& right)
{
    return left.size() == right.size()
        && std::equal(left.begin(), left.end(), right.begin(), sameEntry);
}

struct ProvenancePath
{
    bool found = false;
    std::vector<size_t> lines;
};

ProvenancePath findRawPath(const fpga::Device& device, const RawTileConn& raw,
                           const fpga::Tile& source, const fpga::CBType& source_base,
                           int src_node, const fpga::Tile& target,
                           const fpga::CBType& target_base, int dst_node)
{
    struct Item
    {
        fpga::Coord coord;
        std::string type;
        std::string wire;
        int depth = 0;
        std::vector<size_t> lines;
    };

    auto source_wires_it = raw.wires_by_type.find(source_base.name);
    if (source_wires_it == raw.wires_by_type.end()) {
        return {};
    }
    std::deque<Item> queue;
    std::unordered_set<std::string> seen;
    for (const std::string& wire : source_wires_it->second) {
        int node = fpga::testRouteSrcNodeByPhysicalWireName(
            const_cast<fpga::CBType&>(source_base), wire);
        if (node != src_node) {
            continue;
        }
        std::string key = stateKey(source.coord, source_base.name, wire);
        if (seen.insert(key).second) {
            queue.push_back(Item{source.coord, source_base.name, wire, 0, {}});
        }
    }

    constexpr int max_depth = 64;
    while (!queue.empty()) {
        Item item = std::move(queue.front());
        queue.pop_front();
        if (item.coord.x == target.coord.x && item.coord.y == target.coord.y
            && item.type == target_base.name
            && fpga::testRouteDstNodeByPhysicalWireName(
                const_cast<fpga::CBType&>(target_base), item.wire) == dst_node) {
            return ProvenancePath{true, std::move(item.lines)};
        }
        if (item.depth >= max_depth) {
            continue;
        }
        auto edges_it = raw.edges.find(graphKey(item.type, item.wire));
        if (edges_it == raw.edges.end()) {
            continue;
        }
        for (const RawEdge& edge : edges_it->second) {
            fpga::Coord next{item.coord.x + edge.delta.x, item.coord.y + edge.delta.y};
            if (next.x < 0 || next.y < 0 || next.x >= device.size_width || next.y >= device.size_height) {
                continue;
            }
            const fpga::Tile& grid_tile = device.tile_grid[next.y * device.size_width + next.x];
            if (!grid_tile.tile_type || grid_tile.tile_type->name != edge.to_type) {
                continue;
            }
            std::string key = stateKey(next, edge.to_type, edge.to_wire);
            if (!seen.insert(key).second) {
                continue;
            }
            std::vector<size_t> path_lines = item.lines;
            path_lines.push_back(edge.line);
            queue.push_back(Item{next, edge.to_type, edge.to_wire,
                                 item.depth + 1, std::move(path_lines)});
        }
    }
    return {};
}

fpga::Tile* representativeTile(fpga::Device& device, uint16_t type_id)
{
    for (auto& tile_ref : device.tile_grid) {
        fpga::Tile& tile = tile_ref;
        if (tile.cb_type && tile.cb_type->type_id == type_id
            && tile.coord == tile.cb_coord) {
            return &tile;
        }
    }
    return nullptr;
}

fpga::Tile* targetTile(fpga::Device& device, const fpga::Tile& source,
                       const fpga::CBType::ResolvedJump& entry)
{
    fpga::Coord origin = entry.target_tile_coord ? source.coord : source.cb_coord;
    fpga::Coord expected{origin.x + entry.delta.x, origin.y + entry.delta.y};
    fpga::Tile* attached = nullptr;
    for (auto& tile_ref : device.tile_grid) {
        fpga::Tile& tile = tile_ref;
        if (!tile.cb_type || baseTypeId(*tile.cb_type) != entry.target_cb_type_id) {
            continue;
        }
        if (entry.target_tile_coord) {
            if (tile.coord == expected) {
                return &tile;
            }
            continue;
        }
        if (tile.cb_coord != expected) {
            continue;
        }
        if (tile.coord == tile.cb_coord) {
            return &tile;
        }
        attached = &tile;
    }
    return attached;
}

void loadA7Device(fpga::Device& device, const std::filesystem::path& db)
{
    fpga::TechMap cb_map = makeCbMap();
    for (const std::string& type : routeCbTypes()) {
        std::filesystem::path filename = db / ("tile_type_" + type + ".json");
        if (std::filesystem::exists(filename)) {
            device.loadCBFromSpec(filename.string(), cb_map);
        }
    }

    std::vector<std::filesystem::path> specs;
    for (const auto& entry : std::filesystem::directory_iterator(db)) {
        if (entry.is_regular_file()
            && entry.path().filename().string().rfind("tile_type_", 0) == 0
            && entry.path().extension() == ".json") {
            specs.push_back(entry.path());
        }
    }
    std::sort(specs.begin(), specs.end());
    fpga::TechMap tile_map = makeTileMap();
    for (int pass = 0; pass != 2; ++pass) {
        for (const std::filesystem::path& spec : specs) {
            device.loadTypeFromSpec(spec.string(), tile_map);
        }
    }
    device.loadFromSpec((db / "tilegrid.json").string(),
                        (db / "package_pins.csv").string());
}

void checkFocusedBackwardIndex(fpga::Device& device, const RawTileConn& raw)
{
    fpga::Tile* target = device.getTile(115, 120);
    fpga::Tile* source = device.getTile(121, 120);
    require(target && target->cb_type, "focused target tile has no crossbar");
    require(source && source->cb_type, "focused source tile has no crossbar");

    const uint16_t target_base_id = baseTypeId(*target->cb_type);
    const uint16_t source_base_id = baseTypeId(*source->cb_type);
    require(target_base_id < device.cb_types.size(), "focused target has invalid base type");
    require(source_base_id < device.cb_types.size(), "focused source has invalid base type");
    fpga::CBType& target_base = device.cb_types[target_base_id];
    fpga::CBType& source_base = device.cb_types[source_base_id];
    int target_dst = fpga::testRouteDstNodeByPhysicalWireName(target_base, "WW2END0");
    int source_src = fpga::testRouteSrcNodeByPhysicalWireName(source_base, "WW2BEG0");
    require(target_dst >= 0, "focused WW2END0 is not a switchable destination");
    require(source_src >= 0, "focused WW2BEG0 is not a structural source");

    ProvenancePath raw_path = findRawPath(device, raw, *source, source_base,
        source_src, *target, target_base, target_dst);
    require(raw_path.found,
        "raw tileconn graph does not contain focused WW2BEG0 -> WW2END0 chain");

    bool found_source = false;
    size_t incoming = 0;
    std::cout << "focused backward index target=(115,120) dst=" << target_dst
              << " WW2END0 raw_lines=" << raw_path.lines.size() << '\n';
    constexpr int reverse_radius = 12;
    for (int y = target->coord.y - reverse_radius;
         y <= target->coord.y + reverse_radius; ++y) {
        for (int x = target->coord.x - reverse_radius;
             x <= target->coord.x + reverse_radius; ++x) {
            fpga::Tile* candidate_ptr = device.getTile(x, y);
            if (!candidate_ptr || !candidate_ptr->cb_type) {
                continue;
            }
            fpga::Tile& candidate = *candidate_ptr;
            for (const auto& [src_node, entries] : candidate.cb_type->dst_by_src.values) {
                if (entries.empty()) {
                    continue;
                }
                for (const fpga::TileJumpTarget& resolved :
                     device.resolveJumpTargets(candidate, src_node)) {
                    if (resolved.tile != target || resolved.dst_node != target_dst) {
                        continue;
                    }
                    const std::string* source_name =
                        candidate.cb_type->nodeName(fpga::CB_NODE_SRC, src_node);
                    std::cout << "  source=(" << candidate.coord.x << ',' << candidate.coord.y
                              << ") src=" << src_node << ' '
                              << (source_name ? *source_name : std::string{"<unnamed>"}) << '\n';
                    ++incoming;
                    found_source |= candidate.coord == source->coord && src_node == source_src;
                }
            }
        }
    }
    require(incoming != 0, "focused WW2END0 has an empty constructed backward index");
    require(found_source,
        "constructed backward index omits (121,120)/WW2BEG0 for (115,120)/WW2END0");
}

void checkFocusedAdjacentEastBackwardIndex(fpga::Device& device,
                                           const RawTileConn& raw)
{
    fpga::Tile* source = device.getTile(31, 61);
    fpga::Tile* target = device.getTile(32, 61);
    require(source && source->cb_type,
        "focused adjacent-east source tile has no crossbar");
    require(target && target->cb_type,
        "focused adjacent-east target tile has no crossbar");

    const uint16_t target_base_id = baseTypeId(*target->cb_type);
    require(target_base_id < device.cb_types.size(),
        "focused adjacent-east target has invalid base type");
    fpga::CBType& target_base = device.cb_types[target_base_id];
    int target_dst = fpga::testRouteDstNodeByPhysicalWireName(
        target_base, "ER1END0");
    require(target_dst >= 0,
        "focused adjacent-east ER1END0 is not a switchable destination");

    const auto raw_edges = raw.edges.find(graphKey("INT_L", "ER1BEG0"));
    require(raw_edges != raw.edges.end()
            && std::any_of(raw_edges->second.begin(), raw_edges->second.end(),
                [](const RawEdge& edge) {
                    return edge.to_type == "INT_R"
                        && edge.to_wire == "ER1END0"
                        && edge.delta.x == 1 && edge.delta.y == 0;
                }),
        "raw tileconn graph omits focused adjacent ER1BEG0 -> ER1END0");

    pnr::BackwardResolveIndex backward =
        pnr::buildBackwardResolveIndex(device, target->coord, 5);
    pnr::BackwardResolveKey target_key{
        target->coord.x, target->coord.y, target_dst};
    auto incoming = backward.sources.find(target_key);
    bool has_incoming = incoming != backward.sources.end()
        && !incoming->second.empty();
    require(has_incoming == target->incoming_dst_nodes.testBit(target_dst),
        "focused adjacent ER1END0 disagrees between incoming mask and reverse index");

    pnr::BackwardResolveCache shared_cache;
    (void)pnr::buildBackwardResolveIndex(device, fpga::Coord{30, 61}, 5,
                                         {}, &shared_cache);
    pnr::BackwardResolveIndex cached =
        pnr::buildBackwardResolveIndex(device, target->coord, 5,
                                       {}, &shared_cache);
    auto cached_incoming = shared_cache.incoming.find(target_key);
    bool has_cached_incoming = cached_incoming != shared_cache.incoming.end()
        && !cached_incoming->second.empty();
    require(has_cached_incoming == has_incoming,
        "shared reverse cache loses focused adjacent ER1END0 incoming state");

    // The immediate tileconn wire need not itself be switchable. In that case
    // dst_by_src legitimately collapses an upstream source through this wire.
}

// Check both nominal offsets for a boundary jump with a row shift.
// Used by the subtype regression for the real-device boundary source.
void checkOneNumberBoundarySource(fpga::Device& device,
                                  const RawTileConn& raw)
{
    fpga::Tile* source = device.getTile(25, 89);
    fpga::Tile* target = device.getTile(26, 90);
    require(source && source->cb_type,
        "one-number boundary source tile has no crossbar");
    require(target && target->cb_type,
        "one-number boundary target tile has no crossbar");

    const uint16_t source_base_id = baseTypeId(*source->cb_type);
    const uint16_t target_base_id = baseTypeId(*target->cb_type);
    require(source_base_id < device.cb_types.size(),
        "one-number boundary source has invalid base type");
    require(target_base_id < device.cb_types.size(),
        "one-number boundary target has invalid base type");
    fpga::CBType& source_base = device.cb_types[source_base_id];
    fpga::CBType& target_base = device.cb_types[target_base_id];

    int source_src = fpga::testRouteSrcNodeByPhysicalWireName(
        source_base, "EL1BEG_N3");
    int target_dst = fpga::testRouteDstNodeByPhysicalWireName(
        target_base, "EL1END3");
    require(source_src >= 0,
        "EL1BEG_N3 was not classified as a source node");
    require(fpga::jumpDeltaFromIndex(source_src) == target->coord - source->coord,
        "boundary source lost its horizontal or vertical offset when parsed");
    require(source_base.nodeNum(fpga::CB_NODE_LOCAL, "EL1BEG_N3") < 0,
        "EL1BEG_N3 was incorrectly classified as a local node");
    require(target_dst >= 0,
        "EL1END3 was not classified as a destination node");
    require(fpga::jumpDeltaFromIndex(target_dst) == target->coord - source->coord,
        "boundary landing lost its implicit row offset when parsed");

    source_base.ensureDerivedMasks();
    require(source_base.dsts_reaching_src[source_src].jump != NodeMask{},
        "no switchbox destination can drive EL1BEG_N3");

    ProvenancePath raw_path = findRawPath(device, raw, *source, source_base,
        source_src, *target, target_base, target_dst);
    require(raw_path.found,
        "raw tileconn graph omits EL1BEG_N3 -> EL1BEG3 -> EL1END3");

    bool resolved = false;
    for (const fpga::TileJumpTarget& landing :
         device.resolveJumpTargets(*source, source_src)) {
        resolved |= landing.tile == target && landing.dst_node == target_dst;
    }
    require(resolved,
        "source subtype omits EL1BEG_N3 -> EL1BEG3 -> EL1END3");

    pnr::BackwardResolveIndex backward =
        pnr::buildBackwardResolveIndex(device, target->coord, 3);
    pnr::BackwardResolveKey target_key{
        target->coord.x, target->coord.y, target_dst};
    auto incoming = backward.sources.find(target_key);
    bool indexed = incoming != backward.sources.end()
        && std::any_of(incoming->second.begin(), incoming->second.end(),
            [&](const pnr::BackwardResolveSource& candidate) {
                return candidate.tile == source && candidate.src == source_src;
            });
    require(indexed,
        "backward index omits EL1BEG_N3 -> EL1BEG3 -> EL1END3");
}

void checkTopTerminationBackwardIndex(fpga::Device& device,
                                      const RawTileConn& raw)
{
    fpga::Tile* target = device.getTile(58, 1);
    fpga::Tile* source = device.getTile(58, 2);
    require(target && target->cb_type,
        "top-termination target tile has no crossbar");
    require(source && source->cb_type,
        "top-termination source tile has no crossbar");

    const uint16_t target_base_id = baseTypeId(*target->cb_type);
    const uint16_t source_base_id = baseTypeId(*source->cb_type);
    require(target_base_id < device.cb_types.size(),
        "top-termination target has invalid base type");
    require(source_base_id < device.cb_types.size(),
        "top-termination source has invalid base type");
    fpga::CBType& target_base = device.cb_types[target_base_id];
    fpga::CBType& source_base = device.cb_types[source_base_id];
    int target_dst = fpga::testRouteDstNodeByPhysicalWireName(
        target_base, "SS2END0");
    int source_src = fpga::testRouteSrcNodeByPhysicalWireName(
        source_base, "NN2BEG3");
    require(target_dst >= 0,
        "top-termination SS2END0 is not a switchable destination");
    require(source_src >= 0,
        "top-termination NN2BEG3 is not a structural source");

    ProvenancePath raw_path = findRawPath(device, raw, *source, source_base,
        source_src, *target, target_base, target_dst);
    require(raw_path.found,
        "raw tileconn graph omits NN2BEG3 -> top-termination SS2END0");

    bool resolved = false;
    for (const fpga::TileJumpTarget& landing :
         device.resolveJumpTargets(*source, source_src)) {
        resolved |= landing.tile == target && landing.dst_node == target_dst;
    }
    require(resolved,
        "source subtype omits NN2BEG3 -> top-termination SS2END0");

    pnr::BackwardResolveIndex backward =
        pnr::buildBackwardResolveIndex(device, target->coord, 5);
    pnr::BackwardResolveKey target_key{
        target->coord.x, target->coord.y, target_dst};
    auto incoming = backward.sources.find(target_key);
    bool indexed = incoming != backward.sources.end()
        && std::any_of(incoming->second.begin(), incoming->second.end(),
            [&](const pnr::BackwardResolveSource& candidate) {
                return candidate.tile == source && candidate.src == source_src;
            });
    require(indexed,
        "backward index omits NN2BEG3 -> top-termination SS2END0");

    pnr::BackwardResolveCache shared_cache;
    fpga::Coord device_center{
        device.size_width / 2, device.size_height / 2};
    int device_radius = std::max(device.size_width, device.size_height);
    (void)pnr::buildBackwardResolveIndex(
        device, device_center, device_radius, {}, &shared_cache);
    auto shared_incoming = shared_cache.incoming.find(target_key);
    bool shared_indexed = shared_incoming != shared_cache.incoming.end()
        && std::any_of(shared_incoming->second.begin(),
            shared_incoming->second.end(),
            [&](const pnr::BackwardResolveSource& candidate) {
                return candidate.tile == source && candidate.src == source_src;
            });
    require(shared_indexed,
        "shared backward cache omits NN2BEG3 -> top-termination SS2END0");

    pnr::BackwardResolveIndex production_view;
    production_view.center = {69, 18};
    production_view.radius = 57;
    production_view.shared_cache = &shared_cache;
    const std::vector<pnr::BackwardResolveSource>* production_incoming =
        pnr::resolveBackwardSources(production_view, target_key);
    bool production_indexed = production_incoming
        && std::any_of(production_incoming->begin(), production_incoming->end(),
            [&](const pnr::BackwardResolveSource& candidate) {
                return candidate.tile == source && candidate.src == source_src;
            });
    require(production_indexed,
        "production reverse-index view omits NN2BEG3 -> top-termination SS2END0");

    std::cout << "top-termination backward index: source=("
              << source->coord.x << ',' << source->coord.y << ")/"
              << source_src << " NN2BEG3 target=(" << target->coord.x << ','
              << target->coord.y << ")/" << target_dst
              << " SS2END0 raw_lines="
              << raw_path.lines.size()
              << " indexed=true shared=true production_view=true\n";
}

void checkFocusedLongPassThrough(fpga::Device& device, const RawTileConn& raw)
{
    fpga::Tile* source = device.getTile(25, 157);
    fpga::Tile* expected = device.getTile(36, 157);
    require(source && source->cb_type, "focused long-pass source has no crossbar");
    require(expected && expected->cb_type, "focused long-pass target has no crossbar");
    const uint16_t source_base_id = baseTypeId(*source->cb_type);
    const uint16_t target_base_id = baseTypeId(*expected->cb_type);
    fpga::CBType& source_base = device.cb_types[source_base_id];
    fpga::CBType& target_base = device.cb_types[target_base_id];
    int source_node = fpga::testRouteSrcNodeByPhysicalWireName(
        source_base, "EE4BEG0");
    int target_node = fpga::testRouteDstNodeByPhysicalWireName(
        target_base, "EE4END0");
    require(source_node >= 0 && target_node >= 0,
        "focused long-pass endpoint nodes were not loaded");
    ProvenancePath path = findRawPath(device, raw, *source, source_base,
        source_node, *expected, target_base, target_node);
    require(path.found,
        "raw tileconn graph lacks the focused long pass-through path");
    fpga::TileJumpTarget resolved = device.resolveJump(*source, source_node);
    require(resolved.tile == expected && resolved.dst_node == target_node,
        "subtype cache aliased the focused long pass-through endpoint");
}

void checkFocusedLocalTransition(fpga::Device& device, const std::string& phase = {})
{
    // A known numeric local-to-local tile connection must survive subtype construction.
    // This guards dedicated networks embedded in otherwise ordinary routing tiles.
    fpga::Tile* source = device.getTile(132, 112);
    fpga::Tile* target = device.getTile(131, 112);
    require(source && source->cb_type, "focused local source has no crossbar");
    require(target && target->cb_type, "focused local target has no crossbar");
    int source_local = source->cb_type->nodeNum(fpga::CB_NODE_LOCAL, "GCLK_B0_WEST");
    int target_local = target->cb_type->nodeNum(fpga::CB_NODE_LOCAL, "GCLK_L_B0");
    require(source_local >= 0, "focused source local was not loaded");
    require(target_local >= 0, "focused target local was not loaded");
    std::vector<fpga::TileLocalTarget> resolved = device.resolveLocalTargets(*source, source_local);
    require(std::any_of(resolved.begin(), resolved.end(), [&](const fpga::TileLocalTarget& item) {
        return item.tile == target && item.node_type == fpga::CB_NODE_LOCAL
            && item.node == target_local;
    }), "focused numeric local tile connection was lost" +
        (phase.empty() ? std::string{} : " after " + phase));
    int vertical_local = source->cb_type->nodeNum(fpga::CB_NODE_LOCAL, "GCLK_B0");
    require(vertical_local >= 0, "focused vertical local was not loaded");
    resolved = device.resolveLocalTargets(*source, vertical_local);
    require(std::any_of(resolved.begin(), resolved.end(), [&](const fpga::TileLocalTarget& item) {
        return item.tile && item.tile->coord.x == source->coord.x
            && std::abs(item.tile->coord.y - source->coord.y) == 1
            && item.node_type == fpga::CB_NODE_LOCAL && item.node == vertical_local;
    }), "focused numeric vertical local connection was lost" +
        (phase.empty() ? std::string{} : " after " + phase));
}

void checkDeferredLoadsPreserveLocalTransitions(fpga::Device& device,
                                                const std::filesystem::path& db)
{
    // Post-grid dedicated crossbar loads rebuild numeric local links repeatedly.
    // Every rebuild must preserve previously constructed ordinary-tile links.
    fpga::TechMap map = makeCbMap();
    const std::vector<std::string> dedicated = {
        "BRKH_CLK", "CLK_BUFG_BOT_R", "CLK_BUFG_REBUF", "CLK_BUFG_TOP_R",
        "CLK_FEED", "CLK_HROW_BOT_R", "CLK_HROW_TOP_R"};
    for (const std::string& type : dedicated) {
        device.loadCBFromSpec((db / ("tile_type_" + type + ".json")).string(), map);
        checkFocusedLocalTransition(device, type);
    }
    const std::vector<std::string> pass_through = {
        "CLK_MTBF2", "CLK_PMV", "CLK_PMV2", "CLK_PMV2_SVT", "CLK_PMVIOB", "CLK_TERM"};
    for (const std::string& type : pass_through) {
        device.loadCBFromSpec((db / ("tile_type_" + type + ".json")).string(), map, true);
        checkFocusedLocalTransition(device, type);
    }
    for (const std::string& type : routeCbTypes()) {
        if (type.rfind("HCLK_", 0) != 0) {
            continue;
        }
        device.loadCBFromSpec((db / ("tile_type_" + type + ".json")).string(), map);
        checkFocusedLocalTransition(device, type);
    }
}

void checkProgrammableBreakTransit(fpga::Device& device)
{
    auto* source = device.getTile(12, 53);
    auto* bridge = device.getTile(12, 52);
    auto* target = device.getTile(12, 51);
    require(source && bridge && target && source->cb_type && bridge->cb_type && target->cb_type,
        "programmable break fixture has an unloaded crossbar");
    const int arrival = source->cb_type->nodeNum(fpga::CB_NODE_DST, "SE6END2");
    const int out = source->cb_type->nodeNum(fpga::CB_NODE_SRC, "NR1BEG2");
    const int middle_in = bridge->cb_type->nodeNum(fpga::CB_NODE_DST, "BRKH_INT_NR1BEG2");
    const int middle_out = bridge->cb_type->nodeNum(fpga::CB_NODE_SRC, "BRKH_INT_NR1BEG2_SLOW");
    const int end = target->cb_type->nodeNum(fpga::CB_NODE_DST, "NR1END2");
    // The programmable middle PIP must remain an independently leased DST -> SRC.
    require(arrival >= 0 && out >= 0 && middle_in >= 0 && middle_out >= 0 && end >= 0,
        "programmable break endpoint was not classified as a jump");
    require(source->cb_type->dst_src[arrival].jump.testBit(out),
        "source PIP was pruned before the programmable break");
    require(bridge->cb_type->dst_src[middle_in].jump.testBit(middle_out),
        "programmable break PIP missing from dst_src");
    auto first = device.resolveJumpTargets(*source, out);
    require(first.size() == 1 && first[0].tile == bridge && first[0].dst_node == middle_in,
        "first hop skipped or failed to enter the programmable break");
    auto second = device.resolveJumpTargets(*bridge, middle_out);
    require(second.size() == 1 && second[0].tile == target && second[0].dst_node == end,
        "second hop failed to leave the programmable break");
    require(bridge->incoming_dst_nodes.testBit(middle_in) && target->incoming_dst_nodes.testBit(end),
        "programmable break hops missing from incoming masks");
    std::cout << "Programmable break transit: (12,53)/" << out << " -> (12,52)/"
              << middle_in << " -> " << middle_out << " -> (12,51)/" << end << '\n';
}

void checkInternalWireRoles()
{
    using namespace fpga;
    Device device;
    device.size_width = device.grid_spec.size.x = 5;
    device.size_height = device.grid_spec.size.y = 1;
    device.tile_grid.resize(5);
    device.cb_types.resize(3);
    device.last_subtype_build.initial_types = device.cb_types.size();
    auto& local = device.cb_types[0];
    auto& jumper = device.cb_types[1];
    local.type_id = local.base_type_id = 0;
    jumper.type_id = jumper.base_type_id = 1;
    constexpr int internal_src = 2, internal_dst = 3, terminal = 4;
    local.rememberNodeName(CB_NODE_SRC, internal_src, "wire_0");
    local.rememberNodeName(CB_NODE_DST, internal_dst, "wire_0");
    local.local_src[1].jump.setBit(internal_src);
    local.dst_joint[internal_dst].joint.setBit(0);
    local.joint_local[0].local.setBit(terminal);
    local.rememberConnName(CB_NODE_LOCAL, 1, CB_NODE_SRC, internal_src, "local_1", "wire_0");
    local.rememberConnName(CB_NODE_DST, internal_dst, CB_NODE_JOINT, 0, "wire_0", "joint_0");
    local.materializeIntraCbContinuations();
    jumper.dst_by_src[5].push_back({.delta = {1, 0}, .target_cb_type_id = 0,
        .dsts = {NodeMask{0, 1} << internal_dst}});
    auto& outbound = device.cb_types[2];
    outbound = local;
    outbound.type_id = 2;
    outbound.dst_by_src[internal_src].push_back({.delta = {-2, 0}, .target_cb_type_id = 0,
        .dsts = {NodeMask{0, 1} << internal_dst}});
    static constexpr int types[] = {0, 1, 0, 0, 2};
    for (int x = 0; x < 5; ++x) {
        auto& tile = *device.getTile(x, 0);
        tile.coord = {x, 0};
        tile.cb_coord = {x == 3 ? 0 : x, 0};
        tile.cb_type = tile.cb.type = &device.cb_types[types[x]];
    }
    device.rebuildIncomingDstMasks(true);

    const Tile& internal = *device.getTile(0, 0);
    const Tile& landing = *device.getTile(2, 0);
    const auto& converted = *internal.cb_type;
    const int joint = converted.nodeNum(CB_NODE_JOINT, "wire_0");
    require(joint > 0 && converted.local_joint.get(1).joint.testBit(joint) &&
                converted.joint_joint.get(joint).joint.testBit(0),
            "the internal wire did not join both directed PIPs");
    require(!converted.valid_src_nodes.testBit(internal_src) &&
                !converted.valid_dst_nodes.testBit(internal_dst) &&
                converted.dst_by_src[internal_src].empty() && internal.incoming_dst_nodes == NodeMask{},
            "the converted pair remained in the jump topology or presence masks");
    require(converted.conn_names.contains({CB_NODE_LOCAL, 1, CB_NODE_JOINT, uint16_t(joint)}) &&
                converted.conn_names.contains({CB_NODE_JOINT, uint16_t(joint), CB_NODE_JOINT, 0}) &&
                !converted.conn_names.contains({CB_NODE_LOCAL, 1, CB_NODE_SRC, internal_src}),
            "the converted PIPs did not retain their annotations under the JOINT role");
    require(landing.cb_type != internal.cb_type && internal.cb_type == device.getTile(3, 0)->cb_type &&
                landing.incoming_dst_nodes.testBit(internal_dst) &&
                landing.cb_type->nodeNum(CB_NODE_JOINT, "wire_0") < 0 &&
                !landing.cb_type->dst_by_src[internal_src].empty(),
            "a physical jump arrival failed to keep the SRC/DST roles");
    const auto& departure = *device.getTile(4, 0)->cb_type;
    require(departure.nodeNum(CB_NODE_SRC, "wire_0") == internal_src &&
                departure.dst_by_src[internal_src].size() == 2,
            "a physical jump departure failed to keep both landings");
}
// Verify that an incoming physical jump can keep a wire's roles on one Tile without affecting its sibling subtype.
// Called by main for the fpga.subtypes regression.

void checkFixedWireReturnsToSourceCrossbar()
{
    using namespace fpga;
    Device device;
    device.size_width = device.grid_spec.size.x = 3;
    device.size_height = device.grid_spec.size.y = 1;
    device.tile_grid.resize(3);
    device.cb_types.resize(3);
    device.tile_types.resize(3);
    for (int x = 0; x < 3; ++x) {
        auto& type = device.cb_types[x];
        type.type_id = type.base_type_id = uint16_t(x);
        type.name = "crossbar_" + std::to_string(x);
        auto& tile_type = device.tile_types[x];
        tile_type.name = type.name;
        tile_type.num = x;
        auto& tile = *device.getTile(x, 0);
        tile.coord = tile.cb_coord = {x, 0};
        tile.tile_type = &tile_type;
        tile.cb_type = tile.cb.type = &type;
        const int landing = x == 1 ? 0 : 1;
        type.rememberNodeName(CB_NODE_DST, landing, "wire_1");
        type.dst_local[landing].local.setBit(2);
    }
    auto& source_type = device.cb_types[0];
    source_type.rememberNodeName(CB_NODE_SRC, 0, "wire_0");
    source_type.rememberNodeName(CB_NODE_DST, 0, "wire_0");
    source_type.local_src[0].jump.setBit(0);
    source_type.dst_local[0].local.setBit(2);
    device.tileconn_rules = {
        {"crossbar_0", "crossbar_1", {1, 0}, {{"wire_0", "wire_1"}, {"wire_1", "wire_1"}}},
        {"crossbar_1", "crossbar_2", {1, 0}, {{"wire_1", "wire_1"}}},
    };
    for (const auto& rule : device.tileconn_rules) {
        for (const auto& pair : rule.wire_pairs) {
            device.route_wire_graph[graphKey(rule.from_tile_type, pair.from_wire)].push_back(
                {rule.to_tile_type, pair.to_wire, rule.delta, true});
            device.route_wire_graph[graphKey(rule.to_tile_type, pair.to_wire)].push_back(
                {rule.from_tile_type, pair.from_wire, {-rule.delta.x, -rule.delta.y}, true});
        }
    }
    device.applyTileConnSubtypes();
    const Tile& source = *device.getTile(0, 0);
    const Tile& first_landing = *device.getTile(1, 0);
    const auto targets = device.resolveJumpTargets(source, 0);
    const auto has_landing = [&](const Tile& tile, int dst) {
        return std::ranges::any_of(targets, [&](const TileJumpTarget& target) {
            return target.tile == &tile && target.dst_node == dst;
        });
    };
    require(targets.size() == 2 && has_landing(first_landing, 0) && has_landing(source, 1),
            "the fixed wire lost a physical landing or retained a self-landing");
    require(!source.incoming_dst_nodes.testBit(0) && source.incoming_dst_nodes.testBit(1)
                && first_landing.incoming_dst_nodes.testBit(0),
            "incoming DST masks disagree with the filtered fixed wire");
    auto backward = pnr::buildBackwardResolveIndex(device, source.coord, 2);
    const auto has_predecessor = [&](const Tile& tile, int dst) {
        const auto* previous = pnr::resolveBackwardSources(
            backward, {tile.coord.x, tile.coord.y, dst});
        return previous && std::ranges::any_of(*previous, [&](const auto& edge) {
            return edge.tile == &source && edge.src == 0;
        });
    };
    require(!has_predecessor(source, 0) && has_predecessor(source, 1)
                && has_predecessor(first_landing, 0),
            "reverse search lost a physical jump or retained the self-landing");
}
// Verify that a fixed wire has two physical landings and no self-landing in either direction.
// Called by main for the fpga.subtypes regression.

void runA7SubtypeReverseTest()
{
    const std::filesystem::path db =
        std::filesystem::path(SCALEPNR_SOURCE_DIR) / "tests/prjxray/db";
    require(std::filesystem::exists(db / "tileconn.json"),
        "A7 database is not prepared at " + db.string());

    RawTileConn raw = loadRawTileConn(db / "tileconn.json");
    fpga::Device& device = fpga::Device::current();
    loadA7Device(device, db);
    const fpga::SubtypeBuildStats& stats = device.last_subtype_build;

    auto* logic = device.getTile(13, 148);
    require(logic && logic->tile_type && logic->tile_type->name == "CLBLM_R",
            "expected the CLBLM_R attached to the tested register Takeoffs");
    const auto primary = logic->getOutputPinNodes("FDRE", "Q", 12);
    const auto secondary = logic->getOutputPinNodes("FDRE", "Q", 76);
    require(primary != NodeMask{} && secondary != NodeMask{} &&
            (primary & secondary) == NodeMask{} &&
            primary == logic->tile_type->pin_map.getNodesForPin(fpga::TILE_PIN_OUTPUT, "DQ", 0) &&
            secondary == logic->tile_type->pin_map.getNodesForPin(fpga::TILE_PIN_OUTPUT, "DMUX", 0),
            "DFF and D5FF must have separate Takeoffs through DQ and DMUX");
    require(logic->getNodeNum("FDRE", "Q", 12) == 197 &&
            logic->getNodeNum("FDRE", "Q", 76) == 213,
            "numeric register pin lookup disagrees with the site pin lookup");

    checkFocusedBackwardIndex(device, raw);
    checkFocusedAdjacentEastBackwardIndex(device, raw);
    checkOneNumberBoundarySource(device, raw);
    checkTopTerminationBackwardIndex(device, raw);
    checkSharedSubtypeData(device);
    checkFocusedLongPassThrough(device, raw);
    checkFocusedLocalTransition(device);
    checkProgrammableBreakTransit(device);

    require(stats.created_subtypes != 0, "A7 load created no routing subtypes");
    require(stats.created_subtypes <= 1500,
        "A7 subtype count inflated to " + std::to_string(stats.created_subtypes));
    require(stats.signature_misses <= 7000,
        "A7 subtype signature misses inflated to " + std::to_string(stats.signature_misses));
    const double construction_seconds = stats.elapsed_seconds;
    require(stats.final_types == stats.initial_types + stats.created_subtypes,
        "reported subtype count does not match CBType storage growth");

    std::unordered_set<uint16_t> used_types;
    for (const auto& tile_ref : device.tile_grid) {
        if (tile_ref.cb_type) {
            used_types.insert(tile_ref.cb_type->type_id);
        }
    }

    size_t checked_subtypes = 0;
    size_t checked_sources = 0;
    size_t changed_sources = 0;
    size_t checked_connections = 0;
    size_t checked_internal_connections = 0;
    size_t provenance_lines = 0;
    std::unordered_map<std::string, std::unordered_set<std::string>> internal_wires;
    auto declared_internal_wire = [&](const std::string& type, const std::string& wire) {
        auto [it, inserted] = internal_wires.try_emplace(type);
        if (inserted) {
            std::ifstream input(db / ("tile_type_" + type + ".json"));
            Json::Value root;
            Json::Reader reader;
            require(input && reader.parse(input, root), "cannot read physical PIPs for " + type);
            std::unordered_set<std::string> inputs, outputs;
            for (const auto& pip : root["pips"]) {
                inputs.insert(pip["dst_wire"].asString());
                outputs.insert(pip["src_wire"].asString());
            }
            for (const auto& name : inputs)
                if (outputs.contains(name)) it->second.insert(name);
        }
        return it->second.contains(wire);
    };
    for (const fpga::CBType& subtype : device.cb_types) {
        if (subtype.type_id < stats.initial_types) {
            continue;
        }
        require(used_types.contains(subtype.type_id),
            "generated subtype " + std::to_string(subtype.type_id) + " is unused");
        require(subtype.base_type_id < stats.initial_types,
            "generated subtype has invalid base type " + std::to_string(subtype.base_type_id));
        fpga::Tile* source = representativeTile(device, subtype.type_id);
        require(source != nullptr,
            "generated subtype " + std::to_string(subtype.type_id) + " has no physical representative tile");
        const fpga::CBType& base = device.cb_types[subtype.base_type_id];
        ++checked_subtypes;

        for (const auto& [src_node, entries] : subtype.dst_by_src.values) {
            // Read-only enumeration must not turn a sparse subtype into 4096 empty slots.
            require(!entries.empty(), "generated subtype retains an empty source mapping: "
                + std::to_string(subtype.type_id) + "/" + std::to_string(src_node));
            ++checked_sources;
            if (!sameEntries(entries, base.dst_by_src[src_node])) {
                ++changed_sources;
            }
            for (const fpga::CBType::ResolvedJump& entry : entries) {
                require(entry.target_cb_type_id < stats.initial_types,
                    "subtype target references another generated subtype");
                fpga::Tile* target = targetTile(device, *source, entry);
                require(target != nullptr,
                    "subtype " + std::to_string(subtype.type_id) + " src "
                        + std::to_string(src_node) + " has no target tile for delta ("
                        + std::to_string(entry.delta.x) + "," + std::to_string(entry.delta.y) + ")");
                const fpga::CBType& target_base = device.cb_types[entry.target_cb_type_id];
                entry.dsts.jump.for_each_set_bit([&](int dst_node) {
                    require(target != source || src_node != dst_node,
                            "a populated Crossbar retains a same-ID self-landing");
                    if (entry.delta.x == 0 && entry.delta.y == 0) {
                        // Identity within a CB has no tileconn source line.
                        // Independently prove both PIP roles use the SAME raw
                        // physical wire, not merely equal numeric node IDs.
                        bool physical_identity = false;
                        for (const auto& [wire, src] : base.src_nodes_by_name) {
                            auto dst = target_base.dst_nodes_by_name.find(wire);
                            if (src == src_node && dst != target_base.dst_nodes_by_name.end() &&
                                dst->second == dst_node && declared_internal_wire(base.name, wire)) {
                                physical_identity = true;
                                break;
                            }
                        }
                        if (physical_identity) {
                            require(target == source && base.type_id == target_base.type_id,
                                    "same-wire continuation crossed Crossbar types");
                            ++checked_internal_connections;
                            ++checked_connections;
                            return false;
                        }
                        // Distinct wires in one Crossbar may be connected by a returning Tileconn path.
                    }
                    ProvenancePath path = findRawPath(device, raw, *source, base,
                        src_node, *target, target_base, dst_node);
                    const std::string* source_name =
                        subtype.nodeName(fpga::CB_NODE_SRC, src_node);
                    const std::string* target_name =
                        target_base.nodeName(fpga::CB_NODE_DST, dst_node);
                    require(path.found,
                        "no tileconn database path for subtype " + std::to_string(subtype.type_id)
                            + " base '" + base.name + "' at (" + std::to_string(source->coord.x)
                            + "," + std::to_string(source->coord.y) + ") src="
                            + std::to_string(src_node) + " '"
                            + (source_name ? *source_name : std::string{"<unnamed>"})
                            + "' to base '" + target_base.name
                            + "' at (" + std::to_string(target->coord.x) + ","
                            + std::to_string(target->coord.y) + ") dst="
                            + std::to_string(dst_node) + " '"
                            + (target_name ? *target_name : std::string{"<unnamed>"}) + "'");
                    require(!path.lines.empty(),
                        "resolved subtype connection has no responsible tileconn source line");
                    provenance_lines += path.lines.size();
                    ++checked_connections;
                    return false;
                });
            }
        }
    }

    require(checked_subtypes == stats.created_subtypes,
        "not every generated subtype was reverse-tested");
    require(checked_connections != 0, "no subtype connections were reverse-tested");
    checkDeferredLoadsPreserveLocalTransitions(device, db);
    device.activateDeferredCBTypes();
    checkProgrammableBreakTransit(device);
    checkTopTerminationBackwardIndex(device, raw);
    std::cout << "A7 subtype reverse test: base_types=" << stats.initial_types
              << " subtypes=" << checked_subtypes
              << " specialized_tiles=" << stats.specialized_tiles
              << " sources=" << checked_sources
              << " changed_sources=" << changed_sources
              << " connections=" << checked_connections
              << " internal_connections=" << checked_internal_connections
              << " provenance_lines=" << provenance_lines
              << " signature_hits=" << stats.signature_hits
              << " signature_misses=" << stats.signature_misses
              << " phase_seconds=" << stats.signature_seconds << ','
              << stats.candidate_copy_seconds << ',' << stats.mapping_seconds << ','
              << stats.target_search_seconds << ','
              << stats.dedup_seconds
              << " build_seconds=" << stats.elapsed_seconds << '\n';
    // Keep the performance requirement, but do not let a slow database load
    // prevent checking the provenance of every new internal connection.
    require(construction_seconds <= 300.0,
        "subtype construction took " + std::to_string(construction_seconds) + " seconds");
}
// Verify the Artix-7 device's subtype connectivity and packed register endpoints.
// Called by main for the fpga.subtypes regression.

}

int main()
{
    try {
        checkInternalWireRoles();
        checkFixedWireReturnsToSourceCrossbar();
        runA7SubtypeReverseTest();
    }
    catch (const std::exception& error) {
        std::cerr << "subtype_test failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
// Run the synthetic wire-role and return-tap cases and the installed database topology audit.
// Called by the fpga.subtypes CTest entry.
