#include "Crossbar.h"
#include "JumpEncoding.h"

#include <array>
#include <bit>
#include <cctype>
#include <cstdlib>
#include <limits>
#include <type_traits>
#include <utility>

using namespace fpga;

namespace {

// Joint selection needs only the first common bit, not a materialized mask.
// Inspect words in the same order as (left & right).firstSetBit().
int firstCommonJoint(const NodeMask& left, const NodeMask& right)
{
    for (int word = 0; word < NodeMask::words_count; ++word) {
        const auto common = left.words[word] & right.words[word];
        if (common != 0) return word * 128 + NodeMask::ctz128(common);
    }
    return -1;
}

// Content hashes are used only while loading, never to choose routing edges.
size_t combineCommonHash(size_t seed, size_t value)
{
    return seed ^ (value + 0x9e3779b97f4a7c15ULL + (seed << 6) + (seed >> 2));
}

// Map hashes ignore insertion order; sequence hashes preserve it for exact equality.
template<typename T>
size_t commonDataHash(const T& value)
{
    if constexpr (std::is_integral_v<T>) {
        return std::hash<T>{}(value);
    }
    else if constexpr (std::is_same_v<T, std::string>) {
        return std::hash<std::string>{}(value);
    }
    else if constexpr (std::is_same_v<T, InternedString>) {
        return std::hash<std::string_view>{}(value.view());
    }
    else if constexpr (std::is_same_v<T, NodeMask>) {
        size_t hash = 0;
        for (__uint128_t word : value.words) {
            hash = combineCommonHash(hash, static_cast<uint64_t>(word));
            hash = combineCommonHash(hash, static_cast<uint64_t>(word >> 64));
        }
        return hash;
    }
    else if constexpr (std::is_same_v<T, CBNodeState>) return commonDataHash(value.nodes);
    else if constexpr (std::is_same_v<T, Coord>) {
        return combineCommonHash(commonDataHash(value.x), commonDataHash(value.y));
    }
    else if constexpr (std::is_same_v<T, CBNodeNameKey>) return CBNodeNameKeyHash{}(value);
    else if constexpr (std::is_same_v<T, CBConnNameKey>) return CBConnNameKeyHash{}(value);
    else if constexpr (std::is_same_v<T, CBConnName>) {
        return combineCommonHash(commonDataHash(value.from), commonDataHash(value.to));
    }
    else if constexpr (std::is_same_v<T, CBType::ResolvedJump>) {
        size_t hash = combineCommonHash(commonDataHash(value.delta), value.target_cb_type_id);
        hash = combineCommonHash(hash, commonDataHash(value.node));
        hash = combineCommonHash(hash, commonDataHash(value.wire));
        return combineCommonHash(hash, value.target_tile_coord);
    }
    else if constexpr (std::is_same_v<T, CBType::ResolvedLocal>) {
        size_t hash = combineCommonHash(commonDataHash(value.delta), value.target_cb_type_id);
        hash = combineCommonHash(hash, value.target_node_type);
        return combineCommonHash(hash, commonDataHash(value.target_nodes));
    }
    else if constexpr (requires { typename T::mapped_type; }) {
        size_t hash = value.size();
        for (const auto& [key, mapped] : value) {
            hash += combineCommonHash(commonDataHash(key), commonDataHash(mapped));
        }
        return hash;
    }
    else {
        size_t hash = value.size();
        for (const auto& entry : value) hash = combineCommonHash(hash, commonDataHash(entry));
        return hash;
    }
}

// Encode a jump axis for the numeric SRC/DST index used by routing.
constexpr int encodeSigned4(int value)
{
    return value & 0xf;
}

// Convert a loaded direction and length into the displacement used by parseNode.
Coord directionDelta(int dir, int length)
{
    switch (dir & 7) {
        case 0: return Coord{0, -length};
        case 1: return Coord{length, -length};
        case 2: return Coord{length, 0};
        case 3: return Coord{length, length};
        case 4: return Coord{0, length};
        case 5: return Coord{-length, length};
        case 6: return Coord{-length, 0};
        case 7: return Coord{-length, -length};
    }
    return {};
}

// Key one displacement for the loader priority-mask table.
uint16_t jumpDeltaKey(int dx, int dy)
{
    return static_cast<uint16_t>((encodeSigned4(dx) << 4) | encodeSigned4(dy));
}

// Match SRC and DST spellings of one physical lane during loading.
std::string jumpLaneKey(std::string name)
{
    if (size_t pos = name.find("SRC"); pos != std::string::npos) {
        name.replace(pos, 3, "JUMP");
    }
    if (size_t pos = name.find("DST"); pos != std::string::npos) {
        name.replace(pos, 3, "JUMP");
    }
    return name;
}

// Recognize normalized SRC/DST role tokens during wire parsing.
bool hasNodeTypeMarker(const std::string& name, const char* marker)
{
    // Match normalized role tokens without treating ordinary embedded text as a node role.
    constexpr size_t marker_size = 3;
    for (size_t pos = name.find(marker); pos != std::string::npos;
         pos = name.find(marker, pos + marker_size)) {
        bool left_boundary = pos == 0
            || !std::isalpha(static_cast<unsigned char>(name[pos - 1]));
        size_t end = pos + marker_size;
        bool right_boundary = end == name.size()
            || !std::isalpha(static_cast<unsigned char>(name[end]));
        if (left_boundary && right_boundary) {
            return true;
        }
    }
    return false;
}

// Scale one target component into the angle-priority bucket range.
constexpr int scaledDirectionAxis(int value, int max_abs)
{
    if (value == 0 || max_abs == 0) {
        return 0;
    }
    int scaled = (std::abs(value) * 7 + max_abs / 2) / max_abs;
    if (scaled == 0) {
        scaled = 1;
    }
    return value < 0 ? -scaled : scaled;
}

// Bucket a route target displacement before orderedSrcNodes lookup.
void jumpTargetBucket(Coord diff, int& target_dx, int& target_dy)
{
    int abs_x = std::abs(diff.x);
    int abs_y = std::abs(diff.y);
    int max_abs = abs_x > abs_y ? abs_x : abs_y;
    target_dx = scaledDirectionAxis(diff.x, max_abs);
    target_dy = scaledDirectionAxis(diff.y, max_abs);
}

using JumpBucket = CBType::AngleBucket;

// Classify a dot product for exact angle comparison during priority setup.
int angleHalf(int dot)
{
    if (dot > 0) {
        return 0;
    }
    if (dot == 0) {
        return 1;
    }
    return 2;
}

// Rank two jump shapes for the precomputed angle-order table.
bool jumpBucketBefore(const JumpBucket& lhs, const JumpBucket& rhs, int target_dx, int target_dy)
{
    int lhs_dot = lhs.dx * target_dx + lhs.dy * target_dy;
    int rhs_dot = rhs.dx * target_dx + rhs.dy * target_dy;
    int lhs_cross = std::abs(lhs.dx * target_dy - lhs.dy * target_dx);
    int rhs_cross = std::abs(rhs.dx * target_dy - rhs.dy * target_dx);
    int lhs_half = angleHalf(lhs_dot);
    int rhs_half = angleHalf(rhs_dot);
    if (lhs_half != rhs_half) {
        return lhs_half < rhs_half;
    }

    // Compare atan2(|cross|, dot) exactly. For angles beyond 90 degrees,
    // a larger |cross| / -dot ratio is closer to the target direction.
    if (lhs_half == 0) {
        int lhs_ratio = lhs_cross * rhs_dot;
        int rhs_ratio = rhs_cross * lhs_dot;
        if (lhs_ratio != rhs_ratio) {
            return lhs_ratio < rhs_ratio;
        }
    }
    else if (lhs_half == 2) {
        int lhs_ratio = lhs_cross * -rhs_dot;
        int rhs_ratio = rhs_cross * -lhs_dot;
        if (lhs_ratio != rhs_ratio) {
            return lhs_ratio > rhs_ratio;
        }
    }

    int lhs_length = std::abs(lhs.dx) + std::abs(lhs.dy);
    int rhs_length = std::abs(rhs.dx) + std::abs(rhs.dy);
    if (lhs_length != rhs_length) {
        return lhs_length < rhs_length;
    }
    if (lhs.dx != rhs.dx) {
        return lhs.dx < rhs.dx;
    }
    return lhs.dy < rhs.dy;
}

// Enumerate indexed jump shapes before direction-specific ordering.
std::array<JumpBucket, 224> makeJumpBucketOrder()
{
    std::array<JumpBucket, 224> order{};
    size_t index = 0;
    for (int length = 1; length <= 7; ++length) {
        for (int dx = -length; dx <= length; ++dx) {
            for (int dy = -length; dy <= length; ++dy) {
                if (dx == 0 && dy == 0) {
                    continue;
                }
                if (std::max(std::abs(dx), std::abs(dy)) != length) {
                    continue;
                }
                order[index++] = JumpBucket{
                    static_cast<int8_t>(dx), static_cast<int8_t>(dy),
                    static_cast<uint16_t>(jumpIndexForDelta(dx, dy, 0))};
            }
        }
    }
    return order;
}

// Expose that base jump order to priorityBucketOrder initialization.
const std::array<JumpBucket, 224>& jumpBucketOrder()
{
    static const std::array<JumpBucket, 224> order = makeJumpBucketOrder();
    return order;
}

// Build one target-direction order for orderedSrcNodes.
std::array<JumpBucket, 224> makePriorityBucketOrder(int target_dx, int target_dy)
{
    const std::array<JumpBucket, 224>& base = jumpBucketOrder();
    std::array<JumpBucket, 224> ordered{};
    std::array<bool, 224> used{};
    for (size_t out = 0; out < ordered.size(); ++out) {
        size_t best = base.size();
        for (size_t index = 0; index < base.size(); ++index) {
            if (!used[index]
                && (best == base.size()
                    || jumpBucketBefore(base[index], base[best], target_dx, target_dy))) {
                best = index;
            }
        }
        used[best] = true;
        ordered[out] = base[best];
    }
    return ordered;
}

// Read the precomputed target-direction order during SRC selection.
const std::array<JumpBucket, 224>& priorityBucketOrder(int target_dx, int target_dy)
{
    static const std::array<std::array<JumpBucket, 224>, 225> orders = [] {
        std::array<std::array<JumpBucket, 224>, 225> result{};
        for (int dx = -7; dx <= 7; ++dx) {
            for (int dy = -7; dy <= 7; ++dy) {
                result[static_cast<size_t>((dx + 7) * 15 + (dy + 7))] =
                    makePriorityBucketOrder(dx, dy);
            }
        }
        return result;
    }();
    return orders[static_cast<size_t>((target_dx + 7) * 15 + (target_dy + 7))];
}

// Translate a parsed length code while parseNode builds jump IDs.
// Used by parseNode for the indexed technology-map length list.
int mappedJumpLength(int first_id, const std::vector<std::string>& lengths)
{
    if (first_id >= 0 && first_id < static_cast<int>(lengths.size())) {
        return atoi(lengths[first_id].c_str());
    }
    if (first_id == 4 && lengths.size() > 2) {
        return atoi(lengths[2].c_str());
    }
    if (first_id == 6 && lengths.size() > 3) {
        return atoi(lengths[3].c_str());
    }
    return first_id;
}

// Remove a tile-type prefix before loader name classification.
std::string stripTypePrefix(std::string name, const std::string& type_name)
{
    std::string prefix = type_name + "_";
    if (!type_name.empty() && name.rfind(prefix, 0) == 0) {
        name.erase(0, prefix.size());
    }
    return name;
}

// Enable one selected loader PIP diagnostic from an environment filter.
bool debugCBPairMatches(const std::string& a, const std::string& b)
{
    const char* value = std::getenv("SCALEPNR_DEBUG_CB_PAIR");
    if (!value || !*value) {
        return false;
    }
    std::string text = a + "->" + b;
    return text.find(value) != std::string::npos || a.find(value) != std::string::npos || b.find(value) != std::string::npos;
}

// Read numeric loader diagnostics without changing routing behavior.
int debugEnvInt(const char* name, int fallback = -1)
{
    const char* value = std::getenv(name);
    if (!value || !*value) {
        return fallback;
    }
    return atoi(value);
}

// Remove a type qualifier for route annotations and diagnostics.
std::string nodeDisplayName(std::string name)
{
    size_t pos = name.find('.');
    if (pos != std::string::npos) {
        name.erase(0, pos + 1);
    }
    return name;
}

// Rank aliases when the loader retains one displayed node or edge name.
int techMapAnnotationScore(const std::string& name, const TechMap& map)
{
    if (map.size() < 3) {
        return 3;
    }
    int best = 3;
    for (const auto& expr : map[2]) {
        if (expr.size() < 2 || expr[0].empty() || expr[0][0].empty()
            || expr[1].empty() || expr[1][0].empty()) {
            continue;
        }
        const std::string& token = expr[0][0][0];
        if (token.empty() || name.find(token) == std::string::npos) {
            continue;
        }
        best = std::min(best, atoi(expr[1][0][0].c_str()));
    }
    return best;
}

// Store a typed numeric node alias while loadFromSpec parses PIPs.
void rememberNodeName(CBType& type, CBNodeNameType node_type, int value, const std::string& name, const TechMap& map)
{
    if (value < 0 || value >= CB_MAX_NODES) {
        return;
    }
    std::string display_name = nodeDisplayName(name);
    if (display_name.empty()) {
        return;
    }
    CBNodeNameKey key{static_cast<uint16_t>(node_type), static_cast<uint16_t>(value)};
    auto [it, inserted] = type.node_names.try_emplace(key, display_name);
    if (!inserted && techMapAnnotationScore(display_name, map) < techMapAnnotationScore(it->second, map)) {
        it->second = display_name;
    }

    auto remember_reverse = [&](auto& reverse_map) {
        reverse_map.try_emplace(name, static_cast<uint16_t>(value));
        reverse_map.try_emplace(display_name, static_cast<uint16_t>(value));
    };
    if (node_type == CB_NODE_LOCAL) {
        remember_reverse(type.local_nodes_by_name);
    }
    if (node_type == CB_NODE_SRC) {
        remember_reverse(type.src_nodes_by_name);
    }
    if (node_type == CB_NODE_DST) {
        remember_reverse(type.dst_nodes_by_name);
    }
    if (node_type == CB_NODE_JOINT) {
        remember_reverse(type.joint_nodes_by_name);
    }
}

// Retain a directed PIP alias and direct SRC reachability during loading.
void rememberConnName(CBType& type, CBNodeNameType from_type, int from_value,
                      CBNodeNameType to_type, int to_value,
                      const std::string& from_name, const std::string& to_name,
                      const TechMap& map)
{
    if (from_value < 0 || from_value >= CB_MAX_NODES || to_value < 0 || to_value >= CB_MAX_NODES) {
        return;
    }
    CBConnName conn{nodeDisplayName(from_name), nodeDisplayName(to_name)};
    if (conn.from.empty() || conn.to.empty()) {
        return;
    }

    CBConnNameKey key{
        static_cast<uint16_t>(from_type),
        static_cast<uint16_t>(from_value),
        static_cast<uint16_t>(to_type),
        static_cast<uint16_t>(to_value)
    };
    auto same = [&](const CBConnName& old) {
        return old.from == conn.from && old.to == conn.to;
    };
    const auto known = type.conn_names.find(key);
    if (known == type.conn_names.end() ||
        std::find_if(known->second.begin(), known->second.end(), same) == known->second.end()) {
        auto& conns = type.conn_names[key];
        int new_score = techMapAnnotationScore(conn.from, map) + techMapAnnotationScore(conn.to, map);
        auto insert_pos = std::find_if(conns.begin(), conns.end(), [&](const CBConnName& old) {
            int old_score = techMapAnnotationScore(old.from, map) + techMapAnnotationScore(old.to, map);
            return new_score < old_score;
        });
        conns.insert(insert_pos, conn);
    }

    if (to_type == CB_NODE_SRC) {
        CBNodeNameKey from_key{static_cast<uint16_t>(from_type), static_cast<uint16_t>(from_value)};
        auto& srcs = type.outgoing_srcs[from_key];
        uint16_t src = static_cast<uint16_t>(to_value);
        if (std::find(srcs.begin(), srcs.end(), src) == srcs.end()) {
            srcs.push_back(src);
        }
    }
}

}

// Reuse the forward hop-shape order when ranking reverse physical arrivals.
uint16_t CBType::anglePriorityRank(Coord target_delta, Coord hop_delta)
{
    int target_dx = 0, target_dy = 0;
    int hop_dx = 0, hop_dy = 0;
    jumpTargetBucket(target_delta, target_dx, target_dy);
    jumpTargetBucket(hop_delta, hop_dx, hop_dy);
    if (hop_dx == 0 && hop_dy == 0)
        return target_dx == 0 && target_dy == 0 ? 0 : 224;
    static const std::array<std::array<uint16_t, 225>, 225> ranks = [] {
        std::array<std::array<uint16_t, 225>, 225> result{};
        for (int dx = -7; dx <= 7; ++dx)
            for (int dy = -7; dy <= 7; ++dy) {
                auto &table = result[(dx + 7) * 15 + (dy + 7)];
                const auto &order = priorityBucketOrder(dx, dy);
                for (size_t rank = 0; rank < order.size(); ++rank)
                    table[(order[rank].dx + 7) * 15 +
                          (order[rank].dy + 7)] = static_cast<uint16_t>(rank);
                table[7 * 15 + 7] = 224;
            }
        return result;
    }();
    return ranks[(target_dx + 7) * 15 + (target_dy + 7)]
                [(hop_dx + 7) * 15 + (hop_dy + 7)];
}

namespace {

// Add a reachable SRC to a typed node while rebuilding routing indexes.
void rememberOutgoingSrc(CBType& type, CBNodeNameType from_type, int from_value,
                         CBNodeNameType to_type, int to_value)
{
    if (to_type == CB_NODE_SRC) {
        CBNodeNameKey from_key{static_cast<uint16_t>(from_type), static_cast<uint16_t>(from_value)};
        auto& srcs = type.outgoing_srcs[from_key];
        uint16_t src = static_cast<uint16_t>(to_value);
        if (std::find(srcs.begin(), srcs.end(), src) == srcs.end()) {
            srcs.push_back(src);
        }
    }
}

} // namespace

bool CBType::ResolvedJump::sameMapping(const ResolvedJump& other) const
{
    return delta == other.delta && target_cb_type_id == other.target_cb_type_id
        && target_tile_coord == other.target_tile_coord;
}
// Check whether two endpoints share the same Tile mapping.
// Called by ResolvedJumpTable::insert(), ResolvedJump::operator==() and mappedJumpTarget().

bool CBType::ResolvedJump::operator==(const ResolvedJump& other) const
{
    return sameMapping(other) && node == other.node && wire == other.wire;
}
// Compare exact endpoint mappings and wire annotations.
// Called while sharing loaded jump tables and comparing Crossbar subtypes.

void CBType::ResolvedJumpTable::insert(std::vector<ResolvedJump>& entries, ResolvedJump entry)
{
    if (entry.target_cb_type_id == CB_INVALID_TYPE_ID || entry.node >= CB_MAX_NODES) return;
    auto position = std::ranges::find_if(entries, [&](const ResolvedJump& existing) {
        return existing.sameMapping(entry);
    });
    while (position != entries.end() && position->sameMapping(entry) && position->node < entry.node)
        ++position;
    if (position != entries.end() && position->sameMapping(entry) && position->node == entry.node) {
        if (!entry.wire.empty()) position->wire = entry.wire;
        return;
    }
    entries.insert(position, std::move(entry));
}
// Store one endpoint, preserving mapping order and ascending node order within each mapping.
// Called by Crossbar loading and Device forward and reverse topology population.
// Each existing mapping has its own coordinates and endpoint order to preserve.

// Compare dedicated landings when SharedMap::Pool::share checks
// local_by_local equality from CBType::shareCommonData.
bool CBType::ResolvedLocal::operator==(const ResolvedLocal& other) const
{
    return delta == other.delta && target_cb_type_id == other.target_cb_type_id
        && target_node_type == other.target_node_type && target_nodes == other.target_nodes;
}

// Pool equal immutable tables in Device::applyTileConnSubtypes
// after each CB subtype is prepared.
void CBType::shareCommonData(SharedDataPool& pool)
{
    auto hash = [](const auto& values) { return commonDataHash(values); };
    for (auto* table : {&local_src, &priority_srcs_by_delta, &joint_src, &dst_src,
                        &joint_reachable_srcs, &dsts_reaching_src, &dsts_reaching_local}) {
        pool.jumps.share(table->values, hash);
    }
    for (auto* table : {&local_local, &joint_local, &dst_local}) pool.locals.share(table->values, hash);
    for (auto* table : {&local_joint, &src_joint, &joint_joint, &dst_joint,
                        &src_reachable_joints, &local_reachable_joints}) {
        pool.joints.share(table->values, hash);
    }
    pool.resolved_jumps.share(dst_by_src.values, hash);
    pool.resolved_locals.share(local_by_local.values, hash);
    pool.priorities.share(src_priority_deltas, hash);
    pool.names.share(node_names, hash);
    pool.connections.share(conn_names, hash);
    pool.small_nodes.share(small_node_numbers, hash);
    pool.large_nodes.share(large_node_numbers, hash);
    pool.lanes.share(jump_lane_keys_by_role_delta, hash);
    for (auto* lookup : {&local_nodes_by_name, &src_nodes_by_name, &dst_nodes_by_name,
                         &joint_nodes_by_name, &jump_nodes_by_lane_key}) {
        pool.lookups.share(*lookup, hash);
    }
}

// Store typed names from Device::applyTileConnSubtypes and ensureLocalNode;
// Tech and routing diagnostics read them through CBType::nodeName.
void CBType::rememberNodeName(CBNodeNameType type, int value, const std::string& name)
{
    if (value < 0 || value >= CB_MAX_NODES) {
        return;
    }
    std::string display_name = nodeDisplayName(name);
    if (display_name.empty()) {
        return;
    }
    CBNodeNameKey key{static_cast<uint16_t>(type), static_cast<uint16_t>(value)};
    auto [it, inserted] = node_names.try_emplace(key, display_name);
    if (inserted) node_banks_valid = false;
    if (!inserted && techMapAnnotationScore(display_name, annotation_map) < techMapAnnotationScore(it->second, annotation_map)) {
        it->second = display_name;
    }

    auto remember_reverse = [&](auto& map) {
        map.try_emplace(name, static_cast<uint16_t>(value));
        map.try_emplace(display_name, static_cast<uint16_t>(value));
    };
    if (type == CB_NODE_LOCAL) {
        remember_reverse(local_nodes_by_name);
    }
    if (type == CB_NODE_SRC) {
        remember_reverse(src_nodes_by_name);
    }
    if (type == CB_NODE_DST) {
        remember_reverse(dst_nodes_by_name);
    }
    if (type == CB_NODE_JOINT) {
        remember_reverse(joint_nodes_by_name);
    }
}

// Expose a typed node annotation as text.
// Called by database loading, route diagnostics, visualization, route export and routing fixtures.
const std::string* CBType::nodeName(CBNodeNameType type, int value) const
{
    const auto* name = internedNodeName(type, value);
    return name ? &name->str() : nullptr;
}

// Find the annotation held by the shared numeric node-name table.
// Called by CBType::nodeName() and dstName().
const InternedString* CBType::internedNodeName(CBNodeNameType type, int value) const
{
    if (value < 0 || value >= CB_MAX_NODES) {
        return nullptr;
    }
    CBNodeNameKey key{static_cast<uint16_t>(type), static_cast<uint16_t>(value)};
    auto it = node_names.find(key);
    return it != node_names.end() ? &it->second : nullptr;
}

// Resolve names for Device::loadCBFromSpec, Device::rebuildLocalTransitions,
// and CBType::ensureExactLocalNode.
int CBType::nodeNum(CBNodeNameType type, const std::string& name) const
{
    const decltype(local_nodes_by_name)* map = nullptr;
    if (type == CB_NODE_LOCAL) {
        map = &local_nodes_by_name;
    }
    else if (type == CB_NODE_SRC) {
        map = &src_nodes_by_name;
    }
    else if (type == CB_NODE_DST) {
        map = &dst_nodes_by_name;
    }
    else if (type == CB_NODE_JOINT) {
        map = &joint_nodes_by_name;
    }
    if (!map) {
        return -1;
    }

    auto it = map->find(name);
    if (it != map->end()) {
        return it->second;
    }

    std::string display_name = nodeDisplayName(name);
    it = map->find(display_name);
    return it == map->end() ? -1 : it->second;
}

// No production caller: retained here for reference.
#if 0
int CBType::ensureLocalNode(const std::string& wire_name)
{
    int existing = nodeNum(CB_NODE_LOCAL, wire_name);
    if (existing >= 0) {
        return existing;
    }
    for (int value = 0; value < CB_MAX_NODES; ++value) {
        CBNodeNameKey key{static_cast<uint16_t>(CB_NODE_LOCAL), static_cast<uint16_t>(value)};
        if (!node_names.contains(key)) {
            rememberNodeName(CB_NODE_LOCAL, value, wire_name);
            return value;
        }
    }
    PNR_ASSERT(false, "crossbar '{}' has no free local node for tile connection wire '{}'", name, wire_name);
    return -1;
}
#endif

// Allocate a distinct LOCAL ID for Device::loadCBFromSpec and
// Device::rebuildLocalTransitions.
int CBType::ensureExactLocalNode(const std::string& wire_name)
{
    // Dedicated wires with a shared numeric stem still need distinct runtime identities.
    std::string display_name = nodeDisplayName(wire_name);
    int existing = nodeNum(CB_NODE_LOCAL, wire_name);
    if (existing >= 0) {
        const std::string* existing_name = nodeName(CB_NODE_LOCAL, existing);
        if (existing_name && *existing_name == display_name) {
            return existing;
        }
    }
    for (int value = 0; value < CB_MAX_NODES; ++value) {
        CBNodeNameKey key{static_cast<uint16_t>(CB_NODE_LOCAL), static_cast<uint16_t>(value)};
        if (node_names.contains(key)) {
            continue;
        }
        node_names.emplace(key, display_name);
        node_banks_valid = false;
        local_nodes_by_name.insert_or_assign(wire_name, static_cast<uint16_t>(value));
        local_nodes_by_name.insert_or_assign(display_name, static_cast<uint16_t>(value));
        return value;
    }
    PNR_ASSERT(false, "crossbar '{}' has no free exact local node for tile wire '{}'", name, wire_name);
    return -1;
}

// Store directed edge aliases in Device::applyTileConnSubtypes;
// route export reads them through connName and connNames.
void CBType::rememberConnName(CBNodeNameType from_type, int from_value,
                              CBNodeNameType to_type, int to_value,
                              const std::string& from_name, const std::string& to_name)
{
    if (from_value < 0 || from_value >= CB_MAX_NODES || to_value < 0 || to_value >= CB_MAX_NODES) {
        return;
    }
    CBConnName conn{nodeDisplayName(from_name), nodeDisplayName(to_name)};
    if (conn.from.empty() || conn.to.empty()) {
        return;
    }

    CBConnNameKey key{
        static_cast<uint16_t>(from_type),
        static_cast<uint16_t>(from_value),
        static_cast<uint16_t>(to_type),
        static_cast<uint16_t>(to_value)
    };
    auto same = [&](const CBConnName& old) {
        return old.from == conn.from && old.to == conn.to;
    };
    const auto known = conn_names.find(key);
    if (known == conn_names.end() ||
        std::find_if(known->second.begin(), known->second.end(), same) == known->second.end()) {
        auto& conns = conn_names[key];
        int new_score = techMapAnnotationScore(conn.from, annotation_map) + techMapAnnotationScore(conn.to, annotation_map);
        auto insert_pos = std::find_if(conns.begin(), conns.end(), [&](const CBConnName& old) {
            int old_score = techMapAnnotationScore(old.from, annotation_map) + techMapAnnotationScore(old.to, annotation_map);
            return new_score < old_score;
        });
        conns.insert(insert_pos, conn);
    }

    rememberOutgoingSrc(*this, from_type, from_value, to_type, to_value);
}

// Rebuild angle-priority masks from resolved jumps for orderedSrcNodes;
// called by CBType::rebuildOutgoingSrcs.
void CBType::rebuildPrioritySrcsByDelta()
{
    src_priority_deltas.clear();
    priority_srcs_by_delta.clear();

    for (const auto &[src, entries] : dst_by_src.values)
    {
        // An empty loader entry has no routing priority and needs no cache
        // entry.
        if (entries.empty())
        {
            continue;
        }

        NodeMask src_bit = NodeMask{0, 1} << src;
        auto &deltas = src_priority_deltas[src];
        for (const ResolvedJump &entry : entries)
        {
            Coord priority_delta = entry.delta;
            if (priority_delta.x < -7 || priority_delta.x > 7 ||
                priority_delta.y < -7 || priority_delta.y > 7)
            {
                jumpTargetBucket(entry.delta, priority_delta.x,
                                 priority_delta.y);
            }

            if (priority_delta.x == 0 && priority_delta.y == 0)
            {
                continue;
            }

            priority_srcs_by_delta[jumpIndexForDelta(priority_delta.x,
                                                     priority_delta.y, 0)]
                .nodes |= src_bit;
            bool known = false;
            for (const Coord &delta : deltas)
            {
                if (delta.x == priority_delta.x && delta.y == priority_delta.y)
                {
                    known = true;
                    break;
                }

            }

            if (!known)
            {
                deltas.push_back(priority_delta);
            }

        }

    }

}

NodeMask CBType::materializeIntraCbContinuations()
{
    NodeMask sources;
    const CBType& view = *this;
    for (const auto& [wire, src] : src_nodes_by_name) {
        auto match = dst_nodes_by_name.find(wire);
        if (match == dst_nodes_by_name.end()) continue;
        const uint16_t dst = match->second;
        // A name-only segment alias is not a switchable destination.
        if (view.dst_src[dst].nodes == NodeMask{} &&
            view.dst_local[dst].nodes == NodeMask{} &&
            view.dst_joint[dst].nodes == NodeMask{}) continue;
        ResolvedJumpTable::insert(dst_by_src[src], ResolvedJump{{0, 0},
            base_type_id != CB_INVALID_TYPE_ID ? base_type_id : type_id, dst, {}, false});
        sources.setBit(src);
    }
    if (sources != NodeMask{}) derived_masks_valid = false;
    return sources;
}
// Identify same-wire SRC-to-DST continuations for subsequent JOINT classification.
// Called by CBType::loadFromSpec(), Device::applyTileConnSubtypes() and the subtype regression.
// Each wire name has to resolve to a DST with a switchable connection.

std::vector<std::pair<uint16_t, uint16_t>> CBType::internalJumpCandidates() const
{
    std::map<uint16_t, uint16_t> pairs;
    NodeMask seen_dsts, shared_dsts;
    for (const auto& [wire, src] : src_nodes_by_name) {
        auto match = dst_nodes_by_name.find(wire);
        if (match == dst_nodes_by_name.end() || pairs.contains(src)) continue;
        const auto dst = match->second;
        const auto& entries = dst_by_src[src];
        if (entries.empty() || !std::ranges::all_of(entries, [&](const ResolvedJump& entry) {
                return entry.delta == Coord{0, 0}
                    && entry.target_cb_type_id == (base_type_id == CB_INVALID_TYPE_ID ? type_id : base_type_id)
                    && entry.node == dst;
            })) continue;
        if (seen_dsts.testBit(dst)) shared_dsts.setBit(dst);
        seen_dsts.setBit(dst);
        pairs.emplace(src, dst);
    }
    std::erase_if(pairs, [&](const auto& pair) { return shared_dsts.testBit(pair.second); });
    return {pairs.begin(), pairs.end()};
}
// Find SRC/DST pairs whose only outgoing landing is their same-wire continuation.
// Called by Device::rebuildIncomingDstMasks().
// Wire-name matches and each SRC's resolved landing entries must be compared before selecting the numeric pair.

void CBType::reclassifyInternalJumps(std::span<const std::pair<uint16_t, uint16_t>> pairs)
{
    NodeMask used_joints;
    for (const auto& [key, name] : node_names)
        if (key.type == CB_NODE_JOINT) used_joints.setBit(key.value);
    for (const auto* table : {&local_joint, &src_joint, &dst_joint, &joint_joint})
        for (const auto& [node, state] : table->values) used_joints |= state.nodes;
    for (const auto& [node, state] : joint_src.values) used_joints.setBit(node);
    for (const auto& [node, state] : joint_joint.values) used_joints.setBit(node);
    for (const auto& [node, state] : joint_local.values) used_joints.setBit(node);

    std::map<uint16_t, uint16_t> src_joints, dst_joints;
    for (const auto& [src, dst] : pairs) {
        const int index = (~used_joints).firstSetBit();
        PNR_ASSERT(index >= 0, "no joint slot for internal wire in '{}'", name);
        const auto joint = static_cast<uint16_t>(index);
        used_joints.setBit(joint);
        src_joints.emplace(src, joint);
        dst_joints.emplace(dst, joint);

        const auto move_incoming = [&](auto& jumps, auto& joints) {
            for (auto& [node, state] : jumps.values.write()) {
                if (state.nodes.testBit(src)) {
                    state.nodes.clearBit(src);
                    joints[node].nodes.setBit(joint);
                }
            }
        };
        const auto outward = std::as_const(*this).src_joint[src].nodes;
        move_incoming(local_src, local_joint);
        move_incoming(dst_src, dst_joint);
        move_incoming(joint_src, joint_joint);
        const CBType& view = *this;
        if (view.dst_src[dst].nodes != NodeMask{}) joint_src[joint].nodes |= view.dst_src[dst].nodes;
        if (view.dst_local[dst].nodes != NodeMask{}) joint_local[joint].nodes |= view.dst_local[dst].nodes;
        const NodeMask onward = view.dst_joint[dst].nodes | outward;
        if (onward != NodeMask{}) joint_joint[joint].nodes |= onward;
        dst_src.values.erase(dst);
        dst_local.values.erase(dst);
        dst_joint.values.erase(dst);
        src_joint.values.erase(src);
        dst_by_src.values.erase(src);
        src_priority_deltas.erase(src);

        if (const auto* wire = nodeName(CB_NODE_SRC, src))
            rememberNodeName(CB_NODE_JOINT, joint, *wire);
        node_names.erase({CB_NODE_SRC, src});
        node_names.erase({CB_NODE_JUMP, src});
        node_names.erase({CB_NODE_DST, dst});
    }
    const auto move_names = [&](auto& names, const auto& joints) {
        std::erase_if(names.write(), [&](const auto& item) {
            const auto found = joints.find(item.second);
            if (found == joints.end()) return false;
            joint_nodes_by_name.try_emplace(item.first, found->second);
            return true;
        });
    };
    move_names(src_nodes_by_name, src_joints);
    move_names(dst_nodes_by_name, dst_joints);
    auto& annotations = conn_names.write();
    std::vector<decltype(annotations.extract(annotations.begin()))> moved;
    const auto reclassify_endpoint = [&](uint16_t& type, uint16_t& node) {
        if (type != CB_NODE_SRC && type != CB_NODE_DST) return;
        const auto& joints = type == CB_NODE_SRC ? src_joints : dst_joints;
        if (auto found = joints.find(node); found != joints.end()) {
            type = CB_NODE_JOINT;
            node = found->second;
        }
    };
    for (auto it = annotations.begin(); it != annotations.end();) {
        auto key = it->first;
        reclassify_endpoint(key.from_type, key.from_value);
        reclassify_endpoint(key.to_type, key.to_value);
        if (key == it->first) {
            ++it;
            continue;
        }
        auto item = annotations.extract(it++);
        item.key() = key;
        moved.push_back(std::move(item));
    }
    for (auto& item : moved) {
        auto result = annotations.insert(std::move(item));
        if (!result.inserted)
            for (const auto& alias : result.node.mapped())
                rememberConnName(CBNodeNameType(result.position->first.from_type),
                    result.position->first.from_value, CBNodeNameType(result.position->first.to_type),
                    result.position->first.to_value, alias.from.str(), alias.to.str());
    }
    rebuildOutgoingSrcs();
}
// Replace each selected same-wire continuation with a JOINT and preserve its PIP annotations.
// Called by Device during final Crossbar subtype population.

// Build reachability and angle indexes for CBType::loadFromSpec and
// Device::applyTileConnSubtypes; ensureDerivedMasks calls it when stale.
void CBType::rebuildOutgoingSrcs()
{
    outgoing_srcs.clear();
    ordered_srcs_by_target.clear();
    ordered_node_srcs_by_target.clear();
    terminal_entries_by_local.clear();
    derived_masks_valid = false;
    rebuildPrioritySrcsByDelta();
    joint_reachable_srcs.clear();
    src_reachable_joints.clear();
    local_reachable_joints.clear();
    dsts_reaching_src.clear();
    dsts_reaching_local.clear();
    valid_src_nodes = {};
    valid_dst_nodes = {};
    const CBType& self = *this;

    for (const auto &[node, row] : local_src.values)
        valid_src_nodes |= row.nodes;
    for (const auto &[node, row] : joint_src.values)
        valid_src_nodes |= row.nodes;
    for (const auto &[node, row] : dst_src.values)
        valid_src_nodes |= row.nodes;
    for (const auto &[node, row] : src_joint.values)
        valid_src_nodes.setBit(node);
    for (const auto &[node, row] : dst_by_src.values)
        valid_src_nodes.setBit(node);

    const auto populated = [](auto const &...tables)
    {
        NodeMask result;
        const auto collect = [&](const StateTable &table)
        {
            for (const auto &[id, row] : table.values)
                if (row.nodes != NodeMask{})
                    result.setBit(id);
        };
        (collect(tables), ...);
        return result;
    };
    // Enumerate the existing rows once in numeric order, skipping empty IDs.
    // Called by rebuildOutgoingSrcs() for each typed source namespace.
    // Sparse tables can contain the same row ID in several destination namespaces.
    const NodeMask joint_rows = populated(joint_src, joint_local, joint_joint);
    const NodeMask source_rows = populated(src_joint);
    const NodeMask local_rows = populated(local_src, local_joint);
    const NodeMask destination_rows = populated(dst_src, dst_local, dst_joint);

    joint_rows.for_each_set_bit([&](int joint) {
        self.joint_src[joint].nodes.for_each_set_bit([&](int src) {
            joint_reachable_srcs[joint].nodes.setBit(src);
            src_reachable_joints[src].nodes.setBit(joint);
            return false;
        });
        self.joint_local[joint].nodes.for_each_set_bit([&](int local) {
            local_reachable_joints[local].nodes.setBit(joint);
            return false;
        });
        return false;
    });

    source_rows.for_each_set_bit([&](int src) {
        self.src_joint[src].nodes.for_each_set_bit([&](int joint) {
            joint_reachable_srcs[joint].nodes.setBit(src);
            src_reachable_joints[src].nodes.setBit(joint);
            return false;
        });
        return false;
    });

    auto add_dst_to_src = [&](int dst, const NodeMask &srcs) {
        srcs.for_each_set_bit([&](int src) {
            dsts_reaching_src[src].nodes.setBit(dst);
            return false;
        });
    };

    auto add_dst_to_local = [&](int dst, const NodeMask &locals) {
        locals.for_each_set_bit([&](int local) {
            dsts_reaching_local[local].nodes.setBit(dst);
            return false;
        });
    };

    auto add_dst_through_joints = [&](int dst, const NodeMask &joints) {
        joints.for_each_set_bit([&](int joint) {
            add_dst_to_src(dst, self.joint_reachable_srcs[joint].nodes);
            add_dst_to_local(dst, self.joint_local[joint].nodes);
            self.joint_joint[joint].nodes.for_each_set_bit([&](int next_joint) {
                add_dst_to_src(dst, self.joint_reachable_srcs[next_joint].nodes);
                add_dst_to_local(dst, self.joint_local[next_joint].nodes);
                return false;
            });
            return false;
        });
    };

    valid_dst_nodes = destination_rows;
    destination_rows.for_each_set_bit([&](int dst) {
        add_dst_to_src(dst, self.dst_src[dst].nodes);
        add_dst_to_local(dst, self.dst_local[dst].nodes);
        add_dst_through_joints(dst, self.dst_joint[dst].nodes);
        return false;
    });

    auto add_src = [&](CBNodeNameType from_type, int from_value, int src_value) {
        rememberOutgoingSrc(*this, from_type, from_value, CB_NODE_SRC, src_value);
    };

    auto add_joint_srcs = [&](CBNodeNameType from_type, int from_value, const NodeMask &joints) {
        joints.for_each_set_bit([&](int joint) {
            self.joint_reachable_srcs[joint].nodes.for_each_set_bit([&](int src) {
                add_src(from_type, from_value, src);
                return false;
            });
            self.joint_joint[joint].nodes.for_each_set_bit([&](int next_joint) {
                self.joint_reachable_srcs[next_joint].nodes.for_each_set_bit([&](int src) {
                    add_src(from_type, from_value, src);
                    return false;
                });
                return false;
            });
            return false;
        });
    };

    local_rows.for_each_set_bit([&](int local) {
        self.local_src[local].nodes.for_each_set_bit([&](int src) {
            add_src(CB_NODE_LOCAL, local, src);
            return false;
        });
        add_joint_srcs(CB_NODE_LOCAL, local, self.local_joint[local].nodes);
        return false;
    });

    destination_rows.for_each_set_bit([&](int dst) {
        self.dst_src[dst].nodes.for_each_set_bit([&](int src) {
            add_src(CB_NODE_DST, dst, src);
            return false;
        });
        add_joint_srcs(CB_NODE_DST, dst, self.dst_joint[dst].nodes);
        return false;
    });

    joint_rows.for_each_set_bit([&](int joint) {
        self.joint_src[joint].nodes.for_each_set_bit([&](int src) {
            add_src(CB_NODE_JOINT, joint, src);
            return false;
        });
        add_joint_srcs(CB_NODE_JOINT, joint, self.joint_joint[joint].nodes);
        return false;
    });

    rebuildNodeBanks();
    derived_masks_valid = true;
}

// Assign dense IDs within the LOCAL/JOINT and DST/SRC banks without changing saved node numbers.
// Called by rebuildOutgoingSrcs() and typed path search when a dedicated LOCAL was added.
void CBType::rebuildNodeBanks()
{
    std::array<NodeMask, CB_NODE_DST + 1> used;
    const auto add_arcs = [&](CBNodeNameType from, CBNodeNameType to,
                              const StateTable& table)
    {
        for (const auto& [node, row] : table.values) {
            used[from].setBit(node);
            used[to] |= row.nodes;
        }
    };
    add_arcs(CB_NODE_LOCAL, CB_NODE_LOCAL, local_local);
    add_arcs(CB_NODE_LOCAL, CB_NODE_JOINT, local_joint);
    add_arcs(CB_NODE_LOCAL, CB_NODE_SRC, local_src);
    add_arcs(CB_NODE_JOINT, CB_NODE_LOCAL, joint_local);
    add_arcs(CB_NODE_JOINT, CB_NODE_JOINT, joint_joint);
    add_arcs(CB_NODE_JOINT, CB_NODE_SRC, joint_src);
    add_arcs(CB_NODE_SRC, CB_NODE_JOINT, src_joint);
    add_arcs(CB_NODE_DST, CB_NODE_LOCAL, dst_local);
    add_arcs(CB_NODE_DST, CB_NODE_JOINT, dst_joint);
    add_arcs(CB_NODE_DST, CB_NODE_SRC, dst_src);
    used[CB_NODE_LOCAL] |= local_input_nodes | local_output_nodes |
                           constant_one_nodes | constant_zero_nodes;
    used[CB_NODE_SRC] |= valid_src_nodes;
    used[CB_NODE_DST] |= valid_dst_nodes;
    for (const auto& [key, label] : node_names)
        if (key.type <= CB_NODE_DST) used[key.type].setBit(key.value);
    for (const auto& [node, links] : local_by_local.values)
        if (!links.empty()) used[CB_NODE_LOCAL].setBit(node);

    const auto count = [&](CBNodeNameType type)
    {
        int result = 0;
        for (auto word : used[type].words)
            result += std::popcount(static_cast<uint64_t>(word)) +
                      std::popcount(static_cast<uint64_t>(word >> 64));
        return result;
    };
    const int locals = count(CB_NODE_LOCAL), dsts = count(CB_NODE_DST);
    const int local_bank = locals + count(CB_NODE_JOINT);
    const int jump_bank = dsts + count(CB_NODE_SRC);
    size = std::max(local_bank, jump_bank) > NodeMask256::bit_count;
    first_joint_num = locals < NodeMask256::bit_count ? static_cast<uint8_t>(locals) : 0;
    first_src_num = dsts < NodeMask256::bit_count ? static_cast<uint8_t>(dsts) : 0;
    small_node_numbers.clear();
    large_node_numbers.clear();
    bank_node_ids[0].clear();
    bank_node_ids[1].clear();
    node_to_deltanum.clear();
    const auto fill = [&](auto& table, int capacity)
    {
        table.reserve(std::min(local_bank, capacity) + std::min(jump_bank, capacity));
        bank_node_ids[0].reserve(std::min(local_bank, capacity));
        bank_node_ids[1].reserve(std::min(jump_bank, capacity));
        node_to_deltanum.reserve(std::min(jump_bank, capacity));
        const auto assign = [&](CBNodeNameType type, int first)
        {
            const bool jump = type == CB_NODE_SRC || type == CB_NODE_DST;
            auto& bank = bank_node_ids[jump];
            used[type].for_each_set_bit([&](int node)
            {
                if (first == capacity) return true;
                table.emplace((int(type) << 12) | node, first++);
                bank.push_back(static_cast<uint16_t>(node));
                if (jump) {
                    const auto delta = jumpDeltaFromIndex(node);
                    node_to_deltanum.push_back({static_cast<int8_t>(delta.x), static_cast<int8_t>(delta.y),
                                               static_cast<uint8_t>(node & 0xf)});
                }
                return false;
            });
        };
        assign(CB_NODE_LOCAL, 0);
        if (locals < capacity) assign(CB_NODE_JOINT, locals);
        assign(CB_NODE_DST, 0);
        if (dsts < capacity) assign(CB_NODE_SRC, dsts);
    };
    if (size == 0) fill(small_node_numbers.write(), NodeMask256::bit_count);
    else fill(large_node_numbers.write(), NodeMask1024::bit_count);
    node_banks_valid = true;
}

// Resolve a sparse typed node ID to its dense in-bank bit.
// Called by the typed path search and the fast, local and full mask projections.
int CBType::bankNodeNumber(CBNodeNameType type, int node) const
{
    if (node < 0 || node >= CB_MAX_NODES) return -1;
    const auto key = static_cast<uint16_t>((int(type) << 12) | node);
    if (size == 0) {
        const auto found = small_node_numbers.find(key);
        return found == small_node_numbers.end() ? -1 : found->second;
    }
    const auto found = large_node_numbers.find(key);
    return found == large_node_numbers.end() ? -1 : found->second;
}

// Recover the saved numeric identity from a bit in the selected bank.
// Called by the fast, local and full searches when emitting a mask candidate.
int CBType::externalNodeNumber(CBNodeNameType type, int bit) const
{
    return bank_node_ids[type == CB_NODE_SRC || type == CB_NODE_DST][bit];
}

// Refresh stale masks for orderedSrcNodes, terminalEntries, Tile's
// topology queries, and Device's loading checks.
void CBType::ensureDerivedMasks()
{
    if (!derived_masks_valid) {
        rebuildOutgoingSrcs();
    }
}

NodeMask CBType::dstMaskForSrc(int src) const
{
    NodeMask mask;
    if (src < 0 || src >= CB_MAX_NODES) {
        return mask;
    }
    for (const ResolvedJump& entry : dst_by_src[src]) {
        mask.setBit(entry.node);
    }
    return mask;
}
// Collect the numeric destination nodes of a SRC in a mask.
// Called by Device topology loading, Device::resolveJump() diagnostics and topology tests.
// Each mapping stores a single endpoint, so each endpoint contributes its own bit.

bool CBType::sameDstBySrc(const CBType& other) const
{
    size_t lhs_nonempty = 0;
    size_t rhs_nonempty = 0;
    for (const auto& [src, lhs] : dst_by_src.values) {
        if (lhs.empty()) {
            continue;
        }
        ++lhs_nonempty;
        auto rhs_it = other.dst_by_src.values.find(src);
        if (rhs_it == other.dst_by_src.values.end()) {
            return false;
        }
        if (lhs != rhs_it->second) return false;
    }
    for (const auto& [src, rhs] : other.dst_by_src.values) {
        (void)src;
        rhs_nonempty += !rhs.empty();
    }
    return lhs_nonempty == rhs_nonempty;
}
// Compare the ordered destinations and annotations of each nonempty SRC.
// Called by CBType::sameRoutingSubtype() and the Crossbar subtype regression.
// Sparse SRC rows can include empty entries and each endpoint has its own mapping.

// Compare numeric topology and names in Device::applyTileConnSubtypes
// before shareCommonData.
bool CBType::sameRoutingSubtype(const CBType& other) const
{
    if (!sameDstBySrc(other)) {
        return false;
    }
    if (src_priority_deltas.size() != other.src_priority_deltas.size()) {
        return false;
    }
    for (const auto& [src, lhs] : src_priority_deltas) {
        auto rhs_it = other.src_priority_deltas.find(src);
        if (rhs_it == other.src_priority_deltas.end() || lhs.size() != rhs_it->second.size()) {
            return false;
        }
        for (size_t i = 0; i < lhs.size(); ++i) {
            if (lhs[i].x != rhs_it->second[i].x || lhs[i].y != rhs_it->second[i].y) {
                return false;
            }
        }
    }
    const auto same_sparse_table = [](const StateTable& lhs, const StateTable& rhs) {
        size_t lhs_nonempty = 0;
        size_t rhs_nonempty = 0;
        for (const auto& [node, state] : lhs.values) {
            const auto& mask = state.nodes;
            if (mask == NodeMask{}) {
                continue;
            }
            ++lhs_nonempty;
            auto rhs_it = rhs.values.find(node);
            if (rhs_it == rhs.values.end() || rhs_it->second.nodes != mask) {
                return false;
            }
        }
        for (const auto& [node, state] : rhs.values) {
            (void)node;
            rhs_nonempty += state.nodes != NodeMask{};
        }
        return lhs_nonempty == rhs_nonempty;
    };
    if (!same_sparse_table(priority_srcs_by_delta,
                           other.priority_srcs_by_delta)
        || !same_sparse_table(dst_src, other.dst_src)
        || !same_sparse_table(dst_local, other.dst_local)
        || !same_sparse_table(dst_joint, other.dst_joint)) {
        return false;
    }

    auto subtype_name = [](const CBNodeNameKey& key) {
        return key.type == CB_NODE_SRC || key.type == CB_NODE_DST
            || key.type == CB_NODE_LOCAL || key.type == CB_NODE_JOINT;
    };
    size_t lhs_names = 0;
    size_t rhs_names = 0;
    for (const auto& [key, name] : node_names) {
        if (!subtype_name(key)) {
            continue;
        }
        ++lhs_names;
        auto rhs_it = other.node_names.find(key);
        if (rhs_it == other.node_names.end() || rhs_it->second != name) {
            return false;
        }
    }
    for (const auto& [key, name] : other.node_names) {
        (void)name;
        rhs_names += subtype_name(key);
    }
    if (lhs_names != rhs_names) {
        return false;
    }
    return true;
}

// Size local and JOINT number ranges in CBType::loadFromSpec's first pass.
void CBType::preParseNode(std::string name, TechMap& map, bool finish)
{
    if (finish) {  // enum nodes
        int start = 0;
        for (auto& pair : nodes_enum) {
            pair.second.start_num = start;
            PNR_LOG2("CBAR", "giving '{}' group numbers {}-{}", pair.first, pair.second.start_num, pair.second.start_num + pair.second.cnt-1);
            PNR_ASSERT(pair.second.start_num + pair.second.cnt - 1 < CB_MAX_NODES,
                "nodes enum overflows {} for nodes of type '{}'", CB_MAX_NODES, pair.first);
            start += pair.second.cnt;
        }
        return;
    }

    std::string orig_name = name;
    name = stripTypePrefix(std::move(name), this->name);
    if (map.size()) {  // make replacements according to map
        for (auto& expr : map[0]/*line0*/) {
            if (expr.size()) { // has equals
                if (expr[0].size() /*equal has tokens*/) {
                    PNR_ASSERT(expr[0][0].size(), "token must have at least one part");
                    size_t pos;
                    if ((pos = name.find(expr[0][0][0])) != (size_t)-1) {
                        name.replace(pos, expr[0][0][0].length(), expr[1][0][0]);
                        PNR_LOG2("CBAR", "replacing {} with {}", orig_name, name);
                    }
                }
            }
        }
    }

    std::string base;
    int first_id = -1;
    int last_id = -1;
    size_t last_digit_pos = std::string::npos;
    int nums = 0;
    const char* ptr = name.c_str();
    for (size_t i=0; i < strlen(ptr); ++i) {
        if (ptr[i] >= '0' && ptr[i] <= '9') {
            ++nums;
            last_digit_pos = i;
            last_id = atoi(ptr + i);
            if (nums == 1) {
                size_t digit_pos = i;
                first_id = atoi(ptr + i);
                while (ptr[i] >= '0' && ptr[i] <= '9' && ptr[i] != 0) {
                    ++i;
                }
                base = std::string(ptr, digit_pos);
            }
            if (nums == 2) {
                while (ptr[i] >= '0' && ptr[i] <= '9' && ptr[i] != 0) {
                    ++i;
                }
            }
        }
    }

    if (nums == 0) {
        nums = 1;
        first_id = 0;
        base = name;
    }

    if (nums >= 2 && !hasNodeTypeMarker(name, "SRC")
        && !hasNodeTypeMarker(name, "DST")) {
        nums = 1;
        first_id = last_id;
        base = name.substr(0, last_digit_pos);
    }

    const bool jump_name = hasNodeTypeMarker(name, "SRC")
        || hasNodeTypeMarker(name, "DST");
    if (nums == 1 && !jump_name) {  // !jump
        auto it = nodes_enum.find(base);
        if (it == nodes_enum.end()) {
            nodes_enum.emplace(base, NodeEnum{first_id, 1, 0});
        }
        else {
            // Keep enum ranges valid even when database names are not sorted by numeric suffix.
            if (first_id < it->second.base_id) {
                it->second.cnt += it->second.base_id - first_id;
                it->second.base_id = first_id;
            }
            else if (first_id - it->second.base_id >= it->second.cnt) {
                it->second.cnt = first_id - it->second.base_id + 1;
            }
        }
    }
}

// Classify and number PIP endpoints, including the nominal jump offset.
// Used by CBType::loadFromSpec to classify and connect PIP endpoints.
std::optional<CBNodeNameKey> CBType::parseNode(std::string name, TechMap& map,
                                             CBNodeNameType one_number_jump_role,
                                             bool classify_only, bool force_jump_role)
{
    std::string orig_name = name;
    name = stripTypePrefix(std::move(name), this->name);
    if (map.size()) {  // make replacements according to map
        for (auto& expr : map[0]/*line0*/) {
            if (expr.size()) { // has equals
                if (expr[0].size() /*equal has tokens*/) {
                    PNR_ASSERT(expr[0][0].size(), "token must have at least one part");
                    size_t pos;
                    if ((pos = name.find(expr[0][0][0])) != (size_t)-1) {
                        name.replace(pos, expr[0][0][0].length(), expr[1][0][0]);
                        PNR_LOG2("CBAR", "replacing {} with {}", orig_name, name);
                    }
                }
            }
        }
    }

    std::string base;
    int first_id = -1;
    int second_id = -1;
    int last_id = -1;
    size_t last_digit_pos = std::string::npos;
    int nums = 0;
    const char* ptr = name.c_str();
    for (size_t i=0; i < strlen(ptr); ++i) {
        if (ptr[i] >= '0' && ptr[i] <= '9') {
            ++nums;
            last_digit_pos = i;
            last_id = atoi(ptr + i);
            if (nums == 1) {
                size_t digit_pos = i;
                first_id = atoi(ptr + i);
                while (ptr[i] >= '0' && ptr[i] <= '9' && ptr[i] != 0) {
                    ++i;
                }
                base = std::string(ptr, digit_pos);
            }
            if (nums == 2) {
                second_id = atoi(ptr + i);
                while (ptr[i] >= '0' && ptr[i] <= '9' && ptr[i] != 0) {
                    ++i;
                }
            }
        }
    }

    if (nums == 0) {
        nums = 1;
        first_id = 0;
        base = name;
    }

    if (nums >= 2 && !hasNodeTypeMarker(name, "SRC")
        && !hasNodeTypeMarker(name, "DST")) {
        nums = 1;
        first_id = last_id;
        base = name.substr(0, last_digit_pos);
    }

    const bool source_name = hasNodeTypeMarker(name, "SRC");
    const bool jump_name = source_name || hasNodeTypeMarker(name, "DST");
    if (nums == 1 && !jump_name) {
        auto it = nodes_enum.find(base);
        if (it == nodes_enum.end()) {
            return std::nullopt;
        }
        const int node = it->second.start_num + first_id - it->second.base_id;
        const auto role = name.find("JOINT") != std::string::npos ? CB_NODE_JOINT : CB_NODE_LOCAL;
        PNR_LOG2("CBAR", "for name '{}' found node type {} num {} with base {}",
            name, static_cast<int>(role), node, it->second.start_num);
        return CBNodeNameKey{role, static_cast<uint16_t>(node)};
    }
    else {  // jump marker remains authoritative even when only one number remains
        if (map.size() > 1) { // 2 lines
            for (auto& expr : map[1]) { // line 1 has exprs
                if (expr.size() > 1) {  // expr has 2 equals
                    if (expr[1].size() > 1 && expr[1][1].size() >= 4) {
                        if (name.compare(0, expr[0][0][0].length(), expr[0][0][0]) == 0) {
                            PNR_ASSERT(expr[0].size() && expr[0][0].size(), "empty left equal in expr");
                            int length = mappedJumpLength(first_id, expr[1][1]);
                            int dir = atoi(expr[1][0][0].c_str());
                            Coord delta = directionDelta(dir, length);
                            // A wire alias shifts one endpoint by a row. Shift
                            // the departure and landing in opposite senses.
                            if (name.find("_SD") != std::string::npos ||
                                name.find("_SA") != std::string::npos) {
                                delta.y += source_name ? -1 : 1;
                            }
                            else if (name.find("_ND") != std::string::npos) {
                                delta.y += source_name ? 1 : -1;
                            }
                            else if (!source_name && expr[1].size() > 2
                                     && expr[1][2].size() == 2
                                     && second_id == atoi(expr[1][2][0].c_str())) {
                                delta.y += atoi(expr[1][2][1].c_str());
                            }
                            CBNodeNameType lane_role = (nums == 1 || force_jump_role)
                                && (one_number_jump_role == CB_NODE_SRC
                                    || one_number_jump_role == CB_NODE_DST)
                                ? one_number_jump_role
                                : (source_name ? CB_NODE_SRC : CB_NODE_DST);
                            // Inspect PIP roles without consuming lanes that may need the opposite role.
                            if (classify_only) {
                                return CBNodeNameKey{lane_role, 0};
                            }
                            std::string lane_key = std::to_string(static_cast<int>(lane_role)) + ":" + jumpLaneKey(name);
                            uint16_t exact_key = static_cast<uint16_t>((jumpDeltaKey(delta.x, delta.y) << 4) | (second_id & 0xf));
                            auto node_it = jump_nodes_by_lane_key.find(lane_key);
                            int lane;
                            if (node_it != jump_nodes_by_lane_key.end()) {
                                lane = node_it->second & 0xf;
                            }
                            else {
                                uint32_t role_delta_key =
                                    (static_cast<uint32_t>(lane_role) << 16) | jumpDeltaKey(delta.x, delta.y);
                                auto& lanes = jump_lane_keys_by_role_delta[role_delta_key];
                                lane = -1;
                                if (second_id >= 0 && second_id < 16
                                    && (lanes[second_id].empty() || lanes[second_id] == lane_key)) {
                                    lane = second_id;
                                }
                                if (lane < 0) {
                                    for (int candidate = 0; candidate < 16; ++candidate) {
                                        if (lanes[candidate].empty() || lanes[candidate] == lane_key) {
                                            lane = candidate;
                                            break;
                                        }
                                    }
                                }
                                if (lane < 0) {
                                    std::string used;
                                    for (int candidate = 0; candidate < 16; ++candidate) {
                                        if (!used.empty()) {
                                            used += "; ";
                                        }
                                        used += std::to_string(candidate) + "='" + lanes[candidate] + "'";
                                    }
                                    PNR_ASSERT(false,
                                        "jump lane overuse in cb='{}' for '{}' delta=({}, {}) preferred={} exact_key={} used=[{}]",
                                        this->name, name, delta.x, delta.y, second_id, exact_key, used);
                                }
                                lanes[lane] = lane_key;
                                jump_nodes_by_lane_key.emplace(
                                    lane_key, jumpIndexForDelta(delta.x, delta.y, lane));
                            }
                            const auto node = static_cast<uint16_t>(jumpIndexForDelta(delta.x, delta.y, lane));
                            PNR_LOG2("CBAR", "for name '{}' found rule '{}', jump type {} num={} dx={} dy={} index={}",
                                name, expr[0][0][0], static_cast<int>(lane_role), lane, delta.x, delta.y, node);
                            return CBNodeNameKey{lane_role, node};
                        }
                    }
                }
            }
        }
    }
    PNR_ASSERT(0, "unknown node type: {}", name);
    return std::nullopt;
}

// Build typed connectivity from the Crossbar's PIP endpoints.
// Used by Device::loadCBFromSpec and the Crossbar fixture tests.
void CBType::loadFromSpec(const CBTypeSpec& spec, TechMap& map)
{
    PNR_LOG1("CBAR", "loadFromSpec, size: {}", spec.nodes.size());
    annotation_map = map;
    nodes_enum.clear();
    node_names.clear();
    local_nodes_by_name.clear();
    src_nodes_by_name.clear();
    dst_nodes_by_name.clear();
    joint_nodes_by_name.clear();
    jump_lane_keys_by_role_delta.clear();
    jump_nodes_by_lane_key.clear();
    conn_names.clear();
    outgoing_srcs.clear();
    derived_masks_valid = false;
    local_src.clear();
    local_joint.clear();
    local_local.clear();
    local_by_local.clear();
    src_joint.clear();
    dst_by_src.clear();
    src_by_dst.clear();
    incoming_dsts_by_direction.clear();
    backward_masks.reset();
    src_priority_deltas.clear();
    priority_srcs_by_delta.clear();
    joint_src.clear();
    joint_local.clear();
    joint_joint.clear();
    dst_src.clear();
    dst_local.clear();
    dst_joint.clear();
    joint_reachable_srcs.clear();
    src_reachable_joints.clear();
    local_reachable_joints.clear();
    dsts_reaching_src.clear();
    dsts_reaching_local.clear();
    valid_src_nodes = {};
    valid_dst_nodes = {};
    local_input_nodes = {};
    local_output_nodes = {};
    constant_one_nodes = {};
    constant_zero_nodes = {};
    for (const auto& pair : spec.nodes) {
        PNR_LOG2("CBAR", "loadFromSpec, pair: {} {}", pair.first, pair.second);
        preParseNode(pair.first, map, false);
        preParseNode(pair.second, map, false);
    }
    preParseNode("", map, true);
    for (const auto& pair : spec.nodes) {
        auto from = parseNode(pair.first, map, CB_NODE_DST, true);
        auto to = parseNode(pair.second, map, CB_NODE_SRC, true);
        if (!from || !to) {
            PNR_ASSERT(false, "cant classify node type: {} {}\n", pair.first, pair.second);
            continue;
        }

        // Transit PIPs can inherit two SRC or two DST spellings from neighboring CBs.
        // Within this CB their directed PIP is an incoming DST -> outgoing SRC.
        const auto is_jump = [](CBNodeNameKey node) {
            return node.type == CB_NODE_SRC || node.type == CB_NODE_DST;
        };
        const bool transit_pip = from->type == to->type && is_jump(*from);
        if (is_jump(*from)) {
            from = parseNode(pair.first, map, CB_NODE_DST, false, transit_pip);
        }
        if (is_jump(*to)) {
            to = parseNode(pair.second, map, CB_NODE_SRC, false, transit_pip);
        }
        if (!from || !to) {
            PNR_ASSERT(false, "cant number node: {} {}\n", pair.first, pair.second);
            continue;
        }

        const auto from_type = static_cast<CBNodeNameType>(from->type);
        const auto to_type = static_cast<CBNodeNameType>(to->type);
        const auto from_node = from->value, to_node = to->value;
        const bool debug_pair = debugCBPairMatches(pair.first, pair.second);
        if (debug_pair) {
            PNR_LOG1("CBAR", "debug pair cb='{}' '{} -> {}' from={}:{} to={}:{}",
                name, pair.first, pair.second, from->type, from_node, to->type, to_node);
        }
        const auto remember = [&](CBNodeNameType role, int node, const std::string& name) {
            ::rememberNodeName(*this, role, node, name, map);
            if (role == CB_NODE_SRC) {
                ::rememberNodeName(*this, CB_NODE_JUMP, node, name, map);
            }
        };
        remember(from_type, from_node, pair.first);
        remember(to_type, to_node, pair.second);
        ::rememberConnName(*this, from_type, from_node, to_type, to_node, pair.first, pair.second, map);

        if (from_type == CB_NODE_LOCAL) {  // local
            if (to_type == CB_NODE_LOCAL) {  // local
                local_local[from_node].nodes.setBit(to_node);
                local_output_nodes.setBit(from_node);
                local_input_nodes.setBit(to_node);
            }
            if (to_type == CB_NODE_SRC) {  // src
                local_src[from_node].nodes.setBit(to_node);
                local_output_nodes.setBit(from_node);
            }
            if (to_type == CB_NODE_DST) {  // dst
                local_output_nodes.setBit(from_node);
                PNR_ASSERT(0, "wire from local to dst {}\n", pair.first, pair.second);
            }
            if (to_type == CB_NODE_JOINT) {  // joint
                local_joint[from_node].nodes.setBit(to_node);
                local_output_nodes.setBit(from_node);
            }
        }
        if (from_type == CB_NODE_SRC) {  // src
            if (to_type == CB_NODE_LOCAL) {  // local
                local_input_nodes.setBit(to_node);
                PNR_ASSERT(0, "wire from src to local: {} - {}\n", pair.first, pair.second);
            }
            if (to_type == CB_NODE_SRC) {  // src
                PNR_ASSERT(0, "wire from src to src: {} - {}\n", pair.first, pair.second);
            }
            if (to_type == CB_NODE_DST) {  // dst
                ResolvedJumpTable::insert(dst_by_src[from_node], ResolvedJump{
                    jumpDeltaFromIndex(from_node), type_id, static_cast<uint16_t>(to_node), {}, false});
            }
            if (to_type == CB_NODE_JOINT) {  // joint
                src_joint[from_node].nodes.setBit(to_node);
            }
        }
        if (from_type == CB_NODE_DST) {  // dst
            if (to_type == CB_NODE_LOCAL) {  // local
                dst_local[from_node].nodes.setBit(to_node);
                local_input_nodes.setBit(to_node);
                if (debug_pair) {
                    PNR_LOG1("CBAR", "debug pair loaded dst_local cb='{}' cb_ptr={} dst={} local_mask={} dst_local={}",
                        name, static_cast<const void*>(this), static_cast<int>(from_node), (NodeMask{0,1} << to_node).str(), dst_local[from_node].nodes.str());
                }
            }
            if (to_type == CB_NODE_SRC) {  // src
                dst_src[from_node].nodes.setBit(to_node);
            }
            if (to_type == CB_NODE_DST) {  // dst
                PNR_ASSERT(0, "wire from dst to dst: {} - {}\n", pair.first, pair.second);
            }
            if (to_type == CB_NODE_JOINT) {  // joint
                dst_joint[from_node].nodes.setBit(to_node);
            }
        }
        if (from_type == CB_NODE_JOINT) {  // joint
            if (to_type == CB_NODE_LOCAL) {  // local
                joint_local[from_node].nodes.setBit(to_node);
                local_input_nodes.setBit(to_node);
            }
            if (to_type == CB_NODE_SRC) {  // src
                joint_src[from_node].nodes.setBit(to_node);
            }
            if (to_type == CB_NODE_DST) {  // dst
                PNR_ASSERT(0, "wire from joint to dst: {} - {}\n", pair.first, pair.second);
            }
            if (to_type == CB_NODE_JOINT) {  // joint
                joint_joint[from_node].nodes.setBit(to_node);
            }
        }
    }
    const NodeMask internal_sources = materializeIntraCbContinuations();
    for (const auto& [name, src] : src_nodes_by_name) {
        if (src < CB_MAX_NODES && !internal_sources.testBit(src)) {
            ResolvedJumpTable::insert(dst_by_src[src], ResolvedJump{
                jumpDeltaFromIndex(src), type_id, src, {}, false});
        }
    }
    rebuildOutgoingSrcs();
    int debug_dst = debugEnvInt("SCALEPNR_DEBUG_CB_DST");
    int debug_local = debugEnvInt("SCALEPNR_DEBUG_CB_LOCAL");
    if (debug_dst >= 0 && debug_dst < CB_MAX_NODES) {
        bool local_bit = debug_local >= 0 && debug_local < CB_MAX_NODES
            && (dst_local[debug_dst].nodes & (NodeMask{0,1} << debug_local)) != NodeMask{};
        PNR_LOG1("CBAR", "debug final cb='{}' cb_ptr={} dst={} local={} local_bit={} dst_local={}",
            name, static_cast<const void*>(this), debug_dst, debug_local, local_bit, dst_local[debug_dst].nodes.str());
    }
    for (int pos=0; pos < CB_MAX_NODES; ++pos) {
        PNR_LOG3("CBAR", "loadFromSpec, local_src[{}]: {}", pos, local_src[pos].nodes.str());
        PNR_LOG3("CBAR", "loadFromSpec, local_joint[{}]: {}", pos, local_joint[pos].nodes.str());
        PNR_LOG3("CBAR", "loadFromSpec, local_local[{}]: {}", pos, local_local[pos].nodes.str());
        PNR_LOG3("CBAR", "loadFromSpec, src_joint[{}]: {}", pos, src_joint[pos].nodes.str());
        PNR_LOG3("CBAR", "loadFromSpec, joint_src[{}]: {}", pos, joint_src[pos].nodes.str());
        PNR_LOG3("CBAR", "loadFromSpec, joint_local[{}]: {}", pos, joint_local[pos].nodes.str());
        PNR_LOG3("CBAR", "loadFromSpec, joint_joint[{}]: {}", pos, joint_joint[pos].nodes.str());
        PNR_LOG3("CBAR", "loadFromSpec, dst_src[{}]: {}", pos, dst_src[pos].nodes.str());
        PNR_LOG3("CBAR", "loadFromSpec, dst_local[{}]: {}", pos, dst_local[pos].nodes.str());
        PNR_LOG3("CBAR", "loadFromSpec, dst_joint[{}]: {}", pos, dst_joint[pos].nodes.str());
    }
}

// Resolve a normalized LOCAL ID for Device's resource-pin mapping.
int CBType::localNodeNum(const std::string& name) const
{
    std::string normalized = stripTypePrefix(name, this->name);
    std::string base;
    int first_id = -1;
    int last_id = -1;
    size_t last_digit_pos = std::string::npos;
    int nums = 0;
    const char* ptr = normalized.c_str();
    for (size_t i=0; i < strlen(ptr); ++i) {
        if (ptr[i] >= '0' && ptr[i] <= '9') {
            ++nums;
            last_digit_pos = i;
            last_id = atoi(ptr + i);
            if (nums == 1) {
                size_t digit_pos = i;
                first_id = atoi(ptr + i);
                while (ptr[i] >= '0' && ptr[i] <= '9' && ptr[i] != 0) {
                    ++i;
                }
                base = std::string(ptr, digit_pos);
            }
        }
    }

    if (nums == 0) {
        nums = 1;
        first_id = 0;
        base = normalized;
    }
    if (nums >= 2 && normalized.find("SRC") == std::string::npos && normalized.find("DST") == std::string::npos) {
        nums = 1;
        first_id = last_id;
        base = normalized.substr(0, last_digit_pos);
    }
    if (nums != 1 || normalized.find("JOINT") != (size_t)-1) {
        return -1;
    }

    auto it = nodes_enum.find(base);
    if (it == nodes_enum.end() || first_id < it->second.base_id || first_id - it->second.base_id >= it->second.cnt) {
        return -1;
    }
    return it->second.start_num + first_id - it->second.base_id;
}

// Find a DST-to-SRC transit path for RouteDesign and RouteEndpoints's
// forward trace; supports up to two JOINTs.
bool CBType::canJump(int dst, int src, int orig_curr, int& joint, int* first_joint)
{
    ensureDerivedMasks();
    PNR_LOG3("CBAR", "canJump, dst: {}, src: {}, dst_src[dst]: {}, dst_joint[dst]: {}, src_joint[src]: {},  intersect: {}",
        dst, src, dst_src.get(dst).nodes.str(), dst_joint.get(dst).nodes.str(), src_joint.get(src).nodes.str(), (dst_joint.get(dst).nodes&src_joint.get(src).nodes).str());
    joint = -1;
    if (first_joint) {
        *first_joint = -1;
    }
    if (dst_src.get(dst).nodes.testBit(src)) {  // direct path
        return true;
    }
    // trying joint
    const NodeMask& dst_to_joints = dst_joint.get(dst).nodes;
    const NodeMask& joints_to_src = src_reachable_joints.get(src).nodes;
    if ((joint = firstCommonJoint(dst_to_joints, joints_to_src)) != -1) {
        return true;
    }
    return dst_to_joints.for_each_set_bit( [&](int index) {
            if ((joint = firstCommonJoint(joints_to_src, joint_joint.get(index).nodes)) != -1) {
                if (first_joint) {
                    *first_joint = index;
                }
                PNR_LOG3("CBAR", "canOut, found double joint {} for dst_to_joints {} and joint_joint[index] {} and joints_to_src {}",
                    joint, dst_to_joints.str(), joint_joint.get(index).nodes.str(), joints_to_src.str());
                return true;
            }
            return false;
        }
    );
}

// No production caller: only former test calls used this query.
#if 0
bool CBType::canInAvoidingJoint(int local, int blocked_joint)
{
    ensureDerivedMasks();
    if (local < 0 || blocked_joint < 0) {
        return false;
    }
    NodeMask blocked = NodeMask{0,1} << blocked_joint;
    NodeMask direct_joints = local_reachable_joints.get(local).nodes;
    return dsts_reaching_local.get(local).nodes.for_each_set_bit([&](int dst) {
        if ((dst_local.get(dst).nodes & (NodeMask{0,1} << local)) != NodeMask{}) {
            return true;
        }
        NodeMask first_joints = dst_joint.get(dst).nodes;
        if ((first_joints & direct_joints & ~blocked) != NodeMask{}) {
            return true;
        }
        return first_joints.for_each_set_bit([&](int first_joint) {
            if (first_joint == blocked_joint) {
                return false;
            }
            return (joint_joint.get(first_joint).nodes & direct_joints & ~blocked) != NodeMask{};
        });
    });
}
#endif

// No production caller: iterateSrcMask and iterate were test-only.
#if 0
int CBState::iterateSrcMask(NodeMask candidates, const Coord& from, const Coord& to,
                            int curr)
{
    if (!type) {
        return -1;
    }
    candidates &= ~(src_busy.nodes | src_deadend.nodes);

    bool past_curr = curr < 0;
    for (uint16_t candidate : type->orderedSrcNodes(to - from)) {
        if (!past_curr) {
            if (candidate == curr) {
                past_curr = true;
            }
            continue;
        }
        if ((candidates & (NodeMask{0,1} << candidate)) != NodeMask{}) {
            return candidate;
        }
    }
    return -1;
}

// Former direct DST or LOCAL exit selector.
int CBState::iterate(bool jump, int pos, const Coord& from, const Coord& to, int curr)
{
    if (!type || pos < 0 || pos >= CB_MAX_NODES) {
        return -1;
    }
    NodeMask candidates = jump ? type->dst_src.get(pos).nodes : type->local_src.get(pos).nodes;
    return iterateSrcMask(candidates, from, to, curr);
}
#endif

// No production caller: leaseOut and leaseJump were unused.
#if 0
bool CBState::leaseOut(int pos, int curr, int orig_curr, int joint)
{
    NodeMask prev_local = local_busy.nodes;
    NodeMask prev_src = src_busy.nodes;

    if ((src_deadend.nodes & (NodeMask{0,1}<<curr)) != NodeMask{}) {
        return false;
    }
    local_busy.nodes |= NodeMask{0,1}<<pos;
    src_busy.nodes |= NodeMask{0,1}<<curr;

    if (local_busy.nodes == prev_local || src_busy.nodes == prev_src) {  // already busy
        local_busy.nodes = prev_local;
        src_busy.nodes = prev_src;
        return false;
    }
    return true;
}
// Former DST and SRC transit lease.
bool CBState::leaseJump(int pos, int curr, int orig_curr, int joint)
{
    NodeMask prev_dst = dst_busy.nodes;
    NodeMask prev_src = src_busy.nodes;

    if ((src_deadend.nodes & (NodeMask{0,1}<<curr)) != NodeMask{}) {
        return false;
    }
    dst_busy.nodes |= NodeMask{0,1}<<pos;
    src_busy.nodes |= NodeMask{0,1}<<curr;

    if (dst_busy.nodes == prev_dst || src_busy.nodes == prev_src) {  // already busy
        dst_busy.nodes = prev_dst;
        src_busy.nodes = prev_src;
        return false;
    }
    return true;
}
#endif

#if 0
// Return the next Tile implied by a numeric jump node.
// Has no working caller.
Coord CBState::makeJump(const Coord& src, int curr, int orig_curr)
{
    return src + jumpDeltaFromIndex(curr);
}
#endif

// Invert the Crossbar's direct typed arcs for backward transit.
// Called by Device topology population and CrossbarTraversal::backwardMasks() for explicit indexes.
CBType::BackwardMasks CBType::buildBackwardMasks() const
{
    BackwardMasks result;
    const auto invert = [&](const StateTable &forward, StateTable &reverse,
                            CBNodeNameType from, CBNodeNameType to)
    {
        for (const auto &[node, row] : forward.values)
            row.nodes.for_each_set_bit([&](int successor)
            {
                reverse[successor].nodes.setBit(node);
                result.ordered_predecessors[(int(to) << 12) | successor]
                    .push_back((int(from) << 12) | node);
                return false;
            });
    };
    // Reverse each forward table in the order used by the typed predecessor walk.
    // Called once per table by buildBackwardMasks().
    // A destination bit contributes a typed predecessor to its own ordered list.
    invert(dst_src, result.source_dsts, CB_NODE_DST, CB_NODE_SRC);
    invert(local_src, result.source_locals, CB_NODE_LOCAL, CB_NODE_SRC);
    invert(joint_src, result.source_joints, CB_NODE_JOINT, CB_NODE_SRC);
    invert(dst_local, result.local_dsts, CB_NODE_DST, CB_NODE_LOCAL);
    invert(joint_local, result.local_joints, CB_NODE_JOINT, CB_NODE_LOCAL);
    invert(local_local, result.local_locals, CB_NODE_LOCAL, CB_NODE_LOCAL);
    invert(dst_joint, result.joint_dsts, CB_NODE_DST, CB_NODE_JOINT);
    invert(joint_joint, result.joint_joints, CB_NODE_JOINT, CB_NODE_JOINT);
    invert(local_joint, result.joint_locals, CB_NODE_LOCAL, CB_NODE_JOINT);
    invert(src_joint, result.joint_sources, CB_NODE_SRC, CB_NODE_JOINT);
    return result;
}

// Map a target direction to the fixed angle table; used by RouteEndpoints enumeration.
uint16_t CBType::directionIndex(Coord delta)
{
    int dx = 0, dy = 0;
    jumpTargetBucket(delta, dx, dy);
    return static_cast<uint16_t>((dx + 7) * 15 + dy + 7);
}

// Preserve short-hop shapes when grouping backward exits, just as SRC loading does.
uint16_t CBType::hopDirectionIndex(Coord delta)
{
    if (std::abs(delta.x) > 7 || std::abs(delta.y) > 7)
        return directionIndex(delta);
    return static_cast<uint16_t>((delta.x + 7) * 15 + delta.y + 7);
}

// Share the crossbar's precomputed ordering with the routing selectors.
const std::array<CBType::AngleBucket, 224> &CBType::angleOrder(Coord angle)
{
    int dx = 0, dy = 0;
    jumpTargetBucket(angle, dx, dy);
    return priorityBucketOrder(dx, dy);
}

// Read direct typed connectivity for the trace's single LOCAL/JOINT choice.
NodeMask CBType::sourceMask(CBNodeNameType from_type, int from_value) const
{
    if (from_type == CB_NODE_JUMP && from_value < 0)
        return valid_src_nodes;
    if (from_value < 0 || from_value >= CB_MAX_NODES)
        return {};
    switch (from_type)
    {
    case CB_NODE_DST: return dst_src.get(from_value).nodes;
    case CB_NODE_LOCAL: return local_src.get(from_value).nodes;
    case CB_NODE_JOINT: return joint_src.get(from_value).nodes;
    case CB_NODE_SRC: return NodeMask{0, 1} << from_value;
    default: return {};
    }

}
