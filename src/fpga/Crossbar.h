#pragma once

// This is how I see Crossbar, nodes on one side, nodes on other side and intermediate flexible joint nodes.
// Possible connection pairs are read from database for each type of tile
//
//                                                 CHAIN NODES  NODES FROM/TO
//                                                    │││││     UPPER TILE
//                                                    │││││      ││
//       NODES FROM/TO LEFT TILE              ┌───────┼┼┼┼┼──────┼┼────────────────┐      NODES FROM/TO
//    ──────────────────────────────┐         │    ┌──┼┼┼┼┼──────┼┼────────────────┼──────RIGHT TILE
//    ──────────────────────────────┼─────────┼────┼──┼┼┼┼┼──┐   ││    ┌───────────┼──────
//                                  │    ┌────┼────┼──┼┼┼┼┼──┼───┘│    │    ┌─────┐│
//                                  │    │    │    │  │││││  │    │    │    │     ││
//                  ┌───────────────┼────┼────┼────┼──▲▲▲▲▲──▲────▲────▲────▲──┐  ││
//                  │             ┌─▼─┐┌─▼─┐┌─▼─┐┌─▼─┐│││││┌─┴─┐┌─┴─┐┌─┴─┐┌─┴─┐│  ││
//                  │             │MUX││MUX││MUX││MUX│││││││MUX││MUX││MUX││MUX││  ││ NODES
//                  │             └┬┬┬┘└┬┬┬┘└┬┬┬┘└┬┬─┘│││││└▲▲▲┘└─▲▲┘└▲▲▲┘└▲▲▲┘│  ││ FROM/TO
//                  │              │││  │││  │││  │└──┤│││└─┼┼┼─┐ ││  │││┌─┘││ │  ││ BOTTOM
//                  │              │││  │││  ││└──┼───┼┘│└──┼┼┼┐│ ││  ││││┌─┘│ │  ││ TILE
//                  │ Tile         │││  │││  │└───┼───┼─┼───┘││││ ││  ││└┼┼─┐│ │  ││
//                  │              │││  │└┼──┼┬───┼───┼─┼────┘│││ ││  ││ ││ ││ │  ││
//                  │              │└┼──┼─┼─┐││ ┌─┼───┼─┴─────┼┼┼─┼┴──┼┼─┼┼┐││ │  ││
//                  │ Crossbar     │ │  │ │ │││ │ │ ┌─┼──┬──┐ │││ │ ┌─┘│ │││││ │  ││
//                  │              │ └──┼┐│┌▼▼▼─▼─▼─▼┐│  │ ┌┴─┴┴┴─┴─┴┐ │ │││││ │
//                  │              │┌───┘│││MUX JOINT││  │ │MUX JOINT│ │ │││││ │
//                  │              ││    ││└┬┬┬┬┬┬┬─┬┘│  │ └▲▲▲──▲▲─▲┘ │ │││││ │
//                  │              ││┌───┼┼─┘││││││┌┼─┴─┐│  │││  ││┌┼──┼─┘││││ │
//                  │              │││  ┌┼┼──┘││││││└───┼┼──┘││  │││└─┐│  ││││ │
//                  │              │││  │││   ││││└┼────┼┼┬──┘│  │││  ││  ││││ │
//                  │              │││  ││├──┐│││└─┼───┐│││   │  │││  ││┌─┘│││ │
//                  │              │││  │││  │││└──┼──┐││││   │  │││  │││  │││ │
//                  │              │││  │││  ││└──┐│┌─┼┼┼┼┼──┐│  │││  │││  │││ │
//                  │              │││  │││  ││┌──┼┼┼─┼┼┼┼┼─┐││  │││  │││  │││ │
//                  │             ┌▼▼▼┐┌▼▼▼┐┌▼▼▼┐┌▼▼▼┐│││││┌┴┴┴┐┌┴┴┴┐┌┴┴┴┐┌┴┴┴┐│
//                  │             │MUX││MUX││MUX││MUX│││││││MUX││MUX││MUX││MUX││
//                  │             └─┬─┘└─┬─┘└─┬─┘└─┬─┘│││││└─▲─┘└─▲─┘└─▲─┘└─▲─┘│
//                  └───────────────▼────▼────▼────▼-─▼▼▼▼▼──┼────┼────┼────┼──┘
//
//                                   NODES TO LOGIC  CTRL NODES  NODES FROM LOGIC
//
//                                                  ELEMENTS

#include <string>
#include <stdint.h>
#include <array>
#include <map>
#include <set>
#include <span>
#include <unordered_map>
#include <utility>
#include <vector>
#include <memory>

#include "DeviceFormat.h"
#include "Types.h"
#include "debug.h"
#include "NodeMask.h"
#include "InternedString.h"
#include "SharedMap.h"

#define CB_MAX_NODES 4096
#define CB_INVALID_TYPE_ID 0xffff

namespace fpga {

typedef std::vector<std::vector<std::vector<std::vector<std::vector<std::string>>>>> TechMap;  // "aaa\nbbb;ccc=ddd,eee:fff" easy substitutions descriptions format

struct CBJumpNode  // this is a jump in mesh
{
    union {
        struct {
            uint16_t num:4;
            uint16_t delta_y:4;
            uint16_t delta_x:4;
        };
        uint16_t jump;
    }__attribute__((packed));
}__attribute__((packed));

struct CBLocalNode  // this is a generic local node to a Tile
{
    uint16_t local;
}__attribute__((packed));

struct CBJointNode  // this is a joint node inside CB
{
    uint16_t joint;
}__attribute__((packed));

struct CBJumpState
{  // [(delta_x << 8) + (delta_y << 4) + num]
    NodeMask jump;
    bool operator==(const CBJumpState&) const = default;
};

struct CBLocalState
{
    NodeMask local;
    bool operator==(const CBLocalState&) const = default;
};

struct CBJointState
{
    NodeMask joint;
    bool operator==(const CBJointState&) const = default;
};

enum CBNodeNameType : uint8_t
{
    CB_NODE_LOCAL,
    CB_NODE_JOINT,
    CB_NODE_JUMP,
    CB_NODE_SRC,
    CB_NODE_DST,
};

struct CBNodeNameKey
{
    uint16_t type;
    uint16_t value;

    // Compare typed keys used by node-name lookup tables.
    bool operator==(const CBNodeNameKey& other) const
    {
        return type == other.type && value == other.value;
    }
};

struct CBNodeNameKeyHash
{
    // Hash typed keys for node annotations and outgoing-SRC indexes.
    std::size_t operator()(const CBNodeNameKey& key) const
    {
        return (static_cast<std::size_t>(key.type) << 16) | key.value;
    }
};

struct CBConnNameKey
{
    uint16_t from_type;
    uint16_t from_value;
    uint16_t to_type;
    uint16_t to_value;

    // Compare directed edge keys used by connection-name lookup.
    bool operator==(const CBConnNameKey& other) const
    {
        return from_type == other.from_type && from_value == other.from_value
            && to_type == other.to_type && to_value == other.to_value;
    }
};

struct CBConnName
{
    // Annotation text and equal connection tables are shared between subtypes.
    InternedString from;
    InternedString to;
    // Compare aliases when sharing immutable connection tables.
    bool operator==(const CBConnName&) const = default;
};

struct CBConnNameKeyHash
{
    // Hash directed edge keys for connection annotations.
    std::size_t operator()(const CBConnNameKey& key) const
    {
        return (static_cast<std::size_t>(key.from_type) << 48)
            | (static_cast<std::size_t>(key.from_value) << 32)
            | (static_cast<std::size_t>(key.to_type) << 16)
            | key.to_value;
    }
};

// Subtypes normally have identical annotations. Share the complete table,
// including its hash nodes and alias vectors, until one owner actually edits
// it. Lookup never detaches; mutable references must not span a table copy.
using CBConnNameTable = SharedMap<
    std::unordered_map<CBConnNameKey, std::vector<CBConnName>, CBConnNameKeyHash>>;

struct CBType
{
    uint8_t size = 0;
    uint8_t first_joint_num = 0;
    uint8_t first_src_num = 0;
    std::string name;
    uint16_t type_id = CB_INVALID_TYPE_ID;
    uint16_t base_type_id = CB_INVALID_TYPE_ID;

    CBType() = default;
    // Create an empty named Crossbar before loading its topology.
    // Called by Device::loadCBFromSpec() and named routing fixtures.
    explicit CBType(std::string type_name) : name(std::move(type_name)) {}

    struct ResolvedJump
    {
        Coord delta;
        uint16_t target_cb_type_id = CB_INVALID_TYPE_ID;
        CBJumpState dsts;
        std::unordered_map<uint16_t, InternedString> dst_wires;
        bool target_tile_coord = false;
        // Compare resolved landings while Device shares equal type tables.
        bool operator==(const ResolvedJump& other) const;
    };

    struct ResolvedJumpTable
    {
        SharedMap<std::unordered_map<uint16_t, std::vector<ResolvedJump>>> values;

        // Create a SRC entry while the loader builds resolved jumps.
        std::vector<ResolvedJump>& operator[](int src)
        {
            return values[static_cast<uint16_t>(src)];
        }

        // Read a SRC entry without inserting during routing.
        const std::vector<ResolvedJump>& operator[](int src) const
        {
            return get(src);
        }

        // Return an empty jump list for a missing SRC during lookup.
        const std::vector<ResolvedJump>& get(int src) const
        {
            static const std::vector<ResolvedJump> empty;
            auto it = values.find(static_cast<uint16_t>(src));
            return it == values.end() ? empty : it->second;
        }

        // Reset resolved jumps before loading a replacement type.
        void clear()
        {
            values.clear();
        }
    };

    struct ResolvedLocal
    {
        Coord delta;
        uint16_t target_cb_type_id = CB_INVALID_TYPE_ID;
        CBNodeNameType target_node_type = CB_NODE_LOCAL;
        NodeMask target_nodes;
        // Compare dedicated landings while sharing equal type tables.
        bool operator==(const ResolvedLocal& other) const;
    };

    struct ResolvedLocalTable
    {
        SharedMap<std::unordered_map<uint16_t, std::vector<ResolvedLocal>>> values;

        // Create a LOCAL entry while the loader builds dedicated links.
        std::vector<ResolvedLocal>& operator[](int local)
        {
            return values[static_cast<uint16_t>(local)];
        }

        // Read a LOCAL entry without inserting during routing.
        const std::vector<ResolvedLocal>& operator[](int local) const
        {
            return get(local);
        }

        // Return an empty link list for a missing LOCAL during lookup.
        const std::vector<ResolvedLocal>& get(int local) const
        {
            static const std::vector<ResolvedLocal> empty;
            auto it = values.find(static_cast<uint16_t>(local));
            return it == values.end() ? empty : it->second;
        }

        // Reset dedicated links before loading a replacement type.
        void clear()
        {
            values.clear();
        }
    };

    template<typename State>
    struct StateTable
    {
        SharedMap<std::unordered_map<uint16_t, State>> values;

        // Create a numeric node entry while loading connectivity.
        State& operator[](int node)
        {
            return values[static_cast<uint16_t>(node)];
        }

        // Read a node entry without inserting during routing.
        const State& operator[](int node) const
        {
            return get(node);
        }

        // Return an empty state for a missing node in mask queries.
        const State& get(int node) const
        {
            static const State empty{};
            auto it = values.find(static_cast<uint16_t>(node));
            return it == values.end() ? empty : it->second;
        }

        // Reset a typed mask table before rebuilding connectivity.
        void clear()
        {
            values.clear();
        }
    };

    StateTable<CBJumpState> local_src;
    StateTable<CBJointState> local_joint;
    StateTable<CBLocalState> local_local;
    // Dedicated fabrics use ordinary local nodes internally and resolve their
    // cross-tile continuations numerically through this table.
    ResolvedLocalTable local_by_local;
    StateTable<CBJointState> src_joint;
    ResolvedJumpTable dst_by_src;  // maps a selected SRC bit to destination bits and target delta
    // Numeric routing-priority deltas loaded for this SRC bit.
    SharedMap<std::unordered_map<uint16_t, std::vector<Coord>>> src_priority_deltas;
    StateTable<CBJumpState> priority_srcs_by_delta;  // loaded numeric delta -> SRC bits used for route priority
    StateTable<CBJumpState> joint_src;
    StateTable<CBLocalState> joint_local;
    StateTable<CBJointState> joint_joint;
    StateTable<CBJumpState> dst_src;
    StateTable<CBLocalState> dst_local;
    StateTable<CBJointState> dst_joint;
    StateTable<CBJumpState> joint_reachable_srcs;
    StateTable<CBJointState> src_reachable_joints;
    StateTable<CBJointState> local_reachable_joints;
    StateTable<CBJumpState> dsts_reaching_src;
    StateTable<CBJumpState> dsts_reaching_local;
    NodeMask local_input_nodes;
    NodeMask local_output_nodes;
    NodeMask valid_src_nodes;
    NodeMask valid_dst_nodes;
    // Database-declared local nodes that continuously provide logical one.
    NodeMask constant_one_nodes;
    // Database-declared local nodes that continuously provide logical zero.
    NodeMask constant_zero_nodes;

    struct NodeEnum
    {
        int base_id;   // id it starts from
        int cnt;       // nodes count
        int start_num; // start number it gets
    };

    std::map<std::string,NodeEnum> nodes_enum;
    SharedMap<std::unordered_map<CBNodeNameKey, InternedString, CBNodeNameKeyHash>> node_names;
    SharedMap<std::unordered_map<std::string, uint16_t>> local_nodes_by_name;
    SharedMap<std::unordered_map<std::string, uint16_t>> src_nodes_by_name;
    SharedMap<std::unordered_map<std::string, uint16_t>> dst_nodes_by_name;
    SharedMap<std::unordered_map<std::string, uint16_t>> joint_nodes_by_name;
    SharedMap<std::unordered_map<uint32_t, std::array<std::string, 16>>> jump_lane_keys_by_role_delta;
    SharedMap<std::unordered_map<std::string, uint16_t>> jump_nodes_by_lane_key;
    CBConnNameTable conn_names;
    std::unordered_map<CBNodeNameKey, std::vector<uint16_t>, CBNodeNameKeyHash> outgoing_srcs;

    // Cache the loaded numeric SRC bits in angle order for each target direction.
    std::unordered_map<uint16_t, std::vector<uint16_t>> ordered_srcs_by_target;
    // Cache only SRCs reachable from one node in the same loaded priority.
    std::unordered_map<uint32_t, std::vector<uint16_t>> ordered_node_srcs_by_target;

    struct TerminalEntry
    {
        uint16_t dst = 0;
        int16_t joint = -1;
        int16_t joint2 = -1;
    };

    // Terminal paths are derived lazily only for endpoint locals used by routing.
    std::unordered_map<uint16_t, std::vector<TerminalEntry>> terminal_entries_by_local;
    TechMap annotation_map;
    bool derived_masks_valid = false;
    bool node_banks_valid = false;
    SharedMap<std::unordered_map<uint16_t, uint8_t>> small_node_numbers;
    SharedMap<std::unordered_map<uint16_t, uint16_t>> large_node_numbers;

    // Pools live only during loading; equal containers remain shared afterwards.
    struct SharedDataPool
    {
        decltype(local_src.values)::Pool jumps;
        decltype(local_local.values)::Pool locals;
        decltype(local_joint.values)::Pool joints;
        decltype(dst_by_src.values)::Pool resolved_jumps;
        decltype(local_by_local.values)::Pool resolved_locals;
        decltype(src_priority_deltas)::Pool priorities;
        decltype(node_names)::Pool names;
        decltype(local_nodes_by_name)::Pool lookups;
        decltype(jump_lane_keys_by_role_delta)::Pool lanes;
        decltype(conn_names)::Pool connections;
        decltype(small_node_numbers)::Pool small_nodes;
        decltype(large_node_numbers)::Pool large_nodes;
    };
    // Share equal immutable tables while Device groups loaded CB types.
    void shareCommonData(SharedDataPool& pool);

    // Collect numeric name ranges before loadFromSpec builds connection masks.
    void preParseNode(std::string name, TechMap& map, bool finish);
    // Classify one loaded wire endpoint for directed PIP tables.
    int /*0-3*/ parseNode(std::string name, TechMap& map,
                         CBLocalNode& local_node, CBJumpNode& src_node, CBJumpNode& dst_node, CBJointNode& joint_node,
                         CBLocalState& local_state, CBJumpState& src_state, CBJumpState& dst_state, CBJointState& joint_state,
                         CBNodeNameType one_number_jump_role = CB_NODE_JUMP,
                         bool classify_only = false, bool force_jump_role = false);

    // Build typed connectivity from a tile-type spec during Device loading.
    void loadFromSpec(const CBTypeSpec& spec, TechMap& map);
    // Resolve a normalized local name when Device maps resource pins.
    int localNodeNum(const std::string& name) const;
    // No production caller for ensureLocalNode.
    // int ensureLocalNode(const std::string& name);
    // Keep distinct physical local wires distinct in the tile-link loader.
    int ensureExactLocalNode(const std::string& name);
    // Attach a diagnostic name to a numeric node during loading or tests.
    void rememberNodeName(CBNodeNameType type, int value, const std::string& name);
    // Read a numeric node name for diagnostics and route export.
    const std::string* nodeName(CBNodeNameType type, int value) const;
    // Return the stored annotation for consumers that use interned strings.
    // Called by nodeName() and dstName().
    const InternedString* internedNodeName(CBNodeNameType type, int value) const;
    // Resolve a named node for pin mapping and database loading.
    int nodeNum(CBNodeNameType type, const std::string& name) const;
    // Retain an exact directed PIP name pair for route export.
    void rememberConnName(CBNodeNameType from_type, int from_value,
                          CBNodeNameType to_type, int to_value,
                          const std::string& from_name, const std::string& to_name);
    // Rank physical hop directions using the immutable angle-order array.
    static uint16_t anglePriorityRank(Coord target_delta, Coord hop_delta);
    static uint16_t directionIndex(Coord delta);
    static uint16_t hopDirectionIndex(Coord delta);
    struct AngleBucket
    {
        int8_t dx;
        int8_t dy;
        uint16_t first_src;
    };

    static const std::array<AngleBucket, 224> &angleOrder(Coord angle);

    // Index resolved SRC displacements for angle ordering after loading.
    void rebuildPrioritySrcsByDelta();
    // Rebuild reachable-source and terminal masks used by route tracing.
    void rebuildOutgoingSrcs();
    // Materialize same-wire SRC/DST roles during loadFromSpec.
    // Return the SRC mask without expanding forks.
    NodeMask materializeIntraCbContinuations();
    // Find same-wire continuations without an outgoing physical jump, ordered by SRC.
    std::vector<std::pair<uint16_t, uint16_t>> internalJumpCandidates() const;
    // Replace selected same-wire SRC/DST pairs with JOINTs.
    void reclassifyInternalJumps(std::span<const std::pair<uint16_t, uint16_t>> pairs);
    // Refresh derived topology masks before routing queries when invalidated.
    void ensureDerivedMasks();
    // Prepare dense search IDs for the two independent Crossbar node banks.
    // Called by rebuildOutgoingSrcs() and the typed path search.
    void rebuildNodeBanks();
    // Return the in-bank ID of a node named by a database or replay.
    // Called by the typed path search.
    int bankNodeNumber(CBNodeNameType type, int node) const;
    // Combine resolved landing bits for one SRC during jump inspection.
    NodeMask dstMaskForSrc(int src) const;
    // Compare resolved jumps while Device groups routing subtypes.
    bool sameDstBySrc(const CBType& other) const;
    // Compare all numeric routing data while Device groups subtypes.
    bool sameRoutingSubtype(const CBType& other) const;

    // Find a direct or short joint path from LOCAL to SRC for takeoff.
    bool canOut(int local, int src, int orig_curr, int& joint, int* first_joint = nullptr);
    // Find a direct or short joint path from DST to SRC for transit.
    bool canJump(int dst, int src, int orig_curr, int& joint, int* first_joint = nullptr);
    // Find a direct or short joint path from DST to LOCAL for grounding.
    bool canIn(int dst, int local, int& joint, int* first_joint = nullptr);
    // No production caller for canInAvoidingJoint.
    // bool canInAvoidingJoint(int local, int blocked_joint);

    // Read the existing DST/LOCAL/JOINT-to-SRC bitmap directly.
    NodeMask sourceMask(CBNodeNameType from_type, int from_value) const;

};

struct CBState
{
    CBJumpState src_busy;
    CBLocalState local_busy;
    CBJumpState joint_busy;
    CBJumpState dst_busy;
    CBJumpState src_deadend;
    CBJumpState dst_deadend;
    CBJointState joint_dst_deadend;
    CBType* type;

    // Restore occupancy while retaining the deadends learned since the snapshot.
    // Called by route repair, Moving and Docking when restoring leases.
    void restoreLeases(const CBState& saved) {
        NodeMask learned = src_deadend.jump;
        NodeMask learned_dst = dst_deadend.jump;
        NodeMask learned_joints = joint_dst_deadend.joint;
        *this = saved;
        src_deadend.jump |= learned;
        dst_deadend.jump |= learned_dst;
        joint_dst_deadend.joint |= learned_joints;
    }

    // No production callers for iterateSrcMask or iterate.
    // int iterateSrcMask(NodeMask candidates, const Coord& from, const Coord& to, int curr = 0);
    // int iterate(bool jump, int pos, const Coord& from, const Coord& to, int curr = 0);
    // Check direct and joint-assisted free exits for placement takeoff checks.
    bool hasFreeOut(int pos);
    // No production callers for leaseOut or leaseJump.
    // bool leaseOut(int pos, int curr, int orig_curr, int joint = -1);
    // bool leaseJump(int pos, int curr, int orig_curr, int joint = -1);
    // Lease a DST, LOCAL, and optional JOINT for terminal ingress.
    bool leaseIn(int pos, int curr, int joint = -1);
    // No production caller for makeJump.
    // Coord makeJump(const Coord& src, int curr, int orig_curr);

};

}
