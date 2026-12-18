#pragma once

#include "Tile.h"
#include <absl/container/flat_hash_map.h>
#include <absl/container/flat_hash_set.h>
#include <array>
#include <tuple>
#include <variant>

namespace pnr
{

// Index the stack-owned node masks for Tiles on one backward RouteEndpoints path.
// Used by reverseFastSearchToAnchor(), routeBackwardToTakeoff() and localSearch().
class ActiveReversePath
{
    using Banks = std::array<__uint128_t *, 2>;
    using Node = std::tuple<const fpga::Tile *, fpga::CBNodeNameType, int>;

    absl::flat_hash_map<const fpga::Tile *, Banks> active;
    // Captured CBs can supply sparse IDs without entries in the dense banks.
    absl::flat_hash_set<Node> unmapped;

    // Find the active bit word for a typed node with a bank number.
    // Called by contains() and NodeMark().
    static __uint128_t &word(Banks banks, fpga::CBNodeNameType kind, int index)
    {
        const bool jump = kind == fpga::CB_NODE_SRC || kind == fpga::CB_NODE_DST;
        return banks[jump][index / 128];
    }

public:
    // Check one exact typed node on the active path.
    // Called by the backward RouteEndpoints anchor, nearby, and physical hop searches.
    bool contains(const fpga::Tile &tile, fpga::CBNodeNameType kind, int node) const
    {
        const auto found = active.find(&tile);
        if (found == active.end())
            return false;
        const int index = tile.cb_type->bankNodeNumber(kind, node);
        if (index < 0)
            return unmapped.contains({&tile, kind, node});
        return word(found->second, kind, index) & (__uint128_t{1} << (index % 128));
    }

    class TileScope
    {
        ActiveReversePath &path;
        fpga::Tile &tile;
        std::variant<std::monostate, std::array<NodeMask256, 2>,
                     std::array<NodeMask1024, 2>> masks;

        // Register the two stack masks while this Tile's first frame is active.
        // Called by TileScope() with the width selected by CBType.
        template <typename Mask>
        void registerMasks()
        {
            auto &storage = masks.emplace<std::array<Mask, 2>>();
            path.active.emplace(&tile, Banks{storage[0].words.data(), storage[1].words.data()});
        }

    public:
        // Keep the first active frame's masks available on a Tile revisit.
        // Called at backward RouteEndpoints roots, compact transits, and typed bridge entries.
        TileScope(ActiveReversePath &path, fpga::Tile &tile) : path(path), tile(tile)
        {
            if (path.active.contains(&tile))
                return;
            if (!tile.cb_type->node_banks_valid)
                tile.cb_type->rebuildNodeBanks();
            if (tile.cb_type->size == 0)
                registerMasks<NodeMask256>();
            else
                registerMasks<NodeMask1024>();
        }

        TileScope(const TileScope &) = delete;
        TileScope &operator=(const TileScope &) = delete;

        // Remove the registry entry before the stack masks go out of scope.
        // Called when a backward RouteEndpoints TileScope leaves its recursive frame.
        ~TileScope()
        {
            if (masks.index() != 0)
                path.active.erase(&tile);
        }
    };

    class NodeMark
    {
        ActiveReversePath &path;
        Node key;
        __uint128_t *bits = nullptr;
        __uint128_t bit = 0;
        bool marked;

    public:
        // Mark a typed node in its Tile's existing scope, rejecting repeats.
        // Called at backward RouteEndpoints roots, compact transits, and typed bridge steps.
        NodeMark(ActiveReversePath &path, fpga::Tile &tile,
                 fpga::CBNodeNameType kind, int node) : path(path), key(&tile, kind, node)
        {
            const int index = tile.cb_type->bankNodeNumber(kind, node);
            if (index < 0)
            {
                marked = path.unmapped.insert(key).second;
                return;
            }

            bits = &word(path.active.find(&tile)->second, kind, index);
            bit = __uint128_t{1} << (index % 128);
            marked = (*bits & bit) == 0;
            *bits |= bit;
        }

        NodeMark(const NodeMark &) = delete;
        NodeMark &operator=(const NodeMark &) = delete;

        // Tell the search whether this step added a new node.
        // Called by the typed backward RouteEndpoints bridge search.
        explicit operator bool() const { return marked; }

        // Remove only the bit inserted by this frame, so sibling paths can use it.
        // Called when a backward RouteEndpoints NodeMark leaves its recursive frame.
        ~NodeMark()
        {
            if (!marked)
                return;
            if (bits)
                *bits &= ~bit;
            else
                path.unmapped.erase(key);
        }
    };
};

} // namespace pnr
