#pragma once

#include "LocalSearch.h"
#include "Tile.h"
#include "RouteSearchBudget.h"

#include <memory>
#include <unordered_map>
#include <unordered_set>

namespace pnr::route_detail
{

// One Crossbar owns two disjoint banks. A nested fast search supplies the
// matching pair again if a dedicated link returns to this Crossbar.
class CrossbarVisits
{
    std::array<NodeMask256, 2> small{};
    std::unique_ptr<std::array<NodeMask1024, 2>> large;
    std::unordered_set<uint64_t> undeclared;

public:
    // Only bounded pin walks need a depth for each admitted node on this Tile.
    std::unordered_map<int, size_t> shortest_prefix;

    // Allocate the wide banks only for a large Crossbar.
    // Called by visitAllLocalBackward() and visitAllLocalForward() and the fast search when it first enters a Tile.
    explicit CrossbarVisits(fpga::CBType &type)
    {
        if (!type.node_banks_valid)
            type.rebuildNodeBanks();
        if (type.size)
            large = std::make_unique<std::array<NodeMask1024, 2>>();
    }

    // Keep a node marked during descent and, for a completed scan, across sibling paths.
    // Called by visitAllLocalBackward() and visitAllLocalForward(), visitAllLocalPaths(), visitAllLinkedCrossbars() and markJointDstDeadend().
    template<typename Visit>
    bool visit(const LocalSearchNode &node, Visit &&then, const bool *keep = nullptr)
    {
        const int index = node.tile->cb_type->bankNodeNumber(node.type, node.node);
        if (index < 0)
        {
            // Older captures can contain a node absent from the CBType.
            const auto key = (uint64_t(node.type) << 32) | uint32_t(node.node);
            if (!undeclared.insert(key).second)
                return false;
            const bool found = then();
            if (!keep || !*keep)
                undeclared.erase(key);
            return found;
        }
        const bool jump = node.type == fpga::CB_NODE_SRC || node.type == fpga::CB_NODE_DST;
        auto &word = large ? (*large)[jump].words[index / 128] : small[jump].words[index / 128];
        const auto bit = __uint128_t{1} << (index % 128);
        if (word & bit)
            return false;
        word |= bit;
        const bool found = then();
        if (!keep || !*keep)
            word &= ~bit;
        return found;
    }
};

// Fast search may extend a path after local arcs fail. It owns the next
// Crossbar's visits and passes the same budget to the next local call.
using ContinuePath = absl::FunctionRef<bool(const LocalNodePath &, bool &)>;
struct ActiveLocalPath
{
    RouteSearchBudget &budget;
    RouteSearchBudget::ProbeTimer &timer;
    bool &reached_dst;
    CrossbarVisits &nodes;
    ContinuePath extend;
};

} // namespace pnr::route_detail
