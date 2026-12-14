#pragma once

#include "Crossbar.h"

#include <memory>

namespace pnr
{

// Project a caller's typed candidate set into the corresponding dense bank.
// Called by visitSearchMask() and the fast search cursor initializer.
// Each sparse candidate has its own Crossbar-specific bit number.
template<typename Mask>
bool packSearchNodes(const fpga::CBType &type, fpga::CBNodeNameType kind,
                     const NodeMask &source, Mask &packed, int begin, int end)
{
    if (!type.node_banks_valid)
        return false;
    if (begin == 0 && end >= NodeMask::bit_count)
        return !source.for_each_set_bit([&](int node)
        {
            const int bit = type.bankNodeNumber(kind, node);
            if (bit < 0)
                return true;
            packed.setBit(bit);
            return false;
        });
    for (int node = source.nextSetBit(begin); node >= 0 && node < end;
         node = source.nextSetBit(node + 1))
    {
        const int bit = type.bankNodeNumber(kind, node);
        if (bit < 0)
            return false;
        packed.setBit(bit);
    }
    return true;
}

// Use the Crossbar's mask width and keep sparse numeric fixtures readable.
// Called by forEachSearchNode() and the typed numeric fastSearch().
template<typename Visit>
bool visitSearchMask(const fpga::CBType &type, fpga::CBNodeNameType kind,
                     const NodeMask &source, int begin, int end, Visit &&visit)
{
    const auto decode = [&](int bit) { return type.externalNodeNumber(kind, bit); };
    if (type.size == 0)
    {
        NodeMask256 packed;
        if (packSearchNodes(type, kind, source, packed, begin, end))
            return visit(packed, 0, packed.bit_count, decode);
    }
    else
    {
        NodeMask1024 packed;
        if (packSearchNodes(type, kind, source, packed, begin, end))
            return visit(packed, 0, packed.bit_count, decode);
    }
    return visit(source, begin, end, [](int bit) { return bit; });
}

// Visit eligible nodes in numeric order and pass the external ID to the caller.
// Called by localSearch(), its terminal table and the fast bridge search.
// Every surviving node must be tested until the caller accepts one.
template<typename Visit>
bool forEachSearchNode(const fpga::CBType &type, fpga::CBNodeNameType kind,
                       const NodeMask &source, Visit &&visit,
                       int start = 0)
{
    return visitSearchMask(type, kind, source, start, CB_MAX_NODES,
        [&](const auto &mask, int begin, int end, const auto &decode)
        {
            for (int bit = mask.nextSetBit(begin); bit >= 0 && bit < end;
                 bit = mask.nextSetBit(bit + 1))
                if (visit(decode(bit)))
                    return true;
            return false;
        });
}

// Find the first eligible node at or above an external numeric ID.
// Called by the FastSearch terminal and bridge cursors.
template<typename Eligible>
int firstSearchNode(const fpga::CBType &type, fpga::CBNodeNameType kind,
                    const NodeMask &source, int start, Eligible &&eligible)
{
    int result = -1;
    forEachSearchNode(type, kind, source, [&](int node)
    {
        if (!eligible(node))
            return false;
        result = node;
        return true;
    }, start);
    return result;
}

// Own the remaining candidates for a traced hop in the active Crossbar width.
// Used by FastSearchCursor and BackwardDstCursor.
class SearchNodeCandidates
{
    NodeMask256 small;
    std::unique_ptr<NodeMask1024> wide;
    std::unique_ptr<NodeMask> sparse;
    const fpga::CBType *crossbar = nullptr;
    fpga::CBNodeNameType kind = fpga::CB_NODE_LOCAL;

public:
    // Initialize one cursor from its first set of eligible nodes.
    // Called by keepAvailable().
    void assign(const fpga::CBType &type, fpga::CBNodeNameType role, const NodeMask &source)
    {
        crossbar = &type;
        kind = role;
        if (type.size == 0)
        {
            wide.reset();
            small = {};
            if (packSearchNodes(type, role, source, small, 0, CB_MAX_NODES))
            {
                sparse.reset();
                return;
            }
        }
        else
        {
            if (!wide) wide = std::make_unique<NodeMask1024>();
            *wide = {};
            if (packSearchNodes(type, role, source, *wide, 0, CB_MAX_NODES))
            {
                sparse.reset();
                return;
            }
            wide.reset();
        }
        if (!sparse) sparse = std::make_unique<NodeMask>();
        *sparse = source;
    }

    // Emit remaining candidates in numeric order with their dense number if available.
    // Called by keepAvailable(), nextSource(), firstRemaining(), and forwardBridgeToSource().
    template<typename Visit>
    bool forEach(Visit &&visit) const
    {
        if (sparse)
            return sparse->for_each_set_bit([&](int node) { return visit(node, -1); });
        const auto decode = [&](int bit) { return visit(crossbar->externalNodeNumber(kind, bit), bit); };
        return wide ? wide->for_each_set_bit(decode) : small.for_each_set_bit(decode);
    }

    // Remove one consumed or newly blocked candidate.
    // Called by keepAvailable() and consume().
    void clear(int node)
    {
        if (node < 0) return;
        if (sparse)
        {
            sparse->clearBit(node);
            return;
        }
        const int bit = crossbar->bankNodeNumber(kind, node);
        if (wide) wide->clearBit(bit);
        else small.clearBit(bit);
    }

    // Check whether the hop still has candidates.
    // Called by nextSource() and nextDestination().
    bool empty() const
    {
        if (sparse) return *sparse == NodeMask{};
        return wide ? *wide == NodeMask1024{} : small == NodeMask256{};
    }
};

} // namespace pnr
