#pragma once

#include "Crossbar.h"

namespace pnr
{

// Project a caller's typed candidate set into the corresponding dense bank.
// Called by visitSearchMask() for typed LOCAL, JOINT and terminal masks.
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
// Called by visitAllMaskedSearchNodes().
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
// Called by visitAllLocalBackward() and visitAllLocalForward(), its terminal table and the fast bridge search.
// Every surviving node must be tested until the caller accepts one.
template<typename Visit>
bool visitAllMaskedSearchNodes(const fpga::CBType &type, fpga::CBNodeNameType kind,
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
    visitAllMaskedSearchNodes(type, kind, source, [&](int node)
    {
        if (!eligible(node))
            return false;
        result = node;
        return true;
    }, start);
    return result;
}

} // namespace pnr
