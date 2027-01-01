#pragma once

#include "Types.h"
#include <cstdint>
#include <limits>
#include <cstdlib>

namespace pnr
{
struct JumpDistance
{
    fpga::Coord sink;
    uint64_t scale_x, scale_y;

    // Compute the inverse span once per axis before entering the recursive search.
    // Called by the JumpDistance constructor.
    static uint64_t scale(int span)
    {
        return span > 0 ? UINT64_MAX / static_cast<unsigned>(span) : 0;
    }

    // Keep the fixed endpoint and the two axis scales for one search.
    // Called by visitAllReplacementPaths() and TraceRouteForward::visitForward().
    JumpDistance(fpga::Coord destination, fpga::Coord span)
        : sink(destination), scale_x(scale(span.x)), scale_y(scale(span.y)) {}

    // Round the distance up to whole JUMPs, including axes with no available movement.
    // Called by minDistance() for each coordinate.
    static size_t axisMinimum(unsigned distance, uint64_t inverse_span)
    {
        if (!inverse_span)
            return distance ? std::numeric_limits<size_t>::max() : 0;
        // The scale is just below 2^64/span. Round the product up.
        // With 32-bit distances and spans, the error is less than 1/span,
        // so the ceiling is exact even when distance is a multiple of span.
        return static_cast<size_t>((__uint128_t{distance} * inverse_span + UINT64_MAX) >> 64);
    }

    // A diagonal JUMP can advance on both axes, so only the larger lower bound is guaranteed.
    // Called by visitAllReplacementPaths() and TraceRouteForward::visitAllFastForward().
    size_t minDistance(fpga::Coord at) const
    {
        const fpga::Coord delta = sink - at;
        return std::max(axisMinimum(std::abs(delta.x), scale_x), axisMinimum(std::abs(delta.y), scale_y));
    }
};
}
