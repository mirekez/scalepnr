#pragma once

#include "Types.h"

namespace fpga
{

// Pack the signed Tile offsets and lane into a numeric jump node.
// Used by Crossbar parsing and the synthetic routing puzzle.
constexpr int jumpIndexForDelta(int dx, int dy, int lane)
{
    return ((dx & 0xf) << 8) | ((dy & 0xf) << 4) | (lane & 0xf);
}

// Read the signed Tile offsets from a numeric jump node.
// Used by Crossbar connectivity defaults and the synthetic puzzle audit.
constexpr Coord jumpDeltaFromIndex(int jump)
{
    const int x = (jump >> 8) & 0xf;
    const int y = (jump >> 4) & 0xf;
    return {x < 8 ? x : x - 16, y < 8 ? y : y - 16};
}

}
