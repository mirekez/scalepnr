#include "RouteEndpoints.h"
#include "Device.h"
#include "FastSearch.h"
#include "Tile.h"

namespace pnr
{
// Borrow incoming JUMPs in their indexed physical order.
// Called by TraceRouteBackward::incomingJumps(), canPlaceAtReverseAnchor() and recordBackwardDstBlock().
std::span<const BackwardResolveSource> indexedBackwardSources(
    const BackwardResolveIndex &index, const BackwardResolveKey &key)
{
    const auto &incoming = index.sources;
    const auto found = incoming.find(key);
    return found == incoming.end() ? std::span<const BackwardResolveSource>{}
                                   : std::span<const BackwardResolveSource>(found->second);
}

// Prepare immutable connectivity views before entering recursive tracing.
// Called by TraceRouteBackward::isDeadend(), TraceRouteBackward::run().
// Each indexed arrival has its own source Tile and node to register.
void RouteEndpoints::prepareBackwardTrace(BackwardResolveIndex &index)
{
    if (index.device)
        return;
    auto &trace = index.trace;
    if (trace.prepared)
        return;
    const auto &incoming = index.sources;
    trace.dst_directions.clear();
    for (const auto &[key, sources] : incoming)
    {
        const auto *target = fpga::Device::current().getTile(key.x, key.y);
        for (const auto &source : sources)
        {
            if (target && source.tile)
                trace
                    .dst_directions[target][fpga::CBType::hopDirectionIndex(
                        source.tile->coord - target->coord)]
                    .nodes.setBit(key.dst);
            if (source.tile && source.tile->cb_type &&
                !trace.crossbars.contains(source.tile->cb_type))
                trace.crossbars.emplace(
                    source.tile->cb_type,
                    CrossbarTraversal::backwardMasks(*source.tile->cb_type));
        }

    }

    trace.prepared = true;
}

// Keep reverse arrivals short-first when constructing the numeric index.
// Called by buildBackwardResolveIndex().
//
// Stable insertion also handles cache extensions; traversal needs no sorting.
static void insertBackwardSource(std::vector<BackwardResolveSource> &sources,
                                 const BackwardResolveSource &source,
                                 fpga::Coord target)
{
    auto length_squared = [&](const BackwardResolveSource &candidate)
    {
        const int64_t dx = int64_t(candidate.tile->coord.x) - target.x;
        const int64_t dy = int64_t(candidate.tile->coord.y) - target.y;
        return dx * dx + dy * dy;
    };

    auto position = std::upper_bound(
        sources.begin(), sources.end(), length_squared(source),
        [&](int64_t length, const BackwardResolveSource &candidate)
        { return length < length_squared(candidate); });
    sources.insert(position, source);
}

BackwardResolveIndex buildBackwardResolveIndex(
    fpga::Device &device, fpga::Coord center, int radius,
    const std::function<bool(const fpga::Coord &)> &include_source)
{
    BackwardResolveIndex result;
    result.center = center;
    result.radius = radius;
    for (int y = center.y - radius; y <= center.y + radius; ++y)
    {
        for (int x = center.x - radius; x <= center.x + radius; ++x)
        {
            const fpga::Coord at{x, y};
            if (!withinSearchWindow(at, center, radius) || (include_source && !include_source(at)))
                continue;
            auto *source = device.getTile(x, y);
            if (!source || !source->cb_type)
                continue;
            for (const auto &[local, entries] : source->cb_type->local_by_local.values)
                if (!entries.empty())
                    device.visitLocalTargets(*source, local, [&](const fpga::TileLocalTarget &target)
                    {
                        const auto c = target.tile->coord;
                        result.local_incoming[{c.x, c.y, target.node_type, target.node}].push_back({source, local});
                        return false;
                    });
            if (device.routeTile(*source) != source)
                continue;
            for (const auto &[src, entries] : source->cb_type->dst_by_src.values)
            {
                ++result.mapping_scan_count;
                if (entries.empty()) continue;
                visitForwardJumpTargets(device, *source, src, [&](const fpga::TileJumpTarget &target)
                {
                    const auto c = target.tile->coord;
                    if (!withinSearchWindow(c, center, radius)) return false;
                    auto &arrivals = result.sources[{c.x, c.y, target.dst_node}];
                    if (std::ranges::any_of(arrivals, [&](const auto &edge)
                        { return edge.tile == source && edge.src == src; }))
                        return false;
                    insertBackwardSource(arrivals, {source, int(src), target.jump_node}, c);
                    ++result.mapping_reaches_count;
                    return false;
                }, [] { return false; });
                // Index each in-bounds physical source once per destination.
                // Called by visitForwardJumpTargets() for explicit fixture topology.
            }
        }
    }
    result.trace.complete_local_topology = !include_source && withinSearchWindow({0, 0}, center, radius) &&
        withinSearchWindow({device.size_width - 1, device.size_height - 1}, center, radius);
    return result;
}
// Index an explicit numeric fixture's bounded fabric and its typed LOCAL transitions.
// Called by standalone numeric routing fixtures and helpers without loaded fabric data.

// Decode incoming JUMPs for the exact arrival and filter only the current lookup.
// Called by Landing, Takeoff, Moving, preemption and backward-route diagnostics.
BackwardSources resolveBackwardSources(const BackwardResolveIndex &index,
                                       const BackwardResolveKey &key,
                                       bool include_external_sources)
{
    BackwardSources result;
    const auto in_bounds = [&](const fpga::Tile &source)
    {
        return (include_external_sources && index.allow_external_sources) ||
            withinSearchWindow(source.coord, index.center, index.radius);
    };
    // Apply the search's own window at the source of each JUMP.
    // Called for both loaded and explicitly indexed topology.

    if (index.device)
    {
        const auto *arrival = index.device->getTile(key.x, key.y);
        if (!arrival || !arrival->cb_type)
            return result;
        for (const auto &jump : arrival->cb_type->src_by_dst.get(key.dst))
        {
            const auto at = arrival->coord + jump.delta;
            auto *source = index.device->getTile(at.x, at.y);
            if (source && in_bounds(*source))
                result.decoded.push_back({source, jump.node, jump.node});
        }
        return result;
    }

    const auto indexed = indexedBackwardSources(index, key);
    if (include_external_sources || !index.filter_indexed_sources)
        result.indexed = indexed;
    else
        for (const auto &source : indexed)
            if (source.tile && in_bounds(*source.tile))
                result.decoded.push_back(source);
    return result;
}

// Visit the exact incoming physical arcs used by reverse tracing.
// Called by searchBackwardComponent(), traceMovingConnectionImpl() and backwards_resolve.cpp.
void visitBackwardPhysicalSources(
    BackwardResolveIndex &index, fpga::Coord at, fpga::CBNodeNameType type,
    int node, const VisitIncomingSource &visit)
{
    if (type == fpga::CB_NODE_DST)
    {
        if (const auto sources =
                resolveBackwardSources(index, {at.x, at.y, node}, true))
            visitSearchRange(0, sources->size(), [&](size_t at)
            {
                const auto &source = (*sources)[at];
                if (source.tile)
                    visit(source.tile->coord, fpga::CB_NODE_SRC, source.src);
                return false;
            });
    }

    const auto &locals = index.incomingLocals();
    const auto sources = locals.find({at.x, at.y, type, node});
    if (sources != locals.end())
        visitSearchRange(0, sources->second.size(), [&](size_t at)
        {
            const auto &source = sources->second[at];
            if (source.tile)
                visit(source.tile->coord, fpga::CB_NODE_LOCAL, source.local);
            return false;
        });
}

} // namespace pnr
