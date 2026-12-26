#include "Mesh.h"

namespace routing_engines
{

void case47()
{
    using namespace fpga;
    Mesh mesh;
    constexpr Coord first_source{2, 6}, second_source{2, 7};
    constexpr Coord first_target{4, 6}, second_target{4, 7};
    constexpr Coord first_alias{3, 6}, second_alias{3, 7};
    constexpr int first_dst = 40, second_dst = 41;
    const auto jump = mesh.jump(first_source, first_target, output_local, first_dst, 1, true);
    auto &departures = mesh.tile(first_source).cb_type->dst_by_src[jump.jump];
    auto second_mapping = departures.front();
    second_mapping.node = second_dst;
    departures.push_back(second_mapping);
    constexpr uint16_t internal_dst = 42;
    departures.push_back({{0, 0}, mesh.tile(first_source).cb_type->type_id, internal_dst, {}, true});
    mesh.arc(first_source, CB_NODE_DST, internal_dst, CB_NODE_LOCAL, input_local);
    departures.push_back({{1, 0}, mesh.tile(first_alias).cb_type->type_id, internal_dst, {}, true});
    mesh.tile(first_alias).cb_coord = first_source;
    mesh.tile(second_alias).cb_coord = second_source;
    mesh.arc(first_alias, CB_NODE_DST, internal_dst, CB_NODE_LOCAL, input_local);

    auto &first = mesh.tile(first_target);
    auto &second = mesh.tile(second_target);
    second.cb_type->base_type_id = first.cb_type->base_type_id;
    mesh.arc(first_target, CB_NODE_DST, first_dst, CB_NODE_LOCAL, input_local);
    mesh.arc(second_target, CB_NODE_DST, second_dst, CB_NODE_LOCAL, input_local);

    auto &source_type = *mesh.tile(first_source).cb_type;
    auto &second_departure = mesh.tile(second_source);
    second_departure.cb_type = second_departure.cb.type = &source_type;
    mesh.finalize();

    const auto &first_departure = mesh.tile(first_source);
    const auto &first_row = first_departure.cb_type->dst_by_src.get(jump.jump);
    const auto &second_row = second_departure.cb_type->dst_by_src.get(jump.jump);
    require(first_departure.cb_type != second_departure.cb_type &&
                first_row.size() == 1 && first_row.front().node == first_dst &&
                second_row.size() == 1 && second_row.front().node == second_dst &&
                first_departure.cb_type->src_by_dst.get(internal_dst).empty() &&
                second_departure.cb_type->src_by_dst.get(internal_dst).empty(),
            "each departure must retain only the DST available on its target Tile");
    Device::JumpTargetCursor cursor;
    TileJumpTarget target;
    require(mesh.device.nextJumpTarget(second_departure, jump.jump, cursor, target) &&
                target.tile == &second && target.dst_node == second_dst,
            "the second source did not expose its distinct destination subtype");

    auto index = mesh.router.backwardResolveIndex(second_target, ROUTE_DIAGNOSTIC_RADIUS);
    const auto incoming = pnr::resolveBackwardSources(index,
        {second_target.x, second_target.y, second_dst}, true);
    require(incoming && incoming->size() == 1 && incoming->front().tile == &second_departure &&
                incoming->front().src == jump.jump,
            "the shared backward index omitted the second physical anchor");
    const auto wrong_anchor = pnr::resolveBackwardSources(index,
        {second_target.x, second_target.y, first_dst}, true);
    require(!wrong_anchor || wrong_anchor->empty(),
            "the shared backward index copied an invalid first-subtype anchor");
}
// Check that loading removes same-Crossbar destinations and resolves the two external subtypes.
// Called by runRoutingEngineRegression() for 4.7_backward_index_resolves_each_physical_source.

} // namespace routing_engines
