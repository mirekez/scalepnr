#include "RouteDump.h"

#include "Device.h"
#include "Docking.h"
#include "LocalSearch.h"
#include "Element.h"
#include "RouteHelpers.h"
#include "RouteMoving.h"
#include "RoutePreemption.h"
#include "TraceRouteCommon.h"

#include <algorithm>
#include <cstdlib>
#include <iomanip>
#include <ostream>
#include <sstream>
#include <unordered_set>

using namespace fpga;

namespace pnr
{

#ifdef SCALEPNR_ROUTE_DESIGN_DUMP
void dumpGapWindowState(Device &device, const std::vector<Wire> &route, std::ostream &out)
{
    const auto gap = std::ranges::find(route, Wire::WIRE_GAP, &Wire::type);
    if (gap == route.end())
        return;
    const auto origin = [](int start, int end, int size)
    {
        return std::clamp(end >= start ? start : start - 9, 0, std::max(0, size - 10));
    };
    // Choose ten coordinates extending from the driver toward the sink within the device.
    // Called by dumpGapWindowState() for each axis.
    const Coord first{origin(gap->from.x, gap->to.x, device.size_width),
                      origin(gap->from.y, gap->to.y, device.size_height)};
    out << "GAP_WINDOW origin=(" << first.x << ',' << first.y << ") width="
        << std::min(10, device.size_width) << " height=" << std::min(10, device.size_height) << '\n';
    for (size_t i = 0; i < route.size(); ++i)
    {
        const auto &w = route[i];
        out << "GAP_ROUTE index=" << i << " type=" << int(w.type) << " from=(" << w.from.x << ','
            << w.from.y << ") to=(" << w.to.x << ',' << w.to.y << ") local=" << w.local
            << " pos=" << w.pos << " src=" << w.jump << " route_jump=" << w.route_jump
            << " dst=" << w.dst << " joint=" << w.joint << " joint2=" << w.joint2
            << " from_node=" << w.from_node_type << ':' << w.from_node
            << " to_node=" << w.to_node_type << ':' << w.to_node << " shared=" << int(w.shared)
            << " owns_dst=" << int(w.owns_dst) << " owns_from=" << int(w.owns_from)
            << " owns_landing=" << int(w.owns_landing)
            << " landing_unrouted=" << int(w.landing_unrouted) << '\n';
    }
    for (int y = first.y; y < std::min(first.y + 10, device.size_height); ++y)
        for (int x = first.x; x < std::min(first.x + 10, device.size_width); ++x)
        {
            auto *tile = device.getTile(x, y);
            if (!tile || !tile->cb_type)
                continue;
            printMovingCandidateState(out, *tile, tile->cb);
            const auto joints = packedInputJointReservations(*tile);
            NodeMask locals;
            for (const auto &[local, owner] : tile->input_local_reservations)
                locals.setBit(local);
            out << "PACKED_INPUT_LOCALS=" << route_detail::maskBitsForDump(locals, CB_MAX_NODES)
                << " PACKED_INPUT_JOINTS=" << route_detail::maskBitsForDump(joints, CB_MAX_NODES) << '\n';
        }
}
// Record the complete retained route and exact packing reservations in its failure window.
// Called by RouteDesign::failRouting() for hard failures with a retained GAP.
// Route order, fragment ownership, and reservations across Tiles cannot be recovered from one mask.
#endif

// Diagnostic only: exhaust focus positions using the same cluster orders and preview legality as Moving.
// Called by dumpFailurePlacementMap().
//
// Original placements and all leases stay intact. Check legal packing positions for one diagnostic candidate
// Tile.
static std::vector<int>
failurePackingPositions(fpga::Tile &tile, rtl::Inst &focus,
                        const std::vector<std::vector<rtl::Inst *>> &orders,
                        bool live)
{
    if (!tile.tile_type || orders.empty() || orders.front().empty())
        return {};

    struct Saved
    {
        rtl::Inst *inst;
        Referable<fpga::Tile> *tile;
        fpga::Coord coord;
        int pos;
    };

    struct Restore
    {
        std::vector<Saved> entries;

        // Restore the saved Tile references, coordinates and positions of the inspected instances.
        // Called on scope exit in failurePackingPositions().
        // Each instance has its own saved Tile, coordinates and element position.
        ~Restore()
        {
            for (auto &old : entries)
            {
                old.inst->tile.clear();
                if (old.tile)
                    old.inst->tile.set(old.tile);
                old.inst->coord = old.coord;
                old.inst->pos = old.pos;
            }

        }

    } restore;

    // Original locations are not relocations; do not count their occupied slots
    // twice.
    for (auto *member : orders.front())
        if (!member || !member->cell_ref.peer || member->tile.peer == &tile)
            return {};
    if (std::find(orders.front().begin(), orders.front().end(), &focus) ==
        orders.front().end())
        return {};
    for (auto *member : orders.front())
    {
        restore.entries.push_back(
            {member, member->tile.peer, member->coord, member->pos});
        member->tile.clear();
        member->pos = -1;
    }

    fpga::ElementPackingPreview preview(tile);
    std::vector<int> result;
    for (int focus_pos : tile.candidatePositions(&focus))
    {
        for (const auto &order : orders)
        {
            auto pack = [&](auto &&self, size_t index) -> bool
            {
                if (index == order.size())
                    return true;
                auto *member = order[index];
                for (int pos : tile.candidatePositions(member))
                {
                    if (member == &focus && pos != focus_pos)
                        continue;
                    const size_t checkpoint = preview.checkpoint();
                    const int reserved =
                        live ? preview.reserveAt(member, pos, true)
                             : preview.reservePlacementAt(member, pos);
                    const bool fits = reserved >= 0 && self(self, index + 1);
                    preview.rollback(checkpoint);
                    if (fits)
                        return true;
                }

                return false;
            };

            if (pack(pack, 0))
            {
                result.push_back(focus_pos);
                break;
            }

        }

    }

    return result;
}

// Stream every tile, including empty/unvisited tiles, before any preview detaches refs.
// Called by RouteDesign::failRouting(), with calls in failure_placement_map.cpp.
// The dump associates each occupied site with its Tile and placed instance.
//
// Report resource and crossbar contents across the live fabric.
void dumpFailureTileContents(fpga::Device &device, std::ostream &out)
{
    for (auto &tile : device.tile_grid)
    {
        out << "TILE coord=(" << tile.coord.x << ',' << tile.coord.y
            << ") name=" << std::quoted(tile.full_name) << " type="
            << std::quoted(tile.tile_type ? tile.tile_type->name : "")
            << " cb=(" << tile.cb_coord.x << ',' << tile.cb_coord.y
            << ") sparse=" << tile.sparse
            << " elements_initialized=" << tile.elements_initialized << '\n';
        for (size_t type = 0; type < tile.elements_pos.size(); ++type)
            out << "  ELEMENT type=" << type
                << " positions=" << tile.elements_pos[type]
                << " free=" << tile.elements_free[type] << '\n';
        for (auto *ref : tile.getPeers())
        {
            auto *inst = instFromTileRef(ref);
            out << "  CELL name=" << std::quoted(inst->makeName(1000000))
                << " type="
                << std::quoted(inst->cell_ref.peer ? inst->cell_ref->type : "")
                << " pos=" << inst->pos << " fixed=" << inst->outline.fixed
                << '\n';
            for (auto &conn : inst->conns)
            {
                if (!conn.port_ref.peer ||
                    conn.port_ref->type != rtl::Port::PORT_IN)
                    continue;
                auto *driver = conn.follow();
                out << "    INPUT port="
                    << std::quoted(conn.port_ref->makeName())
                    << " signal=" << conn.port_ref->designator << " driver="
                    << std::quoted(driver && driver->inst_ref.peer
                                       ? driver->inst_ref->makeName(1000000)
                                       : "<none>")
                    << " port="
                    << std::quoted(driver && driver->port_ref.peer
                                       ? driver->port_ref->makeName()
                                       : "")
                    << '\n';
            }

        }

        if (tile.cb_type)
            printMovingCandidateState(out, tile, tile.cb);
        out << "END_TILE\n";
    }

}

// Packing is necessary, not sufficient: live positions include route-capacity and mandatory-joint checks, but neither column proves all inputs can route.
// Called by RouteDesign::failRouting(), with calls in failure_placement_map.cpp.
// Candidate positions and placed elements must be mapped to their individual Tiles.
//
// Report packing and live placement candidates for the failed cell.
std::vector<FailurePlacementCandidate>
dumpFailurePlacementMap(fpga::Device &device, rtl::Inst &focus,
                        const std::vector<std::vector<rtl::Inst *>> &orders,
                        std::ostream &out)
{
    std::vector<FailurePlacementCandidate> result;
    out << "focus=" << std::quoted(focus.makeName(1000000)) << " original=("
        << focus.coord.x << ',' << focus.coord.y << ")\n"
        << "packing_positions=pure packing; live_positions=packing with live "
           "input capacity/joints\n"
        << "Neither list proves routing reachability. All grid tiles are "
           "scanned, not just visited tiles.\n";
    for (auto &tile : device.tile_grid)
    {
        auto positions = failurePackingPositions(tile, focus, orders, false);
        if (positions.empty())
            continue;
        auto live = failurePackingPositions(tile, focus, orders, true);
        result.push_back({&tile, std::move(positions), std::move(live)});
    }

    // Reporting order only, never routing priority or candidate selection.
    auto distance = [&](fpga::Tile *tile)
    {
        return std::max(std::abs(tile->coord.x - focus.coord.x),
                        std::abs(tile->coord.y - focus.coord.y));
    };

    std::stable_sort(result.begin(), result.end(),
                     [&](const auto &a, const auto &b)
                     { return distance(a.tile) < distance(b.tile); });
    for (auto &candidate : result)
    {
        auto &tile = *candidate.tile;
        out << "CANDIDATE tile=(" << tile.coord.x << ',' << tile.coord.y
            << ") cb=(" << tile.cb_coord.x << ',' << tile.cb_coord.y
            << ") distance=" << distance(&tile) << " packing_positions=[";
        for (int pos : candidate.packing_positions)
            out << pos << ',';
        out << "] live_positions=[";
        for (int pos : candidate.live_positions)
            out << pos << ',';
        out << "]\n";
    }

    out << "candidate_tiles=" << result.size() << '\n';
    return result;
}

// Report live terminal options and reverse jump ownership.
// Called by RouteDesign::failRouting() and auditMovingInputFailure(), with calls in docking_test.cpp.
void dumpBackwardTerminalReport(fpga::Tile &target, NodeMask pins,
                                BackwardResolveIndex &index, int docking_radius,
                                const std::vector<rtl::Net *> &design_nets,
                                std::ostream &out,
                                NodeMask reserved_terminal_joints)
{
    out << "BACKWARD_TERMINAL_SNAPSHOT target=(" << target.coord.x << ','
        << target.coord.y << ") docking_radius=" << docking_radius
        << " index_radius=" << index.radius << '\n'
        << "Final-state topology/lease analysis, NOT recorded search attempts. "
           "No anchor lease exemptions; free first hop does not prove a full "
           "route.\n";
    if (!target.cb_type)
    {
        out << "NO_CROSSBAR\n";
        return;
    }

    std::vector<fpga::Tile *> audited{&target};
    std::unordered_set<fpga::Tile *> seen{&target};
    auto node = [&](fpga::Tile &tile, const char *label,
                    fpga::CBNodeNameType type, int id)
    {
        const std::string *name =
            id >= 0 ? tile.cb_type->nodeName(type, id) : nullptr;
        const bool busy =
            id >= 0 && fpga::congestionNodeMask(tile.cb, type).testBit(id);
        out << ' ' << label << '=' << id << '[' << (name ? *name : "")
            << "] busy=" << busy;
    };

    size_t entries = 0, free_entries = 0, incoming_count = 0, free_hops = 0;
    pins.for_each_set_bit(
        [&](int pin)
        {
            out << "PIN";
            node(target, "local", fpga::CB_NODE_LOCAL, pin);
            out << " pin_leased=" << target.isPinNodeLeased(pin) << '\n';
            for (const auto &entry :
                 pnr::localSearchEntries(*(target.cb_type), pin))
            {
                ++entries;
                const bool reserved =
                    (entry.joint >= 0 &&
                     reserved_terminal_joints.testBit(entry.joint)) ||
                    (entry.joint2 >= 0 &&
                     reserved_terminal_joints.testBit(entry.joint2));
                const bool terminal_free =
                    !reserved && !target.isPinNodeLeased(pin) &&
                    canUseLocalInput(target.cb, entry.dst, pin,
                                     {entry.joint, entry.joint2});
                free_entries += terminal_free;
                out << "TERMINAL";
                node(target, "dst", fpga::CB_NODE_DST, entry.dst);
                node(target, "joint", fpga::CB_NODE_JOINT, entry.joint);
                node(target, "joint2", fpga::CB_NODE_JOINT, entry.joint2);
                out << " reserved_joint=" << reserved
                    << " incoming_mask_allows="
                    << (target.incoming_dst_nodes == NodeMask{} ||
                        target.incoming_dst_nodes.testBit(entry.dst))
                    << " terminal_free=" << terminal_free << '\n';
                const auto *sources = resolveBackwardSources(
                    index, {target.coord.x, target.coord.y, entry.dst});
                if (!sources || sources->empty())
                {
                    out << "  NO_INCOMING_SRC\n";
                    continue;
                }

                for (const auto &source : *sources)
                {
                    if (!source.tile || !source.tile->cb_type)
                        continue;
                    ++incoming_count;
                    auto &tile = *source.tile;
                    if (seen.insert(&tile).second)
                        audited.push_back(&tile);
                    out << "  INCOMING tile=(" << tile.coord.x << ','
                        << tile.coord.y << ')';
                    node(tile, "src", fpga::CB_NODE_SRC, source.src);
                    out << " in_docking_window="
                        << withinSearchWindow(tile.coord, target.coord,
                                        docking_radius)
                        << '\n';
                    tile.cb_type->ensureDerivedMasks();
                    const auto predecessors =
                        tile.cb_type->dsts_reaching_src.get(source.src).nodes;
                    if (predecessors == NodeMask{})
                        out << "    NO_PREVIOUS_DST\n";
                    predecessors.for_each_set_bit(
                        [&](int dst)
                        {
                            int joint2 = -1;
                            const int joint =
                                selectJointToSrc(tile, fpga::CB_NODE_DST, dst,
                                                 source.src, &joint2);
                            const bool jump_free =
                                joint != -2 &&
                                canUsePhysicalJump(tile.cb, dst, source.src,
                                                   joint, joint2);
                            const bool first_hop_free =
                                terminal_free && jump_free;
                            free_hops += first_hop_free;
                            out << "    PREDECESSOR";
                            node(tile, "dst", fpga::CB_NODE_DST, dst);
                            node(tile, "joint", fpga::CB_NODE_JOINT, joint);
                            node(tile, "joint2", fpga::CB_NODE_JOINT, joint2);
                            out << " topology_ok=" << (joint != -2)
                                << " jump_free=" << jump_free
                                << " first_hop_free=" << first_hop_free << '\n';
                            return false;
                        });
                }

            }

            return false;
        });
    out << "SUMMARY terminal_entries=" << entries
        << " free_entries=" << free_entries
        << " incoming_alternatives=" << incoming_count
        << " free_first_hops=" << free_hops
        << " audited_tiles=" << audited.size() << '\n';
    out << "OWNERSHIP_AUDITS (live route claims checked against design "
           "registry)\n";
    // Reconstruct route membership once for this read-only group of Tile
    // proofs.
    fpga::CongestionAuditIndex ownership_index(design_nets);
    for (auto *tile : audited)
        fpga::auditTileCongestion(*tile, out, ownership_index);
}

} // namespace pnr

// Write the current bindings, fragments, and their live leases.
// Called by RouteHistoryScope::RouteHistoryScope(), RouteHistoryScope::~RouteHistoryScope(),
// RouteRepair::repairFromSource() and auditRouteCompletion(), with calls in destination_output_island.cpp,
// destination_prefix_output.cpp, fanout_complete_input.cpp, fanout_gap_replay.cpp,
// fanout_shared_terminal_gap.cpp, fanout_source_priority.cpp, fixed_endpoint_preemption.cpp, routing_test.cpp,
// source_candidate_inputs.cpp and source_exhausted_retry.cpp.
void fpga::dumpNetRouteHistory(rtl::Net &net, std::ostream &out)
{
    auto name = [](rtl::Inst *inst)
    {
        return inst && inst->cell_ref.peer ? inst->makeName(1000000)
                                           : std::string("<untyped-or-null>");
    };

    auto leased = [](Coord coord, CBNodeNameType type, int node)
    {
        Tile *tile = Device::current().getTile(coord.x, coord.y);
        return tile && node >= 0 && node < CB_MAX_NODES &&
               (congestionNodeMask(tile->cb, type).testBit(node) ||
                (type == CB_NODE_LOCAL && tile->isPinNodeLeased(node)));
    };

    out << "TREE net=" << std::quoted(net.makeName(1000000))
        << " bindings=" << net.routes.size() << '\n';
    for (size_t b = 0; b < net.routes.size(); ++b)
    {
        auto &binding = net.routes[b];
        auto *route = routeBindingStorage(binding);
        out << "BINDING index=" << b << " id=" << net.routeId(b)
            << " route=" << std::quoted(binding.route_name)
            << " storage=" << binding.route_index
            << " driver=" << std::quoted(name(binding.from))
            << " from_port=" << std::quoted(binding.from_port)
            << " sink=" << std::quoted(name(binding.to))
            << " to_port=" << std::quoted(binding.to_port)
            << " fragments=" << (route ? route->size() : 0)
            << " complete=" << (route && isRouteComplete(*route)) << " state="
            << (!route || route->empty()  ? "unrouted"
                : isRouteComplete(*route) ? "routed"
                                          : "partially_routed")
            << '\n';
        if (!route)
            continue;
        for (size_t f = 0; f < route->size(); ++f)
        {
            const Wire &w = (*route)[f];
            out << "FRAGMENT index=" << f << " type=" << w.type << " from=("
                << w.from.x << ',' << w.from.y << ") to=(" << w.to.x << ','
                << w.to.y << ')' << " local=" << w.local << " src=" << w.jump
                << " dst=" << w.dst << " joint=" << w.joint
                << " joint2=" << w.joint2 << " pos=" << w.pos
                << " shared=" << w.shared << " owns_dst=" << w.owns_dst
                << " owns_landing=" << w.owns_landing << " live_local="
                << leased(w.from,
                          w.pos == 0 || w.type == Wire::WIRE_TILE_PIN
                              ? CB_NODE_LOCAL
                              : CB_NODE_DST,
                          w.local)
                << " live_src=" << leased(w.from, CB_NODE_SRC, w.jump)
                << " live_landing=" << leased(w.to, CB_NODE_DST, w.dst)
                << " live_joint=" << leased(w.from, CB_NODE_JOINT, w.joint)
                << " live_joint2=" << leased(w.from, CB_NODE_JOINT, w.joint2)
                << " from_node=" << w.from_node_type << ':' << w.from_node
                << " to_node=" << w.to_node_type << ':' << w.to_node
                << " pin_dir=" << w.endpoint().pin_dir << '\n';
        }

    }

}

namespace pnr::route_detail
{

// Keep failure artifacts together and overwrite the previous failed run.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(), auditMovingInputFailure() and clearFailureArtifacts().
std::filesystem::path failureArtifactDirectory()
{
    const char *configured = std::getenv("SCALEPNR_FAILURE_ARTIFACT_DIR");
    std::filesystem::path directory =
        configured && configured[0] != '\0' ? configured : ".";
    std::error_code error;
    std::filesystem::create_directories(directory, error);
    if (error)
    {
        PNR_LOG1("ROUT",
                 "cannot create failure artifact directory '{}': {}; using cwd",
                 directory.string(), error.message());
        return ".";
    }

    return directory;
}

} // namespace pnr::route_detail

#ifdef SCALEPNR_ROUTE_DESIGN_DUMP

#include "RouteDesign.h"
#include "RouteDiagnostic.h"
#include "Tech.h"

#include <format>
#include <fstream>
#include <iostream>
#include <iterator>

namespace pnr::route_detail
{

// Return the diagnostic label for a route fragment.
// Called by RouteDesign::sinkMoving(), dumpFullRoutingState() and dumpRouteFragmentDiagnostics().
std::string wireTypeForDump(const Wire &wire)
{
    switch (wire.type)
    {
    case Wire::WIRE_GAP:
        return "gap";
    case Wire::WIRE_CROSSBAR:
        return "crossbar";
    case Wire::WIRE_TILE_PIN:
        return "tile_pin";
    case Wire::WIRE_ROUTE_EDGE:
        return "route_edge";
    }

    return "unknown";
}

// Return the full name of a typed instance.
// Called by RouteDesign::failRouting(), RouteDesign::moveInputSources(), RouteDesign::sinkMoving(),
// RouteDesign::performMovingRelocation(), RouteDesign::routeDesign(), TaskCongestionDiagnostic::definition(),
// TaskCongestionDiagnostic::reportActiveTasks(), dumpFullRoutingState(), dumpRouteTask(),
// dumpTaskLastHopOptions(), movingInputEndpointFailure() and netRouteBindingSummary().
std::string instNameForDump(const rtl::Inst *inst)
{
    return inst && inst->cell_ref.peer
               ? const_cast<rtl::Inst *>(inst)->makeName(FULL_NAME_LIMIT)
               : std::string{};
}

// Return the cell type used in route reports.
// Called by TaskCongestionDiagnostic::definition(), dumpFullRoutingState(), dumpRouteTask() and dumpTaskLastHopOptions().
std::string instTypeForDump(const rtl::Inst *inst)
{
    return inst && inst->cell_ref.peer
               ? const_cast<Ref<rtl::Cell> &>(inst->cell_ref)->type
               : std::string{};
}

// Return the Tile label used in routing reports.
// Called by dumpContinuationOptionsLog(), dumpFullRoutingState(), dumpRouteFragmentDiagnostics(),
// dumpRouteTileCandidates(), dumpRouteTileStateLog(), dumpTargetCandidateSummaryLog(),
// dumpTaskLastHopOptions(), logDockingBackwardState(), logTargetTileEntryTable() and routeTileCandidates().
std::string tileNameForDump(const Tile *tile)
{
    if (!tile)
    {
        return {};
    }

    if (!tile->full_name.empty())
    {
        return tile->full_name;
    }

    return tile->makeName();
}

// Format one Tile coordinate.
// Called by RouteDesign::sinkMoving(), TaskCongestionDiagnostic::definition(),
// TaskCongestionDiagnostic::reportActiveTasks(), dumpFullRoutingState(), dumpRouteTileCandidates() and
// dumpTaskLastHopOptions().
std::string coordForDump(const Coord &coord)
{
    return std::format("({}, {})", coord.x, coord.y);
}

// Write one route task in a stable text form so timeout dumps are grep-friendly.
// Called by dumpFullRoutingState().
//
// Write one queued route task with its binding status.
void dumpRouteTask(std::ostream &out, const char *queue_name, size_t index,
                   const RouteDesign::RouteTask &task)
{
    const std::vector<Wire> *route =
        findBoundRoute(task.net, task.from, task.to, task.from_port,
                       task.to_port, task.net_name);
    out << queue_name << '[' << index << "]"
        << " net='" << task.net_name << "'"
        << " from='" << instNameForDump(task.from) << "'"
        << " from_type='" << instTypeForDump(task.from) << "'"
        << " from_port='" << task.from_port << "'"
        << " to='" << instNameForDump(task.to) << "'"
        << " to_type='" << instTypeForDump(task.to) << "'"
        << " to_port='" << task.to_port << "'"
        << " fanout=" << task.fanout << " attempt=" << task.attempt
        << " route_size=" << (route ? route->size() : 0)
        << " route_xbars=" << routeCrossbarFragments(route)
        << " complete=" << (route && routeIsComplete(*route)) << '\n';
}

// Show endpoint route-tile candidates so blocked tasks can be checked against placement-derived access points.
// Called by TaskCongestionDiagnostic::definition(), auditMovingInputFailure(), dumpBasicUnfinishedDiagnosticsLog() and dumpTaskLastHopOptions().
// Each candidate has a distinct Tile and position in the diagnostic list.
//
// Write the candidate Tiles for one endpoint.
void dumpRouteTileCandidates(std::ostream &out, rtl::Inst *inst,
                             const std::string &port, bool output)
{
    if (!inst)
    {
        out << "  route_candidates=none\n";
        return;
    }

    std::vector<Tile *> candidates = routeTileCandidates(*inst, port, output);
    out << "  route_candidates count=" << candidates.size() << " port='" << port
        << "' output=" << output << '\n';
    for (size_t i = 0; i < candidates.size(); ++i)
    {
        Tile *candidate = candidates[i];
        NodeMask nodes =
            candidate ? routeTileEndpointNodes(*candidate, *inst, port, output)
                      : NodeMask{};
        out << "    candidate[" << i << "] coord="
            << (candidate ? coordForDump(candidate->coord)
                          : std::string{"none"})
            << " name='" << tileNameForDump(candidate) << "'"
            << " cb_type='"
            << (candidate && candidate->cb_type ? candidate->cb_type->name
                                                : std::string{})
            << "'"
            << " nodes=" << maskString(nodes) << '\n';
    }

}

// Print candidate route tiles and entry masks for the destination pin, separate from the current partial endpoint.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving() and dumpBasicUnfinishedDiagnosticsLog().
//
// Log target candidates and their terminal ownership.
void dumpTargetCandidateSummaryLog(const RouteDesign::RouteTask &task,
                                   size_t task_index)
{
    if (!task.to || !task.to->tile.peer || !task.to->cell_ref.peer)
    {
        PNR_LOG1(
            "ROUT",
            "routeDesign unfinished[{}] target candidates skipped: missing "
            "destination placement",
            task_index);
        return;
    }

    std::vector<Tile *> candidates =
        routeTileCandidates(*task.to, task.to_port, false);
    PNR_LOG1(
        "ROUT",
        "routeDesign unfinished[{}] target candidates: net='{}', "
        "target='{}' type='{}' port='{}', placed_tile=({},{})/{}, count={}",
        task_index, task.net_name, task.to->makeName(FULL_NAME_LIMIT),
        task.to->cell_ref.peer ? task.to->cell_ref->type : std::string{},
        task.to_port, task.to->tile->coord.x, task.to->tile->coord.y,
        task.to->pos, candidates.size());
    for (size_t i = 0; i < candidates.size(); ++i)
    {
        Tile *candidate = candidates[i];
        NodeMask pin_nodes =
            candidate ? routeTileInputNodes(*candidate, *task.to, task.to_port)
                      : NodeMask{};
        PNR_LOG1(
            "ROUT",
            "routeDesign unfinished[{}] target candidate[{}]: coord=({},{}) "
            "name='{}', tile_type='{}', cb_type='{}', pin_nodes={}, src={}, "
            "dst={}, joint={}, local={}, pin_leased={}, src_deadend={}",
            task_index, i, candidate ? candidate->coord.x : -1,
            candidate ? candidate->coord.y : -1, tileNameForDump(candidate),
            candidate && candidate->tile_type ? candidate->tile_type->name
                                              : std::string{},
            candidate && candidate->cb_type ? candidate->cb_type->name
                                            : std::string{},
            maskBitsForDump(pin_nodes),
            candidate ? maskBitsForDump(candidate->cb.src_busy.nodes) : std::string{},
            candidate ? maskBitsForDump(candidate->cb.dst_busy.nodes) : std::string{},
            candidate ? maskBitsForDump(candidate->cb.joint_busy.nodes)
                      : std::string{},
            candidate ? maskBitsForDump(candidate->cb.local_busy.nodes)
                      : std::string{},
            candidate ? maskBitsForDump(candidate->pin_state.leased_nodes)
                      : std::string{},
            candidate ? maskBitsForDump(candidate->cb.src_deadend.nodes)
                      : std::string{});
        if (!candidate || !candidate->cb_type)
        {
            continue;
        }

        pin_nodes.for_each_set_bit(
            [&](int pin)
            {
                candidate->cb_type->ensureDerivedMasks();
                NodeMask dst_candidates =
                    candidate->cb_type->dsts_reaching_local.get(pin).nodes;
                PNR_LOG1("ROUT",
                         "routeDesign unfinished[{}] target candidate[{}] pin: "
                         "local={} "
                         "'{}', leased={}, dsts_reaching_local={}",
                         task_index, i, pin,
                         nodeDebugName(*candidate, fpga::CB_NODE_LOCAL, pin),
                         candidate->isPinNodeLeased(pin),
                         maskBitsForDump(dst_candidates));
                dst_candidates.for_each_set_bit(
                    [&](int dst)
                    {
                        for (const auto entry : localInputPaths(*candidate->cb_type, pin, dst))
                        {
                            const bool lease_ok =
                                canUseLocalInput(candidate->cb, dst, pin, entry);
                            bool dst_leased =
                                (candidate->cb.dst_busy.nodes &
                                 (NodeMask{0, 1} << dst)) != NodeMask{};
                            bool joint_leased =
                                entry.joint >= 0 &&
                                (candidate->cb.joint_busy.nodes &
                                 (NodeMask{0, 1} << entry.joint)) != NodeMask{};
                            bool local_leased =
                                candidate->isPinNodeLeased(pin) ||
                                (candidate->cb.local_busy.nodes &
                                 (NodeMask{0, 1} << pin)) != NodeMask{};
                            PNR_LOG1(
                                "ROUT",
                                "routeDesign unfinished[{}] target entry: "
                                "cand={}, pin={} "
                                "'{}', dst={} '{}', joint={} '{}', "
                                "lease_ok={}, "
                                "leased(dst={},joint={},local={}), "
                                "owners(dst='{}',joint='{}',local='{}'), "
                                "transit(dst='{}',joint='{}',local='{}')",
                                task_index, i, pin,
                                nodeDebugName(*candidate, fpga::CB_NODE_LOCAL,
                                                pin),
                                dst,
                                nodeDebugName(*candidate, fpga::CB_NODE_DST,
                                                dst),
                                entry.joint,
                                entry.joint >= 0
                                    ? nodeDebugName(*candidate,
                                                      fpga::CB_NODE_JOINT,
                                                      entry.joint)
                                    : std::string{"direct"},
                                lease_ok, dst_leased, joint_leased,
                                local_leased,
                                nodeOwnerForDump(candidate, fpga::CB_NODE_DST,
                                                 dst, false),
                                entry.joint >= 0
                                    ? nodeOwnerForDump(candidate,
                                                       fpga::CB_NODE_JOINT,
                                                       entry.joint, false)
                                    : std::string{},
                                nodeOwnerForDump(candidate, fpga::CB_NODE_LOCAL,
                                                 pin, false),
                                nodeOwnerForDump(candidate, fpga::CB_NODE_DST,
                                                 dst, true),
                                entry.joint >= 0
                                    ? nodeOwnerForDump(candidate,
                                                       fpga::CB_NODE_JOINT,
                                                       entry.joint, true)
                                    : std::string{},
                                nodeOwnerForDump(candidate, fpga::CB_NODE_LOCAL,
                                                 pin, true));
                        }

                        return false;
                    });
                return false;
            });
    }

}

// Record the possible final-tile choices for unfinished routes plus current state masks.
// Called by dumpFullRoutingState().
//
// Write routing choices at the last hop of a task.
void dumpTaskLastHopOptions(std::ostream &out, const char *queue_name,
                            size_t index, const RouteDesign::RouteTask &task)
{
    const std::vector<Wire> *route =
        findBoundRoute(task.net, task.from, task.to, task.from_port,
                       task.to_port, task.net_name);
    if (!route || route->empty())
    {
        out << queue_name << '[' << index << "] no_partial_route\n";
        return;
    }

    const Wire &last = route->back();
    Tile *tile = nullptr;
    int endpoint_dst = -1;
    std::string endpoint_dst_wire;
    bool has_endpoint =
        partialRouteEndpoint(*route, tile, endpoint_dst, endpoint_dst_wire);
    out << queue_name << '[' << index << "]"
        << " net='" << task.net_name << "'"
        << " failed_tile=" << coordForDump(tile ? tile->coord : last.to)
        << " failed_tile_name='" << tileNameForDump(tile) << "'"
        << " last_from=" << coordForDump(last.from) << " last_src=" << last.jump
        << " last_dst=" << endpoint_dst << " last_joint=" << last.joint
        << " endpoint_resolved=" << has_endpoint << '\n';
    dumpRouteTileCandidates(out, task.to, task.to_port, false);
    if (!tile || !tile->cb_type || endpoint_dst < 0 ||
        endpoint_dst >= CB_MAX_NODES)
    {
        return;
    }

    out << "  dst_name='"
        << nodeDebugName(*tile, fpga::CB_NODE_DST, endpoint_dst) << "'"
        << " dst_wire='" << endpoint_dst_wire << "'"
        << " direct_dst_src="
        << maskString(tile->cb_type->dst_src.get(endpoint_dst).nodes)
        << " dst_joint="
        << maskString(tile->cb_type->dst_joint.get(endpoint_dst).nodes)
        << " leased_src=" << maskString(tile->cb.src_busy.nodes)
        << " leased_dst=" << maskString(tile->cb.dst_busy.nodes)
        << " leased_joint=" << maskString(tile->cb.joint_busy.nodes)
        << " src_deadend=" << maskString(tile->cb.src_deadend.nodes) << '\n';
    if (task.to && task.to->cell_ref.peer)
    {
        NodeMask pin_nodes = routeTileInputNodes(*tile, *task.to, task.to_port);
        out << "  failed_tile_target_pin_nodes=" << maskString(pin_nodes)
            << " target_inst='" << instNameForDump(task.to) << "'"
            << " target_type='" << instTypeForDump(task.to) << "'"
            << " target_port='" << task.to_port << "'" << '\n';
        pin_nodes.for_each_set_bit(
            [&](int pin)
            {
                const auto path = localSearch(*tile->cb_type, LocalSearchDirection::input,
                                              pin, endpoint_dst);
                const bool lease_ok = path && canUseLocalInput(tile->cb, endpoint_dst, pin, *path);
                out << "  target_pin bit=" << pin << " name='"
                    << nodeDebugName(*tile, fpga::CB_NODE_LOCAL, pin) << "'"
                    << " leased=" << tile->isPinNodeLeased(pin)
                    << " can_in=" << path.has_value() << " joint=" << (path ? path->joint : -1)
                    << " lease_ok=" << lease_ok << '\n';
                return false;
            });
    }

    tile->cb_type->dst_src.get(endpoint_dst)
        .nodes.for_each_set_bit(
            [&](int src)
            {
                out << "  possible_direct_src bit=" << src << " name='"
                    << nodeDebugName(*tile, fpga::CB_NODE_SRC, src) << "'"
                    << " leased="
                    << ((tile->cb.src_busy.nodes & (NodeMask{0, 1} << src)) !=
                        NodeMask{})
                    << '\n';
                return false;
            });
    tile->cb_type->dst_joint.get(endpoint_dst)
        .nodes.for_each_set_bit(
            [&](int joint)
            {
                out << "  possible_joint bit=" << joint << " name='"
                    << nodeDebugName(*tile, fpga::CB_NODE_JOINT, joint) << "'"
                    << " leased="
                    << ((tile->cb.joint_busy.nodes & (NodeMask{0, 1} << joint)) !=
                        NodeMask{})
                    << " joint_src="
                    << maskString(tile->cb_type->joint_src.get(joint).nodes)
                    << '\n';
                tile->cb_type->joint_src.get(joint).nodes.for_each_set_bit(
                    [&](int src)
                    {
                        out << "    possible_joint_src joint=" << joint
                            << " src=" << src << " src_name='"
                            << nodeDebugName(*tile, fpga::CB_NODE_SRC, src)
                            << "'"
                            << " leased="
                            << ((tile->cb.src_busy.nodes & (NodeMask{0, 1} << src)) !=
                                NodeMask{})
                            << '\n';
                        return false;
                    });
                return false;
            });
}

// List set bits in a bounded diagnostic string.
// Called by RouteDesign::failRouting(), dumpContinuationOptionsLog(), dumpRouteTileStateLog(), dumpTargetCandidateSummaryLog() and logDockingBackwardState().
std::string maskBitsForDump(NodeMask value, size_t limit)
{
    std::ostringstream out;
    out << '[';
    size_t count = 0;
    bool truncated = false;
    value.for_each_set_bit(
        [&](int bit)
        {
            if (count != 0)
            {
                out << ',';
            }

            if (count >= limit)
            {
                out << "...";
                truncated = true;
                return true;
            }

            out << bit;
            ++count;
            return false;
        });
    out << ']';
    if (truncated)
    {
        out << "(truncated)";
    }

    return out.str();
}

// Look up a live node owner for a report.
// Called by dumpContinuationOptionsLog(), dumpRouteFragmentDiagnostics(), dumpTargetCandidateSummaryLog(),
// logDockingBackwardState(), logMovedSuffixLeaseAudit() and srcCandidateOwnersForDump().
std::string nodeOwnerForDump(Tile *tile, fpga::CBNodeNameType type, int node,
                             bool transit_only)
{
    if (!tile || node < 0)
    {
        return {};
    }

    rtl::Net *net = fpga::findNetByNode(*tile, type, node, transit_only);
    return net ? net->makeName(FULL_NAME_LIMIT) : std::string{};
}

// Report the route binding that owns a SRC.
// Called by dumpContinuationOptionsLog().
std::string srcOwnerBindingForDump(Tile *tile, int src_node)
{
    if (!tile || src_node < 0)
    {
        return {};
    }

    for (auto &ref : tile->routedNets)
    {
        rtl::Net *net = ref.peer;
        if (!net)
        {
            continue;
        }

        for (rtl::NetRouteBinding &binding : net->routes)
        {
            if (!binding.owner ||
                binding.route_index >= binding.owner->wires.size())
            {
                continue;
            }

            const std::vector<Wire> &route =
                binding.owner->wires[binding.route_index];
            for (const Wire &fragment : route)
            {
                if (fragment.type != Wire::WIRE_CROSSBAR ||
                    fragment.jump != src_node ||
                    !sameCoord(fragment.from, tile->coord) ||
                    sameCoord(fragment.from, fragment.to))
                {
                    continue;
                }

                return std::format(
                    "net='{}' from='{}'/'{}' to='{}'/'{}' route='{}' pos={}",
                    net->makeName(FULL_NAME_LIMIT),
                    binding.from ? binding.from->makeName(FULL_NAME_LIMIT)
                                 : std::string{},
                    binding.from_port,
                    binding.to ? binding.to->makeName(FULL_NAME_LIMIT)
                               : std::string{},
                    binding.to_port, binding.route_name, fragment.pos);
            }

        }

    }

    return {};
}

// Report which routes own a set of candidate SRCs.
// No in-tree callers.
// Iterate the supplied order because the mask cannot provide ownership or names.
std::string srcCandidateOwnersForDump(Tile *tile,
                                      const std::vector<uint16_t> *src_nodes,
                                      NodeMask raw_src_mask)
{
    if (!tile || !src_nodes)
    {
        return {};
    }

    std::ostringstream out;
    out << '[';
    size_t count = 0;
    for (uint16_t src : *src_nodes)
    {
        if ((raw_src_mask & (NodeMask{0, 1} << src)) == NodeMask{})
        {
            continue;
        }

        if (count != 0)
        {
            out << ';';
        }

        out << src << " '" << nodeDebugName(*tile, fpga::CB_NODE_SRC, src)
            << "'"
            << " owner='"
            << nodeOwnerForDump(tile, fpga::CB_NODE_SRC, src, false) << "'"
            << " transit='"
            << nodeOwnerForDump(tile, fpga::CB_NODE_SRC, src, true) << "'";
        ++count;
        if (count >= 8)
        {
            out << ";...";
            break;
        }

    }

    out << ']';
    return out.str();
}


// Log a Tile’s live crossbar masks.
// Called by dumpContinuationOptionsLog() and dumpRouteFragmentDiagnostics().
void dumpRouteTileStateLog(const char *prefix, Tile *tile)
{
    if (!tile)
    {
        PNR_LOG1("ROUT", "{} tile_state: tile=none", prefix);
        return;
    }

    PNR_LOG1("ROUT",
             "{} tile_state: coord=({},{}), name='{}', cb_type='{}', src={}, "
             "dst={}, joint={}, local={}, src_deadend={}",
             prefix, tile->coord.x, tile->coord.y, tileNameForDump(tile),
             tile->cb_type ? tile->cb_type->name : std::string{},
             maskBitsForDump(tile->cb.src_busy.nodes),
             maskBitsForDump(tile->cb.dst_busy.nodes),
             maskBitsForDump(tile->cb.joint_busy.nodes),
             maskBitsForDump(tile->cb.local_busy.nodes),
             maskBitsForDump(tile->cb.src_deadend.nodes));
}

// Log the nodes and ownership of route fragments.
// Called by RouteDesign::failRouting(), RouteDesign::driverMoving() and dumpBasicUnfinishedDiagnosticsLog().
void dumpRouteFragmentDiagnostics(const RouteDesign::RouteTask &task,
                                  size_t task_index,
                                  const std::vector<Wire> &route)
{
    for (size_t fragment_index = 0; fragment_index < route.size();
         ++fragment_index)
    {
        const Wire &fragment = route[fragment_index];
        Tile *from_tile =
            fpga::Device::current().getTile(fragment.from.x, fragment.from.y);
        Tile *to_tile =
            fpga::Device::current().getTile(fragment.to.x, fragment.to.y);
        PNR_LOG1(
            "ROUT",
            "routeDesign unfinished[{}] fragment[{}]: net='{}', type={}, "
            "from=({},{}) '{}', to=({},{}) '{}', local={} '{}', dst={} '{}', "
            "jump={} '{}', route_jump={}, joint={} '{}', joint2={} '{}', "
            "pos={}, "
            "shared={}, from_wire='{}', src_wire='{}', dst_wire='{}'",
            task_index, fragment_index, task.net_name,
            wireTypeForDump(fragment), fragment.from.x, fragment.from.y,
            tileNameForDump(from_tile), fragment.to.x, fragment.to.y,
            tileNameForDump(to_tile), fragment.local,
            from_tile ? nodeDebugName(*from_tile,
                                        fragment.pos == 0 ? fpga::CB_NODE_LOCAL
                                                          : fpga::CB_NODE_DST,
                                        fragment.local)
                      : std::string{},
            fragment.dst,
            to_tile ? nodeDebugName(*to_tile, fpga::CB_NODE_DST, fragment.dst)
                    : std::string{},
            fragment.jump,
            from_tile
                ? nodeDebugName(*from_tile, fpga::CB_NODE_SRC, fragment.jump)
                : std::string{},
            fragment.route_jump, fragment.joint,
            from_tile ? nodeDebugName(*from_tile, fpga::CB_NODE_JOINT,
                                        fragment.joint)
                      : std::string{},
            fragment.joint2,
            from_tile ? nodeDebugName(*from_tile, fpga::CB_NODE_JOINT,
                                        fragment.joint2)
                      : std::string{},
            fragment.pos, fragment.shared, fragment.from_wire_name,
            fragment.src_wire_name, fragment.dst_wire_name);
        if (fragment.type == Wire::WIRE_ROUTE_EDGE)
            PNR_LOG1("ROUT",
                     "routeDesign unfinished[{}] graph fragment[{}]: "
                     "from_node={}:{}, to_node={}:{}",
                     task_index, fragment_index, fragment.from_node_type,
                     fragment.from_node, fragment.to_node_type,
                     fragment.to_node);
        if (fragment.type == Wire::WIRE_CROSSBAR)
        {
            PNR_LOG1("ROUT",
                     "routeDesign unfinished[{}] fragment[{}] owners: "
                     "src_owner='{}', "
                     "src_transit='{}', dst_owner='{}', dst_transit='{}', "
                     "joint_owner='{}', joint_transit='{}'",
                     task_index, fragment_index,
                     nodeOwnerForDump(from_tile, fpga::CB_NODE_SRC,
                                      fragment.jump, false),
                     nodeOwnerForDump(from_tile, fpga::CB_NODE_SRC,
                                      fragment.jump, true),
                     nodeOwnerForDump(from_tile, fpga::CB_NODE_DST,
                                      fragment.local, false),
                     nodeOwnerForDump(from_tile, fpga::CB_NODE_DST,
                                      fragment.local, true),
                     nodeOwnerForDump(from_tile, fpga::CB_NODE_JOINT,
                                      fragment.joint, false),
                     nodeOwnerForDump(from_tile, fpga::CB_NODE_JOINT,
                                      fragment.joint, true));
            dumpRouteTileStateLog(
                std::format("routeDesign unfinished[{}] fragment[{}] from",
                            task_index, fragment_index)
                    .c_str(),
                from_tile);
            if (!sameCoord(fragment.from, fragment.to))
            {
                dumpRouteTileStateLog(
                    std::format("routeDesign unfinished[{}] fragment[{}] to",
                                task_index, fragment_index)
                        .c_str(),
                    to_tile);
            }

        }

    }

}

// Log candidate continuations at a retained route frontier.
// Called by dumpBasicUnfinishedDiagnosticsLog().
void dumpContinuationOptionsLog(const RouteDesign::RouteTask &task,
                                size_t task_index,
                                const std::vector<Wire> &route)
{
    Tile *endpoint_tile = nullptr;
    int endpoint_dst = -1;
    std::string endpoint_dst_wire;
    if (!partialRouteEndpoint(route, endpoint_tile, endpoint_dst,
                              endpoint_dst_wire) ||
        !endpoint_tile || !endpoint_tile->cb_type)
    {
        PNR_LOG1("ROUT",
                 "routeDesign unfinished[{}] continuation: no partial endpoint",
                 task_index);
        return;
    }

    NodeMask endpoint_pin_nodes =
        task.to ? routeTileInputNodes(*endpoint_tile, *task.to, task.to_port)
                : NodeMask{};
    PNR_LOG1("ROUT",
             "routeDesign unfinished[{}] continuation: endpoint=({},{}) '{}', "
             "dst={} "
             "'{}', dst_wire='{}', target=({},{}) '{}', endpoint_pin_nodes={}",
             task_index, endpoint_tile->coord.x, endpoint_tile->coord.y,
             tileNameForDump(endpoint_tile), endpoint_dst,
             nodeDebugName(*endpoint_tile, fpga::CB_NODE_DST, endpoint_dst),
             endpoint_dst_wire,
             task.to && task.to->tile.peer ? task.to->tile->coord.x : -1,
             task.to && task.to->tile.peer ? task.to->tile->coord.y : -1,
             task.to ? task.to->makeName(FULL_NAME_LIMIT) : std::string{},
             maskBitsForDump(endpoint_pin_nodes));
    dumpRouteTileStateLog(
        std::format("routeDesign unfinished[{}] endpoint", task_index).c_str(),
        endpoint_tile);
    const std::vector<uint16_t> *srcs =
        pnr::Docking::srcNodes(*(endpoint_tile->cb_type), fpga::CB_NODE_DST, endpoint_dst);
    if (!srcs || srcs->empty())
    {
        PNR_LOG1(
            "ROUT",
            "routeDesign unfinished[{}] continuation: no src nodes from dst={}",
            task_index, endpoint_dst);
        return;
    }

    size_t printed = 0;
    for (uint16_t src : *srcs)
    {
        if (printed >= 48)
        {
            PNR_LOG1("ROUT",
                     "routeDesign unfinished[{}] continuation: remaining src "
                     "options "
                     "truncated after {}",
                     task_index, printed);
            break;
        }

        int joint = -1;
        bool can_jump =
            endpoint_tile->cb_type->canJump(endpoint_dst, src, src, joint);
        bool src_leased = (endpoint_tile->cb.src_busy.nodes &
                           (NodeMask{0, 1} << src)) != NodeMask{};
        bool dst_leased = (endpoint_tile->cb.dst_busy.nodes &
                           (NodeMask{0, 1} << endpoint_dst)) != NodeMask{};
        bool joint_leased =
            joint >= 0 && (endpoint_tile->cb.joint_busy.nodes &
                           (NodeMask{0, 1} << joint)) != NodeMask{};
        bool deadend = (endpoint_tile->cb.src_deadend.nodes &
                        (NodeMask{0, 1} << src)) != NodeMask{};
        fpga::TileJumpTarget target =
            fpga::Device::current().resolveJump(*endpoint_tile, src);
        NodeMask src_mask = NodeMask{0, 1} << src;
        NodeMask dst_mask =
            endpoint_dst >= 0 ? (NodeMask{0, 1} << endpoint_dst) : NodeMask{};
        NodeMask joint_mask =
            joint >= 0 ? (NodeMask{0, 1} << joint) : NodeMask{};
        NodeMask target_dst_mask = target.dst_node >= 0
                                       ? (NodeMask{0, 1} << target.dst_node)
                                       : NodeMask{};
        NodeMask target_pin_nodes =
            task.to && target.tile
                ? routeTileInputNodes(*target.tile, *task.to, task.to_port)
                : NodeMask{};
        bool target_pin_reject =
            task.to && task.to->tile.peer && target.tile &&
            sameCoord(target.tile->coord, task.to->tile->coord) &&
            !targetDstCanEnterPin(*target.tile, target.dst_node,
                                  target_pin_nodes);
        PNR_LOG1(
            "ROUT",
            "routeDesign unfinished[{}] continuation src[{}]: src={} '{}', "
            "can_jump={}, joint={} '{}', "
            "masks(src={},dst={},joint={},target_dst={},target_pin_nodes={}), "
            "leased(src={},dst={},joint={}), deadend={}, owner='{}', "
            "transit='{}', binding=\"{}\", target=({},{}) '{}', target_dst={} "
            "'{}', target_pin_reject={}",
            task_index, printed, src,
            nodeDebugName(*endpoint_tile, fpga::CB_NODE_SRC, src), can_jump,
            joint, nodeDebugName(*endpoint_tile, fpga::CB_NODE_JOINT, joint),
            maskBitsForDump(src_mask), maskBitsForDump(dst_mask),
            maskBitsForDump(joint_mask), maskBitsForDump(target_dst_mask),
            maskBitsForDump(target_pin_nodes), src_leased, dst_leased,
            joint_leased, deadend,
            nodeOwnerForDump(endpoint_tile, fpga::CB_NODE_SRC, src, false),
            nodeOwnerForDump(endpoint_tile, fpga::CB_NODE_SRC, src, true),
            srcOwnerBindingForDump(endpoint_tile, src),
            target.tile ? target.tile->coord.x : -1,
            target.tile ? target.tile->coord.y : -1,
            target.tile ? tileNameForDump(target.tile) : std::string{},
            target.dst_node,
            target.tile ? nodeDebugName(*target.tile, fpga::CB_NODE_DST,
                                          target.dst_node)
                        : std::string{},
            target_pin_reject);
        ++printed;
    }

}

// Log a bounded sample of unfinished tasks and their frontiers.
// Called by RouteDesign::routeDesign() and dumpTimeoutQueue().
void dumpBasicUnfinishedDiagnosticsLog(
    const std::vector<RouteDesign::RouteTask> &route_todo, int stage_pass,
    const char *reason, bool detailed)
{
    constexpr size_t sample_limit = 10;

    struct SampledTask
    {
        uint64_t hash = std::numeric_limits<uint64_t>::max();
        size_t index = 0;
    };

    std::array<SampledTask, sample_limit> sample{};
    size_t sample_size = 0;
    auto task_hash = [](const RouteDesign::RouteTask &task)
    {
        uint64_t hash = 1469598103934665603ULL;
        auto append = [&](std::string_view value)
        {
            for (unsigned char byte : value)
            {
                hash ^= byte;
                hash *= 1099511628211ULL;
            }

            hash ^= 0xff;
            hash *= 1099511628211ULL;
        };

        append(task.net_name);
        append(task.from_port);
        append(task.to_port);
        if (task.from)
        {
            append(task.from->makeName(FULL_NAME_LIMIT));
        }

        if (task.to)
        {
            append(task.to->makeName(FULL_NAME_LIMIT));
        }

        return hash;
    };

    for (size_t index = 0; index < route_todo.size(); ++index)
    {
        SampledTask candidate{task_hash(route_todo[index]), index};
        if (sample_size < sample.size())
        {
            sample[sample_size++] = candidate;
            continue;
        }

        auto worst =
            std::max_element(sample.begin(), sample.end(),
                             [](const SampledTask &lhs, const SampledTask &rhs)
                             { return lhs.hash < rhs.hash; });
        if (candidate.hash < worst->hash)
        {
            *worst = candidate;
        }

    }

    std::sort(sample.begin(), sample.begin() + sample_size,
              [](const SampledTask &lhs, const SampledTask &rhs)
              { return lhs.hash < rhs.hash; });
    PNR_LOG1("ROUT",
             "routeDesign unfinished diagnostics: pass={}, reason='{}', "
             "tasks={}, sampled={}",
             stage_pass, reason, route_todo.size(), sample_size);
    for (size_t sample_index = 0; sample_index < sample_size; ++sample_index)
    {
        size_t i = sample[sample_index].index;
        const RouteDesign::RouteTask &task = route_todo[i];
        const std::vector<Wire> *route =
            findBoundRoute(task.net, task.from, task.to, task.from_port,
                           task.to_port, task.net_name);
        PNR_LOG1(
            "ROUT",
            "routeDesign unfinished[{}] task: net='{}', from='{}' type='{}' "
            "port='{}' tile=({},{})/{}, to='{}' type='{}' port='{}' "
            "tile=({},{})/{}, attempt={}, fanout={}, route_size={}, xbars={}, "
            "complete={}",
            i, task.net_name,
            task.from ? task.from->makeName(FULL_NAME_LIMIT) : std::string{},
            task.from && task.from->cell_ref.peer ? task.from->cell_ref->type
                                                  : std::string{},
            task.from_port,
            task.from && task.from->tile.peer ? task.from->tile->coord.x : -1,
            task.from && task.from->tile.peer ? task.from->tile->coord.y : -1,
            task.from ? task.from->pos : -1,
            task.to ? task.to->makeName(FULL_NAME_LIMIT) : std::string{},
            task.to && task.to->cell_ref.peer ? task.to->cell_ref->type
                                              : std::string{},
            task.to_port,
            task.to && task.to->tile.peer ? task.to->tile->coord.x : -1,
            task.to && task.to->tile.peer ? task.to->tile->coord.y : -1,
            task.to ? task.to->pos : -1, task.attempt, task.fanout,
            route ? route->size() : 0, routeCrossbarFragments(route),
            route && routeIsComplete(*route));
        if (!detailed)
        {
            continue;
        }

        if (!route || route->empty())
        {
            dumpRouteTileCandidates(std::cout, task.from, task.from_port, true);
            dumpRouteTileCandidates(std::cout, task.to, task.to_port, false);
            dumpTargetCandidateSummaryLog(task, i);
            logTargetTileEntryTable(task, "Basic unfinished empty-route");
            continue;
        }

        dumpRouteFragmentDiagnostics(task, i, *route);
        dumpContinuationOptionsLog(task, i, *route);
        dumpTargetCandidateSummaryLog(task, i);
        logTargetTileEntryTable(task, "Basic unfinished");
    }

}

// Collect hierarchical instances for the state report.
// Called by TaskCongestionDiagnostic::refresh(), collectInstsForDump() and dumpFullRoutingState().
// The instance hierarchy must be followed through each child.
void collectInstsForDump(rtl::Inst &inst, std::vector<rtl::Inst *> &insts)
{
    insts.push_back(&inst);
    for (auto &sub_inst : inst.insts)
    {
        collectInstsForDump(sub_inst, insts);
    }

}

// Dump all routable state needed to trace a timeout without rerunning the placer.
// Called by RouteDesign::routeDesign().
//
// Write placements, live routing and the scheduler queues.
void dumpFullRoutingState(
    const std::string &filename,
    const std::vector<RouteDesign::RouteTask> &route_todo,
    const std::vector<RouteDesign::RouteTask> &fanout_route_todo,
    const std::vector<RouteDesign::RouteTask> &pending_route_todo,
    const std::vector<RouteDesign::RouteTask> &moving_deferred_todo,
    rtl::Design *active_design)
{
    std::ofstream out(filename);
    if (!out)
    {
        PNR_LOG1("ROUT", "routeDesign failed to open routing state dump '{}'",
                 filename);
        return;
    }

    rtl::Design &design =
        active_design ? *active_design : technology::Tech::current().design;
    std::vector<rtl::Inst *> insts;
    collectInstsForDump(design.top, insts);

    out << "==============================\n";
    out << "SECTION: CELLS\n";
    out << "==============================\n";
    for (rtl::Inst *inst : insts)
    {
        Tile *tile = inst && inst->tile.peer ? inst->tile.peer : nullptr;
        out << "cell name='" << instNameForDump(inst) << "'"
            << " type='" << instTypeForDump(inst) << "'"
            << " pos=" << (inst ? inst->pos : -1) << " tile="
            << (tile ? coordForDump(tile->coord) : std::string{"none"})
            << " tile_name='" << tileNameForDump(tile) << "'"
            << " cb_coord="
            << (tile ? coordForDump(tile->cb_coord) : std::string{"none"})
            << " cb_name='" << (tile ? tile->cb_full_name : std::string{})
            << "'"
            << " fixed=" << (inst ? inst->outline.fixed : false)
            << " wires=" << (inst ? inst->wires.size() : 0) << '\n';
    }

    out << "\n==============================\n";
    out << "SECTION: NETS\n";
    out << "==============================\n";
    for (auto &module : design.modules)
    {
        out << "module name='" << module.name << "' nets=" << module.nets.size()
            << '\n';
        for (auto &net : module.nets)
        {
            out << "net name='" << net.makeName(FULL_NAME_LIMIT) << "'"
                << " void=" << net.void_net << " routes=" << net.routes.size()
                << " src_port='"
                << (net.src_port.peer ? net.src_port->makeName()
                                      : std::string{})
                << "'"
                << " dst_port='"
                << (net.dst_port.peer ? net.dst_port->makeName()
                                      : std::string{})
                << "'" << '\n';
            for (size_t binding_index = 0; binding_index < net.routes.size();
                 ++binding_index)
            {
                rtl::NetRouteBinding &binding = net.routes[binding_index];
                std::vector<Wire> *route = fpga::routeBindingStorage(binding);
                out << "  binding index=" << binding_index << " route_name='"
                    << binding.route_name << "'"
                    << " owner='" << instNameForDump(binding.owner) << "'"
                    << " route_index=" << binding.route_index << " from='"
                    << instNameForDump(binding.from) << "'"
                    << " from_port='" << binding.from_port << "'"
                    << " to='" << instNameForDump(binding.to) << "'"
                    << " to_port='" << binding.to_port << "'"
                    << " route_size=" << (route ? route->size() : 0)
                    << " route_xbars=" << routeCrossbarFragments(route)
                    << " complete=" << (route && routeIsComplete(*route))
                    << '\n';
            }

        }

    }

    out << "\n==============================\n";
    out << "SECTION: WIRES\n";
    out << "==============================\n";
    const auto route_names = design.routeNames();
    for (rtl::Inst *inst : insts)
    {
        if (!inst)
        {
            continue;
        }

        for (size_t route_index = 0; route_index < inst->wires.size();
             ++route_index)
        {
            const std::vector<Wire> &route = inst->wires[route_index];
            const auto name = route_names.find(&route);
            const std::string_view route_name =
                name != route_names.end() ? name->second : std::string_view{};
            for (size_t fragment_index = 0; fragment_index < route.size();
                 ++fragment_index)
            {
                const Wire &wire = route[fragment_index];
                const auto &endpoint = wire.endpoint();
                Tile *from_tile =
                    fpga::Device::current().getTile(wire.from.x, wire.from.y);
                Tile *to_tile =
                    fpga::Device::current().getTile(wire.to.x, wire.to.y);
                out << "wire owner='" << inst->makeName(FULL_NAME_LIMIT) << "'"
                    << " route_index=" << route_index
                    << " fragment=" << fragment_index << " net='"
                    << route_name << "'"
                    << " type=" << wireTypeForDump(wire)
                    << " from=" << coordForDump(wire.from) << " from_tile='"
                    << tileNameForDump(from_tile) << "'"
                    << " to=" << coordForDump(wire.to) << " to_tile='"
                    << tileNameForDump(to_tile) << "'"
                    << " local=" << wire.local << " dst=" << wire.dst
                    << " jump=" << wire.jump << " joint=" << wire.joint
                    << " pos=" << wire.pos << " shared=" << wire.shared
                    << " from_name='" << wire.from_wire_name << "'"
                    << " src_name='" << wire.src_wire_name << "'"
                    << " dst_name='" << wire.dst_wire_name << "'"
                    << " local_name='"
                    << (from_tile ? nodeDebugName(*from_tile,
                                                    wire.pos == 0
                                                        ? fpga::CB_NODE_LOCAL
                                                        : fpga::CB_NODE_DST,
                                                    wire.local)
                                  : std::string{})
                    << "'"
                    << " src_node_name='"
                    << (from_tile
                            ? nodeDebugName(*from_tile, fpga::CB_NODE_SRC,
                                              wire.jump)
                            : std::string{})
                    << "'"
                    << " dst_node_name='"
                    << (to_tile ? nodeDebugName(*to_tile, fpga::CB_NODE_DST,
                                                  wire.dst)
                                : std::string{})
                    << "'"
                    << " joint_name='"
                    << (from_tile
                            ? nodeDebugName(*from_tile, fpga::CB_NODE_JOINT,
                                              wire.joint)
                            : std::string{})
                    << "'"
                    << " resource=" << coordForDump(endpoint.resource)
                    << " resource_node=" << endpoint.resource_node
                    << " pin_dir=" << endpoint.pin_dir << " cell_type='"
                    << endpoint.cell_type << "'"
                    << " port='" << endpoint.port << "'" << '\n';
            }

        }

    }

    auto dump_queue =
        [&](const char *name, const std::vector<RouteDesign::RouteTask> &queue)
    {
        out << "\n==============================\n";
        out << "SECTION: " << name << "\n";
        out << "==============================\n";
        for (size_t i = 0; i < queue.size(); ++i)
        {
            dumpRouteTask(out, name, i, queue[i]);
        }

    };

    dump_queue("TODO_BASIC_OR_ACTIVE", route_todo);
    dump_queue("TODO_FANOUT_DEFERRED", fanout_route_todo);
    dump_queue("TODO_PENDING", pending_route_todo);
    dump_queue("TODO_MOVING_DEFERRED", moving_deferred_todo);

    out << "\n==============================\n";
    out << "SECTION: TODO_LAST_HOP_OPTIONS\n";
    out << "==============================\n";
    for (size_t i = 0; i < route_todo.size(); ++i)
    {
        dumpTaskLastHopOptions(out, "TODO_BASIC_OR_ACTIVE", i, route_todo[i]);
    }

    out << "\n==============================\n";
    out << "SECTION: TILES\n";
    out << "==============================\n";
    for (Tile &tile : fpga::Device::current().tile_grid)
    {
        out << "tile coord=" << coordForDump(tile.coord) << " name='"
            << tileNameForDump(&tile) << "'"
            << " type=" << tile.type << " tile_type='"
            << (tile.tile_type ? tile.tile_type->name : std::string{}) << "'"
            << " cb_type='"
            << (tile.cb_type ? tile.cb_type->name : std::string{}) << "'"
            << " src=" << maskString(tile.cb.src_busy.nodes)
            << " dst=" << maskString(tile.cb.dst_busy.nodes)
            << " joint=" << maskString(tile.cb.joint_busy.nodes)
            << " local=" << maskString(tile.cb.local_busy.nodes)
            << " src_deadend=" << maskString(tile.cb.src_deadend.nodes)
            << " pin_leased=" << maskString(tile.pin_state.leased_nodes)
            << " routed_nets=" << tile.routedNets.size() << '\n';
        for (Ref<rtl::Net> &routed_net : tile.routedNets)
        {
            if (routed_net.peer)
            {
                out << "  routed_net='" << routed_net->makeName(FULL_NAME_LIMIT)
                    << "'\n";
            }

        }

    }

}

// Log the unfinished tasks in one scheduler queue at stage timeout.
// Called by RouteDesign::routeDesign().
void dumpTimeoutQueue(const std::vector<RouteDesign::RouteTask> &tasks,
                      const char *queue_name, const char *stage_name,
                      const char *failure_kind, int stage_pass)
{
    if (tasks.empty())
        return;

    std::string reason =
        std::format("{} {}: {}", stage_name, failure_kind, queue_name);
    dumpBasicUnfinishedDiagnosticsLog(tasks, stage_pass, reason.c_str(), false);
}

} // namespace pnr::route_detail

// Emit chronological retained decisions, identifying any deliberately dropped history.
// Called by RouteDesign::failRouting(), with calls in moving_input_crossbar_replay.cpp, moving_test.cpp,
// recursive_moving.cpp and source_input_branch_preemption.cpp.
// The ring's records must be emitted in sequence-number order.
//
// Failure output uses this same data in stdout and the existing report file.
void pnr::RouteDesign::dumpFailureDecisions(std::ostream &out) const
{
    const uint64_t count =
        std::min<uint64_t>(failure_decision_sequence, failure_decision_limit);
    out << "FAILURE_DECISIONS retained=" << count
        << " dropped=" << failure_decision_sequence - count << '\n';
    for (uint64_t i = failure_decision_sequence - count;
         i < failure_decision_sequence; ++i)
        out << failure_decisions[i % failure_decision_limit] << '\n';
}

#endif
