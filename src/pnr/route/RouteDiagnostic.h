#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "RouteEndpoints.h"
#include "RouteMoving.h"
#include "RoutePreemption.h"
#include "Device.h"
#include "Wire.h"
#include <chrono>
#include <concepts>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <print>
#include <stdexcept>
#include <string_view>

#include "Tile.h"

#include <functional>
#include <initializer_list>
#include <ostream>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace fpga
{
struct Device;
struct TileJumpTarget;
struct TileLocalTarget;
} // namespace fpga

namespace pnr
{

struct TraceRouteForward;

// Optional observation and logging for one forward route attempt.
// Routing decisions never read its audit history.
struct RouteDiagnostic
{
    using Saved = std::vector<std::pair<fpga::Tile *, fpga::CBState>>;
    using SavedIndex = std::unordered_map<fpga::Tile *, size_t>;
    using Observer = std::function<void(const Saved &)>;

    // Describe one angle-ranked exit in the opt-in audit.
    struct Source
    {
        int src = -1;
        int joint = -1, joint2 = -1;
        bool preexisting_deadend = false;
        bool missing_topology = false;
        bool source_busy = false, destination_busy = false, joint_busy = false;
        bool free = false;
        size_t targets = 0, blocked_targets = 0, descents = 0;
    };

    // Identify one typed node in repeated-visit diagnostics.
    struct Key
    {
        fpga::Tile *tile;
        fpga::CBNodeNameType type;
        int node;

        // Match path entries by Tile, node type and node number.
        // Used by the diagnostic path comparisons and hash tables keyed by RouteDiagnostic::Key.
        bool operator==(const Key &other) const
        {
            return tile == other.tile && type == other.type &&
                   node == other.node;
        }

    };

    struct KeyHash
    {
        // Hash the typed Tile node used in the diagnostic path index.
        // Used by the seen and learned node tables in RouteDiagnostic.
        size_t operator()(const Key &key) const
        {
            size_t value = std::hash<fpga::Tile *>{}(key.tile);
            value ^= static_cast<size_t>(key.type) + 0x9e3779b9U +
                     (value << 6) + (value >> 2);
            value ^= static_cast<size_t>(key.node) + 0x9e3779b9U +
                     (value << 6) + (value >> 2);
            return value;
        }

    };

    // Reproduce the first walk's visibility in failure reports without
    // changing the live deadend masks.
    struct DeadendReplay
    {
        std::unordered_set<Key, KeyHash> learned;
        bool replaying = false;
    };

    struct Seen
    {
        size_t first = 0, visits = 0;
        long long first_parent = -1;
    };

    // Per-recursion-call audit choices, separate from the routing cursor.
    struct Step
    {
        std::vector<Source> sources;
        bool reported = false;
    };

    // Keep the audit path aligned with recursive calls.
    struct PathScope
    {
        RouteDiagnostic *diagnostic;

        // Push the current path entry while diagnostics are active.
        // Called by TraceRouteForward::next().
        PathScope(RouteDiagnostic *diagnostic, fpga::Tile &tile,
                  fpga::CBNodeNameType type, int node, size_t cursor)
            : diagnostic(diagnostic && diagnostic->audit ? diagnostic : nullptr)
        {
            if (this->diagnostic)
                this->diagnostic->path.emplace_back(Key{&tile, type, node},
                                                    cursor);
        }

        // Pop the diagnostic path entry when the trace returns.
        // Called on scope exit in TraceRouteForward::next().
        ~PathScope()
        {
            if (diagnostic)
                diagnostic->path.pop_back();
        }

    };

    // Restore search leases after temporarily showing the original snapshot.
    struct RestoreState
    {
        fpga::Tile &tile;
        const fpga::CBState &state;

        // Restore the saved Tile leases after observing the probe.
        // Called on scope exit in RouteDiagnostic::blocker().
        ~RestoreState()
        {
            tile.cb.restoreLeases(state);
        }

    };

    std::ostream *decisions = nullptr;
    std::ostream *audit = nullptr;
    const Observer *observer = nullptr;
    DeadendReplay *deadend_replay = nullptr;
    Saved saved;
    SavedIndex saved_index;
    std::vector<std::pair<Key, size_t>> path;
    std::unordered_map<Key, Seen, KeyHash> seen;
    size_t toward = 0, away = 0, level = 0;
    size_t jump_prints = 0, source_reports = 0;
    size_t speculative_deadend_skips = 0;
    size_t max_same_tile_frames = 0;
    bool tile_chain_printed = false;

    // Report one visited node and any resulting terminal decision.
    // Called by TraceRouteForward::next().
    void attach_deadline_stream();
    // Log the index of the anchor being tried by the forward trace.
    // Called by routeForwardToPlacement().
    void attempt(size_t index);
    // Reset path-local diagnostic state before searching from a new anchor.
    // Called by TraceRouteForward::run().
    void begin_anchor(fpga::Tile *tile, fpga::CBNodeNameType type, int node,
                      size_t prefix_size);
    // Report the forward search outcome and counters for the completed anchor.
    // Called by TraceRouteForward::run().
    void finish_anchor(size_t queued, const TraceRouteForward &trace);
    // Emit decisions only when a log was requested.
    // No in-tree callers.
    void reject(size_t cursor);
    // Describe a forward search state and its parent in the decision log.
    // Called by TraceRouteForward::next().
    void state(size_t cursor, long long parent, fpga::Tile &tile,
               fpga::CBNodeNameType type, int node);
    // Record the search state at which Grounding succeeded.
    // Called by TraceRouteForward::finishApproach(), TraceRouteForward::next() and TraceRouteForward::tryLocalTerminal().
    void grounded(size_t cursor, bool local);
    // Log the number of available SRC choices for the current state.
    // No in-tree callers.
    void source_count(size_t cursor, size_t count);
    // Log the physical target reached by a candidate SRC.
    // Called by TraceRouteForward::next().
    void target(size_t cursor, int src, const fpga::TileJumpTarget &target);
    // Record the parent and child indices of a forward descent.
    // Called by TraceRouteForward::next().
    void descend(size_t parent, size_t child);
    // Describe the SRC and bridge JOINTs of a candidate forward edge.
    // Called by RouteDiagnostic::busy_exits() and TraceRouteForward::next().
    void edge(size_t cursor, fpga::Tile &tile, int src, int joint, int joint2,
              bool free);
    // Log the number of physical targets resolved from this SRC.
    // No in-tree callers.
    void target_count(size_t cursor, int src, size_t count);
    // Describe a candidate intra-Tile terminal in the forward decision log.
    // No in-tree callers.
    void local_target(size_t cursor, const fpga::TileLocalTarget &target,
                      bool busy);
    // Record a forward trace visit to a LOCAL node.
    // No in-tree callers.
    void local(size_t cursor, fpga::Tile &tile, int node);
    // Save the Tile's original Crossbar state on its first visit by this diagnostic scope.
    // Called by TraceRouteForward::LeaseScope::LeaseScope().
    bool remember(fpga::Tile &tile, TraceRouteForward &trace);
    // Remove the Tile snapshot that this scope added.
    // Called by TraceRouteForward::LeaseScope::~LeaseScope().
    void forget(fpga::Tile &tile, bool added);
    // Expose saved Tile states to the observer before a terminal probe.
    // Called by TraceRouteForward::next() and TraceRouteForward::tryLocalTerminal().
    void before_probe(fpga::CBNodeNameType type, bool has_local_probe);
    // Report occupied exits removed by the fast selector's occupancy mask.
    // Called by TraceRouteForward::next().
    void busy_exits(size_t cursor, fpga::Tile &tile,
                    const NodeMask &connected, int joint,
                    TraceRouteForward &trace);

    // Track opt-in audit observations without changing search state.
    // Called by TraceRouteForward::next().
    void enter(fpga::Tile &tile, fpga::CBNodeNameType type, int node,
               fpga::Coord aim, size_t cursor, long long parent, size_t depth,
               size_t same_tile_depth, const TraceRouteForward &trace);
    // Record a physical jump in the forward trace.
    // Called by TraceRouteForward::next().
    void jump(fpga::Coord aim, fpga::Tile &from, fpga::Tile &to, size_t cursor,
              int src, size_t source_choice, size_t depth);
    // Start an audit entry for the current forward SRC choice.
    // No in-tree callers.
    void source_start(Step &step, int src);
    // Record rejection of a SRC already marked as a dead end.
    // No in-tree callers.
    void preexisting_deadend(Step &step);
    // Count blocked physical targets for the current audited SRC.
    // No in-tree callers.
    void blocked_target(Step &step);
    // Count descents from the current audited SRC.
    // No in-tree callers.
    void target_descent(Step &step);
    // Record the number of physical targets resolved for the current audited SRC.
    // No in-tree callers.
    void source_targets(Step &step, size_t count);
    // Record the selected JOINTs, missing topology and busy leases for the audited exit.
    // No in-tree callers.
    void source_choice(Step &step, fpga::Tile &tile, fpga::CBNodeNameType type,
                       int dst, int src, int joint, int joint2, bool free,
                       bool root);
    // Summarize the outcomes of the forward SRC candidates.
    // No in-tree callers.
    void source_outcomes(Step &step, fpga::Tile &tile,
                         fpga::CBNodeNameType type, int dst, fpga::Coord aim,
                         size_t cursor, size_t depth, size_t source_count);
    // Count and sample SRCs skipped because of speculative dead-end marks.
    // No in-tree callers.
    void speculative_skip(fpga::Tile &tile, int src, size_t depth,
                          size_t cursor);
    // Cross-check the shared fast selector against the loaded angle order.
    // Called by TraceRouteForward::candidates().
    // Candidate SRCs have separate ranks, availability and rejection reasons to report.
    static void audit_candidates(fpga::CBType &type,
                                 fpga::CBNodeNameType from_type, int from_node,
                                 fpga::Coord angle, const NodeMask &allowed,
                                 const std::vector<uint16_t> &active,
                                 const std::vector<uint16_t> &unresolved);
    // Report the occupied node against the saved and current Crossbar states.
    // Called by RouteDiagnostic::busy_exits() and TraceRouteForward::blocked().
    void
    blocker(fpga::Tile &tile, const char *reason,
            std::initializer_list<std::pair<fpga::CBNodeNameType, int>> nodes,
            TraceRouteForward &trace);

    // Return the Manhattan distance to the diagnostic aim, or a sentinel for an unset aim.
    // Called by RouteDiagnostic::enter(), RouteDiagnostic::jump() and RouteDiagnostic::source_outcomes().
    static int distance(fpga::Coord aim, fpga::Coord point);
    // Print a typed node's Tile, number and physical name.
    // Called by RouteDiagnostic::begin_anchor(), RouteDiagnostic::edge(), RouteDiagnostic::local(),
    // RouteDiagnostic::local_target(), RouteDiagnostic::state() and RouteDiagnostic::target().
    static void describe(std::ostream *out, fpga::Tile &tile,
                         fpga::CBNodeNameType type, int id);
};

} // namespace pnr

namespace pnr
{

// Formatting belongs inside the enabled branch, including diagnostic replays.
class PackingTrace
{
  public:
    // Bind the packing diagnostic to its output file or replay stream.
    // Called by RouteDesign::sinkMoving(), with calls in packing_perf.cpp and routing_test.cpp.
    PackingTrace(std::FILE *file, std::ofstream &replay)
        : file(file), replay(replay)
    {
    }

    // Test whether packing diagnostics have an active destination.
    // Called by PackingTrace::operator().
    bool enabled() const
    {
        return file || replay.is_open();
    }

    // Write one packing diagnostic line to the selected destination.
    // Called by the formatter overload and the packing probes in RouteDesign::sinkMoving().
    void operator()(std::string_view message) const
    {
        if (file)
        {
            std::fwrite(message.data(), 1, message.size(), file);
            std::fputc('\n', file);
        }

        else if (replay.is_open())
            replay << message << '\n';
    }

    // Format a packing diagnostic lazily when a destination is active.
    // Called by the packing probes in RouteDesign::sinkMoving().
    template <std::invocable Formatter>
    void operator()(Formatter &&format) const
    {
        if (enabled())
            (*this)(format());
    }

  private:
    std::FILE *file;
    std::ofstream &replay;
};

// Opt-in diagnostic scope shared by Generic, Fanout and RouteEndpoints routines.
// No history is retained in normal routing. Repeated unchanged Tile snapshots
// Explicit blocked events refer to their first snapshot; numeric edge traces
// request snapshots only when state changes. Every rejected edge is printed.
class RouteCongestionTrace : public fpga::RouteSearchTrace
{
  public:
    inline static thread_local RouteCongestionTrace *current = nullptr;

    // Check whether the net matches the configured congestion trace selector.
    // Called by TaskCongestionDiagnostic::refresh().
    static bool matches(std::string_view route)
    {
        static const std::string selected = []
        {
            const char *value = std::getenv("SCALEPNR_CONGESTION_NET");
            return value ? std::string(value) : std::string{};
        }();
        return !selected.empty() && route == selected;
    }

    // Open a scoped congestion trace with the current design and attempt identifier.
    // Called by RouteDesign::sinkMoving(), with calls in destination_input_order.cpp,
    // destination_input_preemption.cpp, destination_triangle.cpp, docking_test.cpp, moving_test.cpp,
    // packing_perf.cpp, repair_trace_placement.cpp, repair_trace_snapshots.cpp, source_boundary_restarts.cpp
    // and source_candidate_inputs.cpp.
    RouteCongestionTrace(std::string_view route, std::string_view stage,
                         std::vector<rtl::Net *> nets,
                         std::ostream *output = nullptr,
                         std::vector<rtl::Inst *> insts = {},
                         bool defer_ownership = false)
        : previous(current), design_nets(std::move(nets)),
          design_insts(std::move(insts)), out(output ? *output : log()),
          id(++sequence), defer_ownership(defer_ownership)
    {
        current = this;
        out << "ATTEMPT_BEGIN id=" << id << " stage=" << stage
            << " route=" << std::quoted(std::string(route)) << '\n';
    }

    // Finish deferred ownership diagnostics and restore the enclosing trace.
    // Called on scope exit in RouteDesign::sinkMoving(), with calls in destination_input_order.cpp,
    // destination_input_preemption.cpp, destination_triangle.cpp, docking_test.cpp, moving_test.cpp,
    // packing_perf.cpp, repair_trace_placement.cpp, repair_trace_snapshots.cpp, source_boundary_restarts.cpp
    // and source_candidate_inputs.cpp.
    // Each deferred Tile has its own leases, and active trace scopes form a linked chain.
    ~RouteCongestionTrace()
    {
        // Deadline windows capture decisions first; full-design owner
        // reconstruction runs only after search returns, without granting extra
        // search time.
        if (defer_ownership && !deferred_tiles.empty())
        {
            fpga::CongestionAuditIndex index(design_nets);
            for (auto *tile : deferred_tiles)
            {
                const auto found =
                    snapshots.find({tile->coord.x, tile->coord.y});
                bool same = found != snapshots.end();
                if (same)
                {
                    for (auto type : {fpga::CB_NODE_SRC, fpga::CB_NODE_DST,
                                      fpga::CB_NODE_JOINT, fpga::CB_NODE_LOCAL})
                        same &=
                            fpga::congestionNodeMask(found->second.cb, type) ==
                            fpga::congestionNodeMask(tile->cb, type);
                    same &= found->second.pin == tile->pin_state.leased_nodes;
                }

                out << "POST_ATTEMPT_AUDIT tile=(" << tile->coord.x << ','
                    << tile->coord.y << ") matches_captured_masks=" << same
                    << " matches_captured_revision="
                    << (found != snapshots.end() &&
                        found->second.revision == fpga::routeMutationRevision())
                    << '\n';
                fpga::auditTileCongestion(*tile, out, index);
            }

        }

        out << "ATTEMPT_END id=" << id << " events=" << events << '\n';
        out.flush();
        // An outer task may activate lazily inside a shorter-lived replay
        // scope. Unlink this scope without restoring or hiding a different live
        // trace.
        auto **link = &current;
        while (*link && *link != this)
            link = &(*link)->previous;
        if (*link == this)
            *link = previous;
    }

    // Prevent copying the active RouteCongestionTrace scope.
    // A deleted overload has no call sites.
    RouteCongestionTrace(const RouteCongestionTrace &) = delete;
    // Prevent assignment of the active RouteCongestionTrace scope.
    // A deleted overload has no call sites.
    RouteCongestionTrace &operator=(const RouteCongestionTrace &) = delete;

    // Start a search record with fresh Tile snapshots and ownership information.
    // Used in packing_perf.cpp.
    void search(fpga::Tile &from, fpga::Tile &to, int node, int depth)
    {
        snapshots.clear();
        ownership_index.reset();
        out << "SEARCH attempt=" << id << " from=(" << from.coord.x << ','
            << from.coord.y << ") node=" << node << " to=(" << to.coord.x << ','
            << to.coord.y << ") depth=" << depth << '\n';
    }

    // Record a blocked resource and resolve its owner for the congestion trace.
    // Called by RouteCongestionTrace::snapshot(), RouteDesign::sinkMoving(),
    // RouteDesign::repairTaskGapsImpl(), RouteDesign::routeFanoutConnection(), RouteDiagnostic::blocker(),
    // TaskCongestionDiagnostic::refresh() and routeBackwardToTakeoff(), with calls in packing_perf.cpp.
    void
    blocked(fpga::Tile &tile, std::string_view reason,
            std::initializer_list<std::pair<fpga::CBNodeNameType, int>> nodes,
            const fpga::CBState *search_state = nullptr)
    {
        if (ownership_index &&
            ownership_revision != fpga::routeMutationRevision())
            changed();
        const size_t event = ++events;
        out << "BLOCK attempt=" << id << " event=" << event
            << " reason=" << reason << " tile=(" << tile.coord.x << ','
            << tile.coord.y << ")";
        for (auto [type, node] : nodes)
        {
            if (node < 0 || node >= CB_MAX_NODES)
                continue;
            bool live =
                fpga::congestionNodeMask(tile.cb, type).testBit(node) ||
                (type == fpga::CB_NODE_LOCAL && tile.isPinNodeLeased(node));
            bool speculative =
                search_state &&
                fpga::congestionNodeMask(*search_state, type).testBit(node);
            const char *label = type == fpga::CB_NODE_SRC     ? "SRC"
                                : type == fpga::CB_NODE_DST   ? "DST"
                                : type == fpga::CB_NODE_JOINT ? "JOINT"
                                                              : "LOCAL";
            out << " node=" << label << ':' << node << "/live=" << live
                << "/search=" << speculative;
        }

        out << '\n';
        if (search_state)
        {
            out << "SEARCH_ONLY";
            for (auto type : {fpga::CB_NODE_SRC, fpga::CB_NODE_DST,
                              fpga::CB_NODE_JOINT, fpga::CB_NODE_LOCAL})
            {
                NodeMask extra = fpga::congestionNodeMask(*search_state, type) &
                                 ~fpga::congestionNodeMask(tile.cb, type);
                extra.for_each_set_bit(
                    [&](int node)
                    {
                        out << ' ' << static_cast<int>(type) << ':' << node;
                        return false;
                    });
            }

            out << '\n';
        }

        auto key = std::pair{tile.coord.x, tile.coord.y};
        auto found = snapshots.find(key);
        const bool unchanged =
            found != snapshots.end() && sameSnapshot(tile, found->second);
        if (unchanged)
        {
            out << "SNAPSHOT_REF attempt=" << id << " event=" << event
                << " snapshot_event=" << found->second.event << '\n';
        }

        else
        {
            out << "SNAPSHOT_BEGIN attempt=" << id << " event=" << event
                << '\n';
            if (defer_ownership)
            {
                deferred_tiles.insert(&tile);
                printMovingCandidateState(out, tile, tile.cb);
            }

            else
            {
                if (!ownership_index)
                {
                    ownership_index.emplace(design_nets);
                    ownership_revision = fpga::routeMutationRevision();
                }

                fpga::auditTileCongestion(tile, out, *ownership_index);
            }

            placement(tile);
            for (auto *resource : tile.attached_resource_tiles)
                if (resource && resource != &tile)
                    placement(*resource);
            out << "SNAPSHOT_END\n";
            snapshots[key] = {tile.cb, tile.pin_state.leased_nodes, event,
                              fpga::routeMutationRevision()};
        }

        out.flush();
    }

    // Call after mutations even if a released lease is immediately reused.
    // Called by RouteCongestionTrace::blocked(), RouteDesign::enqueueRouteTask(),
    // collectIncompleteIncidentRouteTasks() and collectIncompleteRouteTasks(), with calls in
    // repair_trace_placement.cpp.
    void changed()
    {
        snapshots.clear();
        ownership_index.reset();
    }

    // Count registry/peer examinations so diagnostic work has a regression bound.
    // Used in repair_trace_placement.cpp.
    size_t placementChecks() const
    {
        return placement_checks;
    }

    // Return the output stream for the active congestion trace.
    // Called by RouteDesign::sinkMoving(), RouteDiagnostic::attach_deadline_stream(),
    // SearchReport::~SearchReport(), TaskCongestionDiagnostic::definition(),
    // TaskCongestionDiagnostic::refresh(), TaskCongestionDiagnostic::state(), routeBackwardToTakeoff(),
    // traceFixedConnection() and traceMovingConnection(), with calls in moving_test.cpp.
    std::ostream &stream() override
    {
        return out;
    }

    // Record the Tile state when it differs from the previous snapshot.
    // Called directly in repair_trace_placement.cpp and repair_trace_snapshots.cpp and through RouteSearchTrace::snapshot() in RouteRepair::traceRepairDecision().
    void snapshot(fpga::Tile &tile) override
    {
        // The edge already prints both coordinates. Avoid flushing duplicate
        // state records for every converging edge (and twice for internal
        // edges).
        const auto found = snapshots.find({tile.coord.x, tile.coord.y});
        if (found != snapshots.end() && sameSnapshot(tile, found->second))
            return;
        blocked(tile, "numeric_repair", {});
    }

  private:
    struct Snapshot
    {
        fpga::CBState cb;
        NodeMask pin;
        size_t event;
        uint64_t revision;
    };

    // Equal masks can belong to a new owner after a cut and replacement route.
    // Called by RouteCongestionTrace::blocked() and RouteCongestionTrace::snapshot().
    // Each node namespace has separate busy masks to compare between snapshots.
    //
    // Include the publication revision even when ownership auditing is deferred.
    static bool sameSnapshot(const fpga::Tile &tile, const Snapshot &saved)
    {
        if (saved.revision != fpga::routeMutationRevision() ||
            saved.pin != tile.pin_state.leased_nodes ||
            saved.cb.src_deadend.nodes != tile.cb.src_deadend.nodes ||
            saved.cb.dst_deadend.nodes != tile.cb.dst_deadend.nodes ||
            saved.cb.joint_dst_deadend.nodes != tile.cb.joint_dst_deadend.nodes)
            return false;
        for (auto type : {fpga::CB_NODE_SRC, fpga::CB_NODE_DST,
                          fpga::CB_NODE_JOINT, fpga::CB_NODE_LOCAL})
            if (fpga::congestionNodeMask(saved.cb, type) !=
                fpga::congestionNodeMask(tile.cb, type))
                return false;
        return true;
    }

    RouteCongestionTrace *previous;
    std::vector<rtl::Net *> design_nets;
    std::vector<rtl::Inst *> design_insts;
    std::ostream &out;
    size_t id;
    bool defer_ownership;
    std::unordered_set<fpga::Tile *> deferred_tiles;
    size_t events = 0;
    size_t placement_checks = 0;
    // Index reference identity, not tile membership: a candidate can move while
    // this trace is alive, without publishing any routing-mask revision.
    using PlacementRegistry =
        std::unordered_map<const RefBase<Referable<fpga::Tile>> *, rtl::Inst *>;
    std::optional<PlacementRegistry> placement_registry;
    std::map<std::pair<int, int>, Snapshot> snapshots;
    std::optional<fpga::CongestionAuditIndex> ownership_index;
    uint64_t ownership_revision = 0;
    inline static size_t sequence = 0;

    // List physical occupants and all element columns alongside the CB leases.
    // Called by RouteCongestionTrace::blocked() and movingInputEndpointFailure().
    void placement(fpga::Tile &tile)
    {
        out << "PLACEMENT_TILE coord=(" << tile.coord.x << ',' << tile.coord.y
            << ")\n";
        for (size_t i = 0; i < tile.elements_pos.size(); ++i)
        {
            if (!tile.elements_pos[i] && !tile.elements_free[i])
                continue;
            out << "ELEMENT column=" << i << " pos=" << tile.elements_pos[i]
                << " free=" << tile.elements_free[i] << '\n';
            for (size_t bit = 0; bit < tile.elements_left[i].size(); ++bit)
                if (tile.elements_left[i][bit] || tile.elements_right[i][bit])
                    out << "ELEMENT_LINK column=" << i << " bit=" << bit
                        << " left=" << tile.elements_left[i][bit]
                        << " right=" << tile.elements_right[i][bit] << '\n';
        }

        // Restrict occupants to the design registry, including unplaced cells
        // that may acquire a tile later in this diagnostic scope.
        std::unordered_set<rtl::Inst *> printed;
        auto emit = [&](rtl::Inst *inst)
        {
            if (!inst || inst->tile.peer != &tile ||
                !printed.insert(inst).second)
                return;
            out << "OCCUPANT name="
                << std::quoted(inst->cell_ref.peer ? inst->makeName(1000000)
                                                   : "<untyped>")
                << " type="
                << std::quoted(inst->cell_ref.peer ? inst->cell_ref->type : "")
                << " pos=" << inst->pos << " fixed=" << inst->outline.fixed
                << '\n';
            for (auto &conn : inst->conns)
            {
                if (!conn.port_ref.peer)
                    continue;
                out << "OCCUPANT_PIN port="
                    << std::quoted(conn.port_ref->makeName())
                    << " direction=" << conn.port_ref->type;
                if (conn.peer && conn.peer->inst_ref.peer &&
                    conn.peer->port_ref.peer)
                    out << " connected_inst="
                        << std::quoted(
                               conn.peer->inst_ref->cell_ref.peer
                                   ? conn.peer->inst_ref->makeName(1000000)
                                   : "<untyped>")
                        << " connected_port="
                        << std::quoted(conn.peer->port_ref->makeName());
                out << '\n';
            }

        };

        // Only actual grid elements are known to be Referable<Tile>. Standalone
        // diagnostic Tiles retain the registry scan, with no speculative
        // downcast.
        auto &device = fpga::Device::current();
        Referable<fpga::Tile> *grid_tile = nullptr;
        const auto at = tile.coord;
        if (at.x >= 0 && at.y >= 0 && at.x < device.size_width &&
            at.y < device.size_height && device.grid_spec.size.x > 0)
        {
            const size_t index =
                size_t(at.y) * size_t(device.grid_spec.size.x) + size_t(at.x);
            if (index < device.tile_grid.size() &&
                &device.tile_grid[index] == &tile)
                grid_tile = &device.tile_grid[index];
        }

        if (grid_tile && !design_insts.empty())
        {
            if (!placement_registry)
            {
                placement_registry.emplace();
                placement_registry->reserve(design_insts.size());
                for (auto *inst : design_insts)
                {
                    ++placement_checks;
                    if (inst)
                        placement_registry->emplace(&inst->tile, inst);
                }

            }

            // Ref::set/clear maintains these peers during trial moves. Ignore
            // other reference kinds rather than treating every Tile reference
            // as an Inst.
            for (auto *peer : grid_tile->getPeers())
            {
                ++placement_checks;
                auto found = placement_registry->find(peer);
                if (found != placement_registry->end())
                    emit(found->second);
            }

        }

        else
        {
            for (auto *inst : design_insts)
            {
                ++placement_checks;
                emit(inst);
            }

        }

        if (design_insts.empty())
            for (auto *net : design_nets)
                if (net)
                    for (const auto &binding : net->routes)
                    {
                        emit(binding.from);
                        emit(binding.to);
                    }

    }

    // Select the configured stream for congestion diagnostics.
    // Called by RouteCongestionTrace::RouteCongestionTrace().
    static std::ostream &log()
    {
        // A dash keeps opt-in ownership diagnostics in the caller's stdout log.
        const char *path = std::getenv("SCALEPNR_CONGESTION_LOG");
        if (path && std::string_view(path) == "-")
            return std::cout;
        static std::ofstream file(
            []
            {
                const char *path = std::getenv("SCALEPNR_CONGESTION_LOG");
                return path && *path ? path : "routing_congestion.log";
            }());
        if (!file)
            throw std::runtime_error(
                "cannot write routing congestion diagnostic");
        return file;
    }

};

} // namespace pnr

namespace pnr
{

enum class RouteSearchEngine : std::size_t
{
    trace_backward,
    trace_forward,
    forward_join,
    backward_join,
    moving_destination,
    moving_trunk,
    preemption_replacement,
    count
};

inline constexpr auto route_search_engine_count =
    static_cast<std::size_t>(RouteSearchEngine::count);

inline constexpr std::array<std::string_view, route_search_engine_count>
    route_search_engine_names{"trace_backward", "trace_forward", "forward_join",
                              "backward_join",
                              "moving_destination", "moving_trunk", "preemption_replacement"};

using RouteSearchCounts = std::array<std::uint64_t, route_search_engine_count>;

// Count expanded states across all runs. Reporting can sample these counters
// while a blocking search is still active.
inline std::array<std::atomic<std::uint64_t>, route_search_engine_count>
    route_search_expansions{};

// Count each expansion in the corresponding routing engine.
// Called by RouteEndpoints::TerminalSearch::trace(), ForwardJoinSearch::next(),
// ForwardJoinSearch::visitBlockedJumps(), RouteRepair::visitGapHop(), RouteRepair::searchFromDriver(),
// TraceRouteBackward::next(), TraceRouteForward::next(),
// reverseFastSearchToAnchor(), dockPrivateInputInTile(), repairThroughContinuedTakeoff(), routeBackwardToTakeoff()
// and visitTypedGroundingEntries(), ReplacementDistances::measure() and proveReplacementSuffix().
inline void countRouteSearchExpansion(RouteSearchEngine engine)
{
    route_search_expansions[static_cast<std::size_t>(engine)].fetch_add(
        1, std::memory_order_relaxed);
}

inline RouteSearchCounts routeSearchCounts()
{
    RouteSearchCounts snapshot;
    for (std::size_t i = 0; i < snapshot.size(); ++i)
        snapshot[i] = route_search_expansions[i].load(std::memory_order_relaxed);
    return snapshot;
}
// Sample every engine counter for routing-stage and active-task reports.
// Called by RouteSearchStageReport, TaskCongestionDiagnostic, Mesh.cpp and moving_input_crossbar_replay.cpp.
// Each engine has an independent counter to sample.

// Warn when a stored path is published above 500 fragments or crosses that size.
// Called by RouteDesign::routeNetTaskImpl(), Tech::basic_string::char_traits::allocator::readDesignState(),
// registerNetRouteTilesFrom(), routeTaskTree() and routeTaskTreeBatch().
inline void warnLongRoute(std::string_view name,
                          const std::vector<fpga::Wire> &route,
                          size_t first_fragment = 0)
{
    constexpr size_t fragment_limit = 500;
    if (route.size() <= fragment_limit || first_fragment > fragment_limit)
        return;

    const auto from = route.front().from;
    const auto to = route.back().to;
    std::println(stdout,
                 "\nWARNING: LONG_ROUTE net='{}' fragments={} complete={} "
                 "from=({},{}) to=({},{}) exceeds {}; most likely a routing bug",
                 name.empty() ? "(unnamed)" : name, route.size(),
                 fpga::isRouteComplete(route), from.x, from.y, to.x, to.y,
                 fragment_limit);
    std::fflush(stdout);
}

} // namespace pnr

namespace pnr::route_detail
{

// Read a boolean environment switch, treating an empty value or zero as disabled.
// Called by RouteDesign::failRouting(), RouteDesign::sinkMoving(),
// RouteDesign::driverMoving(), RouteDesign::performMovingRelocation(), RouteDesign::routeDesign(),
// RouteDesign::routeFanoutConnection(), RouteDesign::routePlacedConnection(), RouteDesign::routeTaskBatch(),
// TaskCongestionDiagnostic::refresh() and traceMovingConnection().
bool envFlagEnabled(const char *name);
// Check whether the named routing diagnostic variable is set and nonempty.
// Called by RouteDesign::performMovingRelocation(), RouteDesign::routeTaskDebugMatches() and routeTileCandidates().
bool routeDebugEnabled(const char *env_name);
// Format a node mask for routing diagnostics.
// Called by RouteDesign::performMovingRelocation(), RouteDesign::routeDesign(),
// RouteDesign::routePlacedConnection(), dumpFullRoutingState(), dumpRouteTileCandidates(),
// dumpTaskLastHopOptions(), logTargetTileEntryTable() and routeTileCandidates().
std::string maskString(NodeMask value);
// Return a printable hierarchical name for a diagnostic net.
// Called by brutalLocalExitFailure().
std::string netDebugName(rtl::Net *net);

} // namespace pnr::route_detail
