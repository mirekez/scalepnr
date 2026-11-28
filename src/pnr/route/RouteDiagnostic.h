#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

#include "Docking.h"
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

        bool operator==(const Key &other) const
        {
            return tile == other.tile && type == other.type &&
                   node == other.node;
        }

    };

    struct KeyHash
    {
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

        PathScope(RouteDiagnostic *diagnostic, fpga::Tile &tile,
                  fpga::CBNodeNameType type, int node, size_t cursor)
            : diagnostic(diagnostic && diagnostic->audit ? diagnostic : nullptr)
        {
            if (this->diagnostic)
                this->diagnostic->path.emplace_back(Key{&tile, type, node},
                                                    cursor);
        }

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
    void attach_deadline_stream();
    void attempt(size_t index);
    void begin_anchor(fpga::Tile *tile, fpga::CBNodeNameType type, int node,
                      size_t prefix_size);
    void finish_anchor(size_t queued, const TraceRouteForward &trace);
    void reject(size_t cursor);
    void state(size_t cursor, long long parent, fpga::Tile &tile,
               fpga::CBNodeNameType type, int node);
    void grounded(size_t cursor, bool local);
    void source_count(size_t cursor, size_t count);
    void target(size_t cursor, int src, const fpga::TileJumpTarget &target);
    void descend(size_t parent, size_t child);
    void edge(size_t cursor, fpga::Tile &tile, int src, int joint, int joint2,
              bool free);
    void target_count(size_t cursor, int src, size_t count);
    void local_target(size_t cursor, const fpga::TileLocalTarget &target,
                      bool busy);
    void local(size_t cursor, fpga::Tile &tile, int node);
    bool remember(fpga::Tile &tile, TraceRouteForward &trace);
    void forget(fpga::Tile &tile, bool added);
    void before_probe(fpga::CBNodeNameType type, bool has_local_probe);
    // Report occupied exits removed by the fast selector's occupancy mask.
    void busy_exits(size_t cursor, fpga::Tile &tile,
                    const NodeMask &connected, int joint,
                    TraceRouteForward &trace);

    // Track opt-in audit observations without changing search state.
    void enter(fpga::Tile &tile, fpga::CBNodeNameType type, int node,
               fpga::Coord aim, size_t cursor, long long parent, size_t depth,
               size_t same_tile_depth, const TraceRouteForward &trace);
    void jump(fpga::Coord aim, fpga::Tile &from, fpga::Tile &to, size_t cursor,
              int src, size_t source_choice, size_t depth);
    void source_start(Step &step, int src);
    void preexisting_deadend(Step &step);
    void blocked_target(Step &step);
    void target_descent(Step &step);
    void source_targets(Step &step, size_t count);
    void source_choice(Step &step, fpga::Tile &tile, fpga::CBNodeNameType type,
                       int dst, int src, int joint, int joint2, bool free,
                       bool root);
    void source_outcomes(Step &step, fpga::Tile &tile,
                         fpga::CBNodeNameType type, int dst, fpga::Coord aim,
                         size_t cursor, size_t depth, size_t source_count);
    void speculative_skip(fpga::Tile &tile, int src, size_t depth,
                          size_t cursor);
    static void audit_candidates(fpga::CBType &type,
                                 fpga::CBNodeNameType from_type, int from_node,
                                 fpga::Coord angle, const NodeMask &allowed,
                                 const std::vector<uint16_t> &active,
                                 const std::vector<uint16_t> &unresolved);
    void
    blocker(fpga::Tile &tile, const char *reason,
            std::initializer_list<std::pair<fpga::CBNodeNameType, int>> nodes,
            TraceRouteForward &trace);

    static int distance(fpga::Coord aim, fpga::Coord point);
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
    PackingTrace(std::FILE *file, std::ofstream &replay)
        : file(file), replay(replay)
    {
    }

    bool enabled() const
    {
        return file || replay.is_open();
    }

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

// Opt-in diagnostic scope shared by Generic, Fanout and Docking routines.
// No history is retained in normal routing. Repeated unchanged Tile snapshots
// Explicit blocked events refer to their first snapshot; numeric edge traces
// request snapshots only when state changes. Every rejected edge is printed.
class RouteCongestionTrace : public fpga::RouteSearchTrace
{
  public:
    inline static thread_local RouteCongestionTrace *current = nullptr;

    static bool matches(std::string_view route)
    {
        static const std::string selected = []
        {
            const char *value = std::getenv("SCALEPNR_CONGESTION_NET");
            return value ? std::string(value) : std::string{};
        }();
        return !selected.empty() && route == selected;
    }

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

    RouteCongestionTrace(const RouteCongestionTrace &) = delete;
    RouteCongestionTrace &operator=(const RouteCongestionTrace &) = delete;

    void search(fpga::Tile &from, fpga::Tile &to, int node, int depth)
    {
        snapshots.clear();
        ownership_index.reset();
        out << "SEARCH attempt=" << id << " from=(" << from.coord.x << ','
            << from.coord.y << ") node=" << node << " to=(" << to.coord.x << ','
            << to.coord.y << ") depth=" << depth << '\n';
    }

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
    void changed()
    {
        snapshots.clear();
        ownership_index.reset();
    }

    // Count registry/peer examinations so diagnostic work has a regression
    // bound.
    size_t placementChecks() const
    {
        return placement_checks;
    }

    std::ostream &stream() override
    {
        return out;
    }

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
    // Include the publication revision even when ownership auditing is
    // deferred.
    static bool sameSnapshot(const fpga::Tile &tile, const Snapshot &saved)
    {
        if (saved.revision != fpga::routeMutationRevision() ||
            saved.pin != tile.pin_state.leased_nodes ||
            saved.cb.src_deadend.jump != tile.cb.src_deadend.jump ||
            saved.cb.dst_deadend.jump != tile.cb.dst_deadend.jump)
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
    docking_forward,
    docking_backward,
    repair_fast,
    repair_full,
    moving_destination,
    moving_source,
    count
};

inline constexpr auto route_search_engine_count =
    static_cast<std::size_t>(RouteSearchEngine::count);

using RouteSearchCounts = std::array<std::uint64_t, route_search_engine_count>;

// Count expanded states across all runs. Reporting can sample these counters
// while a blocking search is still active.
inline std::array<std::atomic<std::uint64_t>, route_search_engine_count>
    route_search_expansions{};

// Count each expansion in the corresponding routing engine.
// Used by both traces, Docking, and RouteRepair.
inline void countRouteSearchExpansion(RouteSearchEngine engine)
{
    route_search_expansions[static_cast<std::size_t>(engine)].fetch_add(
        1, std::memory_order_relaxed);
}

// Read every engine counter for the current routing-stage report.
// Used by RouteDesign.cpp.
inline RouteSearchCounts routeSearchCounts()
{
    RouteSearchCounts snapshot;
    for (std::size_t i = 0; i < snapshot.size(); ++i)
        snapshot[i] = route_search_expansions[i].load(std::memory_order_relaxed);
    return snapshot;
}

// Warn when a stored path is published above 500 fragments or crosses that size.
// Used by route registration and by the paths that store unbound routes.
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

bool envFlagEnabled(const char *name);
bool routeDebugEnabled(const char *env_name);
std::string maskString(NodeMask value);
std::string netDebugName(rtl::Net *net);

} // namespace pnr::route_detail
