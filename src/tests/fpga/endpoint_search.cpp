#include "route/RouteDump.h"
#include "RoutePreemption.h"
#include "Device.h"
#include "RouteEndpoints.h"
#include "LocalSearch.h"
#include "RouteMoving.h"
#include "RouteDiagnostic.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

struct TestFailure {
  std::string message;
};

void require(bool condition, const std::string &message) {
  if (!condition) {
    throw TestFailure{message};
  }
}

NodeMask bit(int index) { return NodeMask{0, 1} << index; }

void endpoint_duplicate_checks_only_recent_entries() {
  // Suppression is bounded by stored entries, not by routing hops. More than
  // sixteen older entries must neither increase scan work nor hide a candidate.
  for (size_t size : {0u, 1u, 15u, 16u, 17u, 1024u}) {
    std::vector<pnr::ReverseJoinFrontierNode> frontier;
    for (size_t i = 0; i < size; ++i)
      frontier.push_back({{static_cast<int>(i), 0}, 7, 4});
    auto recent = pnr::recentSearchEntries(frontier);
    const size_t count = std::min(size, size_t{16});
    require(recent.size() == count, "RouteEndpoints duplicate lookback exceeds sixteen");
    if (size == 0) continue;
    require(&recent.front() == &frontier[size - count] &&
                &recent.back() == &frontier.back(),
            "RouteEndpoints duplicate lookback does not end at the latest entry");
    size_t comparisons = 0;
    auto find = [&](int x) {
      comparisons = 0;
      return std::find_if(recent.begin(), recent.end(), [&](const auto &entry) {
        ++comparisons;
        return entry.coord.x == x && entry.coord.y == 0 && entry.dst == 7;
      });
    };
    require(find(static_cast<int>(size - count)) == recent.begin(),
            "RouteEndpoints lost the sixteenth-most-recent duplicate");
    auto last = find(static_cast<int>(size - 1));
    require(last != recent.end(), "RouteEndpoints missed its latest duplicate");
    last->depth = 2;
    require(frontier.back().depth == 2,
            "RouteEndpoints shorter-depth update did not reach the stored frontier");
    if (size > 16) {
      require(find(static_cast<int>(size - 17)) == recent.end() && comparisons == 16,
              "RouteEndpoints still scans old frontier history");
    }
  }
  std::vector<pnr::BlockedTakeoff> bridges(1024);
  for (size_t i = 0; i < bridges.size(); ++i) bridges[i].src = static_cast<int>(i);
  auto recent = pnr::recentSearchEntries(bridges);
  require(recent.size() == 16 && recent.front().src == 1008 && recent.back().src == 1023,
          "RouteEndpoints bridge suppression did not use the same bounded window");
}

void terminal_entry_cache_refreshes_after_topology_growth() {
  constexpr int dst = 17;
  constexpr int local = 23;
  fpga::CBType cb;
  cb.derived_masks_valid = true;

  // Cache the initially absent endpoint before the remaining topology arrives.
  require(pnr::localSearchEntries(cb, local).empty(),
          "empty terminal-entry cache setup failed");

  // Grow the numeric topology without rebuilding unrelated derived tables.
  cb.dst_local[dst].nodes.setBit(local);
  cb.dsts_reaching_local[local].nodes.setBit(dst);

  // Check: a formerly empty cache must expose the newly loaded direct path.
  const auto &entries = pnr::localSearchEntries(cb, local);
  require(entries.size() == 1 && entries.front().dst == dst &&
              entries.front().joint < 0,
          "terminal-entry cache hid topology loaded after its first lookup");
}

int encodedJump(int dx, int dy, int num = 0) {
  auto encode = [](int value) { return value & 0xf; };
  return (encode(dx) << 8) | (encode(dy) << 4) | (num & 0xf);
}

void rememberJumpTarget(fpga::CBType &cb, int src, int dst, fpga::Coord delta) {
  fpga::CBType::ResolvedJump entry{};
  entry.delta = delta;
  entry.target_cb_type_id = cb.type_id;
  entry.node = dst;
  cb.dst_by_src[src].push_back(entry);
}

void rememberJumpTarget(fpga::CBType &cb, int src, int dst, fpga::Coord delta,
                        int target_cb_type_id) {
  fpga::CBType::ResolvedJump entry{};
  entry.delta = delta;
  entry.target_cb_type_id = target_cb_type_id;
  entry.node = dst;
  entry.target_tile_coord = true;
  cb.dst_by_src[src].push_back(entry);
}

void rememberConn(fpga::CBType &cb, fpga::CBNodeNameType from_type, int from,
                  fpga::CBNodeNameType to_type, int to) {
  const std::string *from_name = cb.nodeName(from_type, from);
  const std::string *to_name = cb.nodeName(to_type, to);
  cb.rememberConnName(from_type, from, to_type, to,
                      from_name ? *from_name : std::to_string(from),
                      to_name ? *to_name : std::to_string(to));
}

fpga::CBType makeDockingCrossbar() {
  fpga::CBType cb{};
  cb.name = "DOCK";
  cb.type_id = 0;
  constexpr int dst = 0;
  constexpr int pin = 20;
  std::vector<std::pair<int, fpga::Coord>> srcs{
      {encodedJump(0, -1), fpga::Coord{0, -1}},
      {encodedJump(1, 0), fpga::Coord{1, 0}},
      {encodedJump(0, 1), fpga::Coord{0, 1}},
      {encodedJump(-1, 0), fpga::Coord{-1, 0}},
  };

  cb.rememberNodeName(fpga::CB_NODE_DST, dst, "D0");
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, pin, "PIN0");
  for (const auto &[src, delta] : srcs) {
    cb.rememberNodeName(fpga::CB_NODE_SRC, src, "S" + std::to_string(src));
    cb.dst_src[dst].nodes |= bit(src);
    rememberJumpTarget(cb, src, dst, delta);
    rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_SRC, src);
  }
  cb.dst_local[dst].nodes |= bit(pin);
  rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_LOCAL, pin);
  cb.rebuildOutgoingSrcs();
  return cb;
}

fpga::CBType makeLinearDockingCrossbar() {
  fpga::CBType cb{};
  cb.name = "LINEAR_DOCK";
  cb.type_id = 0;
  constexpr int dst = 0;
  constexpr int pin = 20;
  int east = encodedJump(1, 0);

  cb.rememberNodeName(fpga::CB_NODE_DST, dst, "ENTRY");
  cb.rememberNodeName(fpga::CB_NODE_SRC, east, "EAST");
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, pin, "PIN");
  cb.dst_src[dst].nodes |= bit(east);
  rememberJumpTarget(cb, east, dst, fpga::Coord{1, 0});
  rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_SRC, east);
  cb.dst_local[dst].nodes |= bit(pin);
  rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_LOCAL, pin);
  cb.rebuildOutgoingSrcs();
  return cb;
}

// Build a seven-arrival reverse chain through distinct Crossbar nodes.
// Called by combinatorial_search_allows_three_tile_visits_and_rejects_fourth().
// Every arrival needs its own typed arcs and physical jump.
fpga::CBType makeRevisitingBackwardCrossbar() {
  fpga::CBType cb{};
  cb.name = "REVISIT";
  cb.type_id = 0;
  constexpr int pin = 20;
  const int east0 = encodedJump(1, 0, 0);
  const int west0 = encodedJump(-1, 0, 0);
  const int east1 = encodedJump(1, 0, 1);
  const int west1 = encodedJump(-1, 0, 1);
  const int east2 = encodedJump(1, 0, 2);
  const int west2 = encodedJump(-1, 0, 2);
  struct Link {
    int from_dst;
    int src;
    int target_dst;
    fpga::Coord delta;
  };
  const std::array<Link, 6> links{{
      {1, east0, 0, {1, 0}},
      {2, west0, 1, {-1, 0}},
      {3, east1, 2, {1, 0}},
      {4, west1, 3, {-1, 0}},
      {5, east2, 4, {1, 0}},
      {6, west2, 5, {-1, 0}},
  }};
  for (int dst = 0; dst <= 6; ++dst) {
    cb.rememberNodeName(fpga::CB_NODE_DST, dst,
                        "DST_" + std::to_string(dst));
  }
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, pin, "PIN");
  for (const Link &link : links) {
    cb.rememberNodeName(fpga::CB_NODE_SRC, link.src,
                        "SRC_" + std::to_string(link.src));
    cb.dst_src[link.from_dst].nodes |= bit(link.src);
    rememberJumpTarget(cb, link.src, link.target_dst, link.delta);
    rememberConn(cb, fpga::CB_NODE_DST, link.from_dst, fpga::CB_NODE_SRC,
                 link.src);
  }
  cb.dst_local[0].nodes |= bit(pin);
  rememberConn(cb, fpga::CB_NODE_DST, 0, fpga::CB_NODE_LOCAL, pin);
  cb.rebuildOutgoingSrcs();
  return cb;
}

fpga::CBType makeTargetStepOutCrossbar() {
  fpga::CBType cb{};
  cb.name = "DOCK_STEP_OUT";
  cb.type_id = 0;
  constexpr int enter_dst = 0;
  constexpr int blocked_dst = 1;
  constexpr int pin = 20;
  int east = encodedJump(1, 0);
  int west = encodedJump(-1, 0);

  cb.rememberNodeName(fpga::CB_NODE_DST, enter_dst, "ENTER_DST");
  cb.rememberNodeName(fpga::CB_NODE_DST, blocked_dst, "BLOCKED_DST");
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, pin, "PIN0");
  cb.rememberNodeName(fpga::CB_NODE_SRC, east, "EAST");
  cb.rememberNodeName(fpga::CB_NODE_SRC, west, "WEST");

  cb.dst_src[blocked_dst].nodes |= bit(east);
  rememberJumpTarget(cb, east, blocked_dst, fpga::Coord{1, 0});
  rememberConn(cb, fpga::CB_NODE_DST, blocked_dst, fpga::CB_NODE_SRC, east);

  cb.dst_src[blocked_dst].nodes |= bit(west);
  rememberJumpTarget(cb, west, enter_dst, fpga::Coord{-1, 0});
  rememberConn(cb, fpga::CB_NODE_DST, blocked_dst, fpga::CB_NODE_SRC, west);

  cb.dst_local[enter_dst].nodes |= bit(pin);
  rememberConn(cb, fpga::CB_NODE_DST, enter_dst, fpga::CB_NODE_LOCAL, pin);
  cb.rebuildOutgoingSrcs();
  return cb;
}

fpga::CBType makeTwoJointTerminalCrossbar() {
  fpga::CBType cb{};
  cb.name = "TWO_JOINT_TERMINAL";
  cb.type_id = 0;
  constexpr int dst = 0;
  constexpr int first_joint = 11;
  constexpr int second_joint = 12;
  constexpr int pin = 20;

  cb.rememberNodeName(fpga::CB_NODE_DST, dst, "ENTRY");
  cb.rememberNodeName(fpga::CB_NODE_JOINT, first_joint, "FIRST_JOINT");
  cb.rememberNodeName(fpga::CB_NODE_JOINT, second_joint, "SECOND_JOINT");
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, pin, "PIN");
  cb.dst_joint[dst].nodes |= bit(first_joint);
  cb.joint_joint[first_joint].nodes |= bit(second_joint);
  cb.joint_local[second_joint].nodes |= bit(pin);
  rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_JOINT, first_joint);
  rememberConn(cb, fpga::CB_NODE_JOINT, first_joint, fpga::CB_NODE_JOINT,
               second_joint);
  rememberConn(cb, fpga::CB_NODE_JOINT, second_joint, fpga::CB_NODE_LOCAL, pin);
  cb.rebuildOutgoingSrcs();
  return cb;
}

// Define a physical JUMP from the forward Crossbar into the target type's DST namespace.
// Called by endpoint_backward_uses_resolved_target_dst_namespace().
fpga::CBType makeForwardNamespaceCrossbar() {
  fpga::CBType cb{};
  cb.name = "FORWARD_NS";
  cb.type_id = 0;
  constexpr int anchor_dst = 0;
  constexpr int target_dst = 7;
  int east = encodedJump(1, 0);

  cb.rememberNodeName(fpga::CB_NODE_DST, anchor_dst, "ANCHOR_DST");
  cb.rememberNodeName(fpga::CB_NODE_SRC, east, "EAST_SRC");
  cb.dst_src[anchor_dst].nodes |= bit(east);
  rememberJumpTarget(cb, east, target_dst, {1, 0}, 1);
  rememberConn(cb, fpga::CB_NODE_DST, anchor_dst, fpga::CB_NODE_SRC, east);
  cb.rebuildOutgoingSrcs();
  return cb;
}

fpga::CBType makeTargetNamespaceCrossbar() {
  fpga::CBType cb{};
  cb.name = "TARGET_NS";
  cb.type_id = 1;
  constexpr int target_dst = 7;
  constexpr int pin = 20;

  cb.rememberNodeName(fpga::CB_NODE_DST, target_dst, "TARGET_DST");
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, pin, "TARGET_PIN");
  cb.dst_local[target_dst].nodes |= bit(pin);
  rememberConn(cb, fpga::CB_NODE_DST, target_dst, fpga::CB_NODE_LOCAL, pin);
  cb.rebuildOutgoingSrcs();
  return cb;
}

fpga::CBType makeRandomBackwardCrossbar(int type_id, int dst,
                                        int first_target_dst,
                                        int second_target_dst) {
  fpga::CBType cb{};
  cb.name = "RANDOM_BACKWARD_" + std::to_string(type_id);
  cb.type_id = type_id;
  constexpr int pin = 20;
  std::vector<std::pair<int, fpga::Coord>> srcs{
      {encodedJump(0, -1), fpga::Coord{0, -1}},
      {encodedJump(1, 0), fpga::Coord{1, 0}},
      {encodedJump(0, 1), fpga::Coord{0, 1}},
      {encodedJump(-1, 0), fpga::Coord{-1, 0}},
  };

  cb.rememberNodeName(fpga::CB_NODE_DST, dst, "D" + std::to_string(type_id));
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, pin, "P" + std::to_string(type_id));
  for (const auto &[src, delta] : srcs) {
    cb.rememberNodeName(fpga::CB_NODE_SRC, src,
                        "S" + std::to_string(type_id) + "_" +
                            std::to_string(src));
    cb.dst_src[dst].nodes |= bit(src);
    rememberJumpTarget(cb, src, first_target_dst, delta, 0);
    rememberJumpTarget(cb, src, second_target_dst, delta, 1);
    rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_SRC, src);
  }
  cb.dst_local[dst].nodes |= bit(pin);
  rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_LOCAL, pin);
  cb.rebuildOutgoingSrcs();
  return cb;
}

std::vector<fpga::Tile *> resetTwoTypeGrid(int width, int height,
                                           fpga::CBType &forward_cb,
                                           fpga::CBType &target_cb,
                                           fpga::Coord target_coord) {
  fpga::Device &device = fpga::Device::current();
  device.tile_grid.clear();
  device.cb_types.clear();
  forward_cb.type_id = 0;
  target_cb.type_id = 1;
  device.cb_types.push_back(forward_cb);
  device.cb_types.push_back(target_cb);
  device.grid_spec.size = {width, height};
  device.size_width = width;
  device.size_height = height;
  device.tile_grid.resize(static_cast<size_t>(width * height));

  std::vector<fpga::Tile *> result;
  result.reserve(device.tile_grid.size());
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      fpga::Tile &tile = device.tile_grid[static_cast<size_t>(y * width + x)];
      tile.coord = {x, y};
      tile.cb_coord = tile.coord;
      tile.name = {x, y};
      tile.cb = {};
      tile.pin_state = {};
      tile.cb_type = (x == target_coord.x && y == target_coord.y)
                         ? &device.cb_types[1]
                         : &device.cb_types[0];
      tile.routedNets.clear();
      result.push_back(&tile);
    }
  }
  return result;
}

std::vector<fpga::Tile *> resetGrid(int width, int height, fpga::CBType &cb) {
  fpga::Device &device = fpga::Device::current();
  device.tile_grid.clear();
  device.cb_types.clear();
  cb.type_id = 0;
  device.cb_types.push_back(cb);
  device.grid_spec.size = {width, height};
  device.size_width = width;
  device.size_height = height;
  device.tile_grid.resize(static_cast<size_t>(width * height));

  std::vector<fpga::Tile *> result;
  result.reserve(device.tile_grid.size());
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      fpga::Tile &tile = device.tile_grid[static_cast<size_t>(y * width + x)];
      tile.coord = {x, y};
      tile.cb_coord = tile.coord;
      tile.name = {x, y};
      tile.cb = {};
      tile.pin_state = {};
      tile.cb_type = &cb;
      tile.routedNets.clear();
      result.push_back(&tile);
    }
  }
  return result;
}

std::vector<fpga::Tile *> resetRandomTwoTypeGrid(int width, int height,
                                                 fpga::CBType &first_cb,
                                                 fpga::CBType &second_cb,
                                                 std::mt19937 &rng) {
  fpga::Device &device = fpga::Device::current();
  device.tile_grid.clear();
  device.cb_types.clear();
  first_cb.type_id = 0;
  second_cb.type_id = 1;
  device.cb_types.push_back(first_cb);
  device.cb_types.push_back(second_cb);
  device.grid_spec.size = {width, height};
  device.size_width = width;
  device.size_height = height;
  device.tile_grid.resize(static_cast<size_t>(width * height));

  std::vector<fpga::Tile *> result;
  result.reserve(device.tile_grid.size());
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      fpga::Tile &tile = device.tile_grid[static_cast<size_t>(y * width + x)];
      tile.coord = {x, y};
      tile.cb_coord = tile.coord;
      tile.name = {x, y};
      tile.cb = {};
      tile.pin_state = {};
      tile.cb_type = &device.cb_types[rng() & 1u];
      tile.routedNets.clear();
      result.push_back(&tile);
    }
  }
  return result;
}

std::vector<fpga::Coord> makeCorridor(fpga::Coord source, fpga::Coord target,
                                      bool horizontal_first) {
  std::vector<fpga::Coord> path;
  fpga::Coord curr = source;
  path.push_back(curr);
  auto step_x = [&]() {
    while (curr.x != target.x) {
      curr.x += curr.x < target.x ? 1 : -1;
      path.push_back(curr);
    }
  };
  auto step_y = [&]() {
    while (curr.y != target.y) {
      curr.y += curr.y < target.y ? 1 : -1;
      path.push_back(curr);
    }
  };
  if (horizontal_first) {
    step_x();
    step_y();
  } else {
    step_y();
    step_x();
  }
  return path;
}

void occupyBlockedTile(fpga::Tile &tile) {
  tile.cb.dst_busy.nodes |= bit(0);
  tile.cb.src_busy.nodes |= bit(encodedJump(0, -1)) | bit(encodedJump(1, 0)) |
                      bit(encodedJump(0, 1)) | bit(encodedJump(-1, 0));
  tile.cb.local_busy.nodes |= bit(20);
}

void endpoint_finds_one_random_free_path(unsigned seed) {
  std::mt19937 rng(seed);
  fpga::CBType cb = makeDockingCrossbar();
  std::vector<fpga::Tile *> tiles = resetGrid(13, 13, cb);

  std::uniform_int_distribution<int> coord_dist(3, 9);
  fpga::Coord source{coord_dist(rng), coord_dist(rng)};
  fpga::Coord target;
  do {
    target = {coord_dist(rng), coord_dist(rng)};
  } while ((std::abs(target.x - source.x) + std::abs(target.y - source.y)) ==
               0 ||
           (std::abs(target.x - source.x) + std::abs(target.y - source.y)) > 5);

  std::vector<fpga::Coord> corridor =
      makeCorridor(source, target, (seed & 1u) != 0);
  std::set<std::pair<int, int>> free_tiles;
  for (fpga::Coord coord : corridor) {
    free_tiles.insert({coord.x, coord.y});
  }

  for (fpga::Tile *tile : tiles) {
    if (std::abs(tile->coord.x - target.x) <= 5 &&
        std::abs(tile->coord.y - target.y) <= 5 &&
        !free_tiles.contains({tile->coord.x, tile->coord.y})) {
      occupyBlockedTile(*tile);
    }
  }

  fpga::Tile *source_tile = fpga::Device::current().getTile(source.x, source.y);
  fpga::Tile *target_tile = fpga::Device::current().getTile(target.x, target.y);
  require(source_tile && target_tile, "source or target tile missing");
  // Reverse topology is independent of leases and may be reused by every
  // suffix targeting the same tile during a Moving placement attempt.
  pnr::BackwardResolveIndex backward_index =
      pnr::buildBackwardResolveIndex(fpga::Device::current(), target, 5);
  pnr::ReverseJoinResult result =
      pnr::visitLanding({*target_tile, bit(20)},
          pnr::LandingAnchor{*source_tile, 0, "D0"},
          {.max_depth = 5, .radius = 5, .index = &backward_index});
  require(
      result.success,
      "visitLanding (exact anchor) did not find the deliberately freed corridor for seed " +
          std::to_string(seed) + " source=(" + std::to_string(source.x) + "," +
          std::to_string(source.y) + ")" + " target=(" +
          std::to_string(target.x) + "," + std::to_string(target.y) + ")" +
          " fpop=" + std::to_string(result.forward_pop_count) +
          " fpush=" + std::to_string(result.forward_push_count) +
          " bpop=" + std::to_string(result.backward_pop_count) +
          " bpush=" + std::to_string(result.backward_push_count));
  require(result.fragments.size() >= 2,
          "visitLanding (exact anchor) returned an incomplete route suffix");
  require(result.fragments.back().type == fpga::Wire::WIRE_TILE_PIN,
          "visitLanding (exact anchor) did not finish at a tile pin");
  require(result.fragments.back().local == 20,
          "visitLanding (exact anchor) finished at the wrong local input");

  for (const fpga::Wire &fragment : result.fragments) {
    if (fragment.type != fpga::Wire::WIRE_CROSSBAR || fragment.jump < 0) {
      continue;
    }
    require(free_tiles.contains({fragment.from.x, fragment.from.y}),
            "visitLanding (exact anchor) used a blocked source-side tile");
    require(free_tiles.contains({fragment.to.x, fragment.to.y}),
            "visitLanding (exact anchor) used a blocked destination-side tile");
  }
}

void endpoint_extends_from_existing_anchor_dst() {
  fpga::CBType cb = makeDockingCrossbar();
  std::vector<fpga::Tile *> tiles = resetGrid(13, 13, cb);
  fpga::Coord source{4, 4};
  fpga::Coord target{8, 4};
  std::vector<fpga::Coord> corridor = makeCorridor(source, target, true);
  std::set<std::pair<int, int>> free_tiles;
  for (fpga::Coord coord : corridor) {
    free_tiles.insert({coord.x, coord.y});
  }

  for (fpga::Tile *tile : tiles) {
    if (std::abs(tile->coord.x - target.x) <= 5 &&
        std::abs(tile->coord.y - target.y) <= 5 &&
        !free_tiles.contains({tile->coord.x, tile->coord.y})) {
      occupyBlockedTile(*tile);
    }
  }

  fpga::Tile *source_tile = fpga::Device::current().getTile(source.x, source.y);
  fpga::Tile *target_tile = fpga::Device::current().getTile(target.x, target.y);
  require(source_tile && target_tile, "source or target tile missing");

  // A continued partial route already owns its anchor dst; search must only
  // allocate the new outgoing src from that anchor instead of rejecting it.
  source_tile->cb.dst_busy.nodes |= bit(0);
  pnr::ReverseJoinResult result =
      pnr::visitLanding({*target_tile, bit(20)},
          pnr::LandingAnchor{*source_tile, 0, "D0"},
          {.max_depth = 5, .radius = 5});
  require(result.success,
          "visitLanding (exact anchor) rejected an already-leased anchor dst");
  require(!result.fragments.empty(),
          "visitLanding (exact anchor) returned no continuation fragments");
  require(result.fragments.front().from.x == source.x &&
              result.fragments.front().from.y == source.y,
          "visitLanding (exact anchor) did not start from the leased anchor tile");
}

void endpoint_reaches_direct_target_with_other_numeric_exit() {
  fpga::CBType cb{};
  cb.name = "DIRECT_TARGET_ALTERNATIVES";
  cb.type_id = 0;
  constexpr int dst = 0;
  constexpr int pin = 20;
  int north = encodedJump(0, -1);
  int west = encodedJump(-1, 0);
  require(north < west, "direct-target fixture requires two ordered numeric exits");

  cb.rememberNodeName(fpga::CB_NODE_DST, dst, "ENTRY");
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, pin, "PIN");
  cb.rememberNodeName(fpga::CB_NODE_SRC, north, "NORTH");
  cb.rememberNodeName(fpga::CB_NODE_SRC, west, "WEST");
  cb.dst_src[dst].nodes |= bit(north) | bit(west);
  cb.dst_local[dst].nodes |= bit(pin);
  rememberJumpTarget(cb, north, dst, {0, -1});
  rememberJumpTarget(cb, west, dst, {-1, 0});
  rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_SRC, north);
  rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_SRC, west);
  rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_LOCAL, pin);
  cb.rebuildOutgoingSrcs();

  resetGrid(9, 9, cb);
  fpga::Tile *source = fpga::Device::current().getTile(5, 5);
  fpga::Tile *target = fpga::Device::current().getTile(4, 5);
  require(source && target, "priority search tiles are missing");

  pnr::ReverseJoinResult result =
      pnr::visitLanding({*target, bit(pin)},
          pnr::LandingAnchor{*source, dst, "ENTRY"},
          {.max_depth = 5, .radius = 5});
  require(result.success, "search did not reach the adjacent target");
  require(!result.fragments.empty() && result.fragments.front().jump == west,
          "search did not select the direct target connection");
}

// Join the leased DST anchor through its exact incoming anchor while screening seven disconnected entries.
// Called by the endpoint_search aggregate.
void endpoint_backward_meets_an_existing_anchor_dst() {
  fpga::CBType cb{};
  cb.name = "LEASED_ANCHOR";
  cb.type_id = 0;
  constexpr int dst = 0;
  constexpr int pin = 20;
  int east = encodedJump(1, 0);
  cb.rememberNodeName(fpga::CB_NODE_SRC, east, "EAST_SRC");
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, pin, "TARGET_PIN");
  cb.dst_src[dst].nodes |= bit(east);
  rememberJumpTarget(cb, east, dst, fpga::Coord{1, 0});
  for (int entry = 0; entry < 8; ++entry) {
    cb.rememberNodeName(fpga::CB_NODE_DST, entry,
                        "ENTRY_" + std::to_string(entry));
    cb.dst_local[entry].nodes |= bit(pin);
    rememberConn(cb, fpga::CB_NODE_DST, entry, fpga::CB_NODE_LOCAL, pin);
  }
  rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_SRC, east);
  cb.rebuildOutgoingSrcs();
  fpga::Coord source{5, 6};
  fpga::Coord target{6, 6};
  resetGrid(13, 13, cb);

  fpga::Tile *source_tile = fpga::Device::current().getTile(source.x, source.y);
  fpga::Tile *target_tile = fpga::Device::current().getTile(target.x, target.y);
  require(source_tile && target_tile,
          "leased-anchor search source or target tile missing");
  require(pnr::localSearchEntries(*target_tile->cb_type, pin).size() == 8,
          "leased-anchor fixture did not create eight Landing entries");

  // Reproduce a continued route: its final destination node is already
  // leased by the same route before backward landing starts.
  source_tile->cb.dst_busy.nodes |= bit(dst);
  pnr::ReverseJoinResult result = pnr::visitLanding({*target_tile, bit(pin)},
      pnr::LandingAnchor{*source_tile, dst, "ANCHOR_DST"},
      {.max_depth = 5, .radius = 5, .trace_backward_attempts = true});

  require(
      result.success,
      "backward search could not reach the already-leased route anchor"
      " bpop=" + std::to_string(result.backward_pop_count) +
          " bpush=" + std::to_string(result.backward_push_count) +
          " busy=" + std::to_string(result.backward_busy_reject_count) +
          " missing=" + std::to_string(result.backward_missing_prev_dst_count) +
          " reaches=" + std::to_string(result.backward_mapping_reaches_count));
  require(result.backward_pop_count == 1,
          "leased-anchor search expanded a destination with no incoming JUMP from the anchor");
  require(result.backward_push_count == 0,
          "direct backward search queued an alternative after meeting the "
          "route anchor");
  require(result.forward_push_count == 0,
          "search bypassed the leased-anchor regression through forward "
          "expansion");
  require(result.fragments.size() == 3 && result.fragments.front().from == source &&
              result.fragments.front().to == target && result.fragments.front().jump == east &&
              fpga::routeAnchorDst(result.fragments.front()) == dst &&
              result.fragments.back().type == fpga::Wire::WIRE_TILE_PIN && result.fragments.back().local == pin,
          "leased-anchor backward search returned the wrong JUMP or mapped input LOCAL");

  bool traced_meeting_path = false;
  for (const pnr::BackwardJoinAttempt &attempt : result.backward_attempts) {
    require(attempt.target_dst == dst, "backward trace examined the wrong anchor DST");
    if (attempt.result == "meet" && attempt.target_dst == dst &&
        attempt.fragments.size() == 3) {
      traced_meeting_path = true;
    }
  }
  require(
      traced_meeting_path,
      "backward search trace omitted the path meeting the existing anchor");
  require(source_tile->cb.dst_busy.nodes == bit(dst) && source_tile->cb.src_busy.nodes == NodeMask{} &&
              target_tile->cb.dst_busy.nodes == NodeMask{} && !target_tile->isPinNodeLeased(pin),
          "leased-anchor search changed the live leases");
}

// Verify a reachable later terminal when an earlier terminal has 32 unusable predecessors.
// Called by the endpoint_search aggregate.
void endpoint_late_terminal_entry_meets_anchor_after_width_limit() {
  fpga::CBType forward_cb{};
  forward_cb.name = "WIDTH_FORWARD";
  forward_cb.type_id = 0;
  fpga::CBType target_cb{};
  target_cb.name = "WIDTH_TARGET";
  target_cb.type_id = 1;
  constexpr int anchor_dst = 0;
  constexpr int pin = 200;
  constexpr int decoy_entry = 0;
  constexpr int useful_entry = 1;
  constexpr int decoy_count = 32;
  constexpr int middle_dst = 80;
  constexpr int middle_src = 300;
  constexpr int anchor_src = 301;

  forward_cb.rememberNodeName(fpga::CB_NODE_DST, anchor_dst, "ANCHOR");
  forward_cb.rememberNodeName(fpga::CB_NODE_DST, middle_dst, "MIDDLE");
  forward_cb.rememberNodeName(fpga::CB_NODE_SRC, anchor_src, "ANCHOR_SRC");
  forward_cb.rememberNodeName(fpga::CB_NODE_SRC, middle_src, "MIDDLE_SRC");
  forward_cb.dst_src[anchor_dst].nodes |= bit(anchor_src);
  forward_cb.dst_src[middle_dst].nodes |= bit(middle_src);
  rememberConn(forward_cb, fpga::CB_NODE_DST, anchor_dst, fpga::CB_NODE_SRC,
               anchor_src);
  rememberConn(forward_cb, fpga::CB_NODE_DST, middle_dst, fpga::CB_NODE_SRC,
               middle_src);
  target_cb.rememberNodeName(fpga::CB_NODE_LOCAL, pin, "PIN");
  for (int entry : {decoy_entry, useful_entry}) {
    target_cb.rememberNodeName(fpga::CB_NODE_DST, entry,
                               "ENTRY_" + std::to_string(entry));
    target_cb.dst_local[entry].nodes |= bit(pin);
    rememberConn(target_cb, fpga::CB_NODE_DST, entry, fpga::CB_NODE_LOCAL, pin);
  }
  for (int index = 0; index < decoy_count; ++index) {
    int decoy_dst = 100 + index;
    int decoy_src = 400 + index;
    forward_cb.rememberNodeName(fpga::CB_NODE_DST, decoy_dst,
                                "DECOY_DST_" + std::to_string(index));
    forward_cb.rememberNodeName(fpga::CB_NODE_SRC, decoy_src,
                                "DECOY_SRC_" + std::to_string(index));
    forward_cb.dst_src[decoy_dst].nodes |= bit(decoy_src);
    rememberConn(forward_cb, fpga::CB_NODE_DST, decoy_dst, fpga::CB_NODE_SRC,
                 decoy_src);
  }
  forward_cb.rebuildOutgoingSrcs();
  target_cb.rebuildOutgoingSrcs();

  fpga::Coord source{4, 6};
  fpga::Coord middle{5, 6};
  fpga::Coord target{6, 6};
  resetTwoTypeGrid(13, 13, forward_cb, target_cb, target);
  fpga::Tile *source_tile = fpga::Device::current().getTile(source.x, source.y);
  fpga::Tile *middle_tile = fpga::Device::current().getTile(middle.x, middle.y);
  fpga::Tile *target_tile = fpga::Device::current().getTile(target.x, target.y);
  require(source_tile && middle_tile && target_tile,
          "width-starvation search tiles are missing");

  pnr::BackwardResolveIndex backward_index;
  backward_index.center = target;
  backward_index.radius = 5;
  std::vector<fpga::Tile *> decoy_tiles;
  for (fpga::Tile &tile : fpga::Device::current().tile_grid) {
    if (&tile != source_tile && &tile != middle_tile && &tile != target_tile) {
      decoy_tiles.push_back(&tile);
    }
  }
  require(decoy_tiles.size() >= decoy_count,
          "width-starvation grid has too few decoy tiles");
  for (int index = 0; index < decoy_count; ++index) {
    backward_index.sources[{target.x, target.y, decoy_entry}].push_back(
        {decoy_tiles[index], 400 + index, 400 + index});
  }
  backward_index.sources[{target.x, target.y, useful_entry}].push_back(
      {middle_tile, middle_src, middle_src});
  backward_index.sources[{middle.x, middle.y, middle_dst}].push_back(
      {source_tile, anchor_src, anchor_src});

  // The first terminal entry has over 32 unusable branches. The second
  // entry is the only valid path and needs two physical hops.
  source_tile->cb.dst_busy.nodes |= bit(anchor_dst);
  pnr::ReverseJoinResult result =
      pnr::visitLanding({*target_tile, bit(pin)},
          pnr::LandingAnchor{*source_tile, anchor_dst, "ANCHOR"},
          {.max_depth = 5, .radius = 5, .index = &backward_index});
  require(result.success,
          "a late terminal entry was starved by earlier backward candidates"
          " fpush=" +
              std::to_string(result.forward_push_count) +
              " bpush=" + std::to_string(result.backward_push_count));
  require(pnr::localSearchEntries(*target_tile->cb_type, pin).size() == 2,
          "width-starvation fixture did not create both terminal entries");
  require(
      result.fragments.size() == 4,
      "late-entry search did not return two jumps plus terminal fragments");
  require(result.fragments.front().jump == anchor_src &&
              result.fragments[1].jump == middle_src &&
              result.fragments[1].dst == useful_entry,
          "late-entry search did not use the useful seed's two-hop path");
}

// Verify a reachable predecessor after six dead choices and twelve disconnected terminal entries.
// Called by the endpoint_search aggregate.
void endpoint_reuses_beam_slots_from_dead_terminal_seeds() {
  fpga::CBType route_cb{};
  route_cb.name = "BEAM_ROUTE";
  route_cb.type_id = 0;
  fpga::CBType target_cb{};
  target_cb.name = "BEAM_TARGET";
  target_cb.type_id = 1;
  constexpr int anchor_dst = 0;
  constexpr int anchor_src = 301;
  constexpr int middle_src = 300;
  constexpr int first_predecessor = 100;
  constexpr int useful_predecessor = 106;
  constexpr int terminal_count = 13;
  constexpr int pin = 200;

  route_cb.rememberNodeName(fpga::CB_NODE_DST, anchor_dst, "ANCHOR");
  route_cb.rememberNodeName(fpga::CB_NODE_SRC, anchor_src, "ANCHOR_SRC");
  route_cb.rememberNodeName(fpga::CB_NODE_SRC, middle_src, "MIDDLE_SRC");
  route_cb.dst_src[anchor_dst].nodes |= bit(anchor_src);
  rememberConn(route_cb, fpga::CB_NODE_DST, anchor_dst, fpga::CB_NODE_SRC,
               anchor_src);
  for (int index = 0; index < 7; ++index) {
    int predecessor = first_predecessor + index;
    route_cb.rememberNodeName(fpga::CB_NODE_DST, predecessor,
                              "PREDECESSOR_" + std::to_string(index));
    route_cb.dst_src[predecessor].nodes |= bit(middle_src);
    rememberConn(route_cb, fpga::CB_NODE_DST, predecessor, fpga::CB_NODE_SRC,
                 middle_src);
  }
  route_cb.rebuildOutgoingSrcs();

  target_cb.rememberNodeName(fpga::CB_NODE_LOCAL, pin, "PIN");
  for (int entry = 0; entry < terminal_count; ++entry) {
    target_cb.rememberNodeName(fpga::CB_NODE_DST, entry,
                               "TERMINAL_" + std::to_string(entry));
    target_cb.dst_local[entry].nodes |= bit(pin);
    rememberConn(target_cb, fpga::CB_NODE_DST, entry, fpga::CB_NODE_LOCAL, pin);
  }
  target_cb.rebuildOutgoingSrcs();

  fpga::Coord source{4, 6};
  fpga::Coord middle{5, 6};
  fpga::Coord target{6, 6};
  resetTwoTypeGrid(13, 13, route_cb, target_cb, target);
  fpga::Tile *source_tile = fpga::Device::current().getTile(source.x, source.y);
  fpga::Tile *middle_tile = fpga::Device::current().getTile(middle.x, middle.y);
  fpga::Tile *target_tile = fpga::Device::current().getTile(target.x, target.y);
  require(source_tile && middle_tile && target_tile,
          "dead-seed beam regression tiles are missing");

  pnr::BackwardResolveIndex backward_index;
  backward_index.center = target;
  backward_index.radius = 5;
  backward_index.sources[{target.x, target.y, 0}].push_back(
      {middle_tile, middle_src, middle_src});
  backward_index.sources[{middle.x, middle.y, useful_predecessor}].push_back(
      {source_tile, anchor_src, anchor_src});

  // Thirteen free terminal seeds previously divided the 32-node beam into
  // three slots each. Only seed zero has incoming arcs, and its valid seventh
  // predecessor was discarded after three dead predecessors consumed its
  // rigid quota. Dead seeds must release their reserved beam capacity.
  source_tile->cb.dst_busy.nodes |= bit(anchor_dst);
  pnr::ReverseJoinResult result = pnr::visitLanding({*target_tile, bit(pin)},
      pnr::LandingAnchor{*source_tile, anchor_dst, "ANCHOR"},
      {.max_depth = 5, .radius = 5, .index = &backward_index});
  require(result.success,
          "dead terminal seeds stranded usable backward beam capacity");
  require(pnr::localSearchEntries(*target_tile->cb_type, pin).size() == terminal_count,
          "dead-seed fixture did not create every terminal entry");
  require(result.fragments.size() == 4,
          "dead-seed beam recovery returned an unexpected route length");
  require(result.fragments.front().jump == anchor_src &&
              result.fragments[1].local == useful_predecessor &&
              result.fragments[1].jump == middle_src,
          "dead-seed beam recovery did not use the seventh predecessor");
}

// Check that bounded reverse Landing obeys DST marks along its route.
// Used by the RouteEndpoints aggregate and bounded deadend regression.
// Check shared hop depth and direction-specific deadends during reverse Landing.
// Called by endpoint_search for the aggregate and bounded_deadend entry points.
void endpoint_square_landing_reuses_src_deadends() {
  fpga::CBType cb = makeDockingCrossbar();
  resetGrid(13, 13, cb);
  fpga::Coord source{4, 4};
  fpga::Coord target{8, 4};

  for (fpga::Tile &tile : fpga::Device::current().tile_grid)
    tile.cb.src_deadend.nodes = tile.cb_type->dst_src[0].nodes;

  fpga::Tile *source_tile = fpga::Device::current().getTile(source.x, source.y);
  fpga::Tile *target_tile = fpga::Device::current().getTile(target.x, target.y);
  require(source_tile && target_tile,
          "deadend search source or target tile missing");

  for (int attempt = 0; attempt < 2; ++attempt) {
    pnr::ReverseJoinResult bounded =
        pnr::visitLanding({*target_tile, bit(20)},
            pnr::LandingAnchor{*source_tile, 0, "D0"},
            {.max_depth = 5, .radius = 5});
    require(bounded.success && bounded.backward_push_count > 0 &&
                bounded.fragments.back().type == fpga::Wire::WIRE_TILE_PIN &&
                source_tile->cb.src_deadend.nodes != NodeMask{} &&
                source_tile->cb.src_busy.nodes == NodeMask{} &&
                target_tile->cb.local_busy.nodes == NodeMask{},
            "square Landing failed to reuse a marked free SRC or changed live leases");
  }
  const auto io = pnr::visitLanding({*target_tile, bit(20)},
      pnr::LandingAnchor{*source_tile, 0, "D0"});
  require(io.success && io.forward_push_count == 0 &&
              io.backward_push_count > 0,
          "I/O RouteEndpoints must filter marked forward exits and use reverse DST search");
  for (fpga::Tile &tile : fpga::Device::current().tile_grid)
    tile.cb.src_deadend.nodes = {};
  pnr::ReverseJoinResult result =
      pnr::visitLanding({*target_tile, bit(20)},
          pnr::LandingAnchor{*source_tile, 0, "D0"},
          {.max_depth = 5, .radius = 5});
  require(result.success, "unmarked free RouteEndpoints control did not route");
  require(result.fragments.back().type == fpga::Wire::WIRE_TILE_PIN,
          "unmarked RouteEndpoints control did not finish at a tile pin");

  fpga::CBType linear = makeLinearDockingCrossbar();
  const auto corridor = resetGrid(5, 1, linear);
  const int east = encodedJump(1, 0);
  corridor.front()->cb.dst_busy.nodes.setBit(0);
  corridor[1]->cb.src_deadend.nodes.setBit(east);
  const auto too_shallow = pnr::visitLanding({*corridor.back(), bit(20)},
      pnr::LandingAnchor{*corridor.front(), 0, "ENTRY"},
      {.max_depth = 2, .radius = 5});
  require(!too_shallow.success, "Landing exceeded its two-JUMP limit on a four-JUMP corridor");
  constexpr int corridor_depth = 4;
  const auto reverse = pnr::visitLanding({*corridor.back(), bit(20)},
      pnr::LandingAnchor{*corridor.front(), 0, "ENTRY"},
      {.max_depth = corridor_depth, .radius = 5});
  require(reverse.success && reverse.backward_push_count >= 3 &&
              reverse.forward_push_count == 0 &&
              corridor[1]->cb.src_deadend.nodes.testBit(east),
          "reverse Landing rejected a free SRC carrying a forward deadend mark");

  corridor[2]->cb.dst_deadend.nodes.setBit(0);
  const auto blocked = pnr::visitLanding({*corridor.back(), bit(20)},
      pnr::LandingAnchor{*corridor.front(), 0, "ENTRY"},
      {.max_depth = corridor_depth, .radius = 5});
  require(!blocked.success && corridor[2]->cb.dst_deadend.nodes.testBit(0),
          "reverse Landing ignored or changed the marked transit DST");
}

void endpoint_steps_out_from_non_enterable_target_dst() {
  fpga::CBType cb = makeTargetStepOutCrossbar();
  resetGrid(13, 13, cb);
  fpga::Coord target{6, 6};
  fpga::Tile *target_tile = fpga::Device::current().getTile(target.x, target.y);
  require(target_tile, "target tile missing");

  // The forward route has already reached the destination tile, but on a dst
  // rail that cannot reach the required local pin. RouteEndpoints must step out.
  target_tile->cb.dst_busy.nodes |= bit(1);
  pnr::ReverseJoinResult result = pnr::visitLanding({*target_tile, bit(20)},
      pnr::LandingAnchor{*target_tile, 1, "BLOCKED_DST"},
      {.max_depth = 5, .radius = 5});
  require(result.success,
          "visitLanding (exact anchor) could not step out from a non-enterable target dst");
  require(result.fragments.size() >= 4,
          "visitLanding (exact anchor) returned too few fragments for step-out search");
  require(result.fragments.front().type == fpga::Wire::WIRE_CROSSBAR,
          "step-out search did not start with a crossbar step");
  require(result.fragments.front().from.x == target.x &&
              result.fragments.front().from.y == target.y,
          "step-out search did not start on the target tile");
  require(result.fragments.front().to.x != target.x ||
              result.fragments.front().to.y != target.y,
          "step-out search did not leave the target tile before entering");
  require(result.fragments.back().type == fpga::Wire::WIRE_TILE_PIN,
          "step-out search did not finish at a tile pin");
  require(result.fragments.back().local == 20,
          "step-out search finished at the wrong local input");
}


// Exercise I/O Landing at eight and nine Tiles from the sink.
// Called by the RouteEndpoints aggregate regression.

// Verify reverse Landing joins two Crossbar types with different DST numbers.
// Called by the endpoint_search aggregate.
void endpoint_backward_uses_resolved_target_dst_namespace() {
  fpga::CBType forward_cb = makeForwardNamespaceCrossbar();
  fpga::CBType target_cb = makeTargetNamespaceCrossbar();
  fpga::Coord source{5, 6};
  fpga::Coord target{6, 6};
  resetTwoTypeGrid(13, 13, forward_cb, target_cb, target);

  fpga::Tile *source_tile = fpga::Device::current().getTile(source.x, source.y);
  fpga::Tile *target_tile = fpga::Device::current().getTile(target.x, target.y);
  require(source_tile && target_tile,
          "namespace search source or target tile missing");
  const auto targets = fpga::Device::current().resolveJumpTargets(*source_tile, encodedJump(1, 0));
  require(targets.size() == 1 && targets.front().tile == target_tile && targets.front().dst_node == 7,
          "namespace fixture did not resolve the physical JUMP to target DST7");

  // Check: the previous tile has only local dst 0 for the outgoing source,
  // while the resolved destination tile uses dst 7 for the target pin.
  require((source_tile->cb_type->dsts_reaching_src[encodedJump(1, 0)].nodes &
           bit(0)) != NodeMask{},
          "namespace search setup lost previous-tile dst 0");
  require(
      (source_tile->cb_type->dsts_reaching_src[encodedJump(1, 0)].nodes &
       bit(7)) == NodeMask{},
      "namespace search setup accidentally made previous-tile dst 7 valid");

  pnr::ReverseJoinResult result = pnr::visitLanding({*target_tile, bit(20)},
      pnr::LandingAnchor{*source_tile, 0, "ANCHOR_DST"},
      {.max_depth = 5, .radius = 5});
  require(result.success, "visitLanding (exact anchor) failed when previous dst and target "
                          "dst used different numeric namespaces");
  require(result.backward_push_count == 0,
          "namespace search queued a node after target dst 7 met previous "
          "dst 0 directly");
  require(result.fragments.size() == 3,
          "namespace search returned an unexpected route length");
  require(result.fragments.front().from.x == source.x &&
              result.fragments.front().to.x == target.x,
          "namespace search did not use the direct resolved jump");
  require(result.fragments.front().local == 0 &&
              result.fragments.front().jump == encodedJump(1, 0),
          "namespace search used the wrong previous-tile dst/src");
  require(result.fragments[1].local == 7 && result.fragments.back().local == 20,
          "namespace search did not enter the resolved target dst/local");
}

void endpoint_reports_only_the_reachable_blocked_terminal() {
  fpga::CBType forward_cb = makeForwardNamespaceCrossbar();
  fpga::CBType target_cb = makeTargetNamespaceCrossbar();
  constexpr int reachable_dst = 7;
  constexpr int unreachable_dst = 9;
  constexpr int pin = 20;
  target_cb.rememberNodeName(fpga::CB_NODE_DST, unreachable_dst,
                             "UNREACHABLE_DST");
  target_cb.dst_local[unreachable_dst].nodes |= bit(pin);
  rememberConn(target_cb, fpga::CB_NODE_DST, unreachable_dst,
               fpga::CB_NODE_LOCAL, pin);
  target_cb.rebuildOutgoingSrcs();

  fpga::Coord source{5, 6};
  fpga::Coord target{6, 6};
  resetTwoTypeGrid(13, 13, forward_cb, target_cb, target);
  fpga::Tile *source_tile = fpga::Device::current().getTile(source.x, source.y);
  fpga::Tile *target_tile = fpga::Device::current().getTile(target.x, target.y);
  require(source_tile && target_tile, "blocked-terminal test tiles missing");

  // Both terminal rails are occupied, but dst_by_src physically reaches only
  // dst 7. RouteEndpoints must report dst 7 rather than an arbitrary busy entry.
  target_tile->cb.dst_busy.nodes |= bit(reachable_dst) | bit(unreachable_dst);
  pnr::ReverseJoinResult result = pnr::visitLanding({*target_tile, bit(pin)},
      pnr::LandingAnchor{*source_tile, 0, "ANCHOR_DST"},
      {.max_depth = 5, .radius = 5});
  require(!result.success,
          "blocked-terminal search unexpectedly leased an occupied entry");
  require(result.blocked_terminal_reachable,
          "search did not report the occupied entry reached by its forward "
          "search");
  require(
      result.blocked_dst == reachable_dst,
      "search reported an occupied entry that the forward route cannot reach");
  require(result.blocked_pin == pin, "search reported the wrong terminal pin");
  require(result.blocked_terminal_fragments.size() >= 3 &&
              result.blocked_terminal_fragments.front().from == source &&
              result.blocked_terminal_fragments.back().to == target &&
              result.blocked_terminal_fragments.back().type == fpga::Wire::WIRE_TILE_PIN &&
              result.blocked_terminal_fragments.back().local == pin,
          "blocked-terminal report lost the complete path needed for safe replacement validation");
  require(target_tile->cb.dst_busy.nodes.testBit(reachable_dst) &&
              target_tile->cb.dst_busy.nodes.testBit(unreachable_dst) &&
              !target_tile->isPinNodeLeased(pin),
          "materializing a blocked terminal path changed live leases");
}

void endpoint_builds_random_multi_hop_backward_routes(unsigned seed) {
  std::mt19937 rng(seed);
  constexpr int first_dst = 3;
  constexpr int second_dst = 41;
  fpga::CBType first_cb =
      makeRandomBackwardCrossbar(0, first_dst, first_dst, second_dst);
  fpga::CBType second_cb =
      makeRandomBackwardCrossbar(1, second_dst, first_dst, second_dst);
  std::vector<fpga::Tile *> tiles =
      resetRandomTwoTypeGrid(13, 13, first_cb, second_cb, rng);

  std::uniform_int_distribution<int> coord_dist(3, 9);
  fpga::Coord source{coord_dist(rng), coord_dist(rng)};
  fpga::Coord target;
  do {
    target = {coord_dist(rng), coord_dist(rng)};
  } while (std::abs(target.x - source.x) + std::abs(target.y - source.y) < 4 ||
           std::abs(target.x - source.x) + std::abs(target.y - source.y) > 5);

  std::vector<fpga::Coord> corridor =
      makeCorridor(source, target, (seed & 1u) != 0);
  std::set<std::pair<int, int>> free_tiles;
  for (size_t i = 0; i < corridor.size(); ++i) {
    fpga::Coord coord = corridor[i];
    free_tiles.insert({coord.x, coord.y});
    fpga::Tile *tile = fpga::Device::current().getTile(coord.x, coord.y);
    require(tile, "random backward corridor tile missing");
    tile->cb_type = &fpga::Device::current().cb_types[(i + seed) & 1u];
  }
  for (fpga::Tile *tile : tiles) {
    if (!free_tiles.contains({tile->coord.x, tile->coord.y})) {
      occupyBlockedTile(*tile);
    }
  }

  fpga::Tile *source_tile = fpga::Device::current().getTile(source.x, source.y);
  fpga::Tile *target_tile = fpga::Device::current().getTile(target.x, target.y);
  require(source_tile && target_tile,
          "random backward source or target tile missing");
  int source_dst = source_tile->cb_type->type_id == 0 ? first_dst : second_dst;

  pnr::ReverseJoinResult result = pnr::visitLanding({*target_tile, bit(20)},
      pnr::LandingAnchor{*source_tile, source_dst},
      {.max_depth = 5, .radius = 5});
  require(result.success,
          "random multi-hop backward search failed for seed " +
              std::to_string(seed) +
              " bpop=" + std::to_string(result.backward_pop_count) +
              " bpush=" + std::to_string(result.backward_push_count));
  require(
      result.backward_push_count >= 2,
      "random search did not exercise multi-hop backward expansion for seed " +
          std::to_string(seed));
  require(result.fragments.back().type == fpga::Wire::WIRE_TILE_PIN &&
              result.fragments.back().local == 20,
          "random backward search did not finish at the requested pin");

  int cross_type_edges = 0;
  for (const fpga::Wire &fragment : result.fragments) {
    if (fragment.type != fpga::Wire::WIRE_CROSSBAR || fragment.jump < 0) {
      continue;
    }
    fpga::Tile *from_tile =
        fpga::Device::current().getTile(fragment.from.x, fragment.from.y);
    fpga::Tile *to_tile =
        fpga::Device::current().getTile(fragment.to.x, fragment.to.y);
    require(from_tile && to_tile && from_tile->cb_type && to_tile->cb_type,
            "random backward route references a missing tile");
    require((from_tile->cb_type->dsts_reaching_src[fragment.jump].nodes &
             bit(fragment.local)) != NodeMask{},
            "random backward route used a source unreachable from its previous "
            "dst");
    std::vector<fpga::TileJumpTarget> targets =
        fpga::Device::current().resolveJumpTargets(*from_tile, fragment.jump);
    bool resolved = std::any_of(targets.begin(), targets.end(),
                                [&](const fpga::TileJumpTarget &candidate) {
                                  return candidate.tile == to_tile &&
                                         candidate.dst_node == fragment.dst;
                                });
    require(resolved, "random backward route edge is absent from dst_by_src");
    if (from_tile->cb_type != to_tile->cb_type) {
      ++cross_type_edges;
    }
  }
  require(cross_type_edges >= 2, "random backward route did not cross enough "
                                 "distinct destination namespaces");
}

// Check backward cycle rejections and a single reverse-index build on exhaustion.
// Called by the RouteEndpoints regression executable's main().
// The index-scan bound sums the independently sized SRC mapping tables of all Tiles.
void endpoint_exhausts_backward_positions_without_negative_cache() {
  fpga::CBType cb = makeDockingCrossbar();
  resetGrid(9, 9, cb);
  constexpr int radius = 3;
  constexpr int max_depth = 3;
  fpga::Coord source{1, 1};
  fpga::Coord target{4, 4};
  fpga::Tile *source_tile = fpga::Device::current().getTile(source.x, source.y);
  fpga::Tile *target_tile = fpga::Device::current().getTile(target.x, target.y);
  require(source_tile && target_tile,
          "memoized search source or target tile missing");

  // Leave the west exit free outside the sink's search window. The anchor
  // can depart, but the backward search exhausts the in-window cyclic grid.
  source_tile->cb.src_busy.nodes = source_tile->cb_type->dst_src[0].nodes &
                                  ~bit(encodedJump(-1, 0));
  pnr::ReverseJoinResult result = pnr::visitLanding({*target_tile, bit(20)},
      pnr::LandingAnchor{*source_tile, 0, "D0"},
      {.max_depth = max_depth, .radius = radius});
  require(!result.success,
          "memoized search unexpectedly reached the anchor in the search window");
  require(result.backward_pop_count > 4,
          "memoized search test did not expand enough backward positions");
  require(result.backward_deadend_count == 0 &&
              result.backward_deadend_reject_count == 0 &&
              result.backward_seen_reject_count > 0,
          "search retained a duplicate negative cache instead of only cycle checks");
  // Traced search materializes rejected edges for diagnostics. The numeric
  // fast path must preserve its search and rejection accounting exactly.
  auto traced = pnr::visitLanding({*target_tile, bit(20)},
      pnr::LandingAnchor{*source_tile, 0, "D0"},
      {.max_depth = max_depth, .radius = radius, .trace_backward_attempts = true});
  require(traced.success == result.success &&
              traced.backward_pop_count == result.backward_pop_count &&
              traced.backward_push_count == result.backward_push_count &&
              traced.backward_busy_reject_count == result.backward_busy_reject_count &&
              traced.backward_deadend_reject_count == result.backward_deadend_reject_count &&
              traced.backward_seen_reject_count == result.backward_seen_reject_count,
          "numeric early rejection changed the fully materialized search");

  // Standalone landing indexes the complete topology once, so incoming
  // long wires are present even when their source is outside the window.
  int one_device_scan_limit = 0;
  for (int y = 0; y < fpga::Device::current().size_height; ++y) {
    for (int x = 0; x < fpga::Device::current().size_width; ++x) {
      fpga::Tile *tile = fpga::Device::current().getTile(x, y);
      if (tile && tile->cb_type) {
        one_device_scan_limit +=
            static_cast<int>(tile->cb_type->dst_by_src.values.size());
      }
    }
  }
  require(result.backward_mapping_scan_count <= one_device_scan_limit,
          "search rescanned the reverse jump database after its temporary "
          "index was built");
}

void endpoint_reports_busy_bridge_at_committed_forward_anchor() {
  fpga::CBType cb = makeLinearDockingCrossbar();
  resetGrid(2, 1, cb);
  fpga::Tile *source = fpga::Device::current().getTile(0, 0);
  fpga::Tile *target = fpga::Device::current().getTile(1, 0);
  require(source && target, "anchor-blocked search grid is incomplete");
  int east = encodedJump(1, 0);

  // A continued route already owns the anchor destination, while another
  // transit route owns its only exit. RouteEndpoints must still resolve that exit's
  // numeric anchor and expose it as the exact separator to the free target.
  source->cb.dst_busy.nodes |= bit(0);
  source->cb.src_busy.nodes |= bit(east);
  pnr::ReverseJoinResult result =
      pnr::visitLanding({*target, bit(20)},
          pnr::LandingAnchor{*source, 0, "ENTRY"},
          {.max_depth = 5, .radius = 5, .allow_takeoff_preemption = true});
  require(!result.success,
          "search crossed an occupied source at its committed anchor");
  auto blocker = std::find_if(
      result.blocked_bridges.begin(), result.blocked_bridges.end(),
      [&](const pnr::BlockedTakeoff &candidate) {
        return candidate.valid && candidate.tile.x == 0 &&
               candidate.tile.y == 0 && candidate.dst == 0 &&
               candidate.src == east && candidate.anchor_tile.x == 1 &&
               candidate.anchor_tile.y == 0 && candidate.anchor_dst == 0;
      });
  require(blocker != result.blocked_bridges.end(),
          "search discarded the occupied bridge at its forward anchor");
  require(blocker->src_busy && !blocker->dst_busy && !blocker->joint_busy &&
              !blocker->joint2_busy,
          "anchor bridge blocker did not identify the occupied source bit");
  require(blocker->forward_prefix.empty() &&
              blocker->backward_suffix.size() >= 3,
          "anchor bridge blocker did not preserve the complete target suffix");
  pnr::ReverseJoinResult materialized;
  require(pnr::materializeBlockedTakeoff(*blocker, materialized) &&
              materialized.fragments.size() == blocker->backward_suffix.size() &&
              materialized.fragments.front().from.x == source->coord.x &&
              materialized.fragments.front().jump == east &&
              materialized.fragments.back().to.x == target->coord.x,
          "anchor bridge could not reuse its proven target suffix");
}

// Check that one reverse traversal finds an occupied Takeoff behind many decoys.
// Used by the RouteEndpoints aggregate regression.
// Verify a late occupied SRC yields a complete reverse Landing proof with leases intact.
// Called by the endpoint_search aggregate.
void endpoint_finds_blocked_bridge_after_full_backward_beam() {
  fpga::CBType cb = makeLinearDockingCrossbar();
  resetGrid(13, 13, cb);
  fpga::Coord source_coord{4, 6};
  fpga::Coord middle_coord{5, 6};
  fpga::Coord target_coord{6, 6};
  fpga::Tile *source = fpga::Device::current().getTile(source_coord.x,
                                                       source_coord.y);
  fpga::Tile *middle = fpga::Device::current().getTile(middle_coord.x,
                                                       middle_coord.y);
  fpga::Tile *target = fpga::Device::current().getTile(target_coord.x,
                                                       target_coord.y);
  require(source && middle && target,
          "late blocked-bridge search grid is incomplete");
  int east = encodedJump(1, 0);

  pnr::BackwardResolveIndex backward_index;
  backward_index.center = target_coord;
  backward_index.radius = 5;
  std::vector<fpga::Tile *> decoys;
  for (fpga::Tile &tile : fpga::Device::current().tile_grid) {
    if (&tile != source && &tile != middle && &tile != target) {
      decoys.push_back(&tile);
    }
  }
  require(decoys.size() >= 33,
          "late blocked-bridge test has too few decoy source tiles");
  for (int index = 0; index < 33; ++index) {
    backward_index.sources[{target_coord.x, target_coord.y, 0}].push_back(
        {decoys[index], east, east});
  }
  // Put the useful incoming source after the complete 32-entry search beam.
  backward_index.sources[{target_coord.x, target_coord.y, 0}].push_back(
      {middle, east, east});
  backward_index.sources[{middle_coord.x, middle_coord.y, 0}].push_back(
      {source, east, east});

  // The forward anchor's only edge is occupied. Backward search must inspect
  // all numeric incoming sources and retain the bridge anchor even when no
  // additional backward queue slot remains.
  source->cb.dst_busy.nodes |= bit(0);
  source->cb.src_busy.nodes |= bit(east);
  pnr::ReverseJoinResult result = pnr::visitLanding({*target, bit(20)},
      pnr::LandingAnchor{*source, 0, "ANCHOR"},
      {.max_depth = 5, .radius = 5, .index = &backward_index, .trace_backward_attempts = true,
          .allow_takeoff_preemption = true});
  require(!result.success,
          "search crossed the occupied late bridge source");
  auto blocker = std::find_if(
      result.blocked_bridges.begin(), result.blocked_bridges.end(),
      [&](const pnr::BlockedTakeoff &candidate) {
        return candidate.valid && candidate.tile.x == source_coord.x &&
               candidate.tile.y == source_coord.y && candidate.dst == 0 &&
               candidate.src == east &&
               candidate.anchor_tile.x == middle_coord.x &&
               candidate.anchor_tile.y == middle_coord.y &&
               candidate.anchor_dst == 0;
      });
  require(blocker != result.blocked_bridges.end(),
          "backward beam truncation hid the occupied frontier bridge");
  require(blocker->src_busy,
          "late blocked bridge did not retain its occupied source bit");
  require(result.backward_pop_count > 0 && result.forward_pop_count == 0 &&
              blocker->joins_frontiers && !blocker->backward_suffix.empty() &&
              blocker->backward_suffix.back().type == fpga::Wire::WIRE_TILE_PIN &&
              blocker->backward_suffix.back().local == 20 &&
              source->cb.src_busy.nodes.testBit(east) && source->cb.dst_busy.nodes.testBit(0),
          "reverse Landing did not prove the occupied bridge through its exact sink pin");
}

// Verify either occupied or reserved JOINT blocks two-JOINT Landing without changing leases.
// Called by the endpoint_search aggregate.
void endpoint_preserves_and_checks_both_terminal_joints() {
  constexpr int dst = 0;
  constexpr int first_joint = 11;
  constexpr int second_joint = 12;
  constexpr int pin = 20;

  fpga::CBType cb = makeTwoJointTerminalCrossbar();
  resetGrid(1, 1, cb);
  fpga::Tile *tile = fpga::Device::current().getTile(0, 0);
  require(tile, "two-joint search tile missing");

  // A successful terminal route must retain both intermediate nodes so the
  // committed route leases and exports the complete physical connection.
  pnr::ReverseJoinResult result =
      pnr::visitLanding({*tile, bit(pin)},
          pnr::LandingAnchor{*tile, dst, "ENTRY"},
          {.max_depth = 5, .radius = 5});
  require(result.success, "two-joint terminal route was not found");
  require(result.fragments.size() >= 2,
          "two-joint terminal route omitted its endpoint fragments");
  require(result.fragments[0].joint == second_joint,
          "two-joint terminal route lost the joint adjacent to the local pin");
  require(result.fragments[0].joint2 == first_joint,
          "two-joint terminal route lost the joint adjacent to the destination "
          "node");

  // Occupying either intermediate node must reject the same terminal path;
  // otherwise two routes can pass unit tests but conflict in the real fabric.
  for (int occupied_joint : {first_joint, second_joint}) {
    cb = makeTwoJointTerminalCrossbar();
    resetGrid(1, 1, cb);
    tile = fpga::Device::current().getTile(0, 0);
    require(tile, "occupied two-joint search tile missing");
    tile->cb.joint_busy.nodes |= bit(occupied_joint);
    result = pnr::visitLanding({*tile, bit(pin)},
        pnr::LandingAnchor{*tile, dst, "ENTRY"},
        {.max_depth = 5, .radius = 5});
    require(!result.success,
            "two-joint terminal route ignored an occupied intermediate node");
    require(result.blocked_terminal_reachable && result.blocked_pin == pin &&
                result.blocked_joint == second_joint && result.blocked_joint2 == first_joint &&
                tile->cb.joint_busy.nodes == bit(occupied_joint),
            "two-joint Landing did not retain the exact blocked terminal and its live lease");
    // Source-moving reverse proofs must agree: a free DST and final joint
    // do not make an entry free when its other required joint is occupied.
    const auto reverse = pnr::visitBackwardToInput(
        *tile, bit(pin), tile->coord, 5,
        [](fpga::Tile &, int, pnr::BackwardTakeoffChoice &) { return false; },
        nullptr, {}, nullptr, nullptr);
    require(!reverse.success && reverse.expanded == 0 &&
                reverse.diagnostic_fragments.size() == 2 &&
                reverse.diagnostic_fragments.front().joint == second_joint &&
                reverse.diagnostic_fragments.front().joint2 == first_joint &&
                tile->cb.joint_busy.nodes == bit(occupied_joint),
            "reverse input proof lost a busy joint or mutated its lease");
  }

  // Packed endpoint reservations are topology constraints rather than live
  // leases. RouteEndpoints must avoid either reserved joint just like direct entry.
  for (int reserved_joint : {-1, first_joint, second_joint, 4095}) {
    for (bool allow_preemption : {false, true}) {
      cb = makeTwoJointTerminalCrossbar();
      resetGrid(1, 1, cb);
      tile = fpga::Device::current().getTile(0, 0);
      require(tile, "reserved two-joint search tile missing");
      result = pnr::visitLanding({*tile, bit(pin), reserved_joint < 0 ? NodeMask{} : bit(reserved_joint)},
          pnr::LandingAnchor{*tile, dst, "ENTRY"},
          {.max_depth = 5, .radius = 5, .allow_takeoff_preemption = allow_preemption});
      const bool blocked = reserved_joint == first_joint || reserved_joint == second_joint;
      require(result.success == !blocked,
              "two-joint search reservation check changed terminal admission");
      require(tile->cb.joint_busy.nodes == NodeMask{},
              "reserved-joint search changed the live joint leases");
    }
  }
}

void backward_input_avoids_proposed_output(bool input_can_alternate) {
  constexpr int output_pin = 20, input_pin = 21, local = 31;
  int east = encodedJump(1, 0), alternate = encodedJump(1, 0, 1);
  int return_src = encodedJump(-2, 0);
  auto cb = makeLinearDockingCrossbar();
  cb.local_src[local].nodes = bit(east) | bit(alternate);
  cb.dst_src[0].nodes |= bit(return_src);
  cb.dst_src[1].nodes = bit(return_src);
  cb.dst_local[2].nodes = bit(input_pin);
  if (!input_can_alternate) {
    // Only the output can avoid the collision; the placement itself is valid.
    cb.dst_src[1].nodes |= bit(alternate);
    cb.dst_local[1].nodes |= bit(output_pin);
  }
  cb.rememberNodeName(fpga::CB_NODE_DST, 1, "ALTERNATE_ENTRY");
  cb.rememberNodeName(fpga::CB_NODE_DST, 2, "INPUT_ENTRY");
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, local, "DRIVER");
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, input_pin, "INPUT");
  cb.rememberNodeName(fpga::CB_NODE_SRC, alternate, "ALTERNATE_SRC");
  cb.rememberNodeName(fpga::CB_NODE_SRC, return_src, "RETURN_SRC");
  rememberJumpTarget(cb, alternate, 1, {1, 0});
  rememberJumpTarget(cb, return_src, 2, {-2, 0});
  cb.rebuildOutgoingSrcs();
  resetGrid(4, 1, cb);
  auto &device = fpga::Device::current();
  auto *source = device.getTile(0, 0);
  auto *input_driver = device.getTile(1, 0);
  auto *target = device.getTile(3, 0);
  auto input_probe = [&](fpga::Tile &tile, int src,
                         pnr::BackwardTakeoffChoice &choice) {
    if (&tile != input_driver ||
        (src != east && (!input_can_alternate || src != alternate))) {
      choice.counts_toward_probe_limit = false;
      return false;
    }
    choice = {local, -1, -1};
    return true;
  };
  std::vector<fpga::CBState> independent_start;
  for (int x = 0; x < 4; ++x)
    independent_start.push_back(device.getTile(x, 0)->cb);
  auto independent = pnr::visitBackwardToTakeoff(
      *source, bit(input_pin), input_driver->coord, 8, 4, 0, input_probe);
  require(independent.success && independent.source_src == east,
          "collision fixture did not select the shared SRC independently");
  // The independent proof is a separate control. Its learned failures must
  // not alter the initial fabric state for the nested incident-routing case.
  for (int x = 0; x < 4; ++x) {
    auto &state = device.getTile(x, 0)->cb;
    const auto &saved = independent_start[x];
    require(state.src_busy.nodes == saved.src_busy.nodes && state.dst_busy.nodes == saved.dst_busy.nodes &&
                state.joint_busy.nodes == saved.joint_busy.nodes &&
                state.local_busy.nodes == saved.local_busy.nodes,
        "independent incident proof changed live leases");
    state = saved;
  }

  size_t full_path_checks = 0;
  pnr::BackwardTakeoffRoute input;
  auto output = pnr::visitBackwardToTakeoff(
      *target, bit(output_pin), source->coord, 8, 4, 0, {},
      nullptr, {}, 32768, 0, 8, nullptr, nullptr, {},
      [&](fpga::Tile &tile, int src, pnr::BackwardTakeoffChoice &choice,
          const pnr::BackwardTakeoffPath &path) {
        if (&tile != source ||
            (src != east && (input_can_alternate || src != alternate))) {
          choice.counts_toward_probe_limit = false;
          return false;
        }
        choice = {local, -1, -1};
        const auto &proposed = path(choice);
        ++full_path_checks;
        require(proposed.size() == 5 && proposed.front().local == local &&
                    proposed.back().local == output_pin,
                "placement probe did not receive its complete output trunk");
        pnr::BackwardTakeoffStateView trial;
        for (const auto &wire : proposed) {
          auto *route_tile = device.getTile(wire.from.x, wire.from.y);
          auto &state = trial.try_emplace(route_tile, route_tile->cb).first->second;
          if (wire.type == fpga::Wire::WIRE_TILE_PIN) {
            state.local_busy.nodes.setBit(wire.local);
          } else {
            if (wire.pos != 0) state.dst_busy.nodes.setBit(wire.local);
            if (wire.jump >= 0) state.src_busy.nodes.setBit(wire.jump);
          }
        }
        input = pnr::visitBackwardToTakeoff(
            *source, bit(input_pin), input_driver->coord, 8, 4, 0,
            input_probe, nullptr, {}, 32768, 0, 8, &trial);
        return input.success;
      });
  require(output.success && input.success &&
              input.source_src == (input_can_alternate ? alternate : east) &&
              output.source_src == (input_can_alternate ? east : alternate) &&
              full_path_checks >= 1 && full_path_checks <= 2,
          "incident routing failed: output=" + std::to_string(output.source_src) +
              " input=" + std::to_string(input.source_src) +
              " path_checks=" + std::to_string(full_path_checks) +
              " alternate=" + std::to_string(input_can_alternate) +
              " source_dead_east=" +
              std::to_string(source->cb.src_deadend.nodes.testBit(east)) +
              " source_dead_alternate=" +
              std::to_string(source->cb.src_deadend.nodes.testBit(alternate)) +
              " driver_dead_east=" +
              std::to_string(input_driver->cb.src_deadend.nodes.testBit(east)) +
              " driver_dead_alternate=" +
              std::to_string(input_driver->cb.src_deadend.nodes.testBit(alternate)));
  for (int x = 0; x < 4; ++x) {
    const auto &state = device.getTile(x, 0)->cb;
    require(state.src_busy.nodes == NodeMask{} && state.dst_busy.nodes == NodeMask{} &&
                state.local_busy.nodes == NodeMask{},
            "incident proof changed live routing state");
  }
}

// Verify reverse Takeoff tries a deeper free placement and keeps occupied nodes.
// Used by the aggregate RouteEndpoints test.
void moving_source_explores_free_continuations()
{
  constexpr int pin = 20;
  constexpr int local = 31;
  const int east = encodedJump(1, 0);
  fpga::CBType cb = makeLinearDockingCrossbar();
  cb.local_src[local].nodes |= bit(east);
  rememberConn(cb, fpga::CB_NODE_LOCAL, local, fpga::CB_NODE_SRC, east);
  cb.rebuildOutgoingSrcs();
  fpga::CBType branching = cb;
  branching.dst_src[1].nodes.setBit(east);
  branching.rebuildOutgoingSrcs();

  // The first reverse layer has a busy alternative and a free continuation.
  // Its placement is illegal; the next legal placement is two or three hops
  // from the sink. Previously a boundary cut aborted before reaching it.
  for (int hops : {2, 3}) {
    for (int budget : {0, 1, 2}) {
      resetGrid(6, 1, cb);
      auto &device = fpga::Device::current();
      auto *target = device.getTile(5, 0);
      auto *near = device.getTile(4, 0);
      near->cb_type = &branching;
      near->cb.dst_busy.nodes.setBit(1);
      size_t probes = 0;
      auto probe = [&](fpga::Tile &tile, int, pnr::BackwardTakeoffChoice &choice) {
        ++probes;
        choice = {local, -1, -1};
        return tile.coord.x == 5 - hops;
      };
      auto route = pnr::visitBackwardToTakeoff(
          *target, bit(pin), {0, 0}, 0, 6, -1, probe, nullptr, {},
          budget == 1 ? 1 : 0, 0, budget == 2 ? 2 : 0,
          nullptr, nullptr);
      const bool expected_success = budget != 1 && !(budget == 2 && hops == 3);
      require(route.success == expected_success,
              "source search lost a reachable placement or ignored its budget");
      if (expected_success) {
        // The accepted suffix is source-to-sink, not just a successful probe.
        require(route.source_tile == device.getTile(5 - hops, 0) &&
                    probes == static_cast<size_t>(hops) &&
                    route.expanded == static_cast<size_t>(hops),
                "source search failed to probe the deeper free placement promptly");
        int x = 5 - hops;
        for (const auto &wire : route.fragments) {
          if (wire.jump < 0) continue;
          require(wire.from.x == x && wire.to.x == x + 1 && wire.dst == 0,
                  "source search returned a disconnected free suffix");
          ++x;
        }
        require(x == 5 && route.fragments.back().type == fpga::Wire::WIRE_TILE_PIN &&
                    route.fragments.back().local == pin,
                "source search omitted the final sink pin");
      } else {
        // Budget exhaustion is not exhaustion of the free component.
        require(route.remaining_frontier != 0 &&
                    (budget == 1 ? route.expansion_limit_reached : probes == 2),
                "bounded source search did not retain its unfinished status");
        // Resume past the rejected candidates, without resetting the offset
        // merely because no deeper placements had been discovered yet.
        const size_t offset = route.probe_offset_used + route.probe_candidates_scanned;
        probes = 0;
        auto resumed = pnr::visitBackwardToTakeoff(
            *target, bit(pin), {0, 0}, 0, 6, -1, probe, nullptr, {},
            0, offset, 2, nullptr, nullptr);
        require(resumed.success && resumed.source_tile == device.getTile(5 - hops, 0) &&
                    probes == static_cast<size_t>(hops) - offset,
                "resumed source search repeated its rejected window or preempted");
      }
      for (int x = 0; x < 6; ++x) {
        const auto &state = device.getTile(x, 0)->cb;
        // Search is speculative: retain the busy owner and acquire no leases.
        require(state.dst_busy.nodes == (x == 4 ? bit(1) : NodeMask{}) &&
                    state.src_busy.nodes == NodeMask{} && state.local_busy.nodes == NodeMask{} &&
                    state.joint_busy.nodes == NodeMask{},
                "source free-continuation search changed live leases");
      }
    }
  }
}

void backward_search_trace_records_free_busy_and_probe_results() {
  constexpr int pin = 20, local = 31;
  const int east = encodedJump(1, 0);
  fpga::CBType cb = makeLinearDockingCrossbar();
  cb.local_src[local].nodes |= bit(east);
  cb.dst_src[1].nodes.setBit(east);
  rememberJumpTarget(cb, east, 1, {1, 0});
  cb.rebuildOutgoingSrcs();
  resetGrid(4, 1, cb);
  auto& device = fpga::Device::current();
  device.getTile(2, 0)->cb.dst_busy.nodes.setBit(0);
  auto probe = [&](fpga::Tile& tile, int, pnr::BackwardTakeoffChoice& choice) {
    choice = {local, -1, -1};
    return tile.coord.x == 1;
  };
  auto run = [&]() {
    return pnr::visitBackwardToTakeoff(*device.getTile(3, 0), bit(pin), {0, 0},
                                     0, 4, -1, probe);
  };
  auto plain = run();
  std::ostringstream out;
  {
    pnr::RouteCongestionTrace trace("signal_17", "Moving Trunks", {}, &out);
    auto logged = run();
    // Logging observes both the occupied alternative and the usable one; it
    // must not change search order, success, probe count or committed state.
    require(logged.success && plain.success && logged.expanded == plain.expanded &&
                logged.probe_calls == plain.probe_calls &&
                logged.source_tile == plain.source_tile &&
                logged.fragments.size() == plain.fragments.size(),
            "verbose reverse search changed routing behavior");
  }
  const std::string text = out.str();
  for (const char* token : {"route=\"signal_17\"", "BACKWARD_BEGIN", "BACKWARD_VISIT",
       "result=busy", "result=descend", "PROBE_BEGIN", "PROBE_END", "accepted=0",
       "accepted=1", "BACKWARD_END success=1", "SNAPSHOT_BEGIN", "ATTEMPT_END"}) {
    require(text.find(token) != std::string::npos,
            std::string("missing reverse trace evidence: ") + token);
  }
  // Speculative tracing cannot acquire or clear any real resource lease.
  require(device.getTile(2, 0)->cb.dst_busy.nodes == bit(0) &&
              device.getTile(1, 0)->cb.src_busy.nodes == NodeMask{} &&
              !pnr::RouteCongestionTrace::current,
          "trace leaked occupancy or a dangling diagnostic scope");
}

void backward_closed_cycle_preserves_deadend_masks() {
  constexpr int pin = 20, output = 31;
  const int east = encodedJump(1, 0);
  const int west = encodedJump(-1, 0);
  fpga::CBType cb{};
  cb.name = "CLOSED_REVERSE_CYCLE";
  cb.type_id = 0;
  cb.rememberNodeName(fpga::CB_NODE_DST, 0, "RIGHT_ENTRY");
  cb.rememberNodeName(fpga::CB_NODE_DST, 1, "LEFT_ENTRY");
  cb.rememberNodeName(fpga::CB_NODE_SRC, east, "EAST_EXIT");
  cb.rememberNodeName(fpga::CB_NODE_SRC, west, "WEST_EXIT");
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, pin, "INPUT");
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, output, "OUTPUT");
  cb.dst_local[0].nodes = bit(pin);
  cb.dst_src[0].nodes = bit(west);
  cb.dst_src[1].nodes = bit(east);
  cb.local_src[output].nodes = bit(east);
  rememberJumpTarget(cb, east, 0, {1, 0});
  rememberJumpTarget(cb, west, 1, {-1, 0});
  rememberConn(cb, fpga::CB_NODE_DST, 0, fpga::CB_NODE_LOCAL, pin);
  rememberConn(cb, fpga::CB_NODE_DST, 0, fpga::CB_NODE_SRC, west);
  rememberConn(cb, fpga::CB_NODE_DST, 1, fpga::CB_NODE_SRC, east);
  rememberConn(cb, fpga::CB_NODE_LOCAL, output, fpga::CB_NODE_SRC, east);
  cb.rebuildOutgoingSrcs();
  resetGrid(2, 1, cb);
  auto &device = fpga::Device::current();
  auto &left = *device.getTile(0, 0);
  auto &right = *device.getTile(1, 0);
  int probes = 0;
  const auto exhausted = pnr::visitBackwardToTakeoff(
      right, bit(pin), left.coord, 0, 2, -1,
      [&](fpga::Tile &, int, pnr::BackwardTakeoffChoice &) {
        ++probes;
        return false;
      }, nullptr, {}, 0, 0, 0);
  require(!exhausted.success && exhausted.remaining_frontier == 0 &&
              !exhausted.expansion_limit_reached && probes >= 2,
      "closed reverse cycle was truncated instead of fully exhausted");
  require(left.cb.src_deadend.nodes == NodeMask{} &&
              right.cb.src_deadend.nodes == NodeMask{} &&
              left.cb.dst_deadend.nodes == NodeMask{} &&
              right.cb.dst_deadend.nodes == NodeMask{},
      "full reverse cycle exhaustion wrote a deadend mask");
  require(left.cb.src_busy.nodes == NodeMask{} && right.cb.src_busy.nodes == NodeMask{} &&
              left.cb.dst_busy.nodes == NodeMask{} && right.cb.dst_busy.nodes == NodeMask{},
      "closed reverse cycle leaked speculative leases");

  int repeated_probe_calls = 0;
  const auto repeated = pnr::visitBackwardToTakeoff(
      right, bit(pin), left.coord, 0, 2, -1,
      [&](fpga::Tile &tile, int src, pnr::BackwardTakeoffChoice &choice) {
        ++repeated_probe_calls;
        if (&tile != &left || src != east) return false;
        choice = {output, -1, -1};
        return true;
      }, nullptr, {}, 0, 0, 0);
  require(repeated.success && repeated_probe_calls == 1 &&
              left.cb.src_deadend.nodes == NodeMask{} &&
              right.cb.src_deadend.nodes == NodeMask{} &&
              left.cb.dst_deadend.nodes == NodeMask{} &&
              right.cb.dst_deadend.nodes == NodeMask{},
      "full reverse exhaustion rejected a subsequently accepted placement");
}

// Verify reverse Takeoff probes placements as they are reached.
// Used by the aggregate RouteEndpoints test.
void moving_source_probes_before_exhausting_reverse_component()
{
  constexpr int pin = 20;
  constexpr int local = 31;
  const int east = encodedJump(1, 0);
  fpga::CBType cb = makeLinearDockingCrossbar();
  cb.local_src[local].nodes |= bit(east);
  rememberConn(cb, fpga::CB_NODE_LOCAL, local, fpga::CB_NODE_SRC, east);
  cb.rebuildOutgoingSrcs();
  resetGrid(72, 1, cb);
  auto &device = fpga::Device::current();
  auto *source = device.getTile(0, 0);
  auto *target = device.getTile(71, 0);
  auto *near_target = device.getTile(70, 0);
  std::vector<fpga::CBState> clean_route;
  for (const auto &tile : device.tile_grid) clean_route.push_back(tile.cb);
  auto restore_route = [&] {
    for (size_t i = 0; i < clean_route.size(); ++i)
      device.tile_grid[i].cb = clean_route[i];
  };
  int probes = 0;
  auto route = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 0, 72, -1,
      [&](fpga::Tile &, int, pnr::BackwardTakeoffChoice &choice) {
        ++probes;
        choice = {local, -1, -1};
        return true;
      }, nullptr, {}, 0, 0, 0, nullptr, nullptr);
  // A legal reached placement must be tried before scanning the other 70
  // tiles. This reproduced the full-component delay in the 51K-cell run.
  require(route.success && route.source_tile == near_target &&
              route.expanded == 1 && probes == 1,
          "Moving Trunks exhausted reverse routing before trying placement");

  near_target->cb.dst_busy.nodes.setBit(0);
  probes = 0;
  route = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 0, 72, -1,
      [&](fpga::Tile &, int, pnr::BackwardTakeoffChoice &choice) {
        ++probes;
        choice = {local, -1, -1};
        return true;
      }, nullptr, {}, 0, 0, 0, nullptr, nullptr);
  // A free local takeoff wins even beside a busy transit DST: do not evict
  // another route when the reached placement itself works.
  require(route.success &&
              near_target->cb.dst_busy.nodes.testBit(0),
          "Moving Trunks preempted before testing its free takeoff");

  restore_route();
  probes = 0;
  route = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 0, 72, -1,
      [&](fpga::Tile &tile, int, pnr::BackwardTakeoffChoice &choice) {
        ++probes;
        choice = {local, -1, -1};
        return tile.coord.x == 69;
      }, nullptr, {}, 0, 0, 0, nullptr, nullptr);
  // Rejected nearer takeoffs must not terminate the free reverse search;
  // the next depth layer still gets a chance, without any live reservations.
  require(route.success && route.source_tile->coord.x == 69 &&
              route.expanded == 2 && probes == 2,
          "failed layer probes hid the next reachable placement");
  for (int x = 0; x < 72; ++x) {
    const auto &state = device.getTile(x, 0)->cb;
    require(state.src_busy.nodes == NodeMask{} && state.dst_busy.nodes == NodeMask{} &&
                state.local_busy.nodes == NodeMask{},
            "layer probing leaked speculative leases");
  }

  restore_route();
  near_target->cb.dst_busy.nodes.setBit(0);
  bool cancelled = false;
  route = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 0, 72, -1,
      [&](fpga::Tile &, int, pnr::BackwardTakeoffChoice &) {
        cancelled = true;
        return false;
      }, nullptr, [&] { return cancelled; }, 0, 0, 0, nullptr, nullptr);
  // A cancelled placement probe leaves the busy DST leased.
  require(!route.success &&
              near_target->cb.dst_busy.nodes.testBit(0),
          "cancelled source search released another route");
}

void moving_source_reverse_search_depth_is_ten_hops() {
  constexpr int pin = 20;
  constexpr int local = 31;
  const int east = encodedJump(1, 0);
  const int depth = pnr::movingSourceSearchDepth();
  require(depth == 10, "Moving Trunks depth policy changed");
  fpga::CBType cb = makeLinearDockingCrossbar();
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, local, "SOURCE_LOCAL");
  cb.local_src[local].nodes |= bit(east);
  rememberConn(cb, fpga::CB_NODE_LOCAL, local, fpga::CB_NODE_SRC, east);
  cb.rebuildOutgoingSrcs();
  resetGrid(12, 1, cb);
  auto *source = fpga::Device::current().getTile(0, 0);
  const pnr::RouteAnchorOffsets anchors{{{source, 0}, 1}};
  auto source_probe = [&](fpga::Tile &tile, int src,
                          pnr::BackwardTakeoffChoice &choice) {
    choice.counts_toward_probe_limit = false;
    if (&tile != source || src != east) return false;
    choice = {local, -1, -1};
    return true;
  };
  // All three Moving Trunks searches must accept exactly ten hops, reject
  // eleven, and exhaust the bounded frontier without needing cancellation.
  for (int distance : {10, 11}) {
    auto *target = fpga::Device::current().getTile(distance, 0);
    const bool expected = distance == 10;
    auto takeoff = pnr::visitBackwardToTakeoff(
        *target, bit(pin), source->coord, depth, 12,
        pnr::movingSourcePlacementRadius(), source_probe, nullptr, {}, 0, 0,
        pnr::movingSourceProbeLimit());
    auto prefix = pnr::visitLanding({*target, bit(pin)},
        anchors,
        {.max_depth = depth, .radius = 12, .max_expansions = 0});
    auto input = pnr::visitBackwardToInput(
        *target, bit(pin), source->coord, 12, source_probe, nullptr, {},
        nullptr, nullptr, depth);
    auto anchored_input = pnr::visitBackwardToInput(
        *target, bit(pin), source->coord, 12, source_probe, nullptr, {},
        nullptr, &anchors, depth);
    for (const auto *result : {&takeoff, &prefix, &input, &anchored_input}) {
      require(result->success == expected,
              "reverse search violated the ten-hop boundary");
      if (!expected) {
        require(result->remaining_frontier == 0 &&
                    result->diagnostic_depth_limit_reached,
                "depth-limited search left work queued for retry");
      }
    }
    // Establish that rejection is the new depth policy, not broken topology.
    auto unrestricted = pnr::visitBackwardToInput(
        *target, bit(pin), source->coord, 12, source_probe, nullptr, {},
        nullptr, nullptr);
    require(unrestricted.success, "reference linear route is not connected");
    require(source->cb.src_busy.nodes == NodeMask{} &&
                target->cb.dst_busy.nodes == NodeMask{} &&
                target->cb.local_busy.nodes == NodeMask{},
            "reverse depth test changed live leases");
  }
}

void backward_route_stops_at_first_legal_takeoff() {
  constexpr int pin = 20;
  constexpr int local = 31;
  int east = encodedJump(1, 0);
  fpga::CBType cb = makeLinearDockingCrossbar();
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, local, "SOURCE_LOCAL");
  cb.local_src[local].nodes |= bit(east);
  rememberConn(cb, fpga::CB_NODE_LOCAL, local, fpga::CB_NODE_SRC, east);
  cb.rebuildOutgoingSrcs();
  resetGrid(4, 1, cb);

  fpga::Tile *source = fpga::Device::current().getTile(0, 0);
  fpga::Tile *target = fpga::Device::current().getTile(3, 0);
  require(source && target, "backward takeoff test grid is incomplete");
  int probes = 0;
  bool probed_destination_side = false;
  pnr::BackwardTakeoffRoute route = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 8, 4, 0,
      [&](fpga::Tile &tile, int src,
          pnr::BackwardTakeoffChoice &choice) {
        ++probes;
        if (&tile != source || src != east) {
          probed_destination_side = true;
          choice = {local, -1, -1};
          return true;
        }
        choice = {local, -1, -1};
        return true;
      });

  // Check: reverse traversal reaches the requested source tile and emits a
  // complete forward-ordered route without changing any live lease mask.
  require(route.success && route.source_tile == source &&
              route.source_src == east && route.takeoff.local == local,
          "backward routing did not stop at the accepted source takeoff");
  require(route.fragments.size() == 5 &&
              route.fragments.front().from.x == 0 &&
              route.fragments.front().to.x == 1 &&
              route.fragments.front().local == local &&
              route.fragments.front().jump == east &&
              route.fragments.back().type == fpga::Wire::WIRE_TILE_PIN &&
              route.fragments.back().local == pin,
          "backward routing did not materialize the complete ordered trunk");
  require(probes > 0 && !probed_destination_side &&
              route.probe_calls == static_cast<size_t>(probes) &&
              source->cb.src_busy.nodes == NodeMask{} &&
              target->cb.dst_busy.nodes == NodeMask{} &&
              target->pin_state.leased_nodes == NodeMask{},
          "backward placement probing changed live routing state");

  // Check: a stage deadline can stop a speculative reverse search before it
  // scans placement candidates or mutates any routing state.
  probes = 0;
  pnr::BackwardTakeoffRoute cancelled = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 8, 4, 0,
      [&](fpga::Tile &, int, pnr::BackwardTakeoffChoice &) {
        ++probes;
        return false;
      },
      nullptr, []() { return true; });
  require(!cancelled.success && cancelled.expanded == 0 && probes == 0 &&
              cancelled.failure_tile == target,
          "cancelled backward routing continued into placement probing");

  // Check: one difficult source probe yields at its explicit expansion budget
  // so later Moving Trunks tasks cannot be starved by one reverse search.
  pnr::BackwardTakeoffRoute bounded = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 8, 4, 0,
      [](fpga::Tile &, int, pnr::BackwardTakeoffChoice &) { return false; },
      nullptr, {}, 1);
  require(!bounded.success && bounded.expanded == 1 &&
              bounded.failure_tile == target && bounded.failure_dst >= 0 &&
              !bounded.diagnostic_fragments.empty() &&
              bounded.diagnostic_fragments.back().type ==
                  fpga::Wire::WIRE_TILE_PIN &&
              bounded.diagnostic_fragments.back().from.x == target->coord.x &&
              source->cb.src_busy.nodes == NodeMask{} &&
              target->cb.dst_busy.nodes == NodeMask{},
          "backward source search ignored its expansion budget");

  // Check: a deepest frontier stopped by max_depth still resolves and reports
  // its incoming edge; a zero diagnostic must not masquerade as missing topology.
  pnr::BackwardTakeoffRoute depth_bounded = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 1, 4, 0,
      [](fpga::Tile &, int, pnr::BackwardTakeoffChoice &) { return false; });
  require(!depth_bounded.success && depth_bounded.diagnostic_depth == 1 &&
              depth_bounded.diagnostic_depth_limit_reached &&
              depth_bounded.diagnostic_incoming_sources != 0 &&
              depth_bounded.diagnostic_previous_dsts == 0,
          "depth-limited backward frontier falsely reported no incoming edge");

  // Check: a blocked destination that cannot seed reverse expansion still
  // reports its concrete DST-to-local attempt for terminal visualization.
  target->cb.local_busy.nodes.setBit(pin);
  pnr::BackwardTakeoffRoute blocked_diagnostic =
      pnr::visitBackwardToTakeoff(
          *target, bit(pin), source->coord, 8, 4, 0,
          [](fpga::Tile &, int, pnr::BackwardTakeoffChoice &) {
            return false;
          });
  require(!blocked_diagnostic.success && blocked_diagnostic.expanded == 0 &&
              blocked_diagnostic.diagnostic_fragments.size() == 2 &&
              blocked_diagnostic.diagnostic_fragments.front().type ==
                  fpga::Wire::WIRE_CROSSBAR &&
              blocked_diagnostic.diagnostic_fragments.back().type ==
                  fpga::Wire::WIRE_TILE_PIN &&
              blocked_diagnostic.diagnostic_fragments.back().local == pin,
          "blocked backward endpoint lost its visualization path");
  target->cb.local_busy.nodes.clearBit(pin);

  // Check: a bounded reverse walk must not use its fallback to bypass the
  // requested source neighborhood. This used to move sources arbitrarily far.
  fpga::Tile *frontier_source = fpga::Device::current().getTile(2, 0);
  require(frontier_source, "bounded backward frontier tile missing");
  probes = 0;
  pnr::BackwardTakeoffRoute frontier_route = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 8, 4, 0,
      [&](fpga::Tile &tile, int src,
          pnr::BackwardTakeoffChoice &choice) {
        ++probes;
        if (&tile != frontier_source || src != east) {
          return false;
        }
        choice = {local, -1, -1};
        return true;
      },
      nullptr, {}, 1);
  require(!frontier_route.success && probes == 0,
          "bounded backward routing probed outside its source radius");

  // Check: the same proven frontier is accepted when the caller explicitly
  // grants a neighborhood that contains it.
  frontier_route = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 8, 4, 2,
      [&](fpga::Tile &tile, int src,
          pnr::BackwardTakeoffChoice &choice) {
        ++probes;
        if (&tile != frontier_source || src != east) {
          return false;
        }
        choice = {local, -1, -1};
        return true;
      },
      nullptr, {}, 1);
  require(frontier_route.success &&
              frontier_route.source_tile == frontier_source &&
              frontier_route.fragments.size() == 3 && probes == 1,
          "bounded backward routing discarded an in-radius move site");
  require(frontier_source->cb.src_busy.nodes == NodeMask{} &&
              target->cb.dst_busy.nodes == NodeMask{},
          "frontier placement probing changed live routing leases");

  // Check: an equally near frontier rejected by packing cannot hide another
  // reached frontier at the same distance. The old record-minimum list kept
  // only the first tile and incorrectly reported that no placement existed.
  constexpr int branch_local = 32;
  int north_east = encodedJump(1, -1);
  fpga::CBType branched = makeLinearDockingCrossbar();
  branched.rememberNodeName(fpga::CB_NODE_LOCAL, branch_local,
                            "BRANCH_SOURCE_LOCAL");
  branched.rememberNodeName(fpga::CB_NODE_SRC, north_east,
                            "NORTH_EAST");
  branched.dst_src[0].nodes |= bit(north_east);
  branched.local_src[branch_local].nodes |= bit(east) | bit(north_east);
  rememberJumpTarget(branched, north_east, 0, fpga::Coord{1, -1});
  rememberConn(branched, fpga::CB_NODE_DST, 0, fpga::CB_NODE_SRC,
               north_east);
  rememberConn(branched, fpga::CB_NODE_LOCAL, branch_local,
               fpga::CB_NODE_SRC, east);
  rememberConn(branched, fpga::CB_NODE_LOCAL, branch_local,
               fpga::CB_NODE_SRC, north_east);
  branched.rebuildOutgoingSrcs();
  resetGrid(4, 2, branched);
  source = fpga::Device::current().getTile(0, 0);
  target = fpga::Device::current().getTile(3, 0);
  require(source && target, "branched backward frontier grid is incomplete");
  probes = 0;
  pnr::BackwardTakeoffRoute equal_frontier_route =
      pnr::visitBackwardToTakeoff(
          *target, bit(pin), source->coord, 8, 4, 2,
          [&](fpga::Tile &, int, pnr::BackwardTakeoffChoice &choice) {
            ++probes;
            if (probes == 1) {
              return false;
            }
            choice = {branch_local, -1, -1};
            return true;
          },
          nullptr, {}, 1);
  require(equal_frontier_route.success && probes == 2,
          "a rejected equal-distance frontier hid a legal sibling frontier");
  require(equal_frontier_route.source_tile->cb.src_busy.nodes == NodeMask{} &&
              target->cb.dst_busy.nodes == NodeMask{},
          "equal-distance frontier probing changed live routing leases");

  // Check: unrestricted route-guided probing accepts the first legal
  // direction-led frontier even when it lies outside the old source's local
  // neighborhood. Moving Trunks uses this mode so one narrow radius cannot
  // consume the complete reverse-search budget.
  fpga::Tile *remote_frontier = fpga::Device::current().getTile(2, 0);
  std::vector<fpga::CBState> clean_frontier;
  for (const auto &tile : fpga::Device::current().tile_grid)
    clean_frontier.push_back(tile.cb);
  probes = 0;
  pnr::BackwardTakeoffRoute unrestricted = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 8, 4, -1,
      [&](fpga::Tile &tile, int src,
          pnr::BackwardTakeoffChoice &choice) {
        ++probes;
        if (&tile != remote_frontier || src != east) {
          return false;
        }
        choice = {local, -1, -1};
        return true;
      });
  require(unrestricted.success && unrestricted.source_tile == remote_frontier &&
              probes > 0,
          "unrestricted backward probing ignored a legal remote frontier");

  // Rejected choices above persist their deadends. This control starts from
  // the same free fixture so it can compare candidate ordering independently.
  for (size_t i = 0; i < clean_frontier.size(); ++i)
    fpga::Device::current().tile_grid[i].cb = clean_frontier[i];

  // An unrestricted search can accept a legal takeoff at the current hop.
  // It must return that complete suffix without invoking further probes.
  probes = 0;
  pnr::BackwardTakeoffRoute first_legal = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 8, 4, -1,
      [&](fpga::Tile &, int, pnr::BackwardTakeoffChoice &choice) {
        ++probes;
        choice = {local, -1, -1};
        return true;
      });
  require(first_legal.success && first_legal.source_tile == remote_frontier &&
              probes == 1 && first_legal.fragments.front().from == remote_frontier->coord &&
              first_legal.fragments.back().local == pin,
          "recursive placement probing did not return the first legal suffix");

  // Check: zero depth and expansion limits exhaust the reachable frontier.
  // More than 64 rejected probes must expose a resumable candidate window.
  resetGrid(72, 1, cb);
  source = fpga::Device::current().getTile(0, 0);
  target = fpga::Device::current().getTile(71, 0);
  require(source && target, "long backward takeoff grid is incomplete");
  probes = 0;
  pnr::BackwardTakeoffRoute after_rejected_prefix =
      pnr::visitBackwardToTakeoff(
          *target, bit(pin), source->coord, 0, 72, -1,
          [&](fpga::Tile &, int, pnr::BackwardTakeoffChoice &choice) {
            ++probes;
            if (probes <= 64) {
              return false;
            }
            choice = {local, -1, -1};
            return true;
          },
          nullptr, {}, 0, 0, 64);
  require(!after_rejected_prefix.success && probes == 64 &&
              after_rejected_prefix.takeoff_candidates > 64 &&
              !after_rejected_prefix.expansion_limit_reached &&
              after_rejected_prefix.remaining_frontier > 0,
          "bounded backward placement probing did not expose its remaining "
          "candidate window");
  after_rejected_prefix = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 0, 72, -1,
      [&](fpga::Tile &, int, pnr::BackwardTakeoffChoice &choice) {
        ++probes;
        choice = {local, -1, -1};
        return true;
      },
      nullptr, {}, 0, 64, 64);
  require(after_rejected_prefix.success && probes == 65 &&
              after_rejected_prefix.probe_offset_used == 64,
          "backward placement probing did not resume after its rejected "
          "64-candidate prefix");

  // Check: numeric reverse frontiers with no packable source candidate do not
  // consume the bounded placement-probe window. Sparse placement can leave the
  // only usable source behind many such routing-only frontier nodes.
  int frontier_callbacks = 0;
  int placement_probes = 0;
  pnr::BackwardTakeoffRoute sparse_candidates = pnr::visitBackwardToTakeoff(
      *target, bit(pin), target->coord, 0, 72, -1,
      [&](fpga::Tile &tile, int src, pnr::BackwardTakeoffChoice &choice) {
        ++frontier_callbacks;
        if (&tile != source || src != east) {
          choice.counts_toward_probe_limit = false;
          return false;
        }
        ++placement_probes;
        choice = {local, -1, -1};
        return true;
      },
      nullptr, {}, 0, 0, 2);
  require(sparse_candidates.success && sparse_candidates.source_tile == source &&
              frontier_callbacks > 2 && placement_probes == 1 &&
              sparse_candidates.probe_calls == 1 &&
              sparse_candidates.probe_candidates_scanned ==
                  static_cast<size_t>(frontier_callbacks),
          "routing-only reverse frontiers exhausted the placement-probe budget");

  // Check: a partial trunk's own takeoff lease blocks an ordinary reverse
  // search, but an ownership-aware copied state can replace that same trunk.
  resetGrid(4, 1, cb);
  source = fpga::Device::current().getTile(0, 0);
  target = fpga::Device::current().getTile(3, 0);
  require(source && target, "owned-prefix backward takeoff grid is incomplete");
  source->cb.src_busy.nodes |= bit(east);
  pnr::BackwardTakeoffRoute self_blocked = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 8, 4, -1,
      [&](fpga::Tile &tile, int src, pnr::BackwardTakeoffChoice &choice) {
        if (&tile != source || src != east) {
          return false;
        }
        choice = {local, -1, -1};
        return true;
      });
  require(!self_blocked.success,
          "live partial-trunk lease did not block its own replacement route");

  // Check: reverse Takeoff cannot continue through an occupied transit DST.
  resetGrid(4, 1, cb);
  source = fpga::Device::current().getTile(0, 0);
  fpga::Tile *blocked_tile = fpga::Device::current().getTile(2, 0);
  target = fpga::Device::current().getTile(3, 0);
  require(source && blocked_tile && target,
          "blocked reverse-frontier grid is incomplete");
  blocked_tile->cb.dst_busy.nodes.setBit(0);
  pnr::BackwardTakeoffRoute blocked_frontier =
      pnr::visitBackwardToTakeoff(
          *target, bit(pin), source->coord, 8, 4, -1,
          [](fpga::Tile &, int, pnr::BackwardTakeoffChoice &) {
            return false;
          });
  require(!blocked_frontier.success &&
              !blocked_tile->cb.src_busy.nodes.testBit(east) &&
              blocked_tile->cb.dst_busy.nodes.testBit(0),
          "backward Takeoff crossed or changed an occupied transit DST");

  // Check: a caller-confirmed current placement is accepted during reverse
  // traversal, before the ordinary relocation probe phase is entered.
  resetGrid(4, 1, cb);
  source = fpga::Device::current().getTile(0, 0);
  target = fpga::Device::current().getTile(3, 0);
  size_t ordinary_probes = 0;
  size_t preferred_probes = 0;
  pnr::BackwardTakeoffRoute preferred_takeoff = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 8, 4, -1,
      [&](fpga::Tile &, int, pnr::BackwardTakeoffChoice &) {
        ++ordinary_probes;
        return false;
      },
      nullptr, {}, 0, 0, 8, nullptr, nullptr,
      [&](fpga::Tile &tile, int src,
          pnr::BackwardTakeoffChoice &choice) {
        ++preferred_probes;
        if (&tile != source || src != east) {
          return false;
        }
        choice = {local, -1, -1};
        return true;
      });
  require(preferred_takeoff.success && preferred_takeoff.source_tile == source &&
              preferred_probes != 0 && ordinary_probes == 0,
          "backward routing exhausted relocation probes before accepting the "
          "current placement");

  // Clear the exclusively owned source bit only in the speculative copy. The
  // reverse route must succeed without releasing the committed live takeoff.
  resetGrid(4, 1, cb);
  source = fpga::Device::current().getTile(0, 0);
  target = fpga::Device::current().getTile(3, 0);
  require(source && target,
          "owned-prefix replacement grid is incomplete");
  source->cb.src_busy.nodes |= bit(east);
  pnr::BackwardTakeoffStateView replacement_view;
  replacement_view.emplace(source, source->cb);
  replacement_view.at(source).src_busy.nodes &= ~bit(east);
  pnr::BackwardTakeoffRoute replaceable = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 8, 4, -1,
      [&](fpga::Tile &tile, int src, pnr::BackwardTakeoffChoice &choice) {
        if (&tile != source || src != east) {
          return false;
        }
        choice = {local, -1, -1};
        return true;
      },
      nullptr, {}, std::numeric_limits<size_t>::max(), 0,
      std::numeric_limits<size_t>::max(), &replacement_view);
  require(replaceable.success && replaceable.source_tile == source &&
              (source->cb.src_busy.nodes & bit(east)) != NodeMask{},
          "ownership-aware replacement changed live state or stayed blocked");

  // Check: reverse routing first docks to the exact live anchor of a partial
  // trunk. It emits only a forked suffix and leaves the prefix lease intact.
  resetGrid(4, 1, cb);
  fpga::Tile *anchor_tile = fpga::Device::current().getTile(1, 0);
  target = fpga::Device::current().getTile(3, 0);
  require(anchor_tile && target, "partial-anchor test grid is incomplete");
  anchor_tile->cb.dst_busy.nodes |= bit(0);
  pnr::BackwardTakeoffRoute anchored = pnr::visitLanding({*target, bit(pin)},
      pnr::RouteAnchorOffsets{{{anchor_tile, 0}, 0}},
      {.max_depth = 8, .radius = 4});
  require(anchored.success && anchored.completed_from_anchor &&
              anchored.source_tile == anchor_tile &&
              anchored.fragments.size() == 4 &&
              anchored.fragments.front().from.x == 1 &&
              anchored.fragments.front().to.x == 2 &&
              anchored.fragments.front().local == 0 &&
              anchored.fragments.front().pos == 2 &&
              !anchored.fragments.front().owns_dst &&
              anchored.fragments.back().type == fpga::Wire::WIRE_TILE_PIN,
          "reverse routing did not create the exact partial-trunk suffix");
  require(anchor_tile->cb.dst_busy.nodes.testBit(0) &&
              anchor_tile->cb.src_busy.nodes == NodeMask{} &&
              target->cb.dst_busy.nodes == NodeMask{},
          "speculative partial-trunk completion changed live leases");

  // Check: one reverse traversal skips an unreachable newest anchor and
  // docks to the next retained prefix node without probing placement.
  fpga::Tile *dead_tail = fpga::Device::current().getTile(2, 0);
  require(dead_tail, "multi-anchor dead-tail tile is missing");
  pnr::RouteAnchorOffsets anchors{
      {{dead_tail, 99}, 7}, {{anchor_tile, 0}, 5}};
  anchored = pnr::visitLanding({*target, bit(pin)},
      anchors,
      {.max_depth = 8, .radius = 4});
  require(anchored.success && anchored.completed_from_anchor &&
              anchored.anchor_id == 5 && anchored.source_tile == anchor_tile &&
              anchored.anchor_candidates == 1,
          "reverse routing did not fall back from a dead tail to its live "
          "prefix anchor through the indexed numeric anchor");
}

void backward_route_seeds_only_physical_terminal_arrivals() {
  constexpr int pin = 20;
  constexpr int physical_dst = 0;
  constexpr int subtype_only_dst = 2;
  fpga::CBType cb = makeLinearDockingCrossbar();
  cb.rememberNodeName(fpga::CB_NODE_DST, subtype_only_dst,
                      "SUBTYPE_ONLY_DST");
  cb.dst_local[subtype_only_dst].nodes |= bit(pin);
  rememberConn(cb, fpga::CB_NODE_DST, subtype_only_dst,
               fpga::CB_NODE_LOCAL, pin);
  cb.rebuildOutgoingSrcs();
  resetGrid(2, 1, cb);

  fpga::Tile *source = fpga::Device::current().getTile(0, 0);
  fpga::Tile *target = fpga::Device::current().getTile(1, 0);
  require(source && target,
          "physical-terminal filtering grid is incomplete");
  target->incoming_dst_nodes = bit(physical_dst);
  target->cb.dst_busy.nodes.setBit(physical_dst);

  pnr::BackwardTakeoffRoute route = pnr::visitBackwardToTakeoff(
      *target, bit(pin), source->coord, 8, 2, -1,
      [](fpga::Tile &, int, pnr::BackwardTakeoffChoice &) { return false; });

  // The free subtype-only DST is not an arrival at this coordinate. Reverse
  // routing must not seed it after the sole physical terminal is occupied.
  require(!route.success && route.expanded == 0 && route.incoming_edges == 0,
          "backward routing seeded a nonphysical terminal destination");
}

// Reject a cycle and observe simultaneous leases of a LOCAL and JOINT with the same ID.
// Called by main() in the aggregate and backward_endpoint_leases regressions.
void backward_anchor_masks_bound_local_bridge_cycles() {
  constexpr int anchor_dst = 7, relay_dst = 20, sink_dst = 21, pin = 50;
  constexpr int relay_local = 30, relay_joint = 30;
  const int anchor_src = encodedJump(1, 0, 0);
  const int relay_src = encodedJump(1, 0, 1);
  for (bool wide : {false, true}) {
    for (bool open : {false, true}) {
      fpga::CBType cb;
      cb.type_id = cb.base_type_id = 0;
      cb.dst_src[anchor_dst].nodes.setBit(anchor_src);
      rememberJumpTarget(cb, anchor_src, relay_dst, {1, 0});
      cb.local_src[relay_local].nodes.setBit(relay_src);
      cb.local_joint[relay_local].nodes.setBit(relay_joint);
      cb.joint_local[relay_joint].nodes.setBit(relay_local);
      if (open)
        cb.dst_joint[relay_dst].nodes.setBit(relay_joint);
      rememberJumpTarget(cb, relay_src, sink_dst, {1, 0});
      cb.dst_local[sink_dst].nodes.setBit(pin);
      if (wide)
        for (int local = 0; local < 270; ++local)
          cb.local_input_nodes.setBit(local);
      cb.rebuildOutgoingSrcs();
      require(cb.size == wide, "typed bridge did not select the requested mask width");

      const auto tiles = resetGrid(3, 1, cb);
      auto &anchor = *tiles[0];
      auto &relay = *tiles[1];
      auto &target = *tiles[2];
      anchor.cb.dst_busy.nodes.setBit(anchor_dst);
      int cancellation_checks = 0;
      bool saw_bridge = false;
      const auto result = pnr::visitLanding({target, bit(pin)},
          pnr::RouteAnchorOffsets{{{&anchor, anchor_dst}, 0}},
          {.max_depth = 5, .radius = 3,
              .cancel = [&] {
            saw_bridge |= relay.cb.joint_busy.nodes.testBit(relay_joint) &&
                          relay.cb.local_busy.nodes.testBit(relay_local) &&
                          relay.cb.src_busy.nodes.testBit(relay_src);
            return ++cancellation_checks >= 64;
          }});
      require(saw_bridge, "reverse search did not hold LOCAL and JOINT leases together");
      require(cancellation_checks < 64 && result.success == open,
              "backward RouteEndpoints did not exhaust the cycle or lost its legal exit");
      if (open)
        require(result.completed_from_anchor &&
                    std::ranges::any_of(result.fragments, [&](const fpga::Wire &wire) {
                      return wire.type == fpga::Wire::WIRE_ROUTE_EDGE &&
                          wire.from == relay.coord && wire.to == relay.coord &&
                          wire.from_node_type == fpga::CB_NODE_JOINT &&
                          wire.from_node == relay_joint &&
                          wire.to_node_type == fpga::CB_NODE_LOCAL &&
                          wire.to_node == relay_local;
                    }),
                "RouteEndpoints lost the typed bridge whose LOCAL and JOINT share a number");
      require(relay.cb.local_busy.nodes == NodeMask{} &&
                  relay.cb.joint_busy.nodes == NodeMask{} &&
                  anchor.cb.dst_busy.nodes == bit(anchor_dst),
              "backward RouteEndpoints path marks changed live leases");
    }
  }
}


void backward_anchor_search_does_not_starve_free_terminal_entries() {
  constexpr int pin = 20;
  const int long_src = encodedJump(1, 0, 1);
  fpga::CBType cb = makeLinearDockingCrossbar();
  cb.rememberNodeName(fpga::CB_NODE_DST, 1, "LONG_ENTRY");
  cb.rememberNodeName(fpga::CB_NODE_SRC, long_src, "LONG_EXIT");
  cb.dst_src[1].nodes |= bit(long_src);
  cb.dst_local[1].nodes |= bit(pin);
  rememberJumpTarget(cb, long_src, 1, {1, 0});
  cb.rebuildOutgoingSrcs();
  resetGrid(12, 1, cb);
  auto *anchor = fpga::Device::current().getTile(10, 0);
  auto *target = fpga::Device::current().getTile(11, 0);
  anchor->cb.dst_busy.nodes.setBit(0);
  pnr::RouteAnchorOffsets anchors{{{anchor, 0}, 7}};

  // Both target entries are free. Entry 1 leads down a long lane that cannot
  // join the anchor; entry 0 joins it in one hop. DFS used to exhaust lane 1
  // first, starving the usable entry even though it was already discovered.
  auto route = pnr::visitLanding({*target, bit(pin)},
      anchors,
      {.max_depth = 0, .radius = 12, .max_expansions = 2});
  require(route.success && route.anchor_id == 7 && route.expanded <= 2,
          "a long reverse branch starved a free one-hop terminal entry");
  // The accepted suffix is short, forward-ordered, and speculative: the
  // retained trunk lease is unchanged and no new SRC/DST has been leased.
  require(route.fragments.size() == 3 &&
              route.fragments.front().from == anchor->coord &&
              route.fragments.front().to == target->coord &&
              anchor->cb.dst_busy.nodes == bit(0) &&
              anchor->cb.src_busy.nodes == NodeMask{} &&
              target->cb.dst_busy.nodes == NodeMask{},
          "backward entry scheduling damaged the suffix or live leases");
}

void moving_input_proof_reuses_private_prefix_after_sink_move() {
  constexpr int pin = 20;
  fpga::CBType cb = makeLinearDockingCrossbar();
  resetGrid(5, 1, cb);
  auto *anchor_tile = fpga::Device::current().getTile(2, 0);
  auto *target_tile = fpga::Device::current().getTile(4, 0);
  std::vector<fpga::Wire> old_route(4);
  old_route[0].type = fpga::Wire::WIRE_TILE_PIN;
  old_route[0].from = old_route[0].to = {1, 0};
  old_route[1].from = {1, 0};
  old_route[1].to = {2, 0};
  old_route[1].jump = encodedJump(1, 0);
  old_route[1].dst = 0;
  old_route[2].from = old_route[2].to = {2, 0};
  old_route[2].local = 0;
  old_route[2].dst = pin;
  old_route[3].type = fpga::Wire::WIRE_TILE_PIN;
  old_route[3].from = old_route[3].to = {2, 0};
  old_route[3].local = pin;

  // The old input has no sibling. Its driver takeoff stays occupied, so only
  // its own surviving fabric prefix can supply the new input suffix.
  anchor_tile->cb.dst_busy.nodes.setBit(0);
  pnr::RouteAnchorOffsets anchors;
  size_t prefix = fpga::retainedRoutePrefixSize(old_route, false, true);
  for (size_t i = 0; i < prefix; ++i) {
    const auto &wire = old_route[i];
    if (wire.type == fpga::Wire::WIRE_CROSSBAR && wire.dst >= 0) {
      anchors.try_emplace(
          std::pair{fpga::Device::current().getTile(wire.to.x, wire.to.y), wire.dst},
          i + 1);
    }
  }
  require(anchors.size() == 1 && anchors.begin()->first.second == 0,
          "input anchors lost the private prefix or included the old terminal");
  auto reject_second_takeoff = [](fpga::Tile &, int,
                                  pnr::BackwardTakeoffChoice &) { return false; };
  auto proof = pnr::visitBackwardToInput(*target_tile, bit(pin), {1, 0}, 5,
                                        reject_second_takeoff, nullptr, {},
                                        nullptr, &anchors);
  // Check: a complete suffix is found without allocating a second takeoff or
  // changing the retained anchor and the candidate's live resource masks.
  require(proof.success && proof.completed_from_anchor && proof.anchor_id == 2 &&
              proof.fragments.front().from == anchor_tile->coord &&
              proof.fragments.back().local == pin &&
              anchor_tile->cb.dst_busy.nodes == bit(0) &&
              anchor_tile->cb.src_busy.nodes == NodeMask{} &&
              target_tile->cb.dst_busy.nodes == NodeMask{},
          "moving input proof failed to reuse the sole surviving prefix");
}

// Compare a capped walk, its deepest failure evidence, and the complete linear route.
// Called by main() for the RouteEndpoints test.
void moving_input_proof_does_not_mistake_expansion_limit_for_no_path() {
  constexpr int pin = 20;
  constexpr int width = 4102;
  fpga::CBType cb = makeLinearDockingCrossbar();
  resetGrid(width, 1, cb);
  auto *anchor = fpga::Device::current().getTile(0, 0);
  auto *target = fpga::Device::current().getTile(width - 1, 0);
  anchor->cb.dst_busy.nodes.setBit(0);
  pnr::RouteAnchorOffsets anchors{{{anchor, 0}, 1}};
  // Reproduce the previous cutoff: the only path is valid, but its retained
  // anchor is beyond expansion 4096. A bounded miss is not exhausted topology.
  auto bounded = pnr::visitLanding({*target, bit(pin)},
      anchors,
      {.max_depth = 0, .radius = width, .max_expansions = 4096});
  require(!bounded.success && bounded.expansion_limit_reached &&
              bounded.remaining_frontier > 0,
          "input budget regression did not reproduce the unfinished search");
  require(bounded.failure_tile &&
              bounded.diagnostic_fragments.size() == size_t(bounded.diagnostic_depth) + 2 &&
              bounded.diagnostic_fragments.front().from == bounded.failure_tile->coord &&
              bounded.diagnostic_fragments.back().local == pin,
          "the capped backward search did not report its deepest suffix");
  auto proof = pnr::visitBackwardToInput(*target, bit(pin), anchor->coord,
                                        width, {}, nullptr, {}, nullptr, &anchors);
  require(proof.success && proof.completed_from_anchor && proof.expanded > 4096 &&
              !proof.expansion_limit_reached,
          "input validation still rejects a reachable driver at a fixed cutoff");
  // Check: removing the local cutoff does not remove the stage's cancellation.
  size_t polls = 0;
  auto cancelled = pnr::visitBackwardToInput(
      *target, bit(pin), anchor->coord, width, {}, nullptr,
      [&]() { return ++polls > 3; }, nullptr, &anchors);
  require(!cancelled.success && cancelled.expanded <= 3 &&
              anchor->cb.dst_busy.nodes == bit(0) && target->cb.dst_busy.nodes == NodeMask{},
          "input proof ignored cancellation or modified live leases");
}

void moving_input_proof_keeps_its_incomplete_owned_prefix() {
  constexpr int pin = 20;
  fpga::CBType cb = makeLinearDockingCrossbar();
  resetGrid(5, 1, cb);
  auto *driver = fpga::Device::current().getTile(1, 0);
  auto *anchor = fpga::Device::current().getTile(2, 0);
  auto *target = fpga::Device::current().getTile(4, 0);
  const int src = encodedJump(1, 0);
  std::vector<fpga::Wire> partial(2);
  partial[0].type = fpga::Wire::WIRE_TILE_PIN;
  partial[0].from = partial[0].to = driver->coord;
  partial[1].from = driver->coord;
  partial[1].to = anchor->coord;
  partial[1].jump = src;
  partial[1].dst = 0;
  driver->cb.src_busy.nodes.setBit(src);
  anchor->cb.dst_busy.nodes.setBit(0);

  // Reproduce source-moving input validation: this input's takeoff and
  // anchor are leased, but the route never reached its old destination.
  pnr::RouteAnchorOffsets anchors;
  if (pnr::movingInputMayReuseRoute(true, false, false, true)) {
    const size_t keep = fpga::retainedRoutePrefixSize(partial, false, true);
    require(keep == partial.size(), "Moving truncated an unfinished input prefix");
    anchors.try_emplace(std::pair{anchor, 0}, keep);
  }
  size_t takeoff_probes = 0;
  auto proof = pnr::visitBackwardToInput(*target, bit(pin), driver->coord, 5,
      [&](fpga::Tile &tile, int, pnr::BackwardTakeoffChoice &) {
        if (&tile == driver) {
          ++takeoff_probes;
        }
        return false;
      }, nullptr, {}, nullptr, &anchors);

  // The production eligibility rule must expose the owned partial anchor;
  // otherwise backward search needlessly requests a second occupied takeoff.
  require(proof.success && proof.completed_from_anchor && proof.anchor_id == 2 &&
              takeoff_probes == 0 && proof.fragments.front().from == anchor->coord &&
              proof.fragments.back().local == pin,
          "Moving ignored its incomplete input prefix and requested a second takeoff");
  // The proof is speculative: both old leases survive and no suffix is leased.
  require(driver->cb.src_busy.nodes == bit(src) && anchor->cb.dst_busy.nodes == bit(0) &&
              anchor->cb.src_busy.nodes == NodeMask{} && target->cb.dst_busy.nodes == NodeMask{},
          "Moving input proof changed live ownership");
  // Do not extend this exception to incomplete siblings or moving drivers.
  require(!pnr::movingInputMayReuseRoute(false, false, false, false) &&
              !pnr::movingInputMayReuseRoute(true, false, true, true) &&
              !pnr::movingInputMayReuseRoute(false, true, false, true) &&
              pnr::movingInputMayReuseRoute(false, true, false, false),
          "Moving input anchors admitted an invalidated or unfinished sibling route");
}

void backward_failure_reports_last_congestion_with_connected_path() {
  auto cb = makeLinearDockingCrossbar();
  resetGrid(5, 1, cb);
  auto &device = fpga::Device::current();
  auto *blocked = device.getTile(1, 0);
  auto *target = device.getTile(4, 0);
  const int src = encodedJump(1, 0);
  blocked->cb.src_busy.nodes.setBit(src);
  auto result = pnr::visitBackwardToTakeoff(
      *target, bit(20), {0, 0}, 0, 5, 0,
      [](fpga::Tile &, int, pnr::BackwardTakeoffChoice &) { return false; });
  // The blocked predecessor is the congestion tile, not the free frontier
  // where reverse expansion stopped. Include that unleased attempted hop.
  require(!result.success && result.failure_tile == blocked &&
              result.failure_dst == 0 && !result.diagnostic_fragments.empty() &&
              result.diagnostic_fragments.front().from == blocked->coord &&
              result.diagnostic_fragments.front().jump == src &&
              result.diagnostic_fragments.back().from == target->coord,
          "backward failure lost its last congestion or connected suffix");
  // Failure diagnostics must not reserve speculative hops or clear blockers.
  for (auto &tile : device.tile_grid) {
    require(tile.cb.src_busy.nodes == (&tile == blocked ? bit(src) : NodeMask{}) &&
                tile.cb.dst_busy.nodes == NodeMask{},
            "backward failure visualization modified live leases");
  }
}

void moving_source_backward_endpoint_preserves_partial_prefix() {
  constexpr int dst = 0;
  constexpr int pin = 20;
  fpga::CBType cb = makeLinearDockingCrossbar();
  resetGrid(5, 1, cb);

  fpga::Tile *anchor_tile = fpga::Device::current().getTile(1, 0);
  fpga::Tile *target_tile = fpga::Device::current().getTile(4, 0);
  require(anchor_tile && target_tile,
          "Moving Trunks backward-search grid is incomplete");

  // Emulate the useful anchor owned by an incomplete Generic trunk. Moving
  // Sources must dock its destination-side search here without releasing it.
  anchor_tile->cb.dst_busy.nodes |= bit(dst);
  pnr::RouteAnchorOffsets anchors{
      {{anchor_tile, dst}, 3}};
  pnr::BackwardTakeoffRoute suffix = pnr::visitLanding({*target_tile, bit(pin)},
      anchors,
      {.max_depth = 8, .radius = 5});

  // Check: the reverse route joins the retained prefix and emits only the
  // forward-ordered suffix from that anchor to the destination pin.
  require(suffix.success && suffix.completed_from_anchor &&
              suffix.anchor_id == 3 && suffix.source_tile == anchor_tile &&
              !suffix.fragments.empty() &&
              suffix.fragments.front().from == anchor_tile->coord &&
              suffix.fragments.back().type == fpga::Wire::WIRE_TILE_PIN &&
              suffix.fragments.back().local == pin,
          "Moving Trunks failed to dock backward to its Generic prefix");

  // Check: speculative backward search does not release or duplicate the
  // live anchor lease before the suffix is committed by RouteDesign.
  require(anchor_tile->cb.dst_busy.nodes.testBit(dst) &&
              anchor_tile->cb.src_busy.nodes == NodeMask{} &&
              target_tile->cb.dst_busy.nodes == NodeMask{},
          "Moving Trunks backward search changed live prefix leases");
}

// Check reverse search and materialized routes at the three-visit limit.
// Called by the aggregate search test.
// Each wire records an independent Crossbar entrance.
void combinatorial_search_allows_three_tile_visits_and_rejects_fourth() {
  constexpr int pin = 20;
  fpga::CBType cb = makeRevisitingBackwardCrossbar();
  resetGrid(2, 1, cb);
  fpga::Tile *left = fpga::Device::current().getTile(0, 0);
  fpga::Tile *right = fpga::Device::current().getTile(1, 0);
  require(left && right, "combinatorial revisit grid is incomplete");

  // The chain alternates between right and left through distinct destination nodes.
  // Each Tile accepts three visits before the fourth visit to the right Tile is rejected.
  pnr::BackwardTakeoffRoute route = pnr::visitBackwardToTakeoff(
      *right, bit(pin), left->coord, 0, 2, -1,
      [](fpga::Tile &, int, pnr::BackwardTakeoffChoice &) { return false; },
      nullptr, {}, 0, 0, 64);
  require(!route.success && route.expanded == 6 &&
              route.tile_visit_reject_count > 0 &&
              route.remaining_frontier == 0,
          "backward combinatorial search did not stop before the fourth "
          "visit to a Crossbar");

  std::vector<fpga::Wire> valid(5);
  for (size_t index = 0; index < valid.size(); ++index) {
    valid[index].from = (index % 2 == 0 ? left : right)->coord;
    valid[index].to = (index % 2 == 0 ? right : left)->coord;
  }
  require(pnr::combinatorialRouteVisitsValid(valid),
          "combinatorial route rejected a legal third Crossbar visit");

  fpga::Wire fourth_left;
  fourth_left.from = right->coord;
  fourth_left.to = left->coord;
  valid.push_back(fourth_left);
  require(!pnr::combinatorialRouteVisitsValid(valid),
          "combinatorial route accepted a fourth Crossbar visit");
}

void backward_anchor_chooses_short_route(unsigned seed, int rotation,
                                         bool block_short_route) {
  auto &device = fpga::Device::current();
  device.tile_grid.clear();
  device.cb_types.clear();
  device.grid_spec.size = {5, 5};
  device.size_width = device.size_height = 5;
  device.tile_grid.resize(25);
  std::mt19937 rng(seed);
  constexpr int dst = 17, pin = 23;
  auto rotate = [&](fpga::Coord c) {
    for (int i = 0; i < rotation; ++i) c = {4 - c.y, c.x};
    return c;
  };
  for (int i = 0; i < 25; ++i) {
    auto &cb = device.cb_types.emplace_back();
    cb.name = "matrix_" + std::to_string(rng());
    cb.type_id = cb.base_type_id = i;
    cb.rememberNodeName(fpga::CB_NODE_DST, dst, "node_" + std::to_string(rng()));
    cb.rememberNodeName(fpga::CB_NODE_LOCAL, pin, "node_" + std::to_string(rng()));
  }
  for (int i = 0; i < 25; ++i) {
    auto &tile = device.tile_grid[i];
    tile.coord = {i % 5, i / 5};
    tile.cb_coord = tile.name = tile.coord;
    tile.cb_type = &device.cb_types[i];
    tile.cb.type = tile.cb_type;
  }
  auto tile_at = [&](fpga::Coord c) {
    c = rotate(c);
    return device.getTile(c.x, c.y);
  };
  int next_src = 100;
  auto edge = [&](fpga::Coord from, fpga::Coord to) {
    auto *a = tile_at(from), *b = tile_at(to);
    auto &cb = *a->cb_type;
    int src = next_src++;
    cb.rememberNodeName(fpga::CB_NODE_SRC, src, "node_" + std::to_string(rng()));
    cb.dst_src[dst].nodes |= bit(src);
    rememberJumpTarget(cb, src, dst, b->coord - a->coord, b->cb_type->type_id);
    rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_SRC, src);
  };
  // Backward traversal sees the long corridor in the anchor's preferred
  // direction first. A different incoming edge reaches the same anchor in
  // three hops. Both corridors are genuinely connected and legally leasable.
  std::vector<fpga::Coord> long_path{
      {0,2}, {0,3}, {0,4}, {1,4}, {2,4}, {2,3}, {2,2}, {3,2}, {4,2}};
  for (size_t i = 1; i < long_path.size(); ++i) edge(long_path[i-1], long_path[i]);
  edge({0,2}, {3,1});
  edge({3,1}, {3,2});
  auto *anchor = tile_at({0,2}), *target = tile_at({4,2});
  target->cb_type->dst_local[dst].nodes |= bit(pin);
  rememberConn(*target->cb_type, fpga::CB_NODE_DST, dst, fpga::CB_NODE_LOCAL, pin);
  for (auto &cb : device.cb_types) cb.rebuildOutgoingSrcs();
  anchor->cb.dst_busy.nodes |= bit(dst);
  if (block_short_route) tile_at({3,1})->cb.dst_busy.nodes |= bit(dst);
  auto limited = pnr::visitLanding({*target, bit(pin)},
      pnr::RouteAnchorOffsets{{{anchor, dst}, 0}},
      {.max_depth = 0, .radius = 6, .max_expansions = 1});
  require(!limited.success && limited.expansion_limit_reached &&
              limited.expanded == 1 && limited.remaining_frontier == 1,
          "breadth-first anchor search lost its expansion limit or frontier count");
  auto result = pnr::visitLanding({*target, bit(pin)},
      pnr::RouteAnchorOffsets{{{anchor, dst}, 0}},
      {.max_depth = 0, .radius = 6});
  require(result.success && result.completed_from_anchor,
          "reverse anchor search failed with a known free corridor");
  require(result.fragments.size() == (block_short_route ? 10u : 5u),
          "reverse anchor search committed the long detour before the short free corridor");
  for (const auto &tile : device.tile_grid) {
    require(tile.cb.src_busy.nodes == NodeMask{} && tile.cb.joint_busy.nodes == NodeMask{} &&
                tile.cb.local_busy.nodes == NodeMask{} &&
                tile.pin_state.leased_nodes == NodeMask{},
            "speculative anchor search modified live resource leases");
    NodeMask expected = &tile == anchor || (block_short_route && &tile == tile_at({3,1}))
                            ? bit(dst) : NodeMask{};
    require(tile.cb.dst_busy.nodes == expected, "anchor search changed a live destination lease");
  }
}

// Reject different-ID SRC-to-DST self-anchors and trace the legal inter-Tile relay.
// Called by the RouteEndpoints regression executable for one and two relay hops.
void endpoint_rejects_same_tile_jump(int relay_hops) {
  fpga::CBType cb;
  cb.name = "RELAY_MATRIX";
  cb.type_id = 0;
  const int enter_src = encodedJump(1, 0, 0);
  const int exit_src = encodedJump(1, 0, 1);
  const int terminal_dst = relay_hops + 2;
  constexpr int self_anchor = 40;
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, 20, "sink_q");
  for (int dst = 0; dst <= terminal_dst; ++dst)
    cb.rememberNodeName(fpga::CB_NODE_DST, dst, "arrival_" + std::to_string(dst));
  cb.rememberNodeName(fpga::CB_NODE_SRC, enter_src, "launch_q");
  cb.rememberNodeName(fpga::CB_NODE_SRC, exit_src, "launch_r");
  cb.rememberNodeName(fpga::CB_NODE_DST, self_anchor, "arrival_40");
  cb.dst_src[0].nodes = bit(enter_src);
  rememberJumpTarget(cb, enter_src, 1, {1, 0});
  rememberConn(cb, fpga::CB_NODE_DST, 0, fpga::CB_NODE_SRC, enter_src);
  for (int i = 0; i < relay_hops; ++i) {
    int src = 16 + i;
    cb.rememberNodeName(fpga::CB_NODE_SRC, src, "relay_" + std::to_string(i));
    cb.rememberNodeName(fpga::CB_NODE_DST, i + 2, "relay_" + std::to_string(i));
    cb.dst_src[i + 1].nodes = bit(src);
    rememberJumpTarget(cb, src, self_anchor, {0, 0});
    rememberJumpTarget(cb, src, i + 2, {1, 0});
    rememberConn(cb, fpga::CB_NODE_DST, i + 1, fpga::CB_NODE_SRC, src);
  }
  cb.dst_src[relay_hops + 1].nodes = bit(exit_src);
  rememberJumpTarget(cb, exit_src, terminal_dst, {1, 0});
  rememberConn(cb, fpga::CB_NODE_DST, relay_hops + 1, fpga::CB_NODE_SRC, exit_src);
  cb.dst_local[self_anchor].nodes = bit(20);
  rememberConn(cb, fpga::CB_NODE_DST, self_anchor, fpga::CB_NODE_LOCAL, 20);
  cb.rememberNodeName(fpga::CB_NODE_JOINT, 11, "joint_q");
  cb.rememberNodeName(fpga::CB_NODE_JOINT, 12, "joint_r");
  cb.dst_joint[terminal_dst].nodes = bit(11);
  cb.joint_joint[11].nodes = bit(12);
  cb.joint_local[12].nodes = bit(20);
  rememberConn(cb, fpga::CB_NODE_DST, terminal_dst, fpga::CB_NODE_JOINT, 11);
  rememberConn(cb, fpga::CB_NODE_JOINT, 11, fpga::CB_NODE_JOINT, 12);
  rememberConn(cb, fpga::CB_NODE_JOINT, 12, fpga::CB_NODE_LOCAL, 20);
  cb.rebuildOutgoingSrcs();
  resetGrid(relay_hops + 3, 1, cb);
  auto &device = fpga::Device::current();
  auto &start = *device.getTile(0, 0);
  auto &middle = *device.getTile(1, 0);
  auto &next = *device.getTile(2, 0);
  auto &target = *device.getTile(relay_hops + 2, 0);
  auto anchors = device.resolveJumpTargets(middle, 16);
  require(anchors.size() == 1 && anchors.front().tile == &next &&
              anchors.front().dst_node == 2,
          "forward lookup resolved a same-Tile anchor or lost the inter-Tile alternative");
  auto index = pnr::buildBackwardResolveIndex(device, target.coord, 5);
  auto self_sources = pnr::resolveBackwardSources(index, {1, 0, self_anchor});
  require(!self_sources || self_sources->empty(),
          "reverse lookup indexed the same-Tile anchor");
  auto incoming = pnr::resolveBackwardSources(index, {2, 0, 2});
  require(incoming && incoming->size() == 1 && incoming->front().tile == &middle &&
              incoming->front().src == 16,
          "reverse index lost the inter-Tile relay");
  auto forward = pnr::visitLanding({target, bit(20)},
      pnr::LandingAnchor{start, 0, "arrival_0"},
      {.max_depth = 12, .radius = 5});
  require(forward.success && forward.fragments.size() == size_t(relay_hops + 4),
          "forward RouteEndpoints lost the inter-Tile relay");
  auto reverse = pnr::visitLanding({target, bit(20)},
      pnr::RouteAnchorOffsets{{{&start, 0}, 0}},
      {.max_depth = 12, .radius = 5});
  require(reverse.success && reverse.fragments.size() == forward.fragments.size(),
          "reverse RouteEndpoints lost the inter-Tile relay");
  require(reverse.fragments[reverse.fragments.size() - 2].joint == 12 &&
              reverse.fragments[reverse.fragments.size() - 2].joint2 == 11,
          "continuity route lost its two terminal joints");
  // Either role of the physical jump can prevent a competing route.
  for (int role = 0; role < 2; ++role) {
    middle.cb = {};
    next.cb = {};
    if (role == 0) middle.cb.src_busy.nodes = bit(16);
    else next.cb.dst_busy.nodes = bit(2);
    auto blocked = pnr::visitLanding({target, bit(20)},
        pnr::RouteAnchorOffsets{{{&start, 0}, 0}},
        {.max_depth = 12, .radius = 5});
    require(!blocked.success, "continuity search ignored an occupied wire role");
    require(middle.cb.src_busy.nodes == (role == 0 ? bit(16) : NodeMask{}) &&
                next.cb.dst_busy.nodes == (role == 1 ? bit(2) : NodeMask{}),
            "speculative continuity search changed occupancy");
  }
}







// No DST feeds the source's exit: only the requested output LOCAL can
// complete the reverse search. Include a same-numbered leased DST to catch
// accidental LOCAL/DST aliasing and a two-JOINT Takeoff variant.
// RouteEndpoints must find the two-hop attachment in a dense matrix without
// flooding the reverse component. Count expansions, not elapsed time.
void landing_dense_source_local(int rotation, int width) {
  auto rotate = [&](fpga::Coord delta) {
    for (int i = 0; i < rotation; ++i) delta = {-delta.y, delta.x};
    return delta;
  };
  fpga::CBType cb;
  cb.type_id = 0;
  cb.name = "DENSE_LOCAL_MATRIX";
  constexpr int output = 7, input = 20;
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, output, "launch");
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, input, "receive");
  const std::array<fpga::Coord, 4> deltas{{{4, 0}, {0, 4}, {-4, 0}, {0, -4}}};
  for (int i = 0; i < width; ++i) {
    cb.rememberNodeName(fpga::CB_NODE_SRC, i, "exit_" + std::to_string(i));
    cb.rememberNodeName(fpga::CB_NODE_DST, i, "arrival_" + std::to_string(i));
    rememberJumpTarget(cb, i, i, rotate(deltas[i * 4 / width]));
    cb.dst_local[i].nodes = bit(input);
    rememberConn(cb, fpga::CB_NODE_DST, i, fpga::CB_NODE_LOCAL, input);
  }
  for (int dst = 0; dst < width; ++dst)
    for (int src = 0; src < width; ++src) {
      cb.dst_src[dst].nodes.setBit(src);
      rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_SRC, src);
    }
  cb.local_src[output].nodes = bit(0);
  rememberConn(cb, fpga::CB_NODE_LOCAL, output, fpga::CB_NODE_SRC, 0);
  cb.rebuildOutgoingSrcs();
  auto tiles = resetGrid(13, 13, cb);
  auto &device = fpga::Device::current();
  auto &source = *device.getTile(6, 6);
  auto delta = rotate({4, 4});
  auto &target = *device.getTile(6 + delta.x, 6 + delta.y);
  source.cb.dst_busy.nodes = bit(output); // LOCAL and DST namespaces must not alias.
  source.cb.local_busy.nodes = bit(output); // A sibling already uses this output.
  source.cb.src_deadend.nodes = bit(0);
  const auto marked = pnr::visitLanding({target, bit(input)},
      pnr::LandingAnchor{.tile = source, .node = output, .wire = "launch", .source_local = true},
      {.radius = 5});
  require(marked.success && marked.forward_push_count == 0 &&
              source.cb.src_deadend.nodes.testBit(0),
          "Landing failed reverse completion or forward-filtered SRC handling");
  source.cb.src_deadend.nodes = {};
  auto result = pnr::visitLanding({target, bit(input)},
      pnr::LandingAnchor{.tile = source, .node = output, .wire = "launch", .source_local = true},
      {.radius = 5});
  require(result.success && result.fragments.size() == 4 &&
              result.fragments.front().pos == 0 &&
              result.fragments.front().local == output &&
              result.fragments.front().jump == 0 &&
              result.fragments.back().local == input,
          "dense source-local RouteEndpoints lost the two-hop route");
  require(result.backward_pop_count <= 8 && result.forward_pop_count <= 8 &&
              result.backward_push_count <= 2 * width,
          "dense source-local RouteEndpoints flooded the backward component: pops=" +
              std::to_string(result.backward_pop_count) + " pushes=" +
              std::to_string(result.backward_push_count));
  for (auto *tile : tiles)
    require(tile->cb.src_busy.nodes == NodeMask{} && tile->cb.joint_busy.nodes == NodeMask{} &&
                tile->cb.dst_busy.nodes == (tile == &source ? bit(output) : NodeMask{}) &&
                tile->cb.local_busy.nodes == (tile == &source ? bit(output) : NodeMask{}) &&
                !tile->isPinNodeLeased(input),
            "dense source-local search changed live leases");
}



// Verify the report includes incoming JUMPs outside the requested radius and identifies actual blockers.
// Called by the endpoint_search aggregate.
void backward_failure_report_explains_incoming_blockers() {
  fpga::CBType cb = makeLinearDockingCrossbar();
  resetGrid(2, 1, cb);
  auto &device = fpga::Device::current();
  auto &source = *device.getTile(0, 0);
  auto &target = *device.getTile(1, 0);
  auto index = pnr::buildBackwardResolveIndex(device, target.coord, 2);
  const int src = encodedJump(1, 0);
  for (int blocker = 0; blocker < 3; ++blocker) {
    source.cb = {};
    if (blocker == 1) source.cb.src_busy.nodes = bit(src);
    if (blocker == 2) source.cb.dst_busy.nodes = bit(0);
    std::ostringstream out;
    pnr::dumpBackwardTerminalReport(target, bit(20), index, 0, {}, out);
    const auto text = out.str();
    require(text.find("terminal_free=1") != std::string::npos,
            "incoming blocker incorrectly hid the free terminal");
    require(text.find("INCOMING tile=(0,0)") != std::string::npos &&
                text.find("in_docking_window=0") != std::string::npos,
            "failure report hid an incoming source outside the requested radius");
    require(text.find(blocker ? "free_first_hops=0" : "free_first_hops=1") !=
                std::string::npos,
            "failure report misclassified the previous DST/SRC lease");
    require(!blocker || text.find("status=UNOWNED_LEASE") != std::string::npos,
            "failure report failed to verify a blocker with no live owner");
    require(source.cb.src_busy.nodes == (blocker == 1 ? bit(src) : NodeMask{}) &&
                source.cb.dst_busy.nodes == (blocker == 2 ? bit(0) : NodeMask{}) &&
                target.cb.local_busy.nodes == NodeMask{},
            "failure report mutated routing leases");
  }
}

void backward_failure_report_prints_second_terminal_joint() {
  fpga::CBType cb = makeTwoJointTerminalCrossbar();
  resetGrid(1, 1, cb);
  auto &target = *fpga::Device::current().getTile(0, 0);
  target.cb.joint_busy.nodes = bit(11);
  pnr::BackwardResolveIndex index;
  std::ostringstream out;
  pnr::dumpBackwardTerminalReport(target, bit(20), index, 5, {}, out);
  const auto text = out.str();
  const std::string *name = cb.nodeName(fpga::CB_NODE_JOINT, 11);
  require(name && text.find("joint2=11[" + *name + "] busy=1") != std::string::npos &&
              text.find("terminal_free=0") != std::string::npos &&
              text.find("NO_INCOMING_SRC") != std::string::npos,
          "failure report omitted the second joint or absent incoming topology");
  require(target.cb.joint_busy.nodes == bit(11), "report changed the joint lease");
}

} // namespace

// Verify backward RouteEndpoints reaches the in-window predecessor after lower-numbered decoys.
// Used by the aggregate RouteEndpoints test.
void endpoint_checks_late_join_after_all_predecessors()
{
  for (int decoys : {31, 32, 33, 40}) {
    fpga::CBType cb{};
    cb.name = "QUOTA_JOIN";
    cb.type_id = 0;
    constexpr int reached_dst = 3840;
    constexpr int incoming_dst = 80;
    constexpr int terminal_dst = 81;
    constexpr int incoming_src = 88;
    constexpr int continuation_src = 89;
    constexpr int pin = 200;
    for (int dst = 0; dst < decoys; ++dst) {
      cb.rememberNodeName(fpga::CB_NODE_DST, dst, "DECOY_" + std::to_string(dst));
      cb.dst_src[dst].nodes.setBit(incoming_src);
      rememberConn(cb, fpga::CB_NODE_DST, dst, fpga::CB_NODE_SRC, incoming_src);
    }
    cb.rememberNodeName(fpga::CB_NODE_DST, reached_dst, "REACHED_937");
    cb.rememberNodeName(fpga::CB_NODE_DST, incoming_dst, "ARRIVAL_563");
    cb.rememberNodeName(fpga::CB_NODE_DST, terminal_dst, "TERMINAL_821");
    cb.rememberNodeName(fpga::CB_NODE_SRC, incoming_src, "EXIT_419");
    cb.rememberNodeName(fpga::CB_NODE_SRC, continuation_src, "CONTINUATION_277");
    cb.rememberNodeName(fpga::CB_NODE_LOCAL, pin, "INPUT_613");
    cb.dst_src[reached_dst].nodes.setBit(incoming_src);
    cb.dst_src[incoming_dst].nodes.setBit(continuation_src);
    cb.dst_local[terminal_dst].nodes.setBit(pin);
    rememberConn(cb, fpga::CB_NODE_DST, reached_dst, fpga::CB_NODE_SRC, incoming_src);
    rememberConn(cb, fpga::CB_NODE_DST, incoming_dst, fpga::CB_NODE_SRC, continuation_src);
    rememberConn(cb, fpga::CB_NODE_DST, terminal_dst, fpga::CB_NODE_LOCAL, pin);
    rememberJumpTarget(cb, incoming_src, incoming_dst, {1, 0});
    rememberJumpTarget(cb, continuation_src, terminal_dst, {4, 0});
    cb.rebuildOutgoingSrcs();
    auto tiles = resetGrid(6, 1, cb);
    auto *source = tiles[0], *middle = tiles[1], *target = tiles.back();
    source->cb.dst_busy.nodes.setBit(reached_dst); // retained routed branch
    const auto source_before = source->cb, target_before = target->cb;
    auto unchanged = [&]() {
      require(source->cb.src_busy.nodes == source_before.src_busy.nodes &&
                  source->cb.dst_busy.nodes == source_before.dst_busy.nodes &&
                  target->cb.src_busy.nodes == target_before.src_busy.nodes &&
                  target->cb.dst_busy.nodes == target_before.dst_busy.nodes &&
                  target->cb.local_busy.nodes == target_before.local_busy.nodes &&
                  !target->isPinNodeLeased(pin),
              "late-join probing mutated live leases");
    };
    const auto result = pnr::visitLanding({*target, bit(pin)},
        pnr::LandingAnchor{*source, reached_dst, "REACHED_937"},
        {.max_depth = 4, .radius = 5, .trace_backward_attempts = true});
    require(result.success && result.fragments.size() == 4 &&
                result.fragments[0].local == reached_dst &&
                result.fragments[0].jump == incoming_src &&
                result.fragments[1].from == middle->coord &&
                result.fragments[1].jump == continuation_src &&
                result.fragments.back().local == pin,
            "backward search missed the complete path after the decoys");
    require(result.backward_push_count > 0 &&
                result.backward_push_count <= 1 + decoys,
            "recursive RouteEndpoints expanded more predecessors than the fixture contains");
    unchanged();
  }
}

void endpoint_preserves_interned_edge_names() {
  fpga::CBType cb{};
  cb.name = "SYNTHETIC_NAMED_CORRIDOR";
  cb.type_id = 0;
  const std::string incoming = "corridor_destination_long_annotation_127";
  const std::string outgoing = "corridor_source_long_annotation_256";
  const std::string terminal = "corridor_local_long_annotation_511";
  const int src = encodedJump(1, 0);
  cb.rememberNodeName(fpga::CB_NODE_DST, 0, incoming);
  cb.rememberNodeName(fpga::CB_NODE_SRC, src, outgoing);
  cb.rememberNodeName(fpga::CB_NODE_LOCAL, 20, terminal);
  cb.dst_src[0].nodes.setBit(src);
  cb.dst_local[0].nodes.setBit(20);
  rememberJumpTarget(cb, src, 0, {1, 0});
  rememberConn(cb, fpga::CB_NODE_DST, 0, fpga::CB_NODE_SRC, src);
  rememberConn(cb, fpga::CB_NODE_DST, 0, fpga::CB_NODE_LOCAL, 20);
  cb.rebuildOutgoingSrcs();
  auto tiles = resetGrid(3, 1, cb);
  for (bool traced : {false, true}) {
    auto result = pnr::visitLanding({*tiles.back(), bit(20)},
        pnr::LandingAnchor{*tiles.front(), 0, incoming},
        {.max_depth = 5, .radius = 5, .trace_backward_attempts = traced});
    require(result.success, "named corridor search failed");
    size_t hops = 0;
    for (const auto& edge : result.fragments) {
      if (edge.jump < 0) continue;
      ++hops;
      require(edge.from_wire_name == incoming && edge.src_wire_name == outgoing
                  && edge.dst_wire_name == incoming,
              "RouteEndpoints lost or changed an interned edge annotation");
    }
    require(hops == 2 && result.fragments.back().local == 20,
            "named corridor did not retain both jumps and its terminal");
  }
}

// Return to the sink Tile with a Takeoff that must avoid the JOINT used by Landing.
// Called by main() in the backward_endpoint_leases regression.
// The two topologies distinguish a real alternative from preempting the search's own JOINT.
void backward_landing_revisits_tile() {
  constexpr int local = 40, pin = 50, shared = 7, alternate = 8;
  constexpr int middle = 20, arrival = 21;
  const int east = encodedJump(1, 0), west = encodedJump(-1, 0);
  for (bool alternative : {false, true}) {
    fpga::CBType cb;
    cb.type_id = cb.base_type_id = 0;
    cb.local_joint[local].nodes.setBit(shared);
    cb.joint_src[shared].nodes.setBit(east);
    if (alternative) {
      cb.local_joint[local].nodes.setBit(alternate);
      cb.joint_src[alternate].nodes.setBit(east);
    }
    rememberJumpTarget(cb, east, middle, {1, 0});
    cb.dst_src[middle].nodes.setBit(west);
    rememberJumpTarget(cb, west, arrival, {-1, 0});
    cb.dst_joint[arrival].nodes.setBit(shared);
    cb.joint_local[shared].nodes.setBit(pin);
    cb.rebuildOutgoingSrcs();
    const auto tiles = resetGrid(2, 1, cb);
    auto &tile = *tiles[0];
    const auto result = pnr::visitLanding({tile, bit(pin)},
        pnr::LandingAnchor{.tile = tile, .node = local, .source_local = true},
        {.max_depth = 6, .radius = 3, .allow_takeoff_preemption = true});
    require(result.success == alternative, "Landing reused a JOINT or missed the free alternative");
    require(result.blocked_bridges.empty(), "Landing proposed preempting its own temporary JOINT");
    if (alternative)
      require(result.fragments.front().joint == alternate, "Takeoff did not avoid the Landing JOINT");
    require(tile.cb.joint_busy.nodes == NodeMask{} && tile.cb.local_busy.nodes == NodeMask{} &&
            tile.cb.dst_busy.nodes == NodeMask{} && tiles[1]->cb.src_busy.nodes == NodeMask{} &&
            tiles[1]->cb.dst_busy.nodes == NodeMask{}, "Landing left a temporary lease behind");
  }
}

// Observe the entire reverse route during a driver probe and after unwinding.
// Called by the backward_endpoint_leases regression in main().
void backward_endpoint_leases() {
  constexpr int root_dst = 7, transit_dst = 20, sink_dst = 21, pin = 50;
  constexpr int first = 30, second = 31, landing = 32, occupied = 33;
  const int driver_src = encodedJump(1, 0, 0);
  const int relay_src = encodedJump(1, 0, 1);
  fpga::CBType cb;
  cb.type_id = cb.base_type_id = 0;
  cb.dst_src[root_dst].nodes.setBit(driver_src);
  rememberJumpTarget(cb, driver_src, transit_dst, {1, 0});
  cb.dst_joint[transit_dst].nodes.setBit(first);
  cb.joint_joint[first].nodes.setBit(second);
  cb.joint_src[second].nodes.setBit(relay_src);
  rememberJumpTarget(cb, relay_src, sink_dst, {1, 0});
  cb.dst_joint[sink_dst].nodes.setBit(landing);
  cb.joint_local[landing].nodes.setBit(pin);
  cb.rebuildOutgoingSrcs();
  auto tiles = resetGrid(3, 1, cb);
  auto &driver = *tiles[0], &relay = *tiles[1], &sink = *tiles[2];
  driver.cb.dst_busy.nodes.setBit(root_dst);
  relay.cb.joint_busy.nodes.setBit(occupied);
  // Verify restoration after each search, including early returns.
  // Called by backward_endpoint_leases().
  const auto restored = [&] {
    require(driver.cb.dst_busy.nodes == bit(root_dst) && driver.cb.src_busy.nodes == NodeMask{} &&
            relay.cb.src_busy.nodes == NodeMask{} && relay.cb.dst_busy.nodes == NodeMask{} &&
            relay.cb.joint_busy.nodes == bit(occupied) && sink.cb.local_busy.nodes == NodeMask{} &&
            sink.cb.dst_busy.nodes == NodeMask{} && sink.cb.joint_busy.nodes == NodeMask{},
            "backtracking leaked a temporary lease or released a pre-existing lease");
  };
  const auto joined = pnr::visitLanding({sink, bit(pin)},
      pnr::LandingAnchor{driver, root_dst},
      {.max_depth = 8, .radius = 3});
  require(joined.success, "Landing could not use the compact two-JOINT path");
  restored();
  for (bool projected : {false, true}) {
    pnr::BackwardTakeoffStateView view;
    if (projected) view.emplace(&relay, relay.cb);
    const auto &live = projected ? view.at(&relay) : relay.cb;
    for (int mode = 0; mode < 3; ++mode) {
      bool reached = false;
      const auto result = pnr::visitBackwardToTakeoff(sink, bit(pin), driver.coord, 8, 3, -1,
          [&](fpga::Tile &tile, int src, pnr::BackwardTakeoffChoice &choice) {
            if (&tile != &driver || src != driver_src) return false;
            reached = true;
            require(live.src_busy.nodes == bit(relay_src) && live.dst_busy.nodes == bit(transit_dst) &&
                    live.joint_busy.nodes == (bit(first) | bit(second) | bit(occupied)) &&
                    sink.cb.local_busy.nodes == bit(pin) && sink.cb.dst_busy.nodes == bit(sink_dst) &&
                    sink.cb.joint_busy.nodes == bit(landing),
                    "driver probe cannot see the complete active path in Crossbar occupancy");
            if (projected)
              require(relay.cb.joint_busy.nodes == bit(occupied) && relay.cb.src_busy.nodes == NodeMask{},
                      "projected search modified the live Crossbar");
            choice = {40, -1, -1};
            return mode == 0;
          }, nullptr, [&] { return reached && mode == 2; }, 32768, 0, 64, projected ? &view : nullptr);
      require(reached && result.success == (mode == 0), "unexpected reverse Takeoff result");
      restored();
      require(live.src_busy.nodes == NodeMask{} && live.dst_busy.nodes == NodeMask{} &&
              live.joint_busy.nodes == bit(occupied), "projected Crossbar retained a path lease");
    }
  }
}

// Run the requested endpoint regression or the aggregate checks.
// Called by CTest and standalone invocations.
int main(int argc, char **argv) {
  try {
    if (argc == 2 && std::string(argv[1]) == "backward_endpoint_leases") {
      backward_endpoint_leases();
      backward_landing_revisits_tile();
      backward_anchor_masks_bound_local_bridge_cycles();
      endpoint_reports_busy_bridge_at_committed_forward_anchor();
      endpoint_preserves_and_checks_both_terminal_joints();
      return EXIT_SUCCESS;
    }
    if (argc == 2 && std::string(argv[1]) == "backward_closed_cycle_deadend") {
      backward_closed_cycle_preserves_deadend_masks();
      return EXIT_SUCCESS;
    }
    if (argc == 2 && std::string(argv[1]) == "bounded_deadend") {
      endpoint_square_landing_reuses_src_deadends();
      landing_dense_source_local(0, 32);
      return EXIT_SUCCESS;
    }
    endpoint_duplicate_checks_only_recent_entries();
    endpoint_preserves_interned_edge_names();
    for (int rotation = 0; rotation < 4; ++rotation)
      for (int width : {32, 64, 96})
        landing_dense_source_local(rotation, width);
    endpoint_checks_late_join_after_all_predecessors();
    endpoint_rejects_same_tile_jump(1);
    endpoint_rejects_same_tile_jump(2);
    backward_failure_report_explains_incoming_blockers();
    backward_failure_report_prints_second_terminal_joint();
    for (unsigned seed : {17u, 93u, 511u})
      for (int rotation = 0; rotation < 4; ++rotation)
        for (bool blocked : {false, true})
          backward_anchor_chooses_short_route(seed, rotation, blocked);
    terminal_entry_cache_refreshes_after_topology_growth();
    for (unsigned seed = 1; seed <= 20; ++seed) {
      endpoint_finds_one_random_free_path(seed);
    }
    endpoint_extends_from_existing_anchor_dst();
    endpoint_reaches_direct_target_with_other_numeric_exit();
    endpoint_backward_meets_an_existing_anchor_dst();
    endpoint_late_terminal_entry_meets_anchor_after_width_limit();
    endpoint_reuses_beam_slots_from_dead_terminal_seeds();
    endpoint_square_landing_reuses_src_deadends();
    endpoint_steps_out_from_non_enterable_target_dst();
    endpoint_backward_uses_resolved_target_dst_namespace();
    endpoint_reports_only_the_reachable_blocked_terminal();
    for (unsigned seed = 1; seed <= 20; ++seed) {
      endpoint_builds_random_multi_hop_backward_routes(seed);
    }
    endpoint_exhausts_backward_positions_without_negative_cache();
    endpoint_reports_busy_bridge_at_committed_forward_anchor();
    endpoint_finds_blocked_bridge_after_full_backward_beam();
    endpoint_preserves_and_checks_both_terminal_joints();
    backward_input_avoids_proposed_output(true);
    backward_input_avoids_proposed_output(false);
    backward_route_stops_at_first_legal_takeoff();
    moving_source_reverse_search_depth_is_ten_hops();
    moving_source_explores_free_continuations();
    backward_search_trace_records_free_busy_and_probe_results();
    moving_source_probes_before_exhausting_reverse_component();
    backward_route_seeds_only_physical_terminal_arrivals();
    backward_anchor_masks_bound_local_bridge_cycles();
    backward_anchor_search_does_not_starve_free_terminal_entries();
    moving_input_proof_reuses_private_prefix_after_sink_move();
    moving_input_proof_keeps_its_incomplete_owned_prefix();
    backward_failure_reports_last_congestion_with_connected_path();
    moving_input_proof_does_not_mistake_expansion_limit_for_no_path();
    moving_source_backward_endpoint_preserves_partial_prefix();
    combinatorial_search_allows_three_tile_visits_and_rejects_fourth();
  } catch (const TestFailure &failure) {
    std::fprintf(stderr, "endpoint_search failed: %s\n", failure.message.c_str());
    return EXIT_FAILURE;
  } catch (const std::exception &ex) {
    std::fprintf(stderr, "endpoint_search exception: %s\n", ex.what());
    return EXIT_FAILURE;
  }
  return EXIT_SUCCESS;
}
