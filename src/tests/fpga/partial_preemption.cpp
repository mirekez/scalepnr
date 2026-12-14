#include "ElapsedClock.h"
#include "RoutePreemption.h"
#include "RegBunch.h"
#include "TimingPath.h"
#include "Device.h"
#include "Wire.h"
#include "route/RouteDesign.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <sstream>
#include <stdexcept>

namespace {
void check(bool value, const char *message) {
  if (!value) throw std::runtime_error(message);
}

// 24 sinks branch before the contested transit, eight after it. All endpoint
// names and numeric topology are synthetic. The alternate path is a detour,
// not a request to release any other signal's routing.
struct Fixture {
  fpga::Device &device = fpga::Device::current();
  Referable<rtl::Net> net;
  Referable<rtl::Cell> driver_cell;
  std::vector<Referable<rtl::Cell>> sink_cells{32};
  rtl::Inst driver;
  std::vector<rtl::Inst> sinks{32};
  fpga::CBType *cb;
  // Install the shared trunk, its private branches, and both exact GAP bypasses.
  // Called by the partial preemption and distributed LOCAL regressions.
  Fixture() {
    device.tile_grid.clear(); device.cb_types.clear();
    device.cb_types.emplace_back(); cb = &device.cb_types.back();
    cb->name = "matrix_731"; cb->type_id = cb->base_type_id = 0;
    device.grid_spec.size = {5, 2}; device.size_width = 5; device.size_height = 2;
    device.tile_grid.resize(10);
    for (int y = 0; y < 2; ++y) for (int x = 0; x < 5; ++x) {
      auto &t = device.tile_grid[y * 5 + x];
      t.coord = t.cb_coord = {x,y}; t.cb_type = cb; t.cb.type = cb;
    }
    driver_cell.name = "source_593"; driver_cell.type = "abstract_source";
    driver.cell_ref.set(&driver_cell);
    driver.tile.set(&device.tile_grid[0]); net.name = "signal_593";
    fpga::Wire source;
    source.type = fpga::Wire::WIRE_TILE_PIN; source.from = source.to = {0,0};
    source.local = 300; source.setPinDirection(1);
    const auto takeoff = edge({0,0},{1,0},300,100,200,0);
    auto shared = edge({1,0},{2,0},200,120,20);
    shared.joint = 33;
    cb->dst_src[200].nodes.clearBit(120);
    cb->dst_joint[200].nodes.setBit(33);
    cb->joint_src[33].nodes.setBit(120);
    for (size_t i = 0; i < sinks.size(); ++i) {
      auto &sink = sinks[i]; sink.tile.set(&device.tile_grid[4]);
      sink_cells[i].name = "sink_" + std::to_string(i);
      sink_cells[i].type = "abstract_sink";
      sink.cell_ref.set(&sink_cells[i]);
      std::vector<fpga::Wire> wires{source,takeoff};
      if (i < 8) wires.push_back(shared);
      auto branch = edge(i < 8 ? fpga::Coord{2,0} : fpga::Coord{1,0},
          {3,0}, i < 8 ? 20 : 200, 140+i, 220+i);
      wires.push_back(branch);
      wires.push_back(edge({3,0},{4,0},220+i,400+i,500+i));
      fpga::Wire terminal;
      terminal.from = terminal.to = {4,0}; terminal.local = 500+i; terminal.pos = 1;
      wires.push_back(terminal);
      auto pin = source; pin.from = pin.to = {4,0}; pin.local = 600+i; pin.setPinDirection(0);
      cb->dst_local[500+i].nodes.setBit(600+i);
      wires.push_back(pin);
      for (size_t f = 0; f < (i < 8 ? 3 : 2); ++f) wires[f].shared = i != 0;
      sink.wires.push_back(std::move(wires));
      lease(sink.wires[0]);
      fpga::attachNetRoute(net,sink,0,&driver,&sink,"OUT","IN","route_"+std::to_string(i));
      fpga::registerNetRouteTiles(net,sink.wires[0],i);
    }
    // Replacement bypasses the shared hop. A second extension can also bypass
    // one private branch if it is preempted before the first hole is repaired.
    edge({1,0},{1,1},200,180,260);
    edge({1,1},{2,0},260,181,20);
    edge({1,1},{3,0},260,182,220);
    cb->rebuildOutgoingSrcs();
  }
  fpga::Wire edge(fpga::Coord from, fpga::Coord to, int dst, int src, int landing, int pos=1) {
    if (pos == 0) cb->local_src[dst].nodes.setBit(src);
    else cb->dst_src[dst].nodes.setBit(src);
    cb->rememberNodeName(fpga::CB_NODE_SRC,src,"node_s"+std::to_string(src));
    cb->rememberNodeName(fpga::CB_NODE_DST,landing,"node_d"+std::to_string(landing));
    fpga::CBType::ResolvedJump jump{}; jump.delta = to-from;
    jump.target_cb_type_id = 0; jump.node = landing;
    cb->dst_by_src[src].push_back(jump);
    device.getTile(to.x,to.y)->incoming_dst_nodes.setBit(landing);
    fpga::Wire w; w.from=from; w.to=to; w.local=dst; w.jump=src; w.dst=landing; w.pos=pos;
    return w;
  }
  void lease(const std::vector<fpga::Wire> &route) {
    for (const auto &w : route) {
      auto &t = *device.getTile(w.from.x,w.from.y);
      if (w.type == fpga::Wire::WIRE_TILE_PIN) {
        t.cb.local_busy.nodes.setBit(w.local); t.pin_state.leased_nodes.setBit(w.local);
      } else {
        if (w.pos) t.cb.dst_busy.nodes.setBit(w.local);
        if (w.jump >= 0) t.cb.src_busy.nodes.setBit(w.jump);
        if (w.joint >= 0) t.cb.joint_busy.nodes.setBit(w.joint);
      }
    }
  }
  void audit() {
    for (auto &tile : device.tile_grid) {
      std::ostringstream report;
      auto a = fpga::auditTileCongestion(tile,report,{&net});
      if (a.orphan_leases || a.missing_leases || a.missing_registrations || a.stale_registrations)
        throw std::runtime_error(report.str());
    }
  }

};


// Repair the eight affected fanouts while preserving every unaffected path and its live leases.
// Called by the partial preemption, preserved route and optional device regressions.


// Verify that a second cut extends Repair to the exact first retained SRC.
// Called by partial_preemption_regressions().

// Preserve a foreign transit JOINT during distributed LOCAL routing.
// Used by the aggregate Grounding regression.
void distributed_local_preserves_transit_fanouts() {
  Fixture f;
  f.cb->constant_one_nodes.setBit(4);
  f.cb->local_joint[4].nodes.setBit(33);
  f.cb->joint_local[33].nodes.setBit(80);
  f.cb->rebuildOutgoingSrcs();
  fpga::TileType type{"resource_419",0};
  type.pin_map.nodes[{"sink_kind","input",0}].setBit(80);
  auto &tile=f.device.tile_grid[1]; tile.tile_type=&type;
  Referable<rtl::Cell> source_cell, sink_cell;
  source_cell.type="distributed_kind"; sink_cell.type="sink_kind";
  rtl::Inst source, sink;
  source.cell_ref.set(&source_cell); sink.cell_ref.set(&sink_cell);
  sink.tile.set(&tile); sink.pos=0;
  Referable<rtl::Net> net;
  net.name="mandatory_907"; net.route_protected=true; net.distributed_source=true;
  pnr::RouteDesign router; router.fpga=&f.device; router.moving_stage=true;
  pnr::RouteDesign::RouteTask task{&source,&sink,&net,"out","input",net.name};
  check(!router.routeDistributedLocalTask(task),"distributed LOCAL routing cut transit");
  check(router.pending_route_todo.empty() &&
        router.route_stats.preempt_success == 0 && net.routes.empty(),
        "distributed LOCAL routing changed ownership or queued repairs");
  for (auto &s:f.sinks)
    check(fpga::isRouteComplete(s.wires[0]),
          "distributed LOCAL routing disrupted an existing fanout");
  for (auto &t:f.device.tile_grid) {
    std::ostringstream report;
    auto a=fpga::auditTileCongestion(t,report,{&f.net,&net});
    if (a.orphan_leases || a.missing_leases || a.missing_registrations || a.stale_registrations)
      throw std::runtime_error(report.str());
  }
}




// Verify engine selection at four, five and six Tiles measured between trimmed GAP anchors.
// Called by preserved_route_repair_regression().

} // namespace

void route_owner_query_regressions() {
  Fixture f;
  f.audit();
  auto &tile = *f.device.getTile(1,0);
  // Compare the predicate query with exhaustive physical-owner enumeration
  // on every occupied node, including shared replicas and endpoint resources.
  for (bool authoritative : {true, false}) {
    for (auto &t : f.device.tile_grid) {
      t.routed_bindings_authoritative = authoritative;
      for (auto kind : {fpga::CB_NODE_LOCAL, fpga::CB_NODE_DST,
                        fpga::CB_NODE_SRC, fpga::CB_NODE_JOINT}) {
        fpga::congestionNodeMask(t.cb,kind).for_each_set_bit([&](int node) {
          const auto owners = fpga::findNetOwnersByNode(t,kind,node);
          size_t visited = 0;
          const bool all = fpga::allNetOwnersMatch(t,kind,node,[&](const auto &ref) {
            check(visited < owners.size() && ref.net == owners[visited].net &&
                  ref.binding_index == owners[visited].binding_index,
                  "predicate query changed physical owner order or identity");
            ++visited;
            return true;
          });
          check(all == !owners.empty() && visited == owners.size(),
                "predicate query omitted an owner or accepted an orphan");
          visited = 0;
          check(!fpga::allNetOwnersMatch(t,kind,node,[&](const auto &) {
            ++visited; return false;
          }) && visited == size_t(!owners.empty()),
                "rejection did not stop on the first physical owner");
          return false;
        });
      }
    }
    // Shared transit copies do not own the source node. An explicit shared
    // landing does own its DST, and must not be lost by the fast query.
    check(fpga::findNetOwnersByNode(tile,fpga::CB_NODE_SRC,120).size() == 1,
          "shared transit replica counted as an owner");
    check(!fpga::allNetOwnersMatch(*f.device.getTile(3,0),fpga::CB_NODE_SRC,120,
          [](const auto &) { return true; }), "matching numeric ID on another Tile was accepted");
    // Explicit numeric edges own only their output, not their input reference.
    auto &edge = f.sinks[0].wires[0][2];
    const auto saved_edge = edge;
    edge.type = fpga::Wire::WIRE_ROUTE_EDGE;
    edge.from = edge.to = {1,0};
    edge.from_node_type = fpga::CB_NODE_DST; edge.from_node = 904;
    edge.to_node_type = fpga::CB_NODE_JOINT; edge.to_node = 905;
    check(!fpga::allNetOwnersMatch(tile,fpga::CB_NODE_DST,904,
          [](const auto &) { return true; }) &&
          !fpga::findNetRoutesByNode(tile,fpga::CB_NODE_DST,904).empty(),
          "explicit edge input reference became a lease owner");
    check(fpga::allNetOwnersMatch(tile,fpga::CB_NODE_JOINT,905,
          [](const auto &) { return true; }), "explicit edge output owner was filtered out");
    edge.shared = true;
    check(!fpga::allNetOwnersMatch(tile,fpga::CB_NODE_JOINT,905,
          [](const auto &) { return true; }), "shared explicit edge became a lease owner");
    edge = saved_edge;
    auto &replica = f.sinks[1].wires[0][2];
    replica.owns_landing = true;
    auto &landing = *f.device.getTile(2,0);
    bool landing_found = false;
    check(fpga::allNetOwnersMatch(landing,fpga::CB_NODE_DST,20,[&](const auto &ref) {
      landing_found |= ref.binding_index == 1;
      return true;
    }) && landing_found, "explicit shared landing was not an owner");
    replica.owns_landing = false;

    // An acceptable first owner cannot hide a later foreign source. Add three
    // physical claims, then prove rejection stops at the second, not the third.
    replica.shared = false;
    f.sinks[2].wires[0][2].shared = false;
    rtl::Inst other_source;
    f.net.routes[1].from = &other_source;
    size_t visited = 0;
    check(!fpga::allNetOwnersMatch(tile,fpga::CB_NODE_SRC,120,[&](const auto &ref) {
      ++visited;
      return ref.net->routes[ref.binding_index].from == &f.driver;
    }) && visited == 2, "later foreign owner was ignored or query did not short-circuit");
    f.net.routes[1].from = &f.driver;
    visited = 0;
    check(fpga::allNetOwnersMatch(tile,fpga::CB_NODE_SRC,120,[&](const auto &) {
      ++visited; return true;
    }) && visited == 3, "acceptance did not validate every physical owner");
    replica.shared = true;
    f.sinks[2].wires[0][2].shared = true;

    // A busy bit without a live owner is never permission to reuse/preempt.
    tile.cb.src_busy.nodes.setBit(999);
    check(!fpga::allNetOwnersMatch(tile,fpga::CB_NODE_SRC,999,[](const auto &) {
      return true;
    }), "orphan lease was accepted");
    tile.cb.src_busy.nodes.clearBit(999);
  }
  for (auto &t : f.device.tile_grid) t.routed_bindings_authoritative = true;
  tile.routed_bindings.insert(tile.routed_bindings.begin(), {&f.net, UINT64_MAX});
  tile.routed_bindings.insert(tile.routed_bindings.begin(), {nullptr, 0});
  check(fpga::allNetOwnersMatch(tile,fpga::CB_NODE_SRC,120,[](const auto &) {
    return true;
  }), "stale/null registrations masked a live owner");
  tile.routed_bindings.erase(tile.routed_bindings.begin(),tile.routed_bindings.begin()+2);
  check(!fpga::allNetOwnersMatch(*f.device.getTile(0,0),fpga::CB_NODE_SRC,100,
        [](const auto &) { return true; },true), "Takeoff counted as a transit owner");
  // Report, but do not assert, elapsed time. Correctness and short-circuiting
  // above are deterministic; performance thresholds would depend on the host.
  const auto begin = scalepnr::ElapsedClock::now();
  for (int i = 0; i < 20000; ++i) {
    const auto owners = fpga::findNetOwnersByNode(tile,fpga::CB_NODE_SRC,120);
    check(!owners.empty() && !std::all_of(owners.begin(),owners.end(),
          [](const auto &) { return false; }), "exhaustive control accepted rejection");
  }
  const auto middle = scalepnr::ElapsedClock::now();
  for (int i = 0; i < 20000; ++i)
    check(!fpga::allNetOwnersMatch(tile,fpga::CB_NODE_SRC,120,
          [](const auto &) { return false; }), "short-circuit control accepted rejection");
  const auto end = scalepnr::ElapsedClock::now();
  std::printf("owner query 20000 rejects: exhaustive_ms=%.3f short_circuit_ms=%.3f\n",
      std::chrono::duration<double,std::milli>(middle-begin).count(),
      std::chrono::duration<double,std::milli>(end-middle).count());
  f.audit();
}

// Validate distributed source handling without displacing ordinary fanouts.
// Called by the main preemption suite and its partial-route test entry.
void partial_preemption_regressions()
{
    distributed_local_preserves_transit_fanouts();
}
