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
    jump.target_cb_type_id = 0; jump.dsts.nodes.setBit(landing);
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
  void cut(int x, int src) {
    std::vector<fpga::RouteCutNode> nodes{{{x,0},src==33 ? fpga::CB_NODE_JOINT : fpga::CB_NODE_SRC,src}};
    auto victims = fpga::findNetRouteCutVictims(nodes);
    const auto preview = fpga::previewNetRouteCuts(victims,nodes,true);
    check(!preview.empty(),"partial cut has no release preview");
    check(std::none_of(preview.begin(),preview.end(),[](auto &n) {
      return n.type == fpga::CB_NODE_LOCAL;
    }),"partial preview releases a reserved endpoint pin");
    check(fpga::unrouteNetRoutesFromNodes(victims,nodes,true),"partial transit cut failed");
  }
};

void shared_hole_preserves_and_repairs_fanouts(bool preserved = false,
                                            bool bind_device = false) {
  Fixture f;
  f.net.pnr_preserved = preserved;
  f.driver.outline.fixed = f.driver.pnr_completed = preserved;
  for (auto& sink : f.sinks) sink.outline.fixed = sink.pnr_completed = preserved;
  std::vector<std::vector<fpga::Wire>> unaffected;
  for (size_t i = 8; i < f.sinks.size(); ++i) unaffected.push_back(f.sinks[i].wires[0]);
  f.audit();
  rtl::Inst requester, request_driver;
  requester.tile.set(&f.device.tile_grid[1]);
  request_driver.tile.set(&f.device.tile_grid[5]);
  Referable<rtl::Net> request_net;
  pnr::RouteDesign router;
  // Unbound repair must not dereference a null device for an optional reverse
  // proof; the bound case must repair the same eight gaps with that proof.
  if (bind_device) router.fpga = &f.device;
  check((router.fpga != nullptr) == bind_device, "unexpected repair device binding");
  router.preserve_routes = preserved;
  f.cb->dst_joint[201].nodes.setBit(33);
  f.cb->joint_local[33].nodes.setBit(80);
  const auto request_takeoff = f.edge({0,1}, {1,0}, 301, 101, 201, 0);
  f.cb->rebuildOutgoingSrcs();
  pnr::RouteDesign::RouteTask request_task{.from=&request_driver,.to=&requester,.net=&request_net,
      .from_port="OUT",.to_port="IN",.net_name="request_719"};
  router.fanout_stage = true;
  pnr::RouteDesign::ActiveRouteRequest repair(router, request_task, false);
  const auto grounding = router.preemptGroundingTerminal(*f.device.getTile(1,0),80,
      NodeMask{0,1} << 201,{},request_task,{201,33});
  check(grounding.dst==201 && repair.cuts.size()==8 &&
        router.pending_route_todo.empty(),
        "production grounding did not cut exactly the eight dependent fanouts");
  for (size_t i=0; i<32; ++i) {
    const auto &w=f.sinks[i].wires[0];
    check(fpga::routeState(w) == (i<8 ? fpga::RouteState::PartiallyRouted : fpga::RouteState::Routed),
          "shared cut changed the wrong fanouts or reported disconnected sinks complete");
    check(f.device.getTile(3,0)->cb.src_busy.nodes.testBit(400+i) &&
          f.device.getTile(4,0)->isPinNodeLeased(600+i),"cut released a downstream fanout");
  }
  f.audit();
  // A requester's grounding claims the released joint. The bypass must be
  // found while every downstream lease and this grounding remain held.
  fpga::Wire request; request.from=request.to={1,0}; request.local=201;
  request.pos=1; request.joint=33;
  fpga::Wire pin; pin.type=fpga::Wire::WIRE_TILE_PIN;
  pin.from=pin.to={1,0}; pin.local=80; pin.setPinDirection(0);
  auto source_pin = pin;
  source_pin.from = source_pin.to = {0,1};
  source_pin.local = 301;
  source_pin.setPinDirection(1);
  requester.wires.push_back({source_pin,request_takeoff,request,pin});
  f.lease(requester.wires[0]);
  fpga::attachNetRoute(request_net,requester,0,&request_driver,&requester,
      "OUT","IN","request_719");
  fpga::registerNetRouteTiles(request_net,requester.wires[0],0);
  check(repair.finish(true) && router.pending_route_todo.empty() &&
        router.fanout_route_todo.empty() && router.moving_deferred_todo.empty() &&
        router.moving_destination_todo.empty(),
        "the requesting connection returned with a deferred cut binding");
  for (size_t i=0; i<32; ++i) check(fpga::isRouteComplete(f.sinks[i].wires[0]),"shared repair left a fanout disconnected");
  check(f.device.getTile(1,0)->cb.src_busy.nodes.testBit(180) &&
        f.device.getTile(1,1)->cb.src_busy.nodes.testBit(181),"repair did not take the bypass");
  check(f.device.getTile(1,0)->cb.joint_busy.nodes.testBit(33) &&
        f.device.getTile(1,0)->isPinNodeLeased(80),
        "repair stole the requester's newly grounded path");
  check(f.driver.tile.peer == f.device.getTile(0,0), "repair moved the fixed source");
  size_t new_takeoff_landing_owners = 0;
  for (size_t i = 0; i < f.sinks.size(); ++i) {
    check(f.sinks[i].tile.peer == f.device.getTile(4,0), "repair moved a fixed sink");
    if (i < 8) continue;
    const auto& old = unaffected[i-8];
    const auto& now = f.sinks[i].wires[0];
    check(old.size() == now.size(), "repair rewrote an unaffected branch");
    for (size_t j = 0; j < old.size(); ++j) {
      check(old[j].type == now[j].type && old[j].from.x == now[j].from.x &&
            old[j].from.y == now[j].from.y && old[j].to.x == now[j].to.x &&
            old[j].to.y == now[j].to.y && old[j].local == now[j].local &&
            old[j].jump == now[j].jump && old[j].dst == now[j].dst &&
            old[j].joint == now[j].joint && old[j].joint2 == now[j].joint2,
            "repair changed an unaffected branch's geometry");
      const bool keeps_ownership = old[j].shared == now[j].shared &&
          old[j].owns_dst == now[j].owns_dst && old[j].owns_landing == now[j].owns_landing;
      const bool takes_shared_landing = j == 1 && old[j].shared &&
          old[j].owns_dst == now[j].owns_dst && !old[j].owns_landing && now[j].owns_landing;
      if (!keeps_ownership && !takes_shared_landing)
        throw std::runtime_error("repair changed shared claims on branch " + std::to_string(i) +
            " fragment " + std::to_string(j) + " SRC " + std::to_string(now[j].jump) +
            " shared " + std::to_string(old[j].shared) + "->" + std::to_string(now[j].shared) +
            " DST " + std::to_string(old[j].owns_dst) + "->" + std::to_string(now[j].owns_dst) +
            " destination DST " + std::to_string(old[j].owns_landing) + "->" + std::to_string(now[j].owns_landing));
      new_takeoff_landing_owners += takes_shared_landing;
    }
  }
  check(new_takeoff_landing_owners <= 1,
        "repair gave the old Takeoff landing to multiple survivors");
  for (auto& tile : f.device.tile_grid) {
    std::ostringstream proof;
    const auto audit = fpga::auditTileCongestion(tile, proof, {&f.net, &request_net});
    check(!audit.orphan_leases && !audit.missing_leases &&
          !audit.missing_registrations && !audit.stale_registrations,
          "repair left incorrect congestion ownership");
  }
  // Remove the synthetic requester, then audit the victim alone.
  fpga::unrouteNet(request_net);
  f.audit();
}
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
  const auto begin = std::chrono::steady_clock::now();
  for (int i = 0; i < 20000; ++i) {
    const auto owners = fpga::findNetOwnersByNode(tile,fpga::CB_NODE_SRC,120);
    check(!owners.empty() && !std::all_of(owners.begin(),owners.end(),
          [](const auto &) { return false; }), "exhaustive control accepted rejection");
  }
  const auto middle = std::chrono::steady_clock::now();
  for (int i = 0; i < 20000; ++i)
    check(!fpga::allNetOwnersMatch(tile,fpga::CB_NODE_SRC,120,
          [](const auto &) { return false; }), "short-circuit control accepted rejection");
  const auto end = std::chrono::steady_clock::now();
  std::printf("owner query 20000 rejects: exhaustive_ms=%.3f short_circuit_ms=%.3f\n",
      std::chrono::duration<double,std::milli>(middle-begin).count(),
      std::chrono::duration<double,std::milli>(end-middle).count());
  f.audit();
}





// Ordinary gap repair started requesting a reverse index for blocked ingress.
// A standalone router has an optional device pointer, while these real routes
// already belong to Device::current(). Only the default-pointer case crashed.
// Both controls must repair all eight cut fanouts, preserve the other 24,
// retain the requester's Grounding, keep fixed endpoints, and audit all leases.
void gap_repair_device_regression(bool bind_device) {
  shared_hole_preserves_and_repairs_fanouts(true,bind_device);
}
