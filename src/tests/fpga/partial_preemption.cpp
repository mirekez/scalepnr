#include "RouteRepair.h"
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
  pnr::RouteDesign::BlockingRouteRepair repair(router, request_task, false);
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

// Preserve an extended GAP after failure and reconnect it at its retained SRC.
// Called by the aggregate Grounding regression.
void repeated_cuts_and_failed_repair_are_safe() {
  Fixture f;
  f.cut(1,33);
  f.cut(2,140); // extend just one of the eight holes, before any repair/pass
  f.audit();
  const auto &route = f.sinks[0].wires[0];
  check(fpga::hasRouteGaps(route),"repeated cut lost partial state");
  const size_t before=route.size();
  check(!fpga::repairNetRouteGaps(f.net,0,[]{return true;}),"cancelled repair succeeded");
  check(route.size()==before,"cancelled repair changed the cut route");
  check(!fpga::repairNetRouteGaps(f.net,0,{},1),"state-limited repair succeeded");
  const auto gap = std::ranges::find(route, fpga::Wire::WIRE_GAP, &fpga::Wire::type);
  check(gap != route.end() && gap->from == fpga::Coord{1,0} &&
        gap->from_node_type == fpga::CB_NODE_DST && gap->from_node == 200 &&
        gap->to == fpga::Coord{3,0} && gap->to_node_type == fpga::CB_NODE_SRC &&
        gap->to_node == 400, "Repair did not keep the retained driver DST and sink SRC");
  const auto outgoing = std::next(gap);
  check(outgoing != route.end() && outgoing->type == fpga::Wire::WIRE_ROUTE_EDGE &&
        outgoing->from == fpga::Coord{3,0} && outgoing->from_node == 400 &&
        outgoing->to == fpga::Coord{4,0} && outgoing->to_node == 500,
        "Repair removed the retained outgoing jump");
  const size_t trimmed_size=route.size();
  f.audit();
  // Also exhaust a genuinely disconnected topology, not just a budget. Keep
  // all old islands leased and verify the unsuccessful search changes none.
  const auto old_direct = f.cb->dst_src[200].nodes;
  const auto old_joints = f.cb->dst_joint[200].nodes;
  f.cb->dst_src[200].nodes.clearBit(180);
  f.cb->dst_joint[200].nodes.clearBit(33);
  f.cb->rebuildOutgoingSrcs();
  std::vector<fpga::CBState> states;
  for (const auto &tile : f.device.tile_grid) states.push_back(tile.cb);
  std::vector<fpga::Coord> audited;
  check(!fpga::repairNetRouteGaps(f.net,0,{},32768,200,[&](fpga::Tile &tile) {
    audited.push_back(tile.coord);
  }),"disconnected repair unexpectedly succeeded");
  check(std::any_of(audited.begin(),audited.end(),[](const auto &c) {
    return c.x==1 && c.y==0;
  }),"failed repair did not audit its actual starting frontier");
  check(std::any_of(audited.begin(),audited.end(),[](const auto &c) {
    return c.x==3 && c.y==0;
  }),"failed repair did not audit its retained destination boundary");
  for (size_t i=0; i<states.size(); ++i) {
    const auto &a=states[i], &b=f.device.tile_grid[i].cb;
    check(a.src_busy.nodes==b.src_busy.nodes && a.dst_busy.nodes==b.dst_busy.nodes &&
          a.joint_busy.nodes==b.joint_busy.nodes && a.local_busy.nodes==b.local_busy.nodes,
          "unsuccessful repair mutated routing leases");
  }
  check(route.size()==trimmed_size,"exhausted repair changed the trimmed route");
  f.cb->dst_src[200].nodes=old_direct;
  f.cb->dst_joint[200].nodes=old_joints;
  f.cb->rebuildOutgoingSrcs();

  // Replace the approach with a DST that cannot reach the retained SRC.
  const auto exact_targets = f.cb->dst_by_src[182];
  f.cb->dst_by_src[182].clear();
  f.edge({1,1},{3,0},260,183,506);
  f.cb->rebuildOutgoingSrcs();
  check(!fpga::repairNetRouteGaps(f.net,0),"repair skipped the exact retained boundary");
  check(route.size()==trimmed_size,"wrong-boundary repair changed the trimmed route");
  f.audit();

  f.cb->dst_by_src[182] = exact_targets;
  f.cb->rebuildOutgoingSrcs();
  check(fpga::repairNetRouteGaps(f.net,0),"extended hole could not reconnect");
  check(std::any_of(f.sinks[0].wires[0].begin(), f.sinks[0].wires[0].end(),
                    [](const fpga::Wire &wire) {
    return wire.type == fpga::Wire::WIRE_CROSSBAR && wire.from == fpga::Coord{1,1} &&
           wire.to == fpga::Coord{3,0} && wire.local == 260 && wire.jump == 182 &&
           wire.dst == 220;
  }),"extended hole did not use the exact retained landing");
  for (size_t binding=1; binding<8; ++binding) {
    if (fpga::hasRouteGaps(f.sinks[binding].wires[0]))
      check(fpga::repairNetRouteGaps(f.net,binding),"remaining branch GAP could not reconnect");
  }
  for (auto &sink:f.sinks) check(fpga::isRouteComplete(sink.wires[0]),"repair did not finish all bindings");
  f.audit();
  for (const auto &cut : {fpga::RouteCutNode{{0,0},fpga::CB_NODE_SRC,100},
                         fpga::RouteCutNode{{4,0},fpga::CB_NODE_DST,500}}) {
    auto victims=fpga::findNetRouteCutVictims({cut});
    check(!fpga::unrouteNetRoutesFromNodes(victims,{cut},true),"preemption removed a takeoff or grounding");
  }
  f.audit();
}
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

// Cutting the transit Tile keeps the upstream departure and the downstream
// Grounding. The old incoming jump to the cut Tile can describe a free DST.
void terminal_neighbor_stays_routed()
{
    Fixture f;
    auto &route = f.sinks[0].wires[0];
    auto &upstream = *f.device.getTile(2, 0);
    auto &removed = *f.device.getTile(3, 0);
    auto &sink = *f.device.getTile(4, 0);
    removed.cb.src_deadend.nodes.setBit(400);
    route[3].owns_landing = true;
    route[4].owns_dst = false;
    const auto old_terminal = route[route.size() - 2];

    const fpga::RouteCutNode grounding{sink.coord, fpga::CB_NODE_DST, 500};
    const auto protected_victims = fpga::findNetRouteCutVictims({grounding});
    check(fpga::previewNetRouteCuts(protected_victims, {grounding}, true).empty(),
          "direct grounding preemption was allowed");
    const fpga::RouteCutNode cut{removed.coord, fpga::CB_NODE_DST, 220};
    const auto victims = fpga::findNetRouteCutVictims({cut});
    const auto preview = fpga::previewNetRouteCuts(victims, {cut}, true);
    const auto releases = [&](fpga::Coord tile, fpga::CBNodeNameType type, int id)
    {
        return std::any_of(preview.begin(), preview.end(), [&](const auto &node)
        {
            return node.tile == tile && node.type == type && node.node == id;
        });
    };

    check(releases(removed.coord, fpga::CB_NODE_DST, 220) &&
              releases(removed.coord, fpga::CB_NODE_SRC, 400),
          "cut preview left part of the selected visit leased");
    check(!releases(upstream.coord, fpga::CB_NODE_SRC, 140) &&
              !releases(sink.coord, fpga::CB_NODE_DST, 500) &&
              !releases(sink.coord, fpga::CB_NODE_LOCAL, 600),
          "cut preview displaced resources in a neighboring Tile");
    check(fpga::unrouteNetRoutesFromNodes(victims, {cut}, true),
          "whole-Tile transit cut failed");
    check(route[3].landing_unrouted && !route[3].owns_landing &&
              route[4].type == fpga::Wire::WIRE_GAP &&
              route[4].from == removed.coord && route[4].from_node == 220 &&
              route[4].to == sink.coord && route[4].to_node == 500,
          "the gap did not describe the first unrouted Tile");
    check(upstream.cb.src_busy.nodes.testBit(140) &&
              !removed.cb.dst_busy.nodes.testBit(220) &&
              !removed.cb.src_busy.nodes.testBit(400) &&
              removed.cb.src_deadend.nodes.testBit(400) &&
              sink.cb.dst_busy.nodes.testBit(500) && sink.isPinNodeLeased(600),
          "unrouting released the wrong Tile resources");
    f.audit();

    f.cb->dst_by_src[400].clear();
    f.cb->dst_by_src[182].clear();
    f.cb->rebuildOutgoingSrcs();
    check(!fpga::repairNetRouteGaps(f.net, 0, {}, 1, 20),
          "repair crossed a missing connection");
    f.audit();

    f.edge({3, 0}, {3, 1}, 220, 800, 900);
    f.edge({3, 1}, {4, 0}, 900, 801, 500);
    f.cb->rebuildOutgoingSrcs();
    check(fpga::repairNetRouteGaps(f.net, 0),
          "repair did not rebuild the first unrouted Tile");
    const auto &terminal = route[route.size() - 2];
    check(fpga::isRouteComplete(route) && !route[3].landing_unrouted &&
              removed.cb.dst_busy.nodes.testBit(220) && removed.cb.src_busy.nodes.testBit(800) &&
              terminal.local == old_terminal.local &&
              terminal.joint == old_terminal.joint &&
              terminal.joint2 == old_terminal.joint2,
          "repair changed the downstream Grounding");
    f.audit();
}

// Exercise the engine boundary on a real cut route, preserving both the
// source-connected anchor and the first downstream routed fragment.
void repair_distance_boundary(int distance)
{
    auto &device = fpga::Device::current();
    device.tile_grid.clear();
    device.cb_types.clear();
    auto &cb = device.cb_types.emplace_back();
    cb.type_id = cb.base_type_id = 0;
    const int landing = 1 + distance;
    const int sink_x = landing + 1;
    device.size_width = sink_x + 1;
    device.size_height = 1;
    device.grid_spec.size = {device.size_width, 1};
    device.tile_grid.resize(device.size_width);
    for (int x = 0; x < device.size_width; ++x)
    {
        auto &tile = device.tile_grid[x];
        tile.coord = tile.cb_coord = {x, 0};
        tile.cb_type = &cb;
        tile.cb.type = &cb;
    }

    auto jump = [&](int from, int to, int entry, int src, int dst, int pos)
    {
        if (pos == 0)
            cb.local_src[entry].nodes.setBit(src);
        else
            cb.dst_src[entry].nodes.setBit(src);
        fpga::CBType::ResolvedJump mapping{};
        mapping.delta = {to - from, 0};
        mapping.target_cb_type_id = 0;
        mapping.dsts.nodes.setBit(dst);
        cb.dst_by_src[src].push_back(mapping);
        device.tile_grid[to].incoming_dst_nodes.setBit(dst);
        fpga::Wire wire;
        wire.from = {from, 0};
        wire.to = {to, 0};
        wire.local = entry;
        wire.jump = src;
        wire.dst = dst;
        wire.pos = pos;
        return wire;
    };

    Referable<rtl::Net> net;
    net.name = "repair_distance_" + std::to_string(distance);
    rtl::Inst driver, sink;
    driver.tile.set(&device.tile_grid[0]);
    sink.tile.set(&device.tile_grid[sink_x]);
    fpga::Wire source;
    source.type = fpga::Wire::WIRE_TILE_PIN;
    source.from = source.to = {0, 0};
    source.local = 1;
    source.setPinDirection(fpga::TILE_PIN_OUTPUT);
    fpga::Wire terminal;
    terminal.from = terminal.to = {sink_x, 0};
    terminal.local = 7;
    terminal.pos = 1;
    fpga::Wire input = source;
    input.from = input.to = {sink_x, 0};
    input.local = 8;
    input.setPinDirection(fpga::TILE_PIN_INPUT);
    cb.dst_local[7].nodes.setBit(8);
    sink.wires.push_back({source, jump(0, 1, 1, 2, 3, 0),
                          jump(1, landing, 3, 4, 5, 1),
                          jump(landing, sink_x, 5, 6, 7, 1), terminal, input});
    sink.wires[0][2].joint = 41;
    cb.dst_src[3].nodes.clearBit(4);
    cb.dst_joint[3].nodes.setBit(41);
    cb.joint_src[41].nodes.setBit(4);
    jump(1, landing, 3, 9, 5, 1);
    cb.rebuildOutgoingSrcs();
    check(pnr::commitPreparedRoute(sink.wires[0]),
          "distance fixture could not lease its original route");
    const size_t binding = fpga::attachNetRoute(
        net, sink, 0, &driver, &sink, "OUT", "IN", net.name);
    fpga::registerNetRouteTiles(net, sink.wires[0], binding);
    const std::vector<fpga::RouteCutNode> cut{
        {{1, 0}, fpga::CB_NODE_JOINT, 41}};
    check(fpga::unrouteNetRoutesFromNodes(
              fpga::findNetRouteCutVictims(cut), cut, true),
          "distance fixture could not cut its transit");
    cb.dst_joint[3].nodes.clearBit(41);
    cb.rebuildOutgoingSrcs();

    struct Decisions : fpga::RouteSearchTrace
    {
        std::ostringstream output;
        std::ostream &stream() override
        {
            return output;
        }

        void snapshot(fpga::Tile &) override
        {
        }
    } decisions;

    check(fpga::repairNetRouteGaps(net, binding),
          "distance-selected repair failed");
    const std::string expected =
        "REPAIR_SEARCH distance=" + std::to_string(distance) + " mode=" +
        (distance <= 5 ? "full" : "angle");
    check(decisions.output.str().find(expected) != std::string::npos,
          "repair selected the wrong search at the five-Tile boundary");
    const auto &route = sink.wires[0];
    check(fpga::isRouteComplete(route) && route.size() == 7 &&
              route[1].jump == 2 && !route[1].landing_unrouted &&
              route[2].jump == 9 && route[2].local == 3 &&
              route[4].type == fpga::Wire::WIRE_ROUTE_EDGE &&
              route[4].from == fpga::Coord{landing, 0} &&
              route[4].from_node_type == fpga::CB_NODE_SRC && route[4].from_node == 6 &&
              route.back().local == 8,
          "repair failed to preserve its anchor or nearest routed fragment");
    for (auto &tile : device.tile_grid)
    {
        std::ostringstream report;
        const auto audit = fpga::auditTileCongestion(tile, report, {&net});
        check(!audit.orphan_leases && !audit.missing_leases &&
                  !audit.missing_registrations && !audit.stale_registrations,
              "distance-selected repair left inconsistent ownership");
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

void partial_preemption_regressions() {
  shared_hole_preserves_and_repairs_fanouts();
  shared_hole_preserves_and_repairs_fanouts(true);
  shared_hole_preserves_and_repairs_fanouts(false, true);
  shared_hole_preserves_and_repairs_fanouts(true, true);
  repeated_cuts_and_failed_repair_are_safe();
  distributed_local_preserves_transit_fanouts();
  terminal_neighbor_stays_routed();
}

void preserved_route_repair_regression() {
  shared_hole_preserves_and_repairs_fanouts(true);
  shared_hole_preserves_and_repairs_fanouts(true, true);
  for (int distance : {4, 5, 6})
      repair_distance_boundary(distance);
}

// Ordinary gap repair started requesting a reverse index for blocked ingress.
// A standalone router has an optional device pointer, while these real routes
// already belong to Device::current(). Only the default-pointer case crashed.
// Both controls must repair all eight cut fanouts, preserve the other 24,
// retain the requester's Grounding, keep fixed endpoints, and audit all leases.
void gap_repair_device_regression(bool bind_device) {
  shared_hole_preserves_and_repairs_fanouts(true,bind_device);
}
