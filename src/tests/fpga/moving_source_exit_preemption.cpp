#include "RoutePreemption.h"
#include "SourceInputFixture.h"

#include <iostream>

namespace {
using routing_tests::SourceInputFixture;
using routing_tests::require;

void addLogicSlot(fpga::Tile &tile) {
  fpga::Element element;
  element.name = "test_logic";
  element.type = fpga::ELEMENT_LUT5;
  tile.tile_type->elements.push_back(element);
  element.name = "test_logic_extension";
  element.type = fpga::ELEMENT_LUT1;
  tile.tile_type->elements.push_back(element);
}

// Move a requester through an occupied exit and check how its displaced owner resumes.
// Used by moving_source_exit_preemption_regression() for SRC and DST controls.
void runSourceExitCase(bool busy_src, bool protected_owner, bool repairable) {
  SourceInputFixture f(false, 0, 8, 8);
  addLogicSlot(f.tile({3, 0}));
  addLogicSlot(f.tile({5, 0}));
  auto *owner_source = f.cell("transit_source", "LUT6", {{"O", true}}, {3, 0});
  auto *owner_sink = f.cell("transit_sink", "FDRE", {{"CE", false}}, {1, 0});
  auto *owner = f.connect(*owner_source, "O", *owner_sink, "CE");
  owner_source->outline.fixed = owner_sink->outline.fixed = true;
  owner->route_protected = protected_owner;

  const int owner_src = busy_src ? 200 : 300;
  const int owner_dst = busy_src ? 501 : 500;
  std::vector<fpga::Wire> route{
      SourceInputFixture::pin({3, 0}, 169, true),
      f.edge({3, 0}, {7, 0}, 169, 310, 600, true),
      f.edge({7, 0}, {5, 0}, 600, owner_src, owner_dst),
      f.edge({5, 0}, {1, 0}, owner_dst, 400, 700),
      f.terminal({1, 0}, 700, 63),
      SourceInputFixture::pin({1, 0}, 63, false)};
  f.edge({7, 0}, {5, 0}, 141, 200, owner_dst, true);
  f.terminal({5, 0}, 500, 87);
  if (busy_src) {
    // This SRC has two physical landings; only the owner's landing is busy.
    f.tile({7, 0}).cb_type->dst_by_src[200].front().dsts.nodes.setBit(500);
  }
  if (repairable) {
    f.edge({7, 0}, {6, 0}, 600, 305, 750);
    f.edge({6, 0}, busy_src ? fpga::Coord{5, 0} : fpga::Coord{1, 0},
           750, 405, busy_src ? owner_dst : 700);
  }
  for (auto &cb : f.device.cb_types) cb.rebuildOutgoingSrcs();
  f.device.rebuildIncomingDstMasks();
  require(pnr::commitPreparedRoute(route), "cannot install transit owner");
  owner_sink->wires.push_back(std::move(route));
  const size_t owner_binding = fpga::attachNetRoute(*owner, *owner_sink, 0,
      owner_source, owner_sink, "O", "CE", "transit_owner");
  fpga::registerNetRouteTiles(*owner, owner_sink->wires[0], owner_binding);

  f.sink->outline.fixed = false;
  f.sink->wires.emplace_back();
  const std::string route_name = SourceInputFixture::port(*f.sink, "I0").makeNetName();
  const size_t request_binding = fpga::attachNetRoute(*f.signal, *f.sink, 0,
      f.source, f.sink, "Q", "I0", route_name);
  const fpga::RouteCutNode cut{busy_src ? fpga::Coord{7, 0} : fpga::Coord{5, 0},
      busy_src ? fpga::CB_NODE_SRC : fpga::CB_NODE_DST,
      busy_src ? 200 : 500};
  require(f.tile({7, 0}).cb.src_busy.nodes.testBit(200) == busy_src &&
          f.tile({5, 0}).cb.dst_busy.nodes.testBit(500) == !busy_src,
      "source SRC and landing DST are not independently blocked");
  require(fpga::findNetRouteCutVictims({cut}).size() == 1 &&
          fpga::canPreemptNetRouteFromNodes(*owner, owner_binding, {cut}) ==
              !protected_owner,
      "source exit owner eligibility does not match its protection");
  const auto positions = f.tile({5, 0}).candidatePositions(f.sink);
  require(std::find(positions.begin(), positions.end(), 3) != positions.end(),
      "source exit has no packable destination");
  f.auditAll();

  auto &router = f.tech.route;
  router.moving_stage = router.complete_routes_only = true;
  router.preserve_routes = true;
  router.route_preemption_enabled = router.fanout_preemption_enabled = true;

  router.iteration_limit = router.route_suffix_depth_limit = 128;
  router.route_recursion_budget = 64;
  pnr::RouteDesign::RouteTask task{f.source, f.sink, f.signal, "Q", "I0", route_name};
  task.endpoints_prepared = true;
  std::vector<pnr::RouteDesign::RouteTask> affected;
  std::string reason;
  bool wire_only = false;
  const bool done = router.moveUnfinishedCell(task, &affected, &task, &reason,
      false, &wire_only);
  std::cout << "source exit busy_src=" << busy_src << " protected="
            << protected_owner << " done=" << done << " cuts="
            << router.route_stats.preempt_success << " reason=" << reason << '\n';
  if (protected_owner) {
    require(!done && !wire_only &&
            router.route_stats.preempt_success == 0 &&
            fpga::isRouteComplete(owner_sink->wires[0]) &&
            f.sink->tile.peer == &f.tile({0, 0}) &&
            router.pending_route_todo.empty() && router.repair_restart_todo.empty(),
        "protected source exit was cut or accepted");
  } else {
    const auto &binding = f.signal->routes.at(request_binding);
    require(done && !router.route_stage_failed && !wire_only &&
            router.route_stats.preempt_success == 1 &&
            f.sink->tile.peer == &f.tile({5, 0}) && binding.owner &&
            fpga::isRouteComplete(binding.owner->wires[binding.route_index]),
        "requesting connection did not finish before victim repair: " + reason);
    require(router.pending_route_todo.empty(),
        "Moving left repair work in the ordinary pending queue");

    if (repairable && busy_src) {
      const auto &victim = owner->routes.at(owner_binding);
      const auto &retained = victim.owner->wires.at(victim.route_index);
      require(router.repair_restart_todo.empty() &&
              fpga::isRouteComplete(retained) && retained.size() >= 2 &&
              retained[0].type == fpga::Wire::WIRE_TILE_PIN &&
              retained[1].type == fpga::Wire::WIRE_CROSSBAR &&
              retained[1].from == fpga::Coord{3, 0} &&
              retained[1].to == fpga::Coord{7, 0} &&
              retained[1].jump == 310 &&
              std::any_of(retained.begin(), retained.end(), [](const auto &hop) {
                return hop.from == fpga::Coord{7, 0} && hop.jump == 305;
              }),
          "displaced binding did not preserve its Takeoff and use the synchronous detour");
    } else {
      require(owner_sink->wires.empty() || owner_sink->wires.front().empty(),
          "exhausted Repair retained part of the displaced binding");
      require(!f.tile({3, 0}).isPinNodeLeased(169) &&
              !f.tile({3, 0}).cb.src_busy.nodes.testBit(310) &&
              !f.tile({7, 0}).cb.dst_busy.nodes.testBit(600) &&
              !f.tile({5, 0}).cb.src_busy.nodes.testBit(400) &&
              !f.tile({1, 0}).cb.dst_busy.nodes.testBit(700) &&
              !f.tile({1, 0}).isPinNodeLeased(63),
          "exhausted Repair did not release the owner's Takeoff, transit, and Grounding");
      require(router.repair_restart_todo.size() == 1 &&
              router.repair_restart_todo.front().net == owner &&
              router.repair_restart_todo.front().from == owner_source &&
              router.repair_restart_todo.front().to == owner_sink &&
              !router.repair_restart_todo.front().fanout,
          "Moving did not queue exactly one fresh restart for the displaced owner");
      f.auditAll();

      std::vector<pnr::RouteDesign::RouteTask> moving_source_retries;
      if (repairable) {
        const auto completed = router.routeRepairRestarts("Moving destinations", 64, true, nullptr,
                                                         moving_source_retries);
        const auto &victim = owner->routes.at(owner_binding);
        const auto &restored = victim.owner->wires.at(victim.route_index);
        require(!completed.failed && completed.attempted == 1 && completed.completed == 1 &&
                router.repair_restart_todo.empty() && fpga::isRouteComplete(restored) &&
                std::any_of(restored.begin(), restored.end(), [](const auto &hop) {
                  return hop.from == fpga::Coord{7, 0} && hop.jump == 305;
                }) && fpga::isRouteComplete(binding.owner->wires[binding.route_index]),
            "ordinary routing did not use the free bypass around the occupied GAP start");
        f.auditAll();
        return;
      }

      std::string failure;
      try {
        router.routeRepairRestarts("Moving destinations", 64, true, nullptr,
                                   moving_source_retries);
      } catch (const std::runtime_error &error) {
        failure = error.what();
      }
      require(router.route_stage_failed &&
              failure.find("current connection did not finish") != std::string::npos &&
              moving_source_retries.empty() && router.moving_destination_todo.empty() &&
              router.pending_route_todo.empty() &&
              std::none_of(router.repair_restart_todo.begin(), router.repair_restart_todo.end(),
                           [&](const auto &restart) { return restart.net == owner; }),
          "a failed fresh Moving trace did not end the stage exactly once: " + failure);
      require(fpga::isRouteComplete(binding.owner->wires[binding.route_index]) &&
              router.route_stats.preempt_success == 1,
          "the fresh attempt disturbed the completed requester");
    }
  }
  f.auditAll();
}
// Verify the requester and the protected, repaired, or requeued owner after the cut.
// Called by moving_source_exit_preemption_regression() for SRC and DST controls.
} // namespace

// Exercise protected, repairable and unreachable transit owners at the selected exit.
// Used by the four moving_source_exit cases in grounding_preemption.
void moving_source_exit_preemption_regression(bool busy_src, bool protected_owner) {
  runSourceExitCase(busy_src, protected_owner, !protected_owner);
  if (!protected_owner)
    runSourceExitCase(busy_src, false, false);
}
