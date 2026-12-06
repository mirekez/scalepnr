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


// Verify the requester, exact DST detour, and restart when a displaced owner has no bypass.
// Called by moving_source_exit_preemption_regression() for repairable, blocked and protected SRC and DST controls.
} // namespace
