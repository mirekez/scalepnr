# source_current_wire

Complete a longer current-position connection before relocating its driver.

## Fixture

Start with the captured output and its independent completed CE tree.
The original free witness contains 53 nodes and 21 physical jumps.
Several Crossbars use two LOCALs to reach the next SRC.
Map the same decoder endpoints to the synthetic mesh used by the fixture.
Use the real bound driver output and sink input LOCAL.

## Execution

Reproduce the original 53-node witness with the read-only route audit.
Check that a ten-hop budget cannot finish the longer physical path.
Add single-LOCAL connections at the Crossbars with two-LOCAL transit.
Invoke the ordinary routing entry before the Moving Trunks fallback.

## Checks

Require a complete output at the old driver and sink placements.
Keep the driver in its original element.
Leave the separately routed CE tree unchanged.
Audit physical leases and route registrations.
Keep the original route length pressure on the bounded search control.

## History

Derived from a source relocation failure with a free current-position route.
The fast-trace case now uses supported single-LOCAL bridges.
