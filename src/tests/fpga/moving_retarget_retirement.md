# fpga.moving_retarget_retirement

## Purpose

Check that Moving keeps one binding per physical input when its driver changes.
A generated source passthrough can survive a rejected placement.
The restored route still refers to the source from before that attempt.

## Reproduction

The fixture uses numeric Crossbar nodes and two generated source helpers.
Install a completed route and record its binding ID.
Release the route and retarget its binding to the first helper.
Reject that move and restore the original endpoint and path.
One retry retains two fragments and reuses the first helper.
The other releases the route and extends the chain with a second helper.
Attach a new route from the chosen helper in another storage slot.

## Checks

The net must still have one binding with its original ID.
The binding must name the chosen helper and point to the new path.
The Tile audit checks that all leases and registrations agree with the route.
The companion check follows two replacements from an old task to a live route.
It verifies that a completed connection needs no new routing or movement.

## History

Example 1 exposed a stale LUT binding when a retry added a second mux.
A second input exposed the same problem when the retry reused one mux.
