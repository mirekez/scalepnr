# grounding_preemption

## Purpose

Exercise Grounding when the required Tile input can only be reached through
occupied DST or JOINT nodes. Verify that the protection and cut rules agree
with the requesting connection’s live ownership checks.

## Fixture

The tests register numeric routes through a terminal Tile. The requested
LOCAL has direct or JOINT-mediated connections to those incoming DSTs.
Separate cases include a protected Takeoff, a protected transit binding,
a shared landing, and an unused terminal path.

## Checks

- A preview reports the nodes that a cut would release.
- Previewing preserves the owners’ leases and route fragments.
- A permitted cut releases a whole transit CB visit.
- A protected owner prevents changes to every dependent binding.
- A cut records each displaced binding once in the routing call.
- A free entry without a reachable approach cannot hide the proven Grounding.

## Failure signal

A retained lease on a released DST would prevent the requester from using its
selected Grounding. Removing a protected Takeoff or one side of a shared
landing would damage bindings whose transit cannot legally be cut.
An unavailable Const load must fail inside the active move and preserve a
sibling's complete route.

## History

Updated cut-boundary checks for blocking repair. See partial_preemption for
the full sequence through repair.
