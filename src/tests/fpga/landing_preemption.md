# landing_preemption

## Purpose

Exercise Landing through occupied DST or JOINT nodes.
Verify that the protection and cut rules agree with live ownership.

## Fixture

The tests register numeric routes through a terminal Tile.
The input LOCAL connects to incoming DSTs with direct and JOINT-mediated arcs.
Cases include a protected Takeoff, a protected transit, and a shared anchor.

## Checks

- A preview reports releasable nodes while preserving existing leases and paths.
- A permitted cut releases a whole transit CB visit after finding its replacement.
- A protected owner prevents changes to every dependent binding.
- The eligible owner's exact replacement is complete when preemption returns.
- A free entry without a reachable approach cannot hide the proven Landing.

## Failure signal

A retained DST lease blocks the requester's Landing.
Removing a protected Takeoff or one side of a shared anchor damages live routes.
An unavailable Const load fails inside its active move and preserves its sibling.

## History

The cut-boundary control now proves a numeric bypass from the eligible owner's surviving DST.
