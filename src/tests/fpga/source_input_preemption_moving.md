# source_input_preemption_moving

## Purpose

Exercise the control input of a register when it needs a contested routing exit.
Moving relocates a register and recursively reconnects its control input.

## Fixture

The occupied SRC belongs to a complete route through the input’s Takeoff Tile.
The transit route has a separate numeric exit that bypasses the contested SRC.
The requester and transit owner have independent registered bindings.
The test uses the production routing and Moving entry points.

## Checks

- The input and output outcomes match the fixture’s available paths.
- The input completes its fallback and the cut transit takes its bypass.
- The transit binding keeps its owner and input pin.
- The operation leaves no deferred cut repair in the scheduler.
- The ownership audit checks the final physical leases.

## Failure signal

Stopping after the first failed trace can miss a legal input fallback.
Deferring a displaced binding can report completion with a real GAP still open.

## History

The original fixture reproduced competition for the control input.
Updated its assertions for blocking cut repair and hard Moving failure.
