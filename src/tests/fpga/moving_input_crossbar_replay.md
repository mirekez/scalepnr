# fpga.moving_input_crossbar_replay

## Purpose

Keep forward transit angle-guided while Moving reconnects an existing input.
The production engine starts from its mapped Takeoffs and approaches Grounding.
Exhausting a transit Tile's fast choices returns control to the parent cursor.

## Fixture

The numeric mesh is a 10×10 crop of a live routing snapshot.
It restores crossbar masks, physical jumps, occupancy, deadends,
and packed input reservations before each of the four placement probes.
The fixture rebuilds the placed driver, sink, and their resource pin mappings.
Both mapped Takeoffs start outside the production Grounding window.
The production Moving connection entry point owns the search and its limits.

## Checks

The engine resolves both captured Takeoffs from the driver's output mapping.
The forward trace reaches the Grounding window and does Grounding work.
Global Docking expansion counts match the summary's window and typed terminal work.
A separate combinational search in an exhausted transit Tile breaks that equality.
A successful probe must return with a complete connection.
The fixture uses the same production limits as other Moving connections.

## History

Extracted from a recurring input stall in the 50K benchmark.
Typed terminal work gained its own counter when placed Moving added typed Grounding.
