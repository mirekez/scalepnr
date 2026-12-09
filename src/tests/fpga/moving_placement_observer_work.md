# fpga.moving_placement_observer_work

## Purpose

Check the Crossbar snapshot work performed by destination Moving.
Ordinary packing diagnostics read the live search's saved Crossbar states.
Detailed diagnostics retain a copy of the saved states for later inspection.
Disabling packing diagnostics avoids copying those states.

## Fixture

A source has a retained route that can lead to a better destination.
Destination Moving probes an arrival and packs the new destination.
The fixture runs the same relocation for each diagnostic setting.
Each run starts with fresh placement, routes, and Crossbar occupancy.

## Checks

The Forward trace invokes the placement observer in every configuration.
The default and disabled modes make zero diagnostic Crossbar copies.
The detailed mode copies at least one saved Crossbar state.
Routing selects and commits the expected destination in all three runs.
The existing fixture also checks typed wire ownership after the move.

## History

The two-clock 10k CRC feedback test spent hundreds of milliseconds
probing packed destination candidates during a nested move.
The ordinary observer copied each saved Crossbar state at every probe.
Reading the saved states during the probe reduced that work.
This case extends the existing disabled and detailed mode checks.
