# fpga.moving_placement_observer_work

## Purpose

Check the Crossbar snapshot work performed by destination Moving.
Ordinary packing diagnostics read the live search's saved Crossbar states.
Detailed diagnostics retain a copy of the saved states for later inspection.
Disabling packing diagnostics avoids saving those states in the first place.

## Fixture

A source has a retained route that can lead to a better destination.
Destination Moving probes an arrival and packs the new destination.
The fixture runs the same relocation for each diagnostic setting.
Each run starts with fresh placement, routes, and Crossbar occupancy.

## Checks

The Forward trace invokes the observer only in default and detailed modes.
The default mode reads the saved path states without copying them again.
The disabled mode bypasses the placement observer entirely.
The detailed mode copies at least one saved Crossbar state.
Routing selects and commits the expected destination in all three runs.
The existing fixture also checks typed wire ownership after the move.

## History

The two-clock 10k CRC feedback test spent hundreds of milliseconds
probing packed destination candidates during a nested move.
The ordinary observer copied each saved Crossbar state at every probe.
Reading the saved states during the probe reduced that work.
The 50K run exposed path snapshots still being saved with packing tracing off.
The disabled-mode check now requires zero observer calls as well as zero copies.
