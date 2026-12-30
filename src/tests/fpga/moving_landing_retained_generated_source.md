# moving_landing_retained_generated_source

Extend the unfinished connection from its last leased DST.

## Fixture

Use a five-Tile row and start the sink at (4,0).
Map the placed register's Q output to a LOCAL feeding SRC 5 at (0,0).
Resolve the JUMP to DST 7 at (1,0).
Register the prefix and lease the arrival.

## Placement

The driver and its helper belong to the same endpoint group.
The helper drives the actual binding from register slot 4.
Its mapped output can differ from the original driver in slot 0.
Moving must keep this output while it moves the sink.

## Checks

Require the sink at (2,0) in slot 4.
Preserve all fragments of the retained prefix.
Check that JOINTs 21 and 22 reach the mapped input.
Verify the DST, JOINT and input pin leases.
Audit the route ownership on Tiles 0 through 2.

## History

Prefix validation exposed a missing JUMP in the fixture.
The fixture now supplies both the output mapping and the JUMP.
