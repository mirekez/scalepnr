# Backward child return

Check that a reverse trace resumes its parent's next exit after a child fails.
Also check that cancellation reports the active child and its exact suffix.

## Fixture

The sink has a mapped input LOCAL and one physical ingress DST.
Two different SRCs can reach that ingress.
The first comes from a dead branch with a valid transit DST.
The second has a predecessor JUMP from the mapped driver.
Unrelated SRC, LOCAL and pin leases are present on the mesh.

## Checks

Without cancellation, the trace tries the dead SRC before the working SRC.
The successful path reaches the requested driver and sink pins.
With the driver probe disabled, the deepest failed suffix is retained.
The diagnostic begins at the DST where that suffix starts.

The cancellation control triggers when the first child's DST is leased.
The matching diagnostic includes the JUMP from that child toward the sink.
The trace visits no later sibling after cancellation.
All three controls preserve unrelated and temporary lease state.

## History

The cancellation control originally depended on the count of deadline polls.
The live child DST now identifies the intended cancellation point.
