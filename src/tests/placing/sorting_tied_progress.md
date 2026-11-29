# Sorting preserves progress on critical timing ties

Two setup paths tie at one constrained capture.
One launch is fixed and the other launch can move.
The movable launch also drives a less critical capture.
The clocked paths lie on one row of Tiles.

The first shift moves the launch two Tiles toward the tied capture.
The fixed path then determines the same worst slack.
The number of paths at that slack decreases.
The move leaves the neighbor slightly below its sorting threshold.

The neighbor can recover one Tile of distance safely.
Recovering both Tiles would recreate the earlier critical tie.
The neighbor's own timing improves in either case.
Both recoveries preserve the current worst slack.
The solver must preserve the earlier progress through the tie.

The test checks both accepted shifts and their measured slack changes.
It checks the final launch coordinate at the one-Tile compromise.
A small traversal limit keeps an oscillating implementation bounded.
The old predictor alternated between the two earlier positions.

The fixture uses distinct setup clocks for the two captures.
Both paths into the tied capture use the same calibrated delay model.

## History

Added after long Spider admissions repeated neutral timing shifts
during early PlaceSorting traversals.
