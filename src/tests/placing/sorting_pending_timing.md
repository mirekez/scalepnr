# Sorting checks timing across admissions

Two placed registers feed a capture in a later admission.
The capture has an Outline target and no physical Tile.
The first register is fixed at its placed coordinates.
Each setup endpoint has its own clock constraint.

Moving the middle register toward its input improves its setup slack.
The same shift lengthens its output wire to the pending capture.
Placed timing estimates that wire from the capture's Outline target.

The tight case first measures an unsafe candidate directly.
It verifies that the candidate would worsen global worst slack.
It then runs normal PlaceSorting with the original coordinates.
Any committed movement must preserve worst slack.
The capture must stay pending throughout the invocation.

The relaxed case uses the same geometry and a looser capture clock.
The middle register can then move toward its source.
The test requires at least one such move and checks final setup slack.
The two cases differ only in the pending capture's required time.

Together these cases exercise the predictor and committed timing
with one endpoint still outside the current physical admission.
They check the same assertion as the synthesized Spider failure.

## History

Added after the 5k random two-clock mesh failed PlaceSorting
with a setup path that extended into a later Spider admission.
