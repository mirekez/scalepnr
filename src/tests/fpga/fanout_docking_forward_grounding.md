# fanout_docking_forward_grounding

## Purpose

Check that a long Fanout approach preserves an existing Grounding at its first landing.
The new branch's Takeoff would land on the existing owner's terminal DST.

## Fixture

- Use the 13-jump corridor from the free forward Docking case.
- Install a live requesting trunk and branch DST.
- Assign useful first departure SRC500 to a foreign route.
- Ground that route at the shared jump's landing at (7,6)/DST600.
- Keep the remainder of the requesting corridor connected.

## Checks

- Reject the branch and leave the new sink unrouted.
- Preserve both completed routes and the original endpoint placements.
- Require zero successful cuts and unchanged lease masks.
- Audit original route registrations and numeric owners.

## Failure evidence

A prematurely cut first jump would disconnect the victim's completed input.
The free control completes through the same long corridor.

## History

Kept the first-landing Grounding protection check after narrowing preemption.
