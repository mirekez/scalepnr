# fanout_docking_owner_grounding

## Purpose

Check that a new Fanout Takeoff preserves the original route's Grounding at its landing.
The new branch starts from the same trunk as the positive Takeoff test.

## Fixture

- Install a completed trunk through (7,7)/DST3079.
- Let foreign transit own the branch's intended departure SRC162.
- The first jump lands at (7,1)/DST162.
- Connect the original owner's mapped input to that DST.
- Keep the requesting approach connected beyond the protected landing.

## Checks

- Try the source-connected branch and reject the protected landing.
- Fail the branch and keep the existing SRC and DST leased.
- Keep both completed routes and all endpoint positions.
- Compare the original masks and audit the live route bindings.

## Failure evidence

A successful branch would indicate that the first jump stole Grounding.
A missing victim path would indicate a cut made before owner validation.

## History

Made this the protected landing control for the exact Fanout Takeoff.
